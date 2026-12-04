/**
  ******************************************************************************
  * @file    stm32_eqos_ptp.h
  * @brief   IEEE 1588 PTP hardware clock for the STM32C5 Ethernet MAC (ETH1).
  *
  * The STM32C5A3/C59x Ethernet MAC is the same Synopsys Ethernet QoS IP as the
  * STM32H5/H7 MAC: identical MACTSCR/MACSSIR/MACSTxR/MACTSAR/MACPPSxR layout.
  * This module is a register-level port of the PTP clock code of the STM32H7
  * HAL (HAL_ETH_PTP_xxx) and of Zephyr's eth_stm32_hal_ptp.c, which ST's
  * STM32C5 HAL2 does not provide yet.
  *
  * It drives the PTP system time only (start, read, set, step, rate, PPS).
  * Per-packet Tx/Rx timestamps come from the DMA descriptors; see the
  * stm32c5xx_hal_eth PTP patch (USE_HAL_ETH_PTP).
  *
  * The module only needs the CMSIS device header and has no RTOS dependency.
  * Calls that change the clock must not run concurrently: serialize them with
  * a lock or call them from a single context.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#ifndef STM32_EQOS_PTP_H
#define STM32_EQOS_PTP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifndef STM32_EQOS_PTP_DEVICE_HEADER
#define STM32_EQOS_PTP_DEVICE_HEADER "stm32c5xx.h"
#endif
#include STM32_EQOS_PTP_DEVICE_HEADER

#ifdef __cplusplus
extern "C" {
#endif

#define EQOS_PTP_NSEC_PER_SEC        1000000000UL

/** Return codes */
#define EQOS_PTP_OK                  0
#define EQOS_PTP_ERR_PARAM          (-1)  /*!< Invalid argument                               */
#define EQOS_PTP_ERR_TIMEOUT        (-2)  /*!< A self-clearing MACTSCR/MACPPSCR bit got stuck */
#define EQOS_PTP_ERR_NOT_SUPPORTED  (-3)  /*!< MAC built without the timestamp feature        */
#define EQOS_PTP_ERR_BUSY           (-4)  /*!< PPS command still in progress                  */
#define EQOS_PTP_ERR_RANGE          (-5)  /*!< Rate adjustment outside the addend range        */

/** PTP time as kept by the MAC: 32-bit seconds, nanoseconds (digital rollover). */
typedef struct
{
  uint32_t sec;
  uint32_t nsec;
} eqos_ptp_time_t;

/** Which received packets get a timestamp. */
typedef enum
{
  /** Every received packet (TSENALL). This is what Zephyr does on STM32F7/H7.
      Each packet then uses two Rx descriptors (packet + context). */
  EQOS_PTP_RX_FILTER_ALL = 0,
  /** PTPv2 messages used by the E2E and P2P delay mechanisms, over Ethernet
      (0x88F7), UDP/IPv4 and UDP/IPv6 (SNAPTYPSEL=01, TSEVNTENA=0). Same
      setting as Zephyr's PTP_CLOCK_DWC_MAC_RX_TIMESTAMP_PTP. */
  EQOS_PTP_RX_FILTER_PTP_V2 = 1,
} eqos_ptp_rx_filter_t;

/** Clock state. One per MAC instance. */
typedef struct
{
  ETH_TypeDef *eth;            /*!< ETH1                                                  */
  uint32_t     ptp_clk_hz;     /*!< ETH1PTPCLK frequency (after the RCC ETH1PTPDIV divider) */
  uint32_t     ssinc_ns;       /*!< Sub-second increment, ns per accumulator overflow     */
  uint32_t     nominal_addend; /*!< Addend giving exactly 1e9 ns per second               */
  uint32_t     addend;         /*!< Addend currently programmed                           */
  int32_t      ppb;            /*!< Rate adjustment currently applied                     */
} eqos_ptp_t;

/**
  * @brief  Start the PTP clock.
  *
  * Call after HAL_ETH_Init()/HAL_ETH_SetConfig(): a MAC software reset clears the
  * timestamp registers. The clock starts at 0 s.
  *
  * The sub-second increment is the smallest divisor of 1e9 that leaves at least
  * 6 % margin on the addend (e.g. 8 ns at 144 MHz). A divisor of 1e9 keeps the
  * PPS output exact, and the margin covers any realistic rate correction.
  *
  * @param  p           Clock state to initialize
  * @param  eth         ETH instance (ETH1)
  * @param  ptp_clk_hz  ETH1PTPCLK frequency in Hz. Default source is HCLK, divider 1.
  * @param  rx_filter   Which received packets are timestamped
  * @retval EQOS_PTP_OK or a negative EQOS_PTP_ERR_xxx code
  */
int eqos_ptp_init(eqos_ptp_t *p, ETH_TypeDef *eth, uint32_t ptp_clk_hz, eqos_ptp_rx_filter_t rx_filter);

/** @brief Change the Rx timestamp filter without touching the clock. */
void eqos_ptp_set_rx_filter(eqos_ptp_t *p, eqos_ptp_rx_filter_t rx_filter);

/** @brief Read the PTP time (second rollover safe). */
void eqos_ptp_get_time(const eqos_ptp_t *p, eqos_ptp_time_t *t);

/** @brief Set the PTP time (TSINIT). */
int eqos_ptp_set_time(eqos_ptp_t *p, const eqos_ptp_time_t *t);

/**
  * @brief  Step the PTP time by a signed offset (TSUPDT), without stopping the clock.
  * @param  delta_ns  Offset to add, in ns. Negative values move the clock back.
  *                   |delta_ns| must be lower than 2^32 s.
  */
int eqos_ptp_adjust_time(eqos_ptp_t *p, int64_t delta_ns);

/**
  * @brief  Set the clock rate relative to nominal (fine correction through the addend).
  * @param  ppb  Frequency offset in parts per billion. Positive values speed the clock up.
  *              Replaces the previous value; it is not cumulative.
  */
int eqos_ptp_adjust_freq_ppb(eqos_ptp_t *p, int32_t ppb);

/** @brief Program a raw addend value (for drivers with their own rate math). */
int eqos_ptp_set_addend(eqos_ptp_t *p, uint32_t addend);

/**
  * @brief  Start a pulse train on ETH1_PPS_OUT (flexible PPS mode, PPS0).
  *
  * Rising edges occur at start, start + period, start + 2 * period, ... with a
  * 50 % duty cycle. Use start = next full second and period = 1e9 for a 1PPS
  * signal aligned on PTP seconds. Stepping the clock (set_time / adjust_time)
  * can put the next edge in the past: call this again after a step.
  *
  * @param  start      PTP time of the first rising edge, must be in the future
  * @param  period_ns  Period in ns, a multiple of ssinc_ns, at least 4 * ssinc_ns
  */
int eqos_ptp_pps_start(eqos_ptp_t *p, const eqos_ptp_time_t *start, uint32_t period_ns);

/** @brief Stop the pulse train started by eqos_ptp_pps_start(). */
int eqos_ptp_pps_stop(eqos_ptp_t *p);

/**
  * @brief  Fixed-mode 1 Hz output on ETH1_PPS_OUT, no target time to manage.
  *
  * In digital rollover mode PPSCTRL = n outputs bit (30 - n) of the nanoseconds
  * field; bit 30 never toggles, so PPSCTRL = 1 (bit 29) gives 1 Hz. This is the
  * setting Zephyr's DWC MAC PTP driver uses on the NUCLEO-C5A3ZG. The output is
  * high for ns >= 2^29 (536.870912 ms), so the falling edge marks the second.
  * Survives clock steps, unlike eqos_ptp_pps_start().
  */
void eqos_ptp_pps_fixed_1hz(eqos_ptp_t *p);

/* ---------------- time arithmetic helpers ---------------- */

/** @brief a - b in ns (seconds are taken modulo 2^32). */
static inline int64_t eqos_ptp_time_diff_ns(const eqos_ptp_time_t *a, const eqos_ptp_time_t *b)
{
  int64_t ds = (int64_t)(int32_t)(a->sec - b->sec);
  return (ds * (int64_t)EQOS_PTP_NSEC_PER_SEC) + ((int64_t)a->nsec - (int64_t)b->nsec);
}

/** @brief Time to ns since 0. */
static inline int64_t eqos_ptp_time_to_ns(const eqos_ptp_time_t *t)
{
  return ((int64_t)t->sec * (int64_t)EQOS_PTP_NSEC_PER_SEC) + (int64_t)t->nsec;
}

#ifdef __cplusplus
}
#endif

#endif /* STM32_EQOS_PTP_H */
