/**
  ******************************************************************************
  * @file    ptp_slave.h
  * @brief   Minimal IEEE 1588-2008 (PTPv2) slave-only ordinary clock for lwIP.
  *
  *  - UDP/IPv4 multicast transport (224.0.1.129, ports 319/320),
  *  - end-to-end delay mechanism (Delay_Req / Delay_Resp),
  *  - one-step and two-step masters,
  *  - simplified best master selection on Announce data sets,
  *  - PI servo modelled on linuxptp's (kp 0.7, ki 0.3), first step above 20 us,
  *  - hardware timestamps from the STM32C5 MAC through eth_ptp_lwip.
  *
  * Not a full IEEE 1588 implementation: no master role, no P2P, no
  * management messages, no unicast negotiation. Enough to discipline the
  * NUCLEO-C5A3ZG clock to a ptp4l, Meinberg, or switch grandmaster.
  *
  * Threading: with NO_SYS = 1 call everything from the main loop (the lwIP
  * service loop). With an RTOS, call ptp_slave_init() from the tcpip thread
  * (tcpip_callback or LOCK_TCPIP_CORE); Tx timestamps arriving from the
  * Ethernet worker thread are handed to the tcpip thread internally.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#ifndef PTP_SLAVE_H
#define PTP_SLAVE_H

#include <stdbool.h>
#include <stdint.h>

#include "lwip/err.h"
#include "lwip/netif.h"
#include "stm32_eqos_ptp.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint8_t  domain;                 /*!< PTP domain, default 0                                   */
  uint32_t first_step_threshold_ns;/*!< Step instead of slew if |offset| exceeds this when not
                                        locked (default 20000, as linuxptp)                     */
  uint32_t relock_threshold_ns;    /*!< Unlock and step again if |offset| exceeds this when
                                        locked (default 1000000)                                */
  float    kp;                     /*!< PI proportional constant (default 0.7)                 */
  float    ki;                     /*!< PI integral constant (default 0.3)                     */
  int32_t  max_ppb;                /*!< Frequency correction clamp (default 500000 = 500 ppm)  */
  bool     log_each_sync;          /*!< Print offset / delay / frequency for each Sync          */
} ptp_slave_config_t;

typedef enum
{
  PTP_SLAVE_LISTENING = 0,          /*!< no master                         */
  PTP_SLAVE_UNCALIBRATED,           /*!< master selected, not locked yet   */
  PTP_SLAVE_SLAVE,                  /*!< servo locked                      */
} ptp_slave_state_t;

typedef struct
{
  ptp_slave_state_t state;
  int64_t  offset_ns;               /*!< last offset from master (local - master)  */
  int64_t  mean_path_delay_ns;      /*!< filtered one-way delay                    */
  int32_t  freq_ppb;                /*!< frequency correction applied              */
  uint8_t  master_clock_id[8];
  uint16_t master_port;
  uint32_t sync_count;
  uint32_t delay_count;
  uint32_t step_count;
  uint32_t rx_no_timestamp;         /*!< Sync received without hardware timestamp  */
  uint32_t delay_req_no_timestamp;  /*!< Delay_Req sent, no Tx timestamp           */
} ptp_slave_status_t;

/** @brief Fill a configuration with the defaults. */
void ptp_slave_default_config(ptp_slave_config_t *cfg);

/**
  * @brief  Start the slave on a netif. The PTP clock must already run (eth_ptp_init()).
  * @param  netif  Ethernet netif, with an IPv4 address
  * @param  clk    PTP hardware clock (eth_ptp_clock())
  * @param  cfg    Configuration, or NULL for the defaults
  */
err_t ptp_slave_init(struct netif *netif, eqos_ptp_t *clk, const ptp_slave_config_t *cfg);

/** @brief Copy of the current status. */
void ptp_slave_get_status(ptp_slave_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* PTP_SLAVE_H */
