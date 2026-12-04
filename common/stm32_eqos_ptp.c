/**
  ******************************************************************************
  * @file    stm32_eqos_ptp.c
  * @brief   IEEE 1588 PTP hardware clock for the STM32C5 Ethernet MAC (ETH1).
  *
  * Register sequences follow the STM32H7 HAL (HAL_ETH_PTP_SetConfig,
  * HAL_ETH_PTP_SetTime, HAL_ETH_PTP_AddTimeOffset), Zephyr's
  * drivers/ethernet/eth_stm32_hal_ptp.c and Linux stmmac (dwmac4/dwmac5) for the
  * same Synopsys Ethernet QoS MAC.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#include "stm32_eqos_ptp.h"

/* Bounded wait for self-clearing bits. TSINIT/TSUPDT/TSADDREG clear within a few
   PTP clock cycles; this only protects against a MAC that is not clocked. */
#ifndef EQOS_PTP_WAIT_LOOPS
#define EQOS_PTP_WAIT_LOOPS 100000UL
#endif

/* Host unit tests define this to emulate the self-clearing bits. Empty on target. */
#ifndef EQOS_PTP_SELFCLEAR_HOOK
#define EQOS_PTP_SELFCLEAR_HOOK(reg, mask) do { } while (0)
#endif

/* Divisors of 1e9 usable as sub-second increment (8-bit SSINC field). With one of
   these the PTP time advances by an exact number of increments per second, which
   keeps the flexible PPS output exact. */
static const uint8_t eqos_ptp_ssinc_table[] =
{
  1U, 2U, 4U, 5U, 8U, 10U, 16U, 20U, 25U, 32U, 40U, 50U, 64U, 80U, 100U, 125U, 128U, 160U, 200U, 250U
};

/* Keep the nominal addend at or below 15/16 of 2^32 so the rate can be raised. */
#define EQOS_PTP_ADDEND_HEADROOM_NUM 15ULL
#define EQOS_PTP_ADDEND_HEADROOM_DEN 16ULL

#define EQOS_PTP_PPS0_MASK (ETH_MACPPSCR_PPSCMD | ETH_MACPPSCR_PPSEN0 | \
                            ETH_MACPPSCR_TRGTMODSEL0 | ETH_MACPPSCR_MCGREN0)
#define EQOS_PPSCMD_START_TRAIN     0x2UL
#define EQOS_PPSCMD_STOP_IMMEDIATE  0x5UL
#define EQOS_TRGTMODSEL_PPS_ONLY    0x2UL

static int eqos_ptp_wait_clear(volatile uint32_t *reg, uint32_t mask)
{
  for (uint32_t i = 0UL; i < EQOS_PTP_WAIT_LOOPS; i++)
  {
    EQOS_PTP_SELFCLEAR_HOOK(reg, mask);
    if ((*reg & mask) == 0UL)
    {
      return EQOS_PTP_OK;
    }
  }
  return EQOS_PTP_ERR_TIMEOUT;
}

static int eqos_ptp_wait_time_idle(ETH_TypeDef *eth)
{
  return eqos_ptp_wait_clear(&eth->MACTSCR, ETH_MACTSCR_TSINIT | ETH_MACTSCR_TSUPDT);
}

static uint32_t eqos_ptp_filter_bits(eqos_ptp_rx_filter_t rx_filter)
{
  if (rx_filter == EQOS_PTP_RX_FILTER_PTP_V2)
  {
    /* PTPv2, all messages (SNAPTYPSEL = 01, TSEVNTENA = 0), over Ethernet, UDP/IPv4, UDP/IPv6. */
    return ETH_MACTSCR_TSVER2ENA | ETH_MACTSCR_TSIPENA | ETH_MACTSCR_TSIPV4ENA | ETH_MACTSCR_TSIPV6ENA
           | (1UL << ETH_MACTSCR_SNAPTYPSEL_Pos);
  }
  return ETH_MACTSCR_TSENALL;
}

#define EQOS_PTP_FILTER_MASK (ETH_MACTSCR_TSENALL | ETH_MACTSCR_TSVER2ENA | ETH_MACTSCR_TSIPENA | \
                              ETH_MACTSCR_TSIPV4ENA | ETH_MACTSCR_TSIPV6ENA | ETH_MACTSCR_TSEVNTENA | \
                              ETH_MACTSCR_TSMSTRENA | ETH_MACTSCR_SNAPTYPSEL | ETH_MACTSCR_TSENMACADDR)

int eqos_ptp_init(eqos_ptp_t *p, ETH_TypeDef *eth, uint32_t ptp_clk_hz, eqos_ptp_rx_filter_t rx_filter)
{
  uint32_t ssinc = 0UL;
  uint64_t addend;
  int ret;

  if ((p == NULL) || (eth == NULL) || (ptp_clk_hz == 0UL))
  {
    return EQOS_PTP_ERR_PARAM;
  }
  if ((eth->MACHWF0R & ETH_MACHWF0R_TSSEL) == 0UL)
  {
    return EQOS_PTP_ERR_NOT_SUPPORTED;
  }

  /* Smallest divisor of 1e9 such that 1e9 / ssinc <= 15/16 * ptp_clk_hz. */
  for (uint32_t i = 0UL; i < (sizeof(eqos_ptp_ssinc_table) / sizeof(eqos_ptp_ssinc_table[0])); i++)
  {
    uint64_t target_hz = EQOS_PTP_NSEC_PER_SEC / eqos_ptp_ssinc_table[i];
    if ((target_hz * EQOS_PTP_ADDEND_HEADROOM_DEN) <= ((uint64_t)ptp_clk_hz * EQOS_PTP_ADDEND_HEADROOM_NUM))
    {
      ssinc = eqos_ptp_ssinc_table[i];
      break;
    }
  }
  if (ssinc == 0UL)
  {
    return EQOS_PTP_ERR_PARAM; /* PTP clock below ~4.3 MHz */
  }

  /* addend = 2^32 * (1e9 / ssinc) / ptp_clk_hz, rounded. Fits: 2^32 * 1e9 < 2^62. */
  addend = (((uint64_t)1U << 32) * EQOS_PTP_NSEC_PER_SEC + ((uint64_t)ssinc * ptp_clk_hz) / 2U)
           / ((uint64_t)ssinc * ptp_clk_hz);

  p->eth            = eth;
  p->ptp_clk_hz     = ptp_clk_hz;
  p->ssinc_ns       = ssinc;
  p->nominal_addend = (uint32_t)addend;
  p->ppb            = 0;

  /* Timestamp trigger interrupt masked, as in Zephyr; PPS uses no interrupt. */
  eth->MACIER &= ~ETH_MACIER_TSIE;

  /* Enable timestamping, digital rollover (nsec field counts to 999 999 999). */
  eth->MACTSCR = ETH_MACTSCR_TSENA | ETH_MACTSCR_TSCTRLSSR | eqos_ptp_filter_bits(rx_filter);

  /* Sub-second increment: SSINC[23:16], SNSINC = 0 (ssinc is an integer number of ns). */
  eth->MACSSIR = (ssinc << ETH_MACSSIR_SSINC_Pos) & ETH_MACSSIR_SSINC;

  /* Program the addend then switch to fine correction (the addend accumulator drives the time). */
  ret = eqos_ptp_set_addend(p, p->nominal_addend);
  if (ret != EQOS_PTP_OK)
  {
    return ret;
  }
  eth->MACTSCR |= ETH_MACTSCR_TSCFUPDT;

  /* Start the clock at 0. */
  {
    const eqos_ptp_time_t zero = { 0UL, 0UL };
    ret = eqos_ptp_set_time(p, &zero);
  }
  return ret;
}

void eqos_ptp_set_rx_filter(eqos_ptp_t *p, eqos_ptp_rx_filter_t rx_filter)
{
  uint32_t v = p->eth->MACTSCR;
  /* Never write back the self-clearing command bits. */
  v &= ~(EQOS_PTP_FILTER_MASK | ETH_MACTSCR_TSINIT | ETH_MACTSCR_TSUPDT | ETH_MACTSCR_TSADDREG);
  p->eth->MACTSCR = v | eqos_ptp_filter_bits(rx_filter);
}

void eqos_ptp_get_time(const eqos_ptp_t *p, eqos_ptp_time_t *t)
{
  uint32_t sec1;
  uint32_t nsec;
  uint32_t sec2;

  sec1 = p->eth->MACSTSR;
  nsec = p->eth->MACSTNR & ETH_MACSTNR_TSSS;
  sec2 = p->eth->MACSTSR;

  /* Seconds rolled over between the reads: nanoseconds were read after the rollover
     if they are small, so they belong to sec2. Same rule as Zephyr. */
  if ((sec1 != sec2) && (nsec < (EQOS_PTP_NSEC_PER_SEC / 2UL)))
  {
    sec1 = sec2;
  }
  t->sec  = sec1;
  t->nsec = nsec;
}

int eqos_ptp_set_time(eqos_ptp_t *p, const eqos_ptp_time_t *t)
{
  ETH_TypeDef *eth = p->eth;
  int ret;

  if (t->nsec >= EQOS_PTP_NSEC_PER_SEC)
  {
    return EQOS_PTP_ERR_PARAM;
  }
  ret = eqos_ptp_wait_time_idle(eth);
  if (ret != EQOS_PTP_OK)
  {
    return ret;
  }
  eth->MACSTSUR = t->sec;
  eth->MACSTNUR = t->nsec;          /* ADDSUB = 0 */
  eth->MACTSCR |= ETH_MACTSCR_TSINIT;
  return eqos_ptp_wait_clear(&eth->MACTSCR, ETH_MACTSCR_TSINIT);
}

int eqos_ptp_adjust_time(eqos_ptp_t *p, int64_t delta_ns)
{
  ETH_TypeDef *eth = p->eth;
  bool negative = (delta_ns < 0);
  uint64_t mag = negative ? (uint64_t)(-(delta_ns + 1)) + 1U : (uint64_t)delta_ns;
  uint64_t sec = mag / EQOS_PTP_NSEC_PER_SEC;
  uint32_t nsec = (uint32_t)(mag % EQOS_PTP_NSEC_PER_SEC);
  int ret;

  if (sec > 0xFFFFFFFFULL)
  {
    return EQOS_PTP_ERR_PARAM;
  }
  ret = eqos_ptp_wait_time_idle(eth);
  if (ret != EQOS_PTP_OK)
  {
    return ret;
  }

  if (negative)
  {
    /* Subtraction in digital rollover mode (Synopsys databook, Linux dwmac4_adjust_systime):
       TSS = 2^32 - sec, TSSS = 1e9 - nsec, ADDSUB = 1. */
    eth->MACSTSUR = (uint32_t)(0U - (uint32_t)sec);
    eth->MACSTNUR = ETH_MACSTNUR_ADDSUB | ((uint32_t)EQOS_PTP_NSEC_PER_SEC - nsec);
  }
  else
  {
    eth->MACSTSUR = (uint32_t)sec;
    eth->MACSTNUR = nsec;
  }
  eth->MACTSCR |= ETH_MACTSCR_TSUPDT;
  return eqos_ptp_wait_clear(&eth->MACTSCR, ETH_MACTSCR_TSUPDT);
}

int eqos_ptp_set_addend(eqos_ptp_t *p, uint32_t addend)
{
  ETH_TypeDef *eth = p->eth;
  int ret = eqos_ptp_wait_clear(&eth->MACTSCR, ETH_MACTSCR_TSADDREG);

  if (ret != EQOS_PTP_OK)
  {
    return ret;
  }
  eth->MACTSAR = addend;
  eth->MACTSCR |= ETH_MACTSCR_TSADDREG;
  ret = eqos_ptp_wait_clear(&eth->MACTSCR, ETH_MACTSCR_TSADDREG);
  if (ret == EQOS_PTP_OK)
  {
    p->addend = addend;
  }
  return ret;
}

int eqos_ptp_adjust_freq_ppb(eqos_ptp_t *p, int32_t ppb)
{
  /* addend = nominal * (1 + ppb / 1e9). |ppb| <= 2^31 keeps the product within int64. */
  int64_t delta = ((int64_t)p->nominal_addend * (int64_t)ppb) / (int64_t)EQOS_PTP_NSEC_PER_SEC;
  int64_t addend = (int64_t)p->nominal_addend + delta;
  int ret;

  if ((addend <= 0) || (addend > (int64_t)0xFFFFFFFFLL))
  {
    return EQOS_PTP_ERR_RANGE;
  }
  ret = eqos_ptp_set_addend(p, (uint32_t)addend);
  if (ret == EQOS_PTP_OK)
  {
    p->ppb = ppb;
  }
  return ret;
}

int eqos_ptp_pps_start(eqos_ptp_t *p, const eqos_ptp_time_t *start, uint32_t period_ns)
{
  ETH_TypeDef *eth = p->eth;
  uint32_t ticks;
  uint32_t v;

  if (((eth->MACHWF2R & ETH_MACHWF2R_PPSOUTNUM) == 0UL) || (start->nsec >= EQOS_PTP_NSEC_PER_SEC))
  {
    return (start->nsec >= EQOS_PTP_NSEC_PER_SEC) ? EQOS_PTP_ERR_PARAM : EQOS_PTP_ERR_NOT_SUPPORTED;
  }
  if ((period_ns % p->ssinc_ns) != 0UL)
  {
    return EQOS_PTP_ERR_PARAM;
  }
  ticks = period_ns / p->ssinc_ns;          /* interval in units of the sub-second increment */
  if (ticks < 4UL)
  {
    return EQOS_PTP_ERR_PARAM;
  }
  if ((eth->MACPPSTTNR & ETH_MACPPSTTNR_TRGTBUSY0) != 0UL)
  {
    return EQOS_PTP_ERR_BUSY;
  }

  /* Flexible PPS mode, target time drives PPS0 only (no interrupt). Same sequence as Linux
     dwmac5_flex_pps_config(). */
  v = eth->MACPPSCR & ~EQOS_PTP_PPS0_MASK;
  v |= (EQOS_TRGTMODSEL_PPS_ONLY << ETH_MACPPSCR_TRGTMODSEL0_Pos) | ETH_MACPPSCR_PPSEN0;
  eth->MACPPSCR = v;

  eth->MACPPSTTSR = start->sec;
  eth->MACPPSTTNR = start->nsec;           /* digital rollover: value in ns */
  eth->MACPPSIR   = ticks - 1UL;           /* registers hold "value - 1" */
  eth->MACPPSWR   = (ticks / 2UL) - 1UL;   /* 50 % duty cycle */

  eth->MACPPSCR = v | (EQOS_PPSCMD_START_TRAIN << ETH_MACPPSCR_PPSCMD_Pos);
  return EQOS_PTP_OK;
}

void eqos_ptp_pps_fixed_1hz(eqos_ptp_t *p)
{
  uint32_t v = p->eth->MACPPSCR & ~EQOS_PTP_PPS0_MASK;   /* PPSEN0 = 0: fixed mode */
  p->eth->MACPPSCR = v | (1UL << ETH_MACPPSCR_PPSCTRL_Pos);
}

int eqos_ptp_pps_stop(eqos_ptp_t *p)
{
  ETH_TypeDef *eth = p->eth;
  uint32_t v;

  if ((eth->MACPPSTTNR & ETH_MACPPSTTNR_TRGTBUSY0) != 0UL)
  {
    return EQOS_PTP_ERR_BUSY;
  }
  v = eth->MACPPSCR & ~EQOS_PTP_PPS0_MASK;
  eth->MACPPSCR = v | ETH_MACPPSCR_PPSEN0 | (EQOS_PPSCMD_STOP_IMMEDIATE << ETH_MACPPSCR_PPSCMD_Pos);
  return eqos_ptp_wait_clear(&eth->MACPPSCR, ETH_MACPPSCR_PPSCMD);
}
