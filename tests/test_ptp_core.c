/* Host unit test for stm32_eqos_ptp.c: register values and time arithmetic.
 * The MAC is emulated in RAM; self-clearing bits are applied by a hook that
 * follows the Synopsys databook semantics (also used by Linux and Zephyr). */
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>
#include <string.h>
#include <math.h>

#include "host_device.h"
static ETH_TypeDef fake_eth;
static void hw_selfclear(volatile uint32_t *reg, uint32_t mask);
#define EQOS_PTP_SELFCLEAR_HOOK(reg, mask) hw_selfclear((reg), (mask))
#define STM32_EQOS_PTP_DEVICE_HEADER "host_device.h"
#include "stm32_eqos_ptp.c"

#define W(r) (*(volatile uint32_t *)&(r))
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void hw_selfclear(volatile uint32_t *reg, uint32_t mask)
{
  ETH_TypeDef *e = &fake_eth;
  if (reg != &e->MACTSCR) { *reg &= ~mask; return; }
  uint32_t v = e->MACTSCR;
  if (v & ETH_MACTSCR_TSINIT) {
    W(e->MACSTSR) = e->MACSTSUR;
    W(e->MACSTNR) = e->MACSTNUR & ETH_MACSTNUR_TSSS;
  }
  if (v & ETH_MACTSCR_TSUPDT) {
    uint32_t tss = e->MACSTSUR, tsss = e->MACSTNUR & ETH_MACSTNUR_TSSS;
    int64_t ns = e->MACSTNR; uint32_t s = e->MACSTSR;
    if (e->MACSTNUR & ETH_MACSTNUR_ADDSUB) {
      uint32_t sub_s = 0u - tss; int64_t sub_ns = 1000000000LL - tsss;
      ns -= sub_ns; s -= sub_s;
      if (ns < 0) { ns += 1000000000LL; s -= 1; }
    } else {
      ns += tsss; s += tss;
      if (ns >= 1000000000LL) { ns -= 1000000000LL; s += 1; }
    }
    W(e->MACSTSR) = s; W(e->MACSTNR) = (uint32_t)ns;
  }
  e->MACTSCR = v & ~(ETH_MACTSCR_TSINIT | ETH_MACTSCR_TSUPDT | ETH_MACTSCR_TSADDREG);
  (void)mask;
}

static void set_hw_time(uint32_t s, uint32_t ns) { W(fake_eth.MACSTSR) = s; W(fake_eth.MACSTNR) = ns; }

int main(void)
{
  eqos_ptp_t p;
  eqos_ptp_time_t t;

  memset(&fake_eth, 0, sizeof fake_eth);
  CHECK(eqos_ptp_init(&p, &fake_eth, 144000000, EQOS_PTP_RX_FILTER_ALL) == EQOS_PTP_ERR_NOT_SUPPORTED, "no TSSEL");
  W(fake_eth.MACHWF0R) = ETH_MACHWF0R_TSSEL;
  W(fake_eth.MACHWF2R) = 1u << ETH_MACHWF2R_PPSOUTNUM_Pos;

  /* ssinc / addend for a set of PTP clocks */
  struct { uint32_t hz, ssinc; } cases[] = {
    {144000000, 8}, {100000000, 16}, {72000000, 16}, {50000000, 25}, {25000000, 50}, {200000000, 8},
    {48000000, 25}, {8000000, 160},
  };
  for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
    int r = eqos_ptp_init(&p, &fake_eth, cases[i].hz, EQOS_PTP_RX_FILTER_PTP_V2);
    CHECK(r == 0, "init %u Hz r=%d", cases[i].hz, r);
    CHECK(p.ssinc_ns == cases[i].ssinc, "%u Hz: ssinc %u expected %u", cases[i].hz, p.ssinc_ns, cases[i].ssinc);
    double target = 1e9 / p.ssinc_ns, ratio = target / cases[i].hz;
    double ideal = ratio * 4294967296.0;
    CHECK(llabs((long long)p.nominal_addend - (long long)(ideal + 0.5)) <= 1, "%u Hz addend %u ideal %.1f", cases[i].hz, p.nominal_addend, ideal);
    CHECK(ratio <= 15.0 / 16.0, "headroom");
    /* frequency produced by the addend, error vs nominal in ppb */
    double f = (double)p.nominal_addend / 4294967296.0 * cases[i].hz * p.ssinc_ns;
    CHECK(fabs(f - 1e9) < 1.0, "%u Hz: clock %.3f ns/s", cases[i].hz, f);
    CHECK((fake_eth.MACSSIR >> 16) == p.ssinc_ns, "MACSSIR");
    CHECK(fake_eth.MACTSAR == p.nominal_addend, "MACTSAR");
    CHECK((fake_eth.MACTSCR & (ETH_MACTSCR_TSENA | ETH_MACTSCR_TSCTRLSSR | ETH_MACTSCR_TSCFUPDT)) ==
          (ETH_MACTSCR_TSENA | ETH_MACTSCR_TSCTRLSSR | ETH_MACTSCR_TSCFUPDT), "TSCR bits %08x", fake_eth.MACTSCR);
    CHECK((fake_eth.MACTSCR & ETH_MACTSCR_SNAPTYPSEL) == (1u << 16) && !(fake_eth.MACTSCR & ETH_MACTSCR_TSENALL), "filter v2");
  }
  CHECK(eqos_ptp_init(&p, &fake_eth, 4000000, EQOS_PTP_RX_FILTER_ALL) == EQOS_PTP_ERR_PARAM, "too slow clock");

  /* main config: 144 MHz HCLK */
  CHECK(eqos_ptp_init(&p, &fake_eth, 144000000, EQOS_PTP_RX_FILTER_ALL) == 0, "init");
  CHECK(fake_eth.MACTSCR & ETH_MACTSCR_TSENALL, "TSENALL");
  eqos_ptp_set_rx_filter(&p, EQOS_PTP_RX_FILTER_PTP_V2);
  CHECK(!(fake_eth.MACTSCR & ETH_MACTSCR_TSENALL) && (fake_eth.MACTSCR & ETH_MACTSCR_TSENA), "filter switch");
  eqos_ptp_get_time(&p, &t);
  CHECK(t.sec == 0 && t.nsec == 0, "start at 0");

  /* set time */
  eqos_ptp_time_t s = { 1764892800u, 123456789u };
  CHECK(eqos_ptp_set_time(&p, &s) == 0, "set");
  eqos_ptp_get_time(&p, &t);
  CHECK(t.sec == s.sec && t.nsec == s.nsec, "set/get %u.%09u", t.sec, t.nsec);
  s.nsec = 1000000000u;
  CHECK(eqos_ptp_set_time(&p, &s) == EQOS_PTP_ERR_PARAM, "nsec range");

  /* offsets: compare with 64-bit reference */
  int64_t deltas[] = { 0, 1, -1, 999999999, -999999999, 1000000000, -1000000000, 1500000000, -1500000000,
                       -123456789, 123456789, -5000000000LL, 86400000000123LL, -86400000000123LL, -876543211 };
  for (unsigned i = 0; i < sizeof deltas / sizeof deltas[0]; i++) {
    for (uint32_t base_ns = 0; base_ns < 1000000000u; base_ns += 333333333u) {
      set_hw_time(1764892800u, base_ns);
      int64_t before = 1764892800LL * 1000000000LL + base_ns;
      CHECK(eqos_ptp_adjust_time(&p, deltas[i]) == 0, "adjust");
      eqos_ptp_get_time(&p, &t);
      int64_t after = (int64_t)t.sec * 1000000000LL + t.nsec;
      CHECK(after - before == deltas[i], "delta %" PRId64 " base %u: got %" PRId64, deltas[i], base_ns, after - before);
      CHECK(t.nsec < 1000000000u, "nsec range after adjust");
    }
  }
  /* Zephyr's encoding of a negative sub-second step must be identical to ours. */
  set_hw_time(10, 0);
  eqos_ptp_adjust_time(&p, -100);
  CHECK(fake_eth.MACSTSUR == 0 && fake_eth.MACSTNUR == (ETH_MACSTNUR_ADDSUB | (1000000000u - 100u)), "zephyr encoding");

  /* rate */
  CHECK(eqos_ptp_adjust_freq_ppb(&p, 0) == 0 && fake_eth.MACTSAR == p.nominal_addend, "ppb 0");
  CHECK(eqos_ptp_adjust_freq_ppb(&p, 100000) == 0, "ppb +100 ppm");
  double rel = ((double)fake_eth.MACTSAR / p.nominal_addend - 1.0) * 1e9;
  CHECK(fabs(rel - 100000) < 1.0, "+100 ppm -> %.3f ppb", rel);
  CHECK(eqos_ptp_adjust_freq_ppb(&p, -500000) == 0, "ppb -500 ppm");
  rel = ((double)fake_eth.MACTSAR / p.nominal_addend - 1.0) * 1e9;
  CHECK(fabs(rel + 500000) < 1.0, "-500 ppm -> %.3f ppb", rel);
  CHECK(eqos_ptp_adjust_freq_ppb(&p, 50000000) == 0, "+5 %% inside headroom");
  CHECK(eqos_ptp_adjust_freq_ppb(&p, 200000000) == EQOS_PTP_ERR_RANGE, "+20 %% out of range");
  CHECK(p.ppb == 50000000, "ppb kept on error");

  /* PPS */
  eqos_ptp_time_t st = { 100, 0 };
  CHECK(eqos_ptp_pps_start(&p, &st, 1000000000u) == 0, "pps");
  CHECK(fake_eth.MACPPSIR == 125000000u - 1u && fake_eth.MACPPSWR == 62500000u - 1u, "pps interval/width %u %u",
        fake_eth.MACPPSIR, fake_eth.MACPPSWR);
  CHECK((fake_eth.MACPPSCR & 0xFF) == (ETH_MACPPSCR_PPSEN0 | (2u << 5) | 2u), "PPSCR %08x", fake_eth.MACPPSCR);
  CHECK(fake_eth.MACPPSTTSR == 100 && fake_eth.MACPPSTTNR == 0, "target");
  CHECK(eqos_ptp_pps_start(&p, &st, 1000000001u) == EQOS_PTP_ERR_PARAM, "period not multiple");
  CHECK(eqos_ptp_pps_start(&p, &st, 16u) == EQOS_PTP_ERR_PARAM, "period too short");
  CHECK(eqos_ptp_pps_stop(&p) == 0 && (fake_eth.MACPPSCR & 0xFF) == ETH_MACPPSCR_PPSEN0, "stop");

  W(fake_eth.MACPPSCR) = 0xFFu;
  eqos_ptp_pps_fixed_1hz(&p);
  CHECK((fake_eth.MACPPSCR & 0xFF) == 1u, "fixed 1Hz PPSCR %08x", fake_eth.MACPPSCR);
  /* rollover-safe read: emulate sec ticking between reads is not possible with RAM, check diff helper */
  eqos_ptp_time_t a = { 5, 100 }, b = { 4, 999999900 };
  CHECK(eqos_ptp_time_diff_ns(&a, &b) == 200, "diff");
  CHECK(eqos_ptp_time_diff_ns(&b, &a) == -200, "diff neg");
  eqos_ptp_time_t w1 = { 0, 5 }, w0 = { 0xFFFFFFFFu, 999999995 };
  CHECK(eqos_ptp_time_diff_ns(&w1, &w0) == 10, "diff across 2^32 s wrap");

  printf("%s (%d failures)\n", fails ? "FAILED" : "ALL PASSED", fails);
  return fails != 0;
}
