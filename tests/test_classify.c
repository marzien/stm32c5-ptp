#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "lwip/pbuf.h"
#include "eth_ptp_lwip.h"
ETH_TypeDef fake_eth1;
/* minimal pbuf: one or two segments */
u16_t pbuf_copy_partial(const struct pbuf *p, void *d, u16_t len, u16_t off)
{ u16_t n = 0; uint8_t *o = d;
  for (; p && n < len; p = p->next) { if (off >= p->len) { off -= p->len; continue; }
    u16_t c = (u16_t)(p->len - off); if (c > len - n) c = (u16_t)(len - n);
    memcpy(o + n, (uint8_t *)p->payload + off, c); n += c; off = 0; }
  return n; }
static int fails; static int cb_calls; static eth_ptp_msg_info_t cb_info; static eqos_ptp_time_t cb_ts;
void eth_ptp_tx_timestamp_cb(const eth_ptp_msg_info_t *i, const eqos_ptp_time_t *t) { cb_calls++; cb_info = *i; cb_ts = *t; }
#define CHECK(c, m) do { if (!(c)) { fails++; printf("FAIL %s\n", m); } } while (0)
static size_t frame(uint8_t *b, int kind, uint8_t msg, uint16_t seq, int vlan, uint16_t dport, int frag)
{ size_t o = 0; memset(b, 0, 200); memcpy(b, "\x01\x00\x5e\x00\x01\x81", 6); o = 12;
  if (vlan) { b[o] = 0x81; b[o+1] = 0; b[o+2] = 0; b[o+3] = 5; o += 4; }
  if (kind == 0) { b[o] = 0x88; b[o+1] = 0xF7; o += 2; }
  else if (kind == 4) { b[o] = 0x08; b[o+1] = 0x00; o += 2; b[o] = 0x45; b[o+9] = 17; if (frag) b[o+6] = 0x20;
                        o += 20; b[o+2] = (uint8_t)(dport >> 8); b[o+3] = (uint8_t)dport; o += 8; }
  else { b[o] = 0x86; b[o+1] = 0xDD; o += 2; b[o] = 0x60; b[o+6] = 17; o += 40;
         b[o+2] = (uint8_t)(dport >> 8); b[o+3] = (uint8_t)dport; o += 8; }
  b[o] = msg; b[o+1] = 2; b[o+4] = 3; b[o+30] = (uint8_t)(seq >> 8); b[o+31] = (uint8_t)seq; return o + 44; }
int main(void)
{ uint8_t b[200]; struct pbuf p1, p2; eth_ptp_msg_info_t in;
  memset(&p1, 0, sizeof p1); memset(&p2, 0, sizeof p2);
  struct { int kind, vlan; uint16_t dport; int frag; uint8_t msg; int expect; uint8_t tr; } cases[] = {
    {0,0,0,0,0x1,1,0}, {0,1,0,0,0x0,1,0}, {4,0,319,0,0x1,1,1}, {4,1,320,0,0xB,1,1}, {4,0,123,0,0x1,0,1},
    {4,0,319,1,0x1,0,1}, {6,0,319,0,0x3,1,2}, {6,1,320,0,0x9,1,2} };
  for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
    size_t n = frame(b, cases[i].kind, cases[i].msg, (uint16_t)(0x1234 + i), cases[i].vlan, cases[i].dport, cases[i].frag);
    /* split the frame in two pbufs at byte 20 to test chains */
    p1.payload = b; p1.len = 20; p1.next = &p2; p2.payload = b + 20; p2.len = (u16_t)(n - 20); p2.next = NULL;
    p1.tot_len = (u16_t)n;
    memset(&in, 0, sizeof in);
    int r = eth_ptp_classify(&p1, &in);
    char m[80]; snprintf(m, sizeof m, "case %u classify", i); CHECK(r == cases[i].expect, m);
    if (r) { snprintf(m, sizeof m, "case %u fields", i);
      CHECK(in.msg_type == cases[i].msg && in.seq_id == 0x1234 + i && in.domain == 3 && in.transport == cases[i].tr, m); }
  }
  /* non-PTPv2 version */
  size_t n = frame(b, 4, 0x1, 7, 0, 319, 0); b[n - 44 + 1] = 1; p1.payload = b; p1.len = (u16_t)n; p1.next = NULL;
  CHECK(!eth_ptp_classify(&p1, &in), "PTPv1 rejected");
  /* hooks: Delay_Req gets TTSE, completion reports timestamp */
  n = frame(b, 4, 0x1, 0x55, 0, 319, 0); p1.len = (u16_t)n;
  hal_eth_tx_pkt_config_t cfg = {0}; eth_ptp_hook_tx_request(&p1, &cfg);
  CHECK(cfg.attributes & HAL_ETH_TX_PKT_CTRL_TTSE, "TTSE set for Delay_Req");
  hal_eth_tx_cb_pkt_data_t d = { HAL_ETH_TX_STATUS_LD | HAL_ETH_TX_STATUS_TTSS, 0, &p1, 1700000000u, 123u };
  eth_ptp_hook_tx_complete(&d);
  CHECK(cb_calls == 1 && cb_info.seq_id == 0x55 && cb_ts.sec == 1700000000u && cb_ts.nsec == 123u, "tx ts reported");
  eth_ptp_hook_tx_complete(&d); CHECK(cb_calls == 1, "slot freed after completion");
  /* Announce (general) gets no TTSE */
  n = frame(b, 4, 0xB, 1, 0, 320, 0); p1.len = (u16_t)n; cfg.attributes = 0; eth_ptp_hook_tx_request(&p1, &cfg);
  CHECK(cfg.attributes == 0, "no TTSE for Announce");
  /* slots exhaust and abort */
  n = frame(b, 4, 0x0, 9, 0, 319, 0); p1.len = (u16_t)n;
  struct pbuf q[5]; for (int i = 0; i < 5; i++) { q[i] = p1; cfg.attributes = 0; eth_ptp_hook_tx_request(&q[i], &cfg); }
  CHECK(eth_ptp_stats()->tx_ts_no_slot == 1, "5th in flight has no slot");
  for (int i = 0; i < 4; i++) eth_ptp_hook_tx_abort(&q[i]);
  cfg.attributes = 0; eth_ptp_hook_tx_request(&q[4], &cfg); CHECK(cfg.attributes & HAL_ETH_TX_PKT_CTRL_TTSE, "slot reusable after abort");
  /* missing TTSS */
  d.status = HAL_ETH_TX_STATUS_LD; d.p_data = &q[4]; eth_ptp_hook_tx_complete(&d);
  CHECK(eth_ptp_stats()->tx_ts_missing == 1 && cb_calls == 1, "missing ts counted");
  /* rx */
  struct pbuf r = {0}; hal_eth_rx_cb_pkt_data_t rd = {0}; rd.status = HAL_ETH_RX_STATUS_TSA; rd.timestamp_sec = 5; rd.timestamp_nsec = 6;
  eth_ptp_hook_rx(&r, &rd); eqos_ptp_time_t t; CHECK(eth_ptp_pbuf_rx_timestamp(&r, &t) && t.sec == 5 && t.nsec == 6, "rx ts");
  struct pbuf r2 = {0}; rd.status = 0; eth_ptp_hook_rx(&r2, &rd); CHECK(!eth_ptp_pbuf_rx_timestamp(&r2, &t), "no rx ts");
  printf("%s (%d failures)\n", fails ? "FAILED" : "ALL PASSED", fails); return fails != 0; }
