/* Host simulation of ptp_slave.c against a simulated two-step master and a
 * drifting local PTP clock. lwIP and the MAC are stubbed; ptp_slave.c is
 * compiled unchanged with the real lwIP headers. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#include "lwip/opt.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "lwip/igmp.h"
#include "lwip/timeouts.h"
#include "eth_ptp_lwip.h"
#include "ptp_slave.h"

/* ---------------- simulation parameters ---------------- */
static double  SIM_DRIFT_PPB   = 37000.0;   /* local oscillator error            */
static int64_t SIM_DELAY_MS_NS = 5000;      /* master->slave                     */
static int64_t SIM_DELAY_SM_NS = 5000;      /* slave->master                     */
static int64_t SIM_JITTER_NS   = 40;        /* +/- uniform                       */
static int64_t SIM_START_LOCAL = 123456789; /* local clock at true time 0, ns    */

/* ---------------- simulated local PTP clock ---------------- */
static long double sim_true_ns;        /* true time = master time */
static long double sim_local_ns;       /* local PTP clock          */
static int32_t sim_ppb;
static eqos_ptp_t sim_clk = { .ssinc_ns = 8 };

static void sim_advance(long double dt_ns)
{
  sim_true_ns += dt_ns;
  sim_local_ns += dt_ns * (1.0L + ((long double)SIM_DRIFT_PPB + (long double)sim_ppb) * 1e-9L);
}
static eqos_ptp_time_t ns_to_t(long double ns)
{
  int64_t v = (int64_t)ns;
  v -= v % 8;                       /* 8 ns timestamp resolution */
  eqos_ptp_time_t t = { (uint32_t)(v / 1000000000LL), (uint32_t)(v % 1000000000LL) };
  return t;
}
static double jitter(void) { return (double)((rand() % (2 * SIM_JITTER_NS + 1)) - SIM_JITTER_NS); }
/* local clock value at true time sim_true_ns + dt (no rate change inside dt) */
static long double local_at(double dt_ns) { return sim_local_ns + (long double)dt_ns * (1.0L + ((long double)SIM_DRIFT_PPB + sim_ppb) * 1e-9L); }

int eqos_ptp_adjust_time(eqos_ptp_t *p, int64_t delta_ns) { (void)p; sim_local_ns += (long double)delta_ns; return 0; }
int eqos_ptp_adjust_freq_ppb(eqos_ptp_t *p, int32_t ppb) { p->ppb = ppb; sim_ppb = ppb; return 0; }

/* ---------------- stubs: lwIP ---------------- */
const ip_addr_t ip_addr_any = IPADDR4_INIT(IPADDR_ANY);
static uint32_t sim_ms;
u32_t sys_now(void) { return sim_ms; }

static struct { sys_timeout_handler h; void *arg; uint32_t at; bool on; } tmr;
void sys_timeout(u32_t msecs, sys_timeout_handler handler, void *arg) { tmr.h = handler; tmr.arg = arg; tmr.at = sim_ms + msecs; tmr.on = true; }

static struct udp_pcb pcbs[2]; static int npcb;
static udp_recv_fn recv_fn[2];
struct udp_pcb *udp_new_ip_type(u8_t type) { (void)type; return &pcbs[npcb++]; }
err_t udp_bind(struct udp_pcb *pcb, const ip_addr_t *ipaddr, u16_t port) { (void)ipaddr; pcb->local_port = port; return ERR_OK; }
void udp_bind_netif(struct udp_pcb *pcb, const struct netif *netif) { (void)pcb; (void)netif; }
void udp_recv(struct udp_pcb *pcb, udp_recv_fn recv, void *recv_arg) { (void)recv_arg; recv_fn[pcb - pcbs] = recv; }
err_t igmp_joingroup_netif(struct netif *netif, const ip4_addr_t *groupaddr) { (void)netif; (void)groupaddr; return ERR_OK; }
int ip4addr_aton(const char *cp, ip4_addr_t *addr) { (void)cp; addr->addr = 0x810100E0u; return 1; }

struct pbuf *pbuf_alloc(pbuf_layer l, u16_t length, pbuf_type type)
{
  (void)l; (void)type;
  struct pbuf *p = calloc(1, sizeof(struct pbuf) + length);
  p->payload = (uint8_t *)(p + 1); p->len = p->tot_len = length; p->ref = 1;
  return p;
}
err_t pbuf_take(struct pbuf *buf, const void *dataptr, u16_t len) { memcpy(buf->payload, dataptr, len); return ERR_OK; }
u8_t pbuf_free(struct pbuf *p) { free(p); return 1; }
u16_t pbuf_copy_partial(const struct pbuf *p, void *dataptr, u16_t len, u16_t offset)
{
  u16_t n = (u16_t)((p->len - offset) < len ? (p->len - offset) : len);
  memcpy(dataptr, (const uint8_t *)p->payload + offset, n); return n;
}
bool eth_ptp_pbuf_rx_timestamp(const struct pbuf *p, eqos_ptp_time_t *ts)
{
  if (!p->ptp_ts_valid) return false;
  ts->sec = p->ptp_ts_sec; ts->nsec = p->ptp_ts_nsec; return true;
}

/* ---------------- simulated master ---------------- */
static const uint8_t M_ID[8] = { 0x00, 0x1b, 0x21, 0xff, 0xfe, 0x01, 0x02, 0x03 };
static uint16_t m_sync_seq, m_ann_seq;
static uint8_t me_id[10];

static void wr16(uint8_t *b, uint16_t v) { b[0] = (uint8_t)(v >> 8); b[1] = (uint8_t)v; }
static void wr_ts(uint8_t *b, long double ns)
{
  int64_t v = (int64_t)ns; uint64_t s = (uint64_t)(v / 1000000000LL); uint32_t n = (uint32_t)(v % 1000000000LL);
  b[0] = (uint8_t)(s >> 40); b[1] = (uint8_t)(s >> 32); b[2] = (uint8_t)(s >> 24); b[3] = (uint8_t)(s >> 16);
  b[4] = (uint8_t)(s >> 8); b[5] = (uint8_t)s; b[6] = (uint8_t)(n >> 24); b[7] = (uint8_t)(n >> 16);
  b[8] = (uint8_t)(n >> 8); b[9] = (uint8_t)n;
}
static void hdr(uint8_t *b, uint8_t type, uint16_t len, uint16_t seq, uint8_t flags0)
{
  memset(b, 0, len); b[0] = type; b[1] = 2; wr16(&b[2], len); b[6] = flags0;
  memcpy(&b[20], M_ID, 8); wr16(&b[28], 1); wr16(&b[30], seq); b[33] = 0;
}
static void deliver(int general, uint8_t *msg, uint16_t len, bool ts, long double local_rx_ns)
{
  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
  memcpy(p->payload, msg, len);
  if (ts) { eqos_ptp_time_t t = ns_to_t(local_rx_ns); p->ptp_ts_sec = t.sec; p->ptp_ts_nsec = t.nsec; p->ptp_ts_valid = 1; }
  recv_fn[general](NULL, &pcbs[general], p, NULL, general ? 320 : 319);
}
static void master_announce(void)
{
  uint8_t m[64]; hdr(m, 0xB, 64, m_ann_seq++, 0);
  m[47] = 128; m[48] = 6; m[49] = 0x21; wr16(&m[50], 0x4E5D); m[52] = 128; memcpy(&m[53], M_ID, 8);
  deliver(1, m, 64, false, 0);
}
static void master_sync(void)
{
  uint8_t m[44];
  long double t1 = sim_true_ns;
  hdr(m, 0x0, 44, m_sync_seq, 0x02);              /* two-step */
  deliver(0, m, 44, true, local_at(SIM_DELAY_MS_NS + jitter()));
  hdr(m, 0x8, 44, m_sync_seq, 0); wr_ts(&m[34], t1);
  deliver(1, m, 44, false, 0);
  m_sync_seq++;
}

/* Delay_Req sent by the slave: called through udp_sendto */
err_t udp_sendto(struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *dst_ip, u16_t dst_port)
{
  (void)pcb; (void)dst_ip; (void)dst_port;
  const uint8_t *q = p->payload;
  if ((q[0] & 0x0F) != 1) return ERR_OK;
  uint16_t seq = (uint16_t)((q[30] << 8) | q[31]);
  memcpy(me_id, &q[20], 10);
  /* MAC Tx timestamp t3, reported by the Tx complete path */
  eqos_ptp_time_t t3 = ns_to_t(sim_local_ns);
  eth_ptp_msg_info_t info = { ETH_PTP_TRANSPORT_UDP4, 1, 0, seq, 42 };
  eth_ptp_tx_timestamp_cb(&info, &t3);
  /* master receive time t4, Delay_Resp */
  long double t4 = sim_true_ns + SIM_DELAY_SM_NS + jitter();
  uint8_t m[54]; hdr(m, 0x9, 54, seq, 0); wr_ts(&m[34], t4); memcpy(&m[44], me_id, 10);
  deliver(1, m, 54, false, 0);
  return ERR_OK;
}

/* ---------------- run ---------------- */
int main(int argc, char **argv)
{
  struct netif nif; memset(&nif, 0, sizeof nif);
  uint8_t mac[6] = { 0x00, 0x80, 0xE1, 0x11, 0x22, 0x33 };
  memcpy(nif.hwaddr, mac, 6); nif.hwaddr_len = 6;
  int fails = 0;
  if (argc > 1) SIM_DRIFT_PPB = atof(argv[1]);
  if (argc > 2) SIM_START_LOCAL = atoll(argv[2]);
  long long jump = (argc > 4) ? atoll(argv[4]) : 0;
  if (argc > 3) { SIM_DELAY_MS_NS = atoll(argv[3]); SIM_DELAY_SM_NS = atoll(argv[3]); }
  srand(1);
  sim_true_ns = 1.765e18; sim_local_ns = (double)SIM_START_LOCAL;   /* master at ~2025 TAI */
  sim_true_ns = 1765000000.0L * 1e9L;

  ptp_slave_config_t cfg; ptp_slave_default_config(&cfg); cfg.log_each_sync = false;
  ptp_slave_init(&nif, &sim_clk, &cfg);

  ptp_slave_status_t st; double worst_late = 0;
  for (sim_ms = 1; sim_ms <= 180000; sim_ms++) {
    sim_advance(1e6);
    if (jump && sim_ms == 100000) { sim_true_ns += jump; printf("master jumps %lld ns\n", jump); }
    if (tmr.on && (int32_t)(sim_ms - tmr.at) >= 0) { tmr.on = false; tmr.h(tmr.arg); }
    if (sim_ms % 1000 == 500) master_announce();
    if (sim_ms % 1000 == 0) {
      master_sync();
      ptp_slave_get_status(&st);
      double true_off = (double)(sim_local_ns - sim_true_ns);
      if (sim_ms % 10000 == 0)
        printf("t=%3us state=%d offset=%7lld ns (true %9.0f) delay=%5lld ns freq=%7ld ppb steps=%lu\n",
               sim_ms / 1000, st.state, (long long)st.offset_ns, true_off, (long long)st.mean_path_delay_ns,
               (long)st.freq_ppb, (unsigned long)st.step_count);
      if (sim_ms >= 60000 && !(jump && sim_ms >= 100000 && sim_ms < 130000) && fabs(true_off) > worst_late) worst_late = fabs(true_off);
    }
  }
  ptp_slave_get_status(&st);
  if (st.state != PTP_SLAVE_SLAVE) { printf("FAIL not locked\n"); fails++; }
  if (worst_late > 200) { printf("FAIL true offset after 60 s up to %.0f ns\n", worst_late); fails++; }
  if (llabs(st.mean_path_delay_ns - SIM_DELAY_MS_NS) > 100) { printf("FAIL delay %lld\n", (long long)st.mean_path_delay_ns); fails++; }
  if (fabs(st.freq_ppb + SIM_DRIFT_PPB) > 200) { printf("FAIL freq %ld vs %.0f\n", (long)st.freq_ppb, -SIM_DRIFT_PPB); fails++; }
  printf("drift %.0f ppb: worst |true offset| after 60 s = %.0f ns, steps %lu -> %s\n",
         SIM_DRIFT_PPB, worst_late, (unsigned long)st.step_count, fails ? "FAILED" : "PASSED");
  return fails != 0;
}
