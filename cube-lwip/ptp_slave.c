/**
  ******************************************************************************
  * @file    ptp_slave.c
  * @brief   Minimal IEEE 1588-2008 (PTPv2) slave-only ordinary clock for lwIP,
  *          using the STM32C5 MAC hardware timestamps.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#include "ptp_slave.h"
#include "eth_ptp_lwip.h"

#include <string.h>

#include "lwip/igmp.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/sys.h"
#include "lwip/timeouts.h"
#include "lwip/udp.h"
#if !NO_SYS
#include "lwip/tcpip.h"
#endif

#ifndef PTP_SLAVE_LOG
#define PTP_SLAVE_LOG(x) LWIP_PLATFORM_DIAG(x)
#endif

#define PTP_MCAST_ADDR            "224.0.1.129"
#define PTP_HDR_LEN               34U
#define PTP_SYNC_LEN              44U
#define PTP_FOLLOW_UP_LEN         44U
#define PTP_DELAY_REQ_LEN         44U
#define PTP_DELAY_RESP_LEN        54U
#define PTP_ANNOUNCE_LEN          64U
#define PTP_FLAG_TWO_STEP         0x02U       /* flagField[0] */
#define PTP_LOG_INTERVAL_UNKNOWN  0x7F
#define PTP_TICK_MS               125U
#define PTP_ANNOUNCE_TIMEOUT_N    3U
#define NSEC_PER_SEC              1000000000LL

/* ------------------------------------------------------------------------- */

typedef struct
{
  uint8_t clock_id[8];
  uint16_t port;
} port_id_t;

typedef struct
{
  uint8_t  priority1;
  uint8_t  clock_class;
  uint8_t  clock_accuracy;
  uint16_t variance;
  uint8_t  priority2;
  uint8_t  gm_id[8];
  uint16_t steps_removed;
} gm_dataset_t;

typedef struct
{
  uint64_t sec;      /* 48 bits on the wire */
  uint32_t nsec;
} ptp_ts_t;

static struct
{
  ptp_slave_config_t cfg;
  struct netif      *netif;
  eqos_ptp_t        *clk;
  struct udp_pcb    *ev_pcb;
  struct udp_pcb    *gen_pcb;
  ip_addr_t          mcast;
  port_id_t          me;

  /* master */
  bool               have_master;
  port_id_t          master;
  gm_dataset_t       master_ds;
  uint32_t           last_announce_ms;
  int8_t             log_announce_interval;

  /* Sync / Follow_Up */
  bool               sync_pending;     /* two-step Sync waiting for its Follow_Up */
  uint16_t           sync_seq;
  eqos_ptp_time_t    sync_t2;
  int64_t            sync_corr_ns;
  bool               ms_valid;         /* last_ms_diff usable for the delay      */
  int64_t            last_ms_diff;     /* t2 - t1 - corrections                  */
  int64_t            last_t1_ns;       /* master time of the last Sync, servo dt */

  /* Delay_Req / Delay_Resp */
  uint16_t           dreq_seq;
  bool               dreq_outstanding;
  bool               dreq_have_t3;
  bool               dreq_have_t4;
  eqos_ptp_time_t    dreq_t3;
  ptp_ts_t           dreq_t4;
  int64_t            dreq_corr_ns;
  int8_t             log_min_delay_req;
  uint32_t           next_dreq_ms;
  bool               delay_valid;
  int64_t            mean_path_delay;

  /* servo */
  uint32_t           servo_count;
  int64_t            servo_off0;
  int64_t            servo_t0;
  double             servo_integral;   /* ppb */
  int32_t            freq_ppb;

  ptp_slave_status_t st;
} ps;

#if !NO_SYS
/* Tx timestamps come from the Ethernet worker thread: hand them to the tcpip thread. */
static volatile struct
{
  uint16_t        seq;
  eqos_ptp_time_t ts;
  volatile bool   full;
} ps_t3_mailbox;
#endif

/* ------------------------------------------------------------------------- */

static uint16_t rd16(const uint8_t *b) { return (uint16_t)(((uint16_t)b[0] << 8) | b[1]); }
static uint32_t rd32(const uint8_t *b)
{
  return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}
static int64_t rd64s(const uint8_t *b)
{
  return (int64_t)(((uint64_t)rd32(b) << 32) | rd32(b + 4));
}
static void wr16(uint8_t *b, uint16_t v) { b[0] = (uint8_t)(v >> 8); b[1] = (uint8_t)v; }

static void rd_ts(const uint8_t *b, ptp_ts_t *t)
{
  t->sec  = ((uint64_t)rd16(b) << 32) | rd32(b + 2);
  t->nsec = rd32(b + 6);
}

static void rd_port(const uint8_t *b, port_id_t *p)
{
  memcpy(p->clock_id, b, 8);
  p->port = rd16(b + 8);
}

static bool port_eq(const port_id_t *a, const port_id_t *b)
{
  return (a->port == b->port) && (memcmp(a->clock_id, b->clock_id, 8) == 0);
}

/* correctionField is ns * 2^16 */
static int64_t corr_ns(const uint8_t *hdr)
{
  return rd64s(&hdr[8]) / 65536;
}

/* local (32-bit seconds) minus master (48-bit seconds), in ns */
static int64_t diff_local_master(const eqos_ptp_time_t *local, const ptp_ts_t *master)
{
  int64_t ds = (int64_t)(int32_t)(local->sec - (uint32_t)master->sec);
  return (ds * NSEC_PER_SEC) + ((int64_t)local->nsec - (int64_t)master->nsec);
}

static int64_t ts_to_ns(const ptp_ts_t *t)
{
  return ((int64_t)t->sec * NSEC_PER_SEC) + (int64_t)t->nsec;
}

static int64_t abs64(int64_t v) { return (v < 0) ? -v : v; }

static long clamp_long(int64_t v)
{
  if (v > 2000000000LL) { return 2000000000L; }
  if (v < -2000000000LL) { return -2000000000L; }
  return (long)v;
}

static uint32_t interval_ms(int8_t log2_s)
{
  if (log2_s == PTP_LOG_INTERVAL_UNKNOWN) { log2_s = 0; }
  if (log2_s < -3) { log2_s = -3; }
  if (log2_s > 4) { log2_s = 4; }
  return (log2_s >= 0) ? (1000UL << (uint8_t)log2_s) : (1000UL >> (uint8_t)(-log2_s));
}

/* ---------------------------- clock control ------------------------------ */

static void set_freq(double ppb)
{
  int32_t v;

  if (ppb > (double)ps.cfg.max_ppb) { ppb = (double)ps.cfg.max_ppb; }
  if (ppb < -(double)ps.cfg.max_ppb) { ppb = -(double)ps.cfg.max_ppb; }
  v = (int32_t)ppb;
  if (eqos_ptp_adjust_freq_ppb(ps.clk, v) == EQOS_PTP_OK)
  {
    ps.freq_ppb = v;
  }
}

static void step_clock(int64_t offset)
{
  (void)eqos_ptp_adjust_time(ps.clk, -offset);
  ps.st.step_count++;
  /* Local timestamps taken before the step are now meaningless. */
  ps.ms_valid      = false;
  ps.sync_pending  = false;
  ps.dreq_have_t3  = false;
  ps.dreq_have_t4  = false;
  ps.dreq_outstanding = false;
}

static void servo_reset(void)
{
  ps.servo_count = 0U;
  ps.st.state = ps.have_master ? PTP_SLAVE_UNCALIBRATED : PTP_SLAVE_LISTENING;
}

/* offset = local - master, t1_ns = master time of the Sync */
static void servo_sample(int64_t offset, int64_t t1_ns)
{
  double dt_s;

  if (ps.servo_count == 0U)
  {
    ps.servo_off0 = offset;
    ps.servo_t0   = t1_ns;
    ps.servo_count = 1U;
    return;
  }

  dt_s = (double)(t1_ns - ps.servo_t0) / 1e9;
  if ((dt_s <= 0.0) || (dt_s > 16.0))
  {
    ps.servo_off0 = offset;
    ps.servo_t0   = t1_ns;
    return;
  }

  if (ps.servo_count == 1U)
  {
    /* Two samples: the offset drifted by (off - off0) over dt, i.e. the local clock runs
       fast by that rate. Correct the frequency, then step the remaining offset. */
    double rate_err_ppb = (double)(offset - ps.servo_off0) / dt_s;
    double f = (double)ps.freq_ppb - rate_err_ppb;

    set_freq(f);
    ps.servo_integral = -(double)ps.freq_ppb;
    if (abs64(offset) > (int64_t)ps.cfg.first_step_threshold_ns)
    {
      step_clock(offset);
    }
    ps.servo_count = 2U;
    ps.servo_t0 = t1_ns;
    ps.st.state = PTP_SLAVE_SLAVE;
    return;
  }

  if (abs64(offset) > (int64_t)ps.cfg.relock_threshold_ns)
  {
    PTP_SLAVE_LOG(("[PTP] offset %ld ns too large, unlocking\n", clamp_long(offset)));
    servo_reset();
    ps.servo_off0 = offset;
    ps.servo_t0   = t1_ns;
    ps.servo_count = 1U;
    return;
  }

  /* PI controller, as linuxptp pi.c: ppb = -(kp * offset + integral). */
  {
    double ki_term = (double)ps.cfg.ki * (double)offset * dt_s;
    double f = -((double)ps.cfg.kp * (double)offset + ps.servo_integral + ki_term);

    if ((f < (double)ps.cfg.max_ppb) && (f > -(double)ps.cfg.max_ppb))
    {
      ps.servo_integral += ki_term;   /* no integration while saturated */
    }
    set_freq(f);
  }
  ps.servo_t0 = t1_ns;
}

/* ------------------------------ messages ---------------------------------- */

static void build_header(uint8_t *b, uint8_t msg_type, uint16_t len, uint16_t seq, uint8_t control)
{
  memset(b, 0, PTP_HDR_LEN);
  b[0] = msg_type & 0x0FU;
  b[1] = 2U;                           /* versionPTP */
  wr16(&b[2], len);
  b[4] = ps.cfg.domain;
  memcpy(&b[20], ps.me.clock_id, 8);
  wr16(&b[28], ps.me.port);
  wr16(&b[30], seq);
  b[32] = control;
  b[33] = (uint8_t)PTP_LOG_INTERVAL_UNKNOWN;
}

static void send_delay_req(void)
{
  struct pbuf *p;
  uint8_t msg[PTP_DELAY_REQ_LEN];

  if (ps.dreq_outstanding && !ps.dreq_have_t3)
  {
    ps.st.delay_req_no_timestamp++;
  }

  ps.dreq_seq++;
  ps.dreq_outstanding = true;
  ps.dreq_have_t3 = false;
  ps.dreq_have_t4 = false;

  build_header(msg, PTP_MSG_DELAY_REQ, PTP_DELAY_REQ_LEN, ps.dreq_seq, 1U);
  /* originTimestamp: 0, allowed for a two-step style Delay_Req (t3 comes from the MAC). */
  memset(&msg[PTP_HDR_LEN], 0, PTP_DELAY_REQ_LEN - PTP_HDR_LEN);

  p = pbuf_alloc(PBUF_TRANSPORT, PTP_DELAY_REQ_LEN, PBUF_RAM);
  if (p == NULL)
  {
    ps.dreq_outstanding = false;
    return;
  }
  (void)pbuf_take(p, msg, PTP_DELAY_REQ_LEN);
  (void)udp_sendto(ps.ev_pcb, p, &ps.mcast, PTP_EVENT_PORT);
  pbuf_free(p);
}

static void try_compute_delay(void)
{
  int64_t sample;

  if (!(ps.dreq_have_t3 && ps.dreq_have_t4 && ps.ms_valid))
  {
    return;
  }
  ps.dreq_outstanding = false;
  ps.dreq_have_t3 = false;
  ps.dreq_have_t4 = false;

  /* meanPathDelay = ((t2 - t1 - cSync) + (t4 - t3 - cDelayResp)) / 2 */
  {
    int64_t sm = -diff_local_master(&ps.dreq_t3, &ps.dreq_t4) - ps.dreq_corr_ns;  /* t4 - t3 - c */
    sample = (ps.last_ms_diff + sm) / 2;
  }
  if ((sample < 0) || (sample > 100000000LL))  /* > 100 ms: not a LAN, sample from a step */
  {
    return;
  }
  if (!ps.delay_valid)
  {
    ps.mean_path_delay = sample;
    ps.delay_valid = true;
  }
  else
  {
    ps.mean_path_delay += (sample - ps.mean_path_delay) / 8;   /* EMA, 1/8 */
  }
  ps.st.delay_count++;
}

static void process_sync(const ptp_ts_t *t1, const eqos_ptp_time_t *t2, int64_t corr)
{
  int64_t offset;

  ps.last_ms_diff = diff_local_master(t2, t1) - corr;
  ps.ms_valid = true;
  ps.last_t1_ns = ts_to_ns(t1);
  ps.st.sync_count++;

  offset = ps.last_ms_diff - (ps.delay_valid ? ps.mean_path_delay : 0);
  servo_sample(offset, ps.last_t1_ns);

  ps.st.offset_ns = offset;
  ps.st.mean_path_delay_ns = ps.delay_valid ? ps.mean_path_delay : 0;
  ps.st.freq_ppb = ps.freq_ppb;

  if (ps.cfg.log_each_sync)
  {
    PTP_SLAVE_LOG(("[PTP] %s offset %ld ns, delay %ld ns, freq %ld ppb\n",
                   (ps.st.state == PTP_SLAVE_SLAVE) ? "SLAVE" : "UNCAL",
                   clamp_long(offset), clamp_long(ps.st.mean_path_delay_ns), (long)ps.freq_ppb));
  }
}

/* Lower is better (IEEE 1588-2008 9.3.4, without the topology part). */
static int compare_ds(const gm_dataset_t *a, const gm_dataset_t *b)
{
  if (a->priority1 != b->priority1) { return (a->priority1 < b->priority1) ? -1 : 1; }
  if (a->clock_class != b->clock_class) { return (a->clock_class < b->clock_class) ? -1 : 1; }
  if (a->clock_accuracy != b->clock_accuracy) { return (a->clock_accuracy < b->clock_accuracy) ? -1 : 1; }
  if (a->variance != b->variance) { return (a->variance < b->variance) ? -1 : 1; }
  if (a->priority2 != b->priority2) { return (a->priority2 < b->priority2) ? -1 : 1; }
  {
    int c = memcmp(a->gm_id, b->gm_id, 8);
    if (c != 0) { return (c < 0) ? -1 : 1; }
  }
  if (a->steps_removed != b->steps_removed) { return (a->steps_removed < b->steps_removed) ? -1 : 1; }
  return 0;
}

static void handle_announce(const uint8_t *m, uint16_t len, const port_id_t *src)
{
  gm_dataset_t ds;

  if (len < PTP_ANNOUNCE_LEN)
  {
    return;
  }
  ds.priority1      = m[47];
  ds.clock_class    = m[48];
  ds.clock_accuracy = m[49];
  ds.variance       = rd16(&m[50]);
  ds.priority2      = m[52];
  memcpy(ds.gm_id, &m[53], 8);
  ds.steps_removed  = rd16(&m[61]);
  if (ds.steps_removed >= 255U)
  {
    return;
  }

  if (ps.have_master && port_eq(src, &ps.master))
  {
    ps.master_ds = ds;
  }
  else if (!ps.have_master || (compare_ds(&ds, &ps.master_ds) < 0))
  {
    ps.have_master = true;
    ps.master = *src;
    ps.master_ds = ds;
    ps.sync_pending = false;
    ps.ms_valid = false;
    ps.delay_valid = false;
    ps.dreq_outstanding = false;
    ps.log_min_delay_req = 0;
    servo_reset();
    memcpy(ps.st.master_clock_id, src->clock_id, 8);
    ps.st.master_port = src->port;
    PTP_SLAVE_LOG(("[PTP] new master %02x%02x%02x.%02x%02x.%02x%02x%02x-%u\n",
                   src->clock_id[0], src->clock_id[1], src->clock_id[2], src->clock_id[3],
                   src->clock_id[4], src->clock_id[5], src->clock_id[6], src->clock_id[7], src->port));
  }
  else
  {
    return;   /* worse than the current master */
  }
  ps.last_announce_ms = sys_now();
  ps.log_announce_interval = (int8_t)m[33];
}

static void handle_sync(const uint8_t *m, uint16_t len, struct pbuf *p)
{
  eqos_ptp_time_t t2;

  if (len < PTP_SYNC_LEN)
  {
    return;
  }
  if (!eth_ptp_pbuf_rx_timestamp(p, &t2))
  {
    ps.st.rx_no_timestamp++;
    return;
  }
  if ((m[6] & PTP_FLAG_TWO_STEP) != 0U)
  {
    ps.sync_pending = true;
    ps.sync_seq = rd16(&m[30]);
    ps.sync_t2 = t2;
    ps.sync_corr_ns = corr_ns(m);
  }
  else
  {
    ptp_ts_t t1;
    ps.sync_pending = false;
    rd_ts(&m[PTP_HDR_LEN], &t1);
    process_sync(&t1, &t2, corr_ns(m));
  }
}

static void handle_follow_up(const uint8_t *m, uint16_t len)
{
  ptp_ts_t t1;

  if ((len < PTP_FOLLOW_UP_LEN) || !ps.sync_pending || (rd16(&m[30]) != ps.sync_seq))
  {
    return;
  }
  ps.sync_pending = false;
  rd_ts(&m[PTP_HDR_LEN], &t1);
  process_sync(&t1, &ps.sync_t2, ps.sync_corr_ns + corr_ns(m));
}

static void handle_delay_resp(const uint8_t *m, uint16_t len)
{
  port_id_t req;

  if (len < PTP_DELAY_RESP_LEN)
  {
    return;
  }
  rd_port(&m[44], &req);
  if (!port_eq(&req, &ps.me) || !ps.dreq_outstanding || (rd16(&m[30]) != ps.dreq_seq))
  {
    return;
  }
  rd_ts(&m[PTP_HDR_LEN], &ps.dreq_t4);
  ps.dreq_corr_ns = corr_ns(m);
  ps.dreq_have_t4 = true;
  if ((int8_t)m[33] != PTP_LOG_INTERVAL_UNKNOWN)
  {
    ps.log_min_delay_req = (int8_t)m[33];
  }
  try_compute_delay();
}

static void on_t3(uint16_t seq, const eqos_ptp_time_t *ts)
{
  if (ps.dreq_outstanding && (seq == ps.dreq_seq))
  {
    ps.dreq_t3 = *ts;
    ps.dreq_have_t3 = true;
    try_compute_delay();
  }
}

#if !NO_SYS
static void t3_in_tcpip_thread(void *arg)
{
  (void)arg;
  if (ps_t3_mailbox.full)
  {
    eqos_ptp_time_t ts;
    uint16_t seq = ps_t3_mailbox.seq;
    ts.sec  = ps_t3_mailbox.ts.sec;
    ts.nsec = ps_t3_mailbox.ts.nsec;
    ps_t3_mailbox.full = false;
    on_t3(seq, &ts);
  }
}
#endif

/* Strong definition of the eth_ptp_lwip hook: Tx timestamp of our Delay_Req. */
void eth_ptp_tx_timestamp_cb(const eth_ptp_msg_info_t *info, const eqos_ptp_time_t *ts)
{
  if ((info->msg_type != PTP_MSG_DELAY_REQ) || (info->domain != ps.cfg.domain))
  {
    return;
  }
#if NO_SYS
  on_t3(info->seq_id, ts);
#else
  ps_t3_mailbox.seq = info->seq_id;
  ps_t3_mailbox.ts.sec = ts->sec;
  ps_t3_mailbox.ts.nsec = ts->nsec;
  ps_t3_mailbox.full = true;
  (void)tcpip_try_callback(t3_in_tcpip_thread, NULL);
#endif
}

static void ptp_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
  uint8_t m[PTP_ANNOUNCE_LEN];
  uint16_t len;
  uint8_t type;
  port_id_t src;

  (void)arg; (void)pcb; (void)addr; (void)port;

  len = pbuf_copy_partial(p, m, (u16_t)sizeof(m), 0U);
  if ((len < PTP_HDR_LEN) || ((m[1] & 0x0FU) != 2U) || (m[4] != ps.cfg.domain))
  {
    pbuf_free(p);
    return;
  }
  type = (uint8_t)(m[0] & 0x0FU);
  rd_port(&m[20], &src);
  if (memcmp(src.clock_id, ps.me.clock_id, 8) == 0)
  {
    pbuf_free(p);           /* our own Delay_Req */
    return;
  }

  if (type == PTP_MSG_ANNOUNCE)
  {
    handle_announce(m, len, &src);
  }
  else if (ps.have_master && port_eq(&src, &ps.master))
  {
    switch (type)
    {
      case PTP_MSG_SYNC:       handle_sync(m, len, p);      break;
      case PTP_MSG_FOLLOW_UP:  handle_follow_up(m, len);    break;
      case PTP_MSG_DELAY_RESP: handle_delay_resp(m, len);   break;
      default:                                              break;
    }
  }
  pbuf_free(p);
}

static void ptp_tick(void *arg)
{
  uint32_t now = sys_now();

  (void)arg;
  if (ps.have_master)
  {
    uint32_t timeout = PTP_ANNOUNCE_TIMEOUT_N * interval_ms(ps.log_announce_interval);
    if ((uint32_t)(now - ps.last_announce_ms) > timeout)
    {
      PTP_SLAVE_LOG(("[PTP] announce timeout, master lost\n"));
      ps.have_master = false;
      ps.ms_valid = false;
      ps.delay_valid = false;
      servo_reset();
    }
    else if (ps.ms_valid && ((int32_t)(now - ps.next_dreq_ms) >= 0))
    {
      send_delay_req();
      ps.next_dreq_ms = now + interval_ms(ps.log_min_delay_req);
    }
  }
  ps.st.state = (ps.have_master) ? ps.st.state : PTP_SLAVE_LISTENING;
  sys_timeout(PTP_TICK_MS, ptp_tick, NULL);
}

/* ------------------------------- public ----------------------------------- */

void ptp_slave_default_config(ptp_slave_config_t *cfg)
{
  cfg->domain = 0U;
  cfg->first_step_threshold_ns = 20000U;
  cfg->relock_threshold_ns = 1000000U;
  cfg->kp = 0.7f;
  cfg->ki = 0.3f;
  cfg->max_ppb = 500000;
  cfg->log_each_sync = true;
}

err_t ptp_slave_init(struct netif *netif, eqos_ptp_t *clk, const ptp_slave_config_t *cfg)
{
  err_t err;

  if ((netif == NULL) || (clk == NULL) || (netif->hwaddr_len != 6U))
  {
    return ERR_ARG;
  }
  memset(&ps, 0, sizeof(ps));
  if (cfg != NULL)
  {
    ps.cfg = *cfg;
  }
  else
  {
    ptp_slave_default_config(&ps.cfg);
  }
  ps.netif = netif;
  ps.clk = clk;
  ps.freq_ppb = clk->ppb;

  /* clockIdentity: EUI-64 from the MAC address (IEEE 1588-2008 7.5.2.2.2) */
  ps.me.clock_id[0] = netif->hwaddr[0];
  ps.me.clock_id[1] = netif->hwaddr[1];
  ps.me.clock_id[2] = netif->hwaddr[2];
  ps.me.clock_id[3] = 0xFFU;
  ps.me.clock_id[4] = 0xFEU;
  ps.me.clock_id[5] = netif->hwaddr[3];
  ps.me.clock_id[6] = netif->hwaddr[4];
  ps.me.clock_id[7] = netif->hwaddr[5];
  ps.me.port = 1U;

  (void)ipaddr_aton(PTP_MCAST_ADDR, &ps.mcast);
  err = igmp_joingroup_netif(netif, ip_2_ip4(&ps.mcast));
  if (err != ERR_OK)
  {
    return err;
  }

  ps.ev_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
  ps.gen_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
  if ((ps.ev_pcb == NULL) || (ps.gen_pcb == NULL))
  {
    return ERR_MEM;
  }
  err = udp_bind(ps.ev_pcb, IP4_ADDR_ANY, PTP_EVENT_PORT);
  if (err == ERR_OK)
  {
    err = udp_bind(ps.gen_pcb, IP4_ADDR_ANY, PTP_GENERAL_PORT);
  }
  if (err != ERR_OK)
  {
    return err;
  }
  udp_bind_netif(ps.ev_pcb, netif);
  udp_bind_netif(ps.gen_pcb, netif);
#if LWIP_MULTICAST_TX_OPTIONS
  udp_set_multicast_netif_addr(ps.ev_pcb, netif_ip4_addr(netif));
  udp_set_multicast_ttl(ps.ev_pcb, 1U);
#endif
  udp_recv(ps.ev_pcb, ptp_recv, NULL);
  udp_recv(ps.gen_pcb, ptp_recv, NULL);

  servo_reset();
  sys_timeout(PTP_TICK_MS, ptp_tick, NULL);
  PTP_SLAVE_LOG(("[PTP] slave started, domain %u, clock %02x%02x%02x.%02x%02x.%02x%02x%02x, ssinc %lu ns\n",
                 ps.cfg.domain, ps.me.clock_id[0], ps.me.clock_id[1], ps.me.clock_id[2], ps.me.clock_id[3],
                 ps.me.clock_id[4], ps.me.clock_id[5], ps.me.clock_id[6], ps.me.clock_id[7],
                 (unsigned long)clk->ssinc_ns));
  return ERR_OK;
}

void ptp_slave_get_status(ptp_slave_status_t *status)
{
  *status = ps.st;
}
