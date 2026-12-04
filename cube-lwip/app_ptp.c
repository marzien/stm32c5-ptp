/**
  ******************************************************************************
  * @file    app_ptp.c
  * @brief   NUCLEO-C5A3ZG: PTP slave on top of the STM32CubeC5 lwIP examples.
  *
  * Call app_ptp_start(&Netif1) once the interface has its IPv4 address
  * (end of app_lwip_init() with a static address, or when DHCP is bound),
  * and app_ptp_service() from the main loop next to app_lwip_service().
  * With FreeRTOS, run app_ptp_start() in the tcpip thread (tcpip_callback).
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#include <stdio.h>

#include "app_ptp.h"
#include "eth_ptp_lwip.h"
#include "ptp_slave.h"
#include "lwip/sys.h"

#ifndef APP_PTP_STATUS_PERIOD_MS
#define APP_PTP_STATUS_PERIOD_MS 10000U
#endif

static bool     app_ptp_running;
static uint32_t app_ptp_last_print;

int app_ptp_start(struct netif *netif)
{
  ptp_slave_config_t cfg;
  int ret;

  /* Timestamp only PTPv2 frames: every timestamped frame uses 2 Rx descriptors. */
  ret = eth_ptp_init(EQOS_PTP_RX_FILTER_PTP_V2);
  if (ret != EQOS_PTP_OK)
  {
    printf("[PTP] clock init failed (%d)\n", ret);
    return ret;
  }

  /* 1 Hz on PB5 (ETH1_PPS_OUT, AF10): falling edge on each PTP second. */
  eth_ptp_pps_pin_init();
  eqos_ptp_pps_fixed_1hz(eth_ptp_clock());

  ptp_slave_default_config(&cfg);
  cfg.log_each_sync = false;      /* app_ptp_service() prints a summary instead */
  if (ptp_slave_init(netif, eth_ptp_clock(), &cfg) != ERR_OK)
  {
    printf("[PTP] slave init failed\n");
    return -1;
  }
  app_ptp_running = true;
  app_ptp_last_print = sys_now();
  return 0;
}

void app_ptp_service(void)
{
  static const char *const state_name[] = { "LISTENING", "UNCALIBRATED", "SLAVE" };
  ptp_slave_status_t st;
  eqos_ptp_time_t now;
  const eth_ptp_stats_t *ts;

  if (!app_ptp_running || ((uint32_t)(sys_now() - app_ptp_last_print) < APP_PTP_STATUS_PERIOD_MS))
  {
    return;
  }
  app_ptp_last_print = sys_now();

  ptp_slave_get_status(&st);
  eqos_ptp_get_time(eth_ptp_clock(), &now);
  ts = eth_ptp_stats();
  printf("[PTP] %s time %lu.%09lu offset %ld ns delay %ld ns freq %ld ppb syncs %lu steps %lu"
         " (rx ts %lu, tx ts %lu/%lu)\n",
         state_name[st.state], (unsigned long)now.sec, (unsigned long)now.nsec,
         (long)st.offset_ns, (long)st.mean_path_delay_ns, (long)st.freq_ppb,
         (unsigned long)st.sync_count, (unsigned long)st.step_count,
         (unsigned long)ts->rx_ts, (unsigned long)ts->tx_ts_reported, (unsigned long)ts->tx_ts_requested);
}
