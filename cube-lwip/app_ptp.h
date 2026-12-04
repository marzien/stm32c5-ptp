/**
  * @file    app_ptp.h
  * @brief   NUCLEO-C5A3ZG: PTP slave on top of the STM32CubeC5 lwIP examples.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  */
#ifndef APP_PTP_H
#define APP_PTP_H

#include "lwip/netif.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Start the PTP clock, the 1PPS output on PB5 and the PTP slave. 0 on success. */
int app_ptp_start(struct netif *netif);

/** @brief Print the PTP status every 10 s. Call from the main loop. */
void app_ptp_service(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_PTP_H */
