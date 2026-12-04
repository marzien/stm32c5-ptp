/**
  ******************************************************************************
  * @file    eth_ptp_lwip.h
  * @brief   Glue between the STM32C5 HAL2 ETH driver (PTP patch), the PTP
  *          hardware clock (stm32_eqos_ptp) and lwIP.
  *
  *  - starts the PTP clock and lets PTP multicast through the MAC filter,
  *  - requests a Tx timestamp for outgoing PTP event messages and reports it
  *    with the message type and sequenceId (no change needed in the sender),
  *  - attaches the Rx timestamp to the received pbuf.
  *
  * Requirements:
  *  - stm32c5xx_hal_eth PTP patch, built with USE_HAL_ETH_PTP=1,
  *  - lwipopts.h includes lwipopts_ptp.h (pbuf custom data for the timestamp),
  *  - the 3 hooks below called from eth_interface_no_os.c or
  *    eth_interface_freertos.c (see eth_interface-ptp.patch).
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#ifndef ETH_PTP_LWIP_H
#define ETH_PTP_LWIP_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32_hal.h"
#include "lwip/pbuf.h"
#include "stm32_eqos_ptp.h"

#ifdef __cplusplus
extern "C" {
#endif

#if !defined(USE_HAL_ETH_PTP) || (USE_HAL_ETH_PTP != 1)
#error "eth_ptp_lwip needs the stm32c5xx_hal_eth PTP patch and USE_HAL_ETH_PTP=1 for every file"
#endif

/** PTP message types (IEEE 1588-2008, table 19) */
#define PTP_MSG_SYNC                  0x0U
#define PTP_MSG_DELAY_REQ             0x1U
#define PTP_MSG_PDELAY_REQ            0x2U
#define PTP_MSG_PDELAY_RESP           0x3U
#define PTP_MSG_FOLLOW_UP             0x8U
#define PTP_MSG_DELAY_RESP            0x9U
#define PTP_MSG_PDELAY_RESP_FOLLOW_UP 0xAU
#define PTP_MSG_ANNOUNCE              0xBU
#define PTP_MSG_SIGNALING             0xCU
#define PTP_MSG_MANAGEMENT            0xDU

#define PTP_EVENT_PORT                319U
#define PTP_GENERAL_PORT              320U
#define PTP_ETHERTYPE                 0x88F7U

typedef enum
{
  ETH_PTP_TRANSPORT_L2   = 0,
  ETH_PTP_TRANSPORT_UDP4 = 1,
  ETH_PTP_TRANSPORT_UDP6 = 2,
} eth_ptp_transport_t;

/** Identifies a PTP message inside an Ethernet frame. */
typedef struct
{
  eth_ptp_transport_t transport;
  uint8_t             msg_type;      /*!< PTP_MSG_xxx                       */
  uint8_t             domain;
  uint16_t            seq_id;
  uint16_t            ptp_offset;    /*!< Offset of the PTP header in frame */
} eth_ptp_msg_info_t;

/**
  * @brief  Start the PTP clock on ETH1. Call once, after the lwIP netif is up
  *         (HAL_ETH_Init/SetConfig must have run: a MAC reset clears the clock).
  *
  *  - selects HCLK (prescaler 1) as ETH1PTPCLK if no source is selected,
  *  - sets "pass all multicast" in ETH_MACPFR: the HAL2 driver has no multicast
  *    filter API and mx_lwip's IGMP MAC filter hook is empty,
  *  - starts the clock at 0 with the given Rx timestamp filter.
  *
  * @retval EQOS_PTP_OK or a negative EQOS_PTP_ERR_xxx code
  */
int eth_ptp_init(eqos_ptp_rx_filter_t rx_filter);

/** @brief PTP clock instance started by eth_ptp_init(). */
eqos_ptp_t *eth_ptp_clock(void);

/** @brief Route ETH1_PPS_OUT to PB5 (AF10), as in Zephyr's nucleo_c5a3zg overlay. */
void eth_ptp_pps_pin_init(void);

/**
  * @brief  Find a PTPv2 message in an Ethernet frame (optional 802.1Q tag,
  *         EtherType 0x88F7, or UDP port 319/320 over IPv4/IPv6).
  * @retval true if the frame holds a PTPv2 message
  */
bool eth_ptp_classify(const struct pbuf *p, eth_ptp_msg_info_t *info);

/** @brief Rx timestamp of a received pbuf, if the MAC took one. */
bool eth_ptp_pbuf_rx_timestamp(const struct pbuf *p, eqos_ptp_time_t *ts);

/* ---------------- hooks for the lwIP Ethernet interface ---------------- */

/** @brief Before HAL_ETH_RequestTx(): adds HAL_ETH_TX_PKT_CTRL_TTSE for PTP event messages. */
void eth_ptp_hook_tx_request(struct pbuf *p, hal_eth_tx_pkt_config_t *p_tx_config);

/** @brief When HAL_ETH_RequestTx() finally fails for a frame passed to eth_ptp_hook_tx_request(). */
void eth_ptp_hook_tx_abort(const struct pbuf *p);

/** @brief In the Tx complete callback, before the pbuf is freed. */
void eth_ptp_hook_tx_complete(const hal_eth_tx_cb_pkt_data_t *p_tx_pkt_data);

/** @brief In the Rx complete callback, on the last descriptor, before netif->input(). */
void eth_ptp_hook_rx(struct pbuf *p_first, const hal_eth_rx_cb_pkt_data_t *p_rx_pkt_data);

/**
  * @brief  Tx timestamp of a PTP event message, called from the Tx complete path.
  *         Weak: the PTP stack (ptp_slave.c) provides its own.
  */
void eth_ptp_tx_timestamp_cb(const eth_ptp_msg_info_t *info, const eqos_ptp_time_t *ts);

/** Counters, for debugging */
typedef struct
{
  uint32_t tx_ts_requested;
  uint32_t tx_ts_reported;
  uint32_t tx_ts_missing;     /*!< TTSE set, no TTSS on completion      */
  uint32_t tx_ts_no_slot;     /*!< too many timestamped frames in flight */
  uint32_t rx_ts;
} eth_ptp_stats_t;

const eth_ptp_stats_t *eth_ptp_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* ETH_PTP_LWIP_H */
