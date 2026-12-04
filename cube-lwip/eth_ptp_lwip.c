/**
  ******************************************************************************
  * @file    eth_ptp_lwip.c
  * @brief   Glue between the STM32C5 HAL2 ETH driver (PTP patch), the PTP
  *          hardware clock (stm32_eqos_ptp) and lwIP.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  ******************************************************************************
  */
#include "eth_ptp_lwip.h"

#include <string.h>

#ifndef ETH_PTP_TX_SLOTS
#define ETH_PTP_TX_SLOTS 4U   /* timestamped frames in flight at the same time */
#endif

/* Bytes needed to reach the end of a PTP common header in the worst case:
   Ethernet 14 + VLAN 4 + IPv6 40 (or IPv4 up to 60) + UDP 8 + PTP header 34. */
#define ETH_PTP_PARSE_LEN 128U

#define PTP_HDR_LEN       34U

typedef struct
{
  const struct pbuf *p;      /* first pbuf, as given in tx_pkt_data.p_data */
  eth_ptp_msg_info_t info;
  bool               used;
} eth_ptp_tx_slot_t;

static eqos_ptp_t        eth_ptp_clk;
static eth_ptp_tx_slot_t eth_ptp_tx_slots[ETH_PTP_TX_SLOTS];
static eth_ptp_stats_t   eth_ptp_cnt;

static inline uint16_t rd16(const uint8_t *b)
{
  return (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
}

int eth_ptp_init(eqos_ptp_rx_filter_t rx_filter)
{
  uint32_t ptp_clk_hz;

  if (HAL_RCC_ETH1PTP_GetKernelClkSource() == HAL_RCC_ETH1PTP_CLK_SRC_NONE)
  {
    if (HAL_RCC_ETH1PTP_SetConfigKernelClk(HAL_RCC_ETH1PTP_CLK_SRC_HCLK, 1U) != HAL_OK)
    {
      return EQOS_PTP_ERR_PARAM;
    }
  }
  ptp_clk_hz = HAL_RCC_ETH1PTP_GetKernelClkFreq();

  /* Pass all multicast frames: 224.0.1.129 (01:00:5E:00:01:81), 224.0.0.107 and the
     L2 PTP addresses 01:1B:19:00:00:00 / 01:80:C2:00:00:0E. */
  ETH1->MACPFR |= ETH_MACPFR_PM;

  memset(eth_ptp_tx_slots, 0, sizeof(eth_ptp_tx_slots));
  memset(&eth_ptp_cnt, 0, sizeof(eth_ptp_cnt));

  return eqos_ptp_init(&eth_ptp_clk, ETH1, ptp_clk_hz, rx_filter);
}

eqos_ptp_t *eth_ptp_clock(void)
{
  return &eth_ptp_clk;
}

void eth_ptp_pps_pin_init(void)
{
  hal_gpio_config_t gpio_config;

  HAL_RCC_GPIOB_EnableClock();
  gpio_config.mode        = HAL_GPIO_MODE_ALTERNATE;
  gpio_config.pull        = HAL_GPIO_PULL_NO;
  gpio_config.speed       = HAL_GPIO_SPEED_FREQ_VERY_HIGH;
  gpio_config.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  gpio_config.alternate   = HAL_GPIO_AF10_ETH1_PPS_OUT;
  gpio_config.init_state  = HAL_GPIO_PIN_RESET;
  (void)HAL_GPIO_Init(HAL_GPIOB, HAL_GPIO_PIN_5, &gpio_config);
}

bool eth_ptp_classify(const struct pbuf *p, eth_ptp_msg_info_t *info)
{
  uint8_t  b[ETH_PTP_PARSE_LEN];
  uint16_t len;
  uint16_t off = 12U;
  uint16_t ptp;
  uint16_t ethertype;

  if (p == NULL)
  {
    return false;
  }
  len = pbuf_copy_partial(p, b, (u16_t)sizeof(b), 0U);
  if (len < (14U + PTP_HDR_LEN))
  {
    return false;
  }

  ethertype = rd16(&b[off]);
  if (ethertype == 0x8100U)             /* 802.1Q tag */
  {
    off += 4U;
    ethertype = rd16(&b[off]);
  }
  off += 2U;                            /* start of the Ethernet payload */

  if (ethertype == PTP_ETHERTYPE)
  {
    info->transport = ETH_PTP_TRANSPORT_L2;
    ptp = off;
  }
  else if (ethertype == 0x0800U)        /* IPv4 */
  {
    uint16_t ihl;
    if ((uint16_t)(off + 20U) > len)
    {
      return false;
    }
    ihl = (uint16_t)((b[off] & 0x0FU) * 4U);
    if (((b[off] >> 4) != 4U) || (ihl < 20U) || (b[off + 9U] != 17U)
        || ((rd16(&b[off + 6U]) & 0x3FFFU) != 0U))  /* not UDP, or a fragment */
    {
      return false;
    }
    off = (uint16_t)(off + ihl);
    info->transport = ETH_PTP_TRANSPORT_UDP4;
    ptp = (uint16_t)(off + 8U);
  }
  else if (ethertype == 0x86DDU)        /* IPv6, no extension header */
  {
    if (((uint16_t)(off + 40U) > len) || ((b[off] >> 4) != 6U) || (b[off + 6U] != 17U))
    {
      return false;
    }
    off = (uint16_t)(off + 40U);
    info->transport = ETH_PTP_TRANSPORT_UDP6;
    ptp = (uint16_t)(off + 8U);
  }
  else
  {
    return false;
  }

  if (info->transport != ETH_PTP_TRANSPORT_L2)
  {
    uint16_t dport;
    if ((uint16_t)(off + 8U) > len)
    {
      return false;
    }
    dport = rd16(&b[off + 2U]);
    if ((dport != PTP_EVENT_PORT) && (dport != PTP_GENERAL_PORT))
    {
      return false;
    }
  }

  if (((uint16_t)(ptp + PTP_HDR_LEN) > len) || ((b[ptp + 1U] & 0x0FU) != 2U))  /* PTPv2 only */
  {
    return false;
  }
  info->msg_type   = (uint8_t)(b[ptp] & 0x0FU);
  info->domain     = b[ptp + 4U];
  info->seq_id     = rd16(&b[ptp + 30U]);
  info->ptp_offset = ptp;
  return true;
}

bool eth_ptp_pbuf_rx_timestamp(const struct pbuf *p, eqos_ptp_time_t *ts)
{
  if ((p == NULL) || (p->ptp_ts_valid == 0U))
  {
    return false;
  }
  ts->sec  = p->ptp_ts_sec;
  ts->nsec = p->ptp_ts_nsec;
  return true;
}

void eth_ptp_hook_tx_request(struct pbuf *p, hal_eth_tx_pkt_config_t *p_tx_config)
{
  eth_ptp_msg_info_t info;

  /* Event messages (Sync, Delay_Req, Pdelay_Req, Pdelay_Resp) need a Tx timestamp. */
  if (!eth_ptp_classify(p, &info) || (info.msg_type > PTP_MSG_PDELAY_RESP))
  {
    return;
  }
  for (uint32_t i = 0U; i < ETH_PTP_TX_SLOTS; i++)
  {
    if (!eth_ptp_tx_slots[i].used)
    {
      eth_ptp_tx_slots[i].p    = p;
      eth_ptp_tx_slots[i].info = info;
      eth_ptp_tx_slots[i].used = true;
      p_tx_config->attributes |= HAL_ETH_TX_PKT_CTRL_TTSE;
      eth_ptp_cnt.tx_ts_requested++;
      return;
    }
  }
  eth_ptp_cnt.tx_ts_no_slot++;
}

void eth_ptp_hook_tx_abort(const struct pbuf *p)
{
  for (uint32_t i = 0U; i < ETH_PTP_TX_SLOTS; i++)
  {
    if (eth_ptp_tx_slots[i].used && (eth_ptp_tx_slots[i].p == p))
    {
      eth_ptp_tx_slots[i].used = false;
    }
  }
}

void eth_ptp_hook_tx_complete(const hal_eth_tx_cb_pkt_data_t *p_tx_pkt_data)
{
  if (((p_tx_pkt_data->status & HAL_ETH_TX_STATUS_LD) == 0U) || (p_tx_pkt_data->p_data == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < ETH_PTP_TX_SLOTS; i++)
  {
    if (eth_ptp_tx_slots[i].used && (eth_ptp_tx_slots[i].p == (const struct pbuf *)p_tx_pkt_data->p_data))
    {
      eth_ptp_msg_info_t info = eth_ptp_tx_slots[i].info;

      eth_ptp_tx_slots[i].used = false;     /* free the slot before the callback may send again */
      if ((p_tx_pkt_data->status & HAL_ETH_TX_STATUS_TTSS) != 0U)
      {
        eqos_ptp_time_t ts;
        ts.sec  = p_tx_pkt_data->timestamp_sec;
        ts.nsec = p_tx_pkt_data->timestamp_nsec;
        eth_ptp_cnt.tx_ts_reported++;
        eth_ptp_tx_timestamp_cb(&info, &ts);
      }
      else
      {
        eth_ptp_cnt.tx_ts_missing++;
      }
      return;
    }
  }
}

void eth_ptp_hook_rx(struct pbuf *p_first, const hal_eth_rx_cb_pkt_data_t *p_rx_pkt_data)
{
  if ((p_first != NULL) && ((p_rx_pkt_data->status & HAL_ETH_RX_STATUS_TSA) != 0U))
  {
    p_first->ptp_ts_sec   = p_rx_pkt_data->timestamp_sec;
    p_first->ptp_ts_nsec  = p_rx_pkt_data->timestamp_nsec;
    p_first->ptp_ts_valid = 1U;
    eth_ptp_cnt.rx_ts++;
  }
}

__attribute__((weak)) void eth_ptp_tx_timestamp_cb(const eth_ptp_msg_info_t *info, const eqos_ptp_time_t *ts)
{
  (void)info;
  (void)ts;
}

const eth_ptp_stats_t *eth_ptp_stats(void)
{
  return &eth_ptp_cnt;
}
