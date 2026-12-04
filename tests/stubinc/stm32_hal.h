/* host stub with the HAL ETH types used by eth_ptp_lwip.c */
#pragma once
#include <stdint.h>
#include "host_device.h"
#define USE_HAL_ETH_PTP 1
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } hal_status_t;
typedef struct hal_eth_tx_pkt_config_s { uint32_t attributes; void *p_data; } hal_eth_tx_pkt_config_t;
typedef struct hal_eth_tx_cb_pkt_data_s { uint32_t status, errors; void *p_data; uint32_t timestamp_sec, timestamp_nsec; } hal_eth_tx_cb_pkt_data_t;
typedef struct hal_eth_rx_cb_pkt_data_s { uint32_t status, errors; void *p_data; uint16_t vlan_tag, inner_vlan_tag; uint32_t timestamp_sec, timestamp_nsec; } hal_eth_rx_cb_pkt_data_t;
#define HAL_ETH_TX_PKT_CTRL_TTSE 0x40U
#define HAL_ETH_TX_STATUS_LD   (1UL << 28U)
#define HAL_ETH_TX_STATUS_TTSS (1UL << 17U)
#define HAL_ETH_RX_STATUS_TSA  (1UL << 14U)
typedef enum { HAL_RCC_ETH1PTP_CLK_SRC_NONE, HAL_RCC_ETH1PTP_CLK_SRC_HCLK } hal_rcc_eth1ptp_clk_src_t;
static inline hal_rcc_eth1ptp_clk_src_t HAL_RCC_ETH1PTP_GetKernelClkSource(void) { return HAL_RCC_ETH1PTP_CLK_SRC_HCLK; }
static inline hal_status_t HAL_RCC_ETH1PTP_SetConfigKernelClk(hal_rcc_eth1ptp_clk_src_t s, uint32_t d) { (void)s; (void)d; return HAL_OK; }
static inline uint32_t HAL_RCC_ETH1PTP_GetKernelClkFreq(void) { return 144000000U; }
extern ETH_TypeDef fake_eth1;
#define ETH1 (&fake_eth1)
typedef struct { int mode, pull, speed, output_type, alternate, init_state; } hal_gpio_config_t;
#define HAL_GPIO_MODE_ALTERNATE 2
#define HAL_GPIO_PULL_NO 0
#define HAL_GPIO_SPEED_FREQ_VERY_HIGH 3
#define HAL_GPIO_OUTPUT_PUSHPULL 0
#define HAL_GPIO_AF10_ETH1_PPS_OUT 10
#define HAL_GPIO_PIN_RESET 0
#define HAL_GPIOB 1
#define HAL_GPIO_PIN_5 (1U << 5)
static inline void HAL_RCC_GPIOB_EnableClock(void) {}
static inline hal_status_t HAL_GPIO_Init(int g, uint32_t pins, const hal_gpio_config_t *c) { (void)g; (void)pins; (void)c; return HAL_OK; }
