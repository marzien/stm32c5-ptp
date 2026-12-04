/**
  * @file    lwipopts_ptp.h
  * @brief   lwIP options for IEEE 1588 hardware timestamps. Include at the end of lwipopts.h.
  *
  * SPDX-License-Identifier: BSD-3-Clause
  */
#ifndef LWIPOPTS_PTP_H
#define LWIPOPTS_PTP_H

/* Rx hardware timestamp stored in each pbuf (filled by eth_ptp_hook_rx()). */
#define LWIP_PBUF_CUSTOM_DATA           u32_t ptp_ts_sec; u32_t ptp_ts_nsec; u8_t ptp_ts_valid;
#define LWIP_PBUF_CUSTOM_DATA_INIT(p)   do { (p)->ptp_ts_valid = 0U; } while (0)

/* PTP over UDP/IPv4 (ports 319/320) */
#if !defined(LWIP_UDP) || (LWIP_UDP != 1)
#error "PTP needs LWIP_UDP=1 in lwipopts.h (the tcp_echo examples set it to 0)"
#endif

/* PTP over UDP/IPv4 uses the 224.0.1.129 multicast group. */
#ifndef LWIP_IGMP
#define LWIP_IGMP                       1
#endif
#if LWIP_IGMP != 1
#error "PTP over UDP/IPv4 needs LWIP_IGMP=1"
#endif

/* ptp_slave.c needs 2 UDP pcbs and 1 timeout: also add 1 to MEMP_NUM_SYS_TIMEOUT in lwipopts.h. */
#ifndef MEMP_NUM_UDP_PCB
#define MEMP_NUM_UDP_PCB                6
#endif

#endif /* LWIPOPTS_PTP_H */
