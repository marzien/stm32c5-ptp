#!/bin/bash
# Host tests (Linux, gcc). Needs:
#   DFP  = path to stm32c5xx-dfp      (github.com/STMicroelectronics/stm32c5xx-dfp)
#   LWIP = path to stm32-mw-lwip, branch hal2 (github.com/STMicroelectronics/stm32-mw-lwip)
set -e
cd "$(dirname "$0")"
: "${DFP:?set DFP}" "${LWIP:?set LWIP}"
B=build; mkdir -p $B/opts
H=$DFP/Include/stm32c5a3xx.h
# Host copy of ETH_TypeDef and ETH_* bit definitions
L1=$(grep -n '^typedef struct' $H | awk -F: -v e=$(grep -n '} ETH_TypeDef;' $H | cut -d: -f1) '$1<e{s=$1} END{print s}')
L2=$(grep -n '} ETH_TypeDef;' $H | cut -d: -f1)
{ echo '#pragma once'; echo '#include <stdint.h>'; echo '#define __IOM volatile'; echo '#define __IM volatile const'
  echo '#define __OM volatile'; sed -n "${L1},${L2}p" $H
  grep -E '^#define ETH_[A-Za-z0-9_]+\s' $H | grep -v 'ETH1\b\|_BASE' | sed -E 's#\s*/\*.*$##'; } > $B/host_device.h
# Minimal NO_SYS lwipopts for the host build
cat > $B/opts/lwipopts.h <<'EOT'
#pragma once
#define NO_SYS 1
#define LWIP_UDP 1
#define LWIP_TCP 0
#define LWIP_IGMP 1
#define LWIP_NETCONN 0
#define LWIP_SOCKET 0
#define SYS_LIGHTWEIGHT_PROT 0
#include "lwipopts_ptp.h"
EOT
INC="-I$B -I$B/opts -I../common -I../cube-lwip -I$LWIP/src/include -I$LWIP/ports/common"
CF="-std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function"
gcc $CF -I$B -I../common -o $B/test_ptp_core test_ptp_core.c -lm
gcc $CF -DSTM32_EQOS_PTP_DEVICE_HEADER='"host_device.h"' -I. $INC -o $B/sim_ptp_slave sim_ptp_slave.c ../cube-lwip/ptp_slave.c -lm
gcc $CF -DSTM32_EQOS_PTP_DEVICE_HEADER='"host_device.h"' -Istubinc $INC -o $B/test_classify test_classify.c \
    ../cube-lwip/eth_ptp_lwip.c ../common/stm32_eqos_ptp.c
$B/test_ptp_core
$B/test_classify
for a in "37000 123456789 5000" "-120000 0 5000" "250000 999999999 20000" "-499000 42 3000" "37000 0 5000 10000000"; do
  $B/sim_ptp_slave $a | tail -1
done
