#!/bin/bash
# 烧录从臂固件到大疆 C 板（SWD）。
# 依赖：sudo apt install openocd
# 调试器：ST-Link（默认）或 DAPLink/CMSIS-DAP。
set -e

cd "$(dirname "$0")/.."
FW=build/follower_fw.elf

if [ ! -f "$FW" ]; then
    echo "未找到 $FW，请先 make"
    exit 1
fi

INTERFACE="stlink"
if [ "${1:-}" = "dap" ]; then
    INTERFACE="cmsis-dap"
fi

echo "==> 烧录 $FW（接口 $INTERFACE）"
openocd \
    -f "interface/${INTERFACE}.cfg" \
    -f target/stm32f4x.cfg \
    -c "program $FW verify reset exit"
echo "==> 完成"
