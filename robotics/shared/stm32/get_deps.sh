#!/bin/sh
# Downloads ST/ARM headers and the FreeRTOS kernel next to this script (not stored in the repo).
set -e
cd "$(dirname "$0")"; mkdir -p deps; cd deps
[ -d cmsis_device_f4 ] || git clone -q --depth 1 https://github.com/STMicroelectronics/cmsis_device_f4
[ -d CMSIS_5 ] || { git clone -q --depth 1 -b 5.9.0 --filter=blob:none --sparse https://github.com/ARM-software/CMSIS_5
                    git -C CMSIS_5 sparse-checkout set CMSIS/Core/Include; }
[ -d FreeRTOS-Kernel ] || git clone -q --depth 1 -b V11.1.0 https://github.com/FreeRTOS/FreeRTOS-Kernel
