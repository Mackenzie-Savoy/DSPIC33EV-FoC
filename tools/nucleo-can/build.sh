#!/bin/sh
# Builds nucleo-can.elf/.hex/.bin with the STM32CubeCLT toolchain.
# Flash: copy nucleo-can.bin to the NODE_F042K6 drive, or
#   "$CLT/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe" -c port=SWD -w nucleo-can.hex -v -rst
set -e
cd "$(dirname "$0")"
CLT=${CLT:-/c/ST/STM32CubeCLT_1.20.0}
BIN=$CLT/GNU-tools-for-STM32/bin
"$BIN/arm-none-eabi-gcc" -mcpu=cortex-m0 -mthumb -Os -g -Wall -Wextra -std=c99 \
	-ffunction-sections -fdata-sections -nostdlib -nostartfiles \
	-T f042k6.ld -Wl,--gc-sections -Wl,-Map=nucleo-can.map \
	startup.c main.c -lgcc -o nucleo-can.elf
"$BIN/arm-none-eabi-objcopy" -O ihex nucleo-can.elf nucleo-can.hex
"$BIN/arm-none-eabi-objcopy" -O binary nucleo-can.elf nucleo-can.bin
"$BIN/arm-none-eabi-size" nucleo-can.elf
