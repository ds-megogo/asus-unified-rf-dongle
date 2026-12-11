TOOLCHAIN_PREFIX ?= arm-none-eabi-
CC      := $(TOOLCHAIN_PREFIX)gcc
OBJCOPY := $(TOOLCHAIN_PREFIX)objcopy
SIZE    := $(TOOLCHAIN_PREFIX)size

CFLAGS  := -mcpu=cortex-m4 -mthumb -Os -ffunction-sections -fdata-sections \
           -Wall -Wextra -Wno-unused-parameter -fno-builtin -nostdlib -g
LDFLAGS := -T linker.ld -Wl,--gc-sections -nostdlib -lgcc

SRCS := startup.c usbd.c esb_omni.c ble_aircis.c main.c
OBJS := $(SRCS:.c=.o)

all: omni_unified.bin

omni_unified.elf: $(OBJS) linker.ld
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

omni_unified.bin: omni_unified.elf
	$(OBJCOPY) -O binary $< $@
	ls -la $@

%.o: %.c nrf52820.h usbd.h esb_omni.h ble_aircis.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) omni_unified.elf omni_unified.bin

.PHONY: all clean
