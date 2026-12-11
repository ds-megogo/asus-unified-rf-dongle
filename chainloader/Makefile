TOOLCHAIN_PREFIX ?= arm-none-eabi-
CC      := $(TOOLCHAIN_PREFIX)gcc
OBJCOPY := $(TOOLCHAIN_PREFIX)objcopy
PYTHON  ?= python3

all: chainload-slot.bin

chainload.elf: chainload.S chainload.ld
	$(CC) -mcpu=cortex-m4 -mthumb -nostdlib -T chainload.ld chainload.S -o $@

chainload.bin: chainload.elf
	$(OBJCOPY) -O binary $< $@

chainload-slot.bin: chainload.bin ../tools/pack_slot.py
	$(PYTHON) ../tools/pack_slot.py $< $@

clean:
	rm -f chainload.elf chainload.bin chainload-slot.bin

.PHONY: all clean
