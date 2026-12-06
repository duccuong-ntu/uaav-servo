CC = arm-none-eabi-gcc
CFLAGS = -mcpu=cortex-m3 -mthumb -Os -g -Wall -ffunction-sections -fdata-sections -ffreestanding -fno-tree-loop-distribute-patterns
LDFLAGS = -T link.ld -nostdlib -nostartfiles -Wl,--gc-sections

# pyocd has no built-in STM32F103C8 target; stm32f103rc works when the whole chip is erased first
PYOCD = python3 -m pyocd
TARGET = stm32f103rc

all: sts.elf

sts.elf: main.c link.ld
	$(CC) $(CFLAGS) main.c $(LDFLAGS) -o $@
	arm-none-eabi-size $@
	@arm-none-eabi-nm $@ | grep -q '^20000000 B dbg$$' || (echo "ERROR: dbg is not at 0x20000000"; exit 1)

flash: sts.elf
	$(PYOCD) load -t $(TARGET) -f 1000000 -e chip sts.elf
	$(PYOCD) commander -t $(TARGET) -c reset

clean:
	rm -f sts.elf

.PHONY: all flash clean
