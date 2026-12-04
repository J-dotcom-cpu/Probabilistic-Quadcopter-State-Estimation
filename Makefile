# Makefile - TM4C123GH6PM (EK-TM4C123GXL), register level, no TivaWare
# Usage (from this folder, in Git Bash):
#   make         build build/drone.elf
#   make flash   program the LaunchPad with OpenOCD
#   make clean   delete the build folder

# Command lines start with "> " instead of a Tab, so copy-pasting can't break them
.RECIPEPREFIX = >

TARGET   = drone
SRCS     = $(wildcard src/*.c) startup.c $(wildcard lib/cmsis_dsp/*.c)
LDSCRIPT = tm4c123gh6pm.ld

CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

# inc/mavlink = the MAVLink C library (c_library_v2); mavlink.h is in its common/ folder
CFLAGS  = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
          -O0 -g -Wall -Wextra -std=c11 \
          -ffunction-sections -fdata-sections \
          -Iinc -Iinc/cmsis -Iinc/mavlink/common \
          -Wno-address-of-packed-member
LDFLAGS = -T $(LDSCRIPT) -nostartfiles --specs=nosys.specs -Wl,--gc-sections \
          -Wl,-Map=build/$(TARGET).map
LIBS    = -lm

all: build/$(TARGET).elf build/$(TARGET).bin

build/$(TARGET).elf: $(SRCS) $(wildcard inc/*.h inc/cmsis/*.h inc/cmsis/dsp/*.h) $(LDSCRIPT)
> mkdir -p build
> $(CC) $(CFLAGS) $(LDFLAGS) $(SRCS) $(LIBS) -o $@
> $(SIZE) $@

build/$(TARGET).bin: build/$(TARGET).elf
> $(OBJCOPY) -O binary $< $@

flash: build/$(TARGET).elf
> openocd -f board/ti_ek-tm4c123gxl.cfg -c "program $< verify reset exit"

clean:
> rm -rf build

.PHONY: all flash clean