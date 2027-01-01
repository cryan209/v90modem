CC_ARM ?= clang
LD_ARM ?= arm-none-eabi-ld
OBJCOPY_ARM ?= arm-none-eabi-objcopy
CFLAGS_ARM = --target=arm-none-eabi -mcpu=arm7tdmi -marm -O2 -ffreestanding -fno-builtin -fno-stack-protector -Wall -Wextra
.PHONY: all clean
all: build/baud-modem.gba
build:
	mkdir -p build
build/boot.o: boot.s | build
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
build/modem_tones.o: modem_tones.c modem_tones.h sine256.h protocol_fixture.h rrc_tables.h | build
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
build/gba_main.o: gba_main.c modem_tones.h font5x7.h | build
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
build/baud-modem.elf: build/boot.o build/modem_tones.o build/gba_main.o gba.ld
	$(LD_ARM) -T gba.ld -Map build/baud-modem.map $(filter %.o,$^) -o $@
build/baud-modem.gba: build/baud-modem.elf fix_header.py
	$(OBJCOPY_ARM) -O binary $< $@
	python3 fix_header.py $@
clean:
	rm -rf build

MGBA_PREFIX ?= /opt/homebrew/opt/mgba
.PHONY: test
build/test_mgba: test_mgba.c modem_tones.c modem_tones.h sine256.h protocol_fixture.h rrc_tables.h | build
	$(CC) -O2 -I$(MGBA_PREFIX)/include test_mgba.c modem_tones.c -L$(MGBA_PREFIX)/lib -lmgba -Wl,-rpath,$(MGBA_PREFIX)/lib -o $@
test: build/baud-modem.gba build/test_mgba
	build/test_mgba build/baud-modem.gba build/actual-speaker.wav
	python3 verify_audio.py build/actual-speaker.wav
