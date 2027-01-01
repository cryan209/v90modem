CC_ARM ?= clang
LD_ARM ?= arm-none-eabi-ld
OBJCOPY_ARM ?= arm-none-eabi-objcopy
DUPLEX ?= 0
PROFILE ?= $(if $(filter 1,$(DUPLEX)),4,0)
BIS ?= 0
ifeq ($(DUPLEX),1)
ifneq ($(PROFILE),4)
$(error DUPLEX=1 uses the measurement profile 4)
endif
ifneq ($(BIS),0)
$(error V.8bis is a separate demo)
endif
else ifeq ($(PROFILE),4)
$(error PROFILE=4 requires DUPLEX=1)
endif
BUILD ?= $(if $(filter 1,$(DUPLEX)),build/duplex,$(if $(filter 1,$(BIS)),build/v8bis,$(if $(filter 0,$(PROFILE)),build,build/profile$(PROFILE))))
DEMO_FLAGS = -DGBA_PROFILE=$(PROFILE) $(if $(filter 1,$(DUPLEX)),-DGBA_DUPLEX,) $(if $(filter 1,$(BIS)),-DGBA_BIS_ONLY,)
DUPLEX_OBJ = $(if $(filter 1,$(DUPLEX)),$(BUILD)/duplex_call.o,)
DUPLEX_SRC = $(if $(filter 1,$(DUPLEX)),duplex_call.c,)
FIXTURES = protocol_fixture.h $(wildcard protocol_fixture_*.h)
CFLAGS_ARM = $(DEMO_FLAGS) --target=arm-none-eabi -mcpu=arm7tdmi -marm -O2 -ffreestanding -fno-builtin -fno-stack-protector -Wall -Wextra
.PHONY: all clean
all: $(BUILD)/baud-modem.gba
$(BUILD):
	mkdir -p $(BUILD)
$(BUILD)/boot.o: boot.s | $(BUILD)
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
$(BUILD)/modem_tones.o: modem_tones.c modem_tones.h sine256.h $(FIXTURES) rrc_tables.h | $(BUILD)
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
$(BUILD)/duplex_call.o: duplex_call.c duplex_call.h modem_tones.h $(FIXTURES) | $(BUILD)
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
$(BUILD)/gba_main.o: gba_main.c modem_tones.h demo.h duplex_call.h font5x7.h $(FIXTURES) | $(BUILD)
	$(CC_ARM) $(CFLAGS_ARM) -c $< -o $@
$(BUILD)/baud-modem.elf: $(BUILD)/boot.o $(BUILD)/modem_tones.o $(BUILD)/gba_main.o $(DUPLEX_OBJ) gba.ld
	$(LD_ARM) -T gba.ld -Map $(BUILD)/baud-modem.map $(filter %.o,$^) -o $@
$(BUILD)/baud-modem.gba: $(BUILD)/baud-modem.elf fix_header.py
	$(OBJCOPY_ARM) -O binary $< $@
	python3 fix_header.py $@
clean:
	rm -rf $(BUILD)

MGBA_PREFIX ?= /opt/homebrew/opt/mgba
.PHONY: test
$(BUILD)/test_mgba: test_mgba.c modem_tones.c $(DUPLEX_SRC) demo.h duplex_call.h modem_tones.h sine256.h $(FIXTURES) rrc_tables.h | $(BUILD)
	$(CC) $(DEMO_FLAGS) -O2 -I$(MGBA_PREFIX)/include test_mgba.c modem_tones.c $(DUPLEX_SRC) -L$(MGBA_PREFIX)/lib -lmgba -Wl,-rpath,$(MGBA_PREFIX)/lib -o $@
test: $(BUILD)/baud-modem.gba $(BUILD)/test_mgba
	$(BUILD)/test_mgba $(BUILD)/baud-modem.gba $(BUILD)/actual-speaker.wav
	$(if $(filter 1,$(DUPLEX)),python3 verify_duplex.py $(BUILD)/actual-speaker.wav,python3 verify_audio.py $(BUILD)/actual-speaker.wav $(PROFILE) $(BIS))

.PHONY: profiles
profiles:
	$(MAKE) test PROFILE=0 BUILD=build/profile0
	$(MAKE) test PROFILE=1 BUILD=build/profile1
	$(MAKE) test PROFILE=2 BUILD=build/profile2
	$(MAKE) test PROFILE=3 BUILD=build/profile3
	$(MAKE) test PROFILE=0 BIS=1 BUILD=build/v8bis
