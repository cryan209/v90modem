HOSTCC ?= cc
CLANG ?= clang
PREFIX ?= arm-none-eabi-
PYTHON ?= python3
CPUS = arm7tdmi arm926ej-s
HEADERS = v34_arm.h ../v34_fixed.h ../v34_iq.h
.DELETE_ON_ERROR:
.PHONY: all test clean
all: $(CPUS:%=build/libv34-%.a)

build:
	mkdir -p $@

build/gen_tables: gen_tables.c $(HEADERS) ../../spandsp-master/src/v34_t3_rrc.h | build
	$(HOSTCC) -O2 -ffp-contract=off $< -lm -o $@

build/tables.inc: build/gen_tables
	$< > $@

.SECONDARY:
build/%.o: v34_arm.c $(HEADERS) build/tables.inc
	$(CLANG) --target=arm-none-eabi -mcpu=$* -marm -mfloat-abi=soft -O3 \
	    -ffreestanding -fno-stack-protector -Wall -Wextra -Ibuild -c $< -o $@
	$(PREFIX)nm -u $@ > $@.undefined
	test ! -s $@.undefined || { echo 'Unexpected runtime dependencies:'; $(PREFIX)nm -u $@; exit 1; }

build/libv34-%.a: build/%.o
	$(PREFIX)ar rcs $@ $<

build/%.elf: build/%.o
	$(PREFIX)ld -Ttext=0x10000 -e v34_arm_init $< -o $@

build/%.bin: build/%.elf
	$(PREFIX)objcopy -O binary $< $@
	$(PREFIX)nm -n $< > $@.symbols

test: all $(CPUS:%=build/%.bin)
	$(PYTHON) test_arm.py $(CPUS)

clean:
	rm -rf build
