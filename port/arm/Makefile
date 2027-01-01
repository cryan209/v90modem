HOSTCC ?= cc
CLANG ?= clang
PREFIX ?= arm-none-eabi-
PYTHON ?= python3
CPUS = arm7tdmi arm926ej-s
HEADERS = v34_arm.h ../v34_fixed.h ../v34_iq.h
PAYLOAD = v34_payload.c v34_payload.h ../../spandsp-master/src/v34_shell_map.h \
          ../../spandsp-master/src/v34_convolutional_coders.h \
          ../../spandsp-master/src/v34_superconstellation_map.h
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
ARMCC = $(CLANG) --target=arm-none-eabi -mcpu=$* -marm -mfloat-abi=soft -O3 \
        -ffreestanding -fno-stack-protector -Wall -Wextra -Ibuild
build/libv34-%.a: v34_arm.c v34_symbols.c $(PAYLOAD) $(HEADERS) build/tables.inc Makefile
	$(ARMCC) -c v34_arm.c -o build/$*.front.o
	$(ARMCC) -fno-unroll-loops -c v34_symbols.c -o build/$*.symbols.o
	$(ARMCC) -fno-unroll-loops -c v34_payload.c -o build/$*.payload.o
	$(PREFIX)ld -r build/$*.front.o build/$*.symbols.o build/$*.payload.o -o build/$*.combined.o
	$(PREFIX)nm -u build/$*.combined.o > $@.undefined
	test ! -s $@.undefined || { echo 'Unexpected runtime dependencies:'; $(PREFIX)nm -u build/$*.combined.o; exit 1; }
	rm -f $@
	$(PREFIX)ar rcs $@ build/$*.front.o build/$*.symbols.o build/$*.payload.o

build/%.elf: build/libv34-%.a test_symbols.c test_payload.c
	$(ARMCC) -c test_symbols.c -o build/$*.test.o
	$(ARMCC) -c test_payload.c -o build/$*.payload_test.o
	$(PREFIX)ld -Ttext=0x10000 -e v34_arm_init build/$*.test.o build/$*.payload_test.o $< -o $@

build/%.bin: build/%.elf
	$(PREFIX)objcopy -O binary $< $@
	$(PREFIX)nm -n $< > $@.symbols

build/test_symbols: test_symbols.c v34_arm.c v34_symbols.c $(HEADERS) build/tables.inc
	$(HOSTCC) -O2 -Wall -Wextra -Ibuild test_symbols.c v34_arm.c v34_symbols.c -o $@

build/test_payload: test_payload.c v34_arm.c v34_symbols.c $(PAYLOAD) $(HEADERS) build/tables.inc
	$(HOSTCC) -O2 -Wall -Wextra -Ibuild test_payload.c v34_payload.c v34_arm.c v34_symbols.c -o $@

test: all build/test_symbols build/test_payload $(CPUS:%=build/%.bin)
	build/test_symbols
	build/test_payload
	$(PYTHON) test_arm.py $(CPUS)

clean:
	rm -rf build
