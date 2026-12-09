# Apple USB modem HT802 bench (tools/ht802_bench/README.md).  From the repo root:
#   git apply tools/ht802_bench/engine-bench.patch
#   C_INCLUDE_PATH=/usr/include/libusb-1.0 make -f makefile -f tools/ht802_bench/apple.mk apple-native-link LIBUSB_LIBS=-lusb-1.0
.PHONY: apple-native-link
tools/ht802_bench/apple-native-call.o: tools/ht802_bench/apple-native-call.c tools/ht802_bench/apple_rs.h tools/apple_usb_modem_probe.c tools/apple_modem_line.h
	$(CC) $(CFLAGS) -Itools -Itools/ht802_bench -c $< -o $@
apple-native-link: tools/ht802_bench/apple-native-call.o $(filter-out sip_modem.o,$(OBJS))
	$(CC) $(filter-out -lavformat -lavcodec -lswscale -lavutil -lv4l2 -lopus,$^) -o apple-native-call $(filter-out -lavformat -lavcodec -lswscale -lavutil -lv4l2 -lopus,$(LDFLAGS)) $(LIBUSB_LIBS)
