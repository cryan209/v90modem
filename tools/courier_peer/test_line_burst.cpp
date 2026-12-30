#include "line_burst.h"
#include <cassert>
#include <cstdint>
#include <cstdio>

int main() {
    CourierLineBurst normal;
    assert(normal.parse(nullptr));
    for (int i=0;i<100;++i) {
        assert(normal.apply(1234,i,CourierLineBurst::Up)==1234);
        assert(normal.apply(-2345,i,CourierLineBurst::Down)==-2345);
    }
    CourierLineBurst cut;
    assert(cut.parse("up:3:2:0"));
    for (int i=0;i<80;++i) {
        assert(cut.apply(1234,i,CourierLineBurst::Up)==(i>=24 && i<40?0:1234));
        assert(cut.apply(-2345,i,CourierLineBurst::Down)==-2345);
    }
    assert(cut.applied[0]==16 && cut.changed[0]==16 && cut.applied[1]==0);
    CourierLineBurst a,b;
    assert(a.parse("both:0:20:2000") && b.parse("both:0:20:2000"));
    for (int i=0;i<160;++i) {
        auto up=a.apply(0,i,CourierLineBurst::Up);
        auto down=a.apply(0,i,CourierLineBurst::Down);
        assert(up>=-2000 && up<=2000 && down>=-2000 && down<=2000);
        // Invocation order doesn't correlate or change either stream.
        assert(down==b.apply(0,i,CourierLineBurst::Down));
        assert(up==b.apply(0,i,CourierLineBurst::Up));
    }
    assert(a.applied[0]==160 && a.applied[1]==160);
    assert(a.changed[0]>150 && a.changed[1]>150);
    CourierLineBurst saturate;
    assert(saturate.parse("both:0:1:32767"));
    for (int i=0;i<8;++i) {
        assert(saturate.apply(32767,i,CourierLineBurst::Up)>=0);
        assert(saturate.apply(-32768,i,CourierLineBurst::Down)<0);
    }
    for(auto spec: {"bad:0:1:0","up:-1:1:0","up:0:0:0","up:0:1:32768",
                    "up:0:1","up:0:1:0xyz","up:600001:1:0","both:0:60001:0","up:999999999999999999999:1:0"}) {
        CourierLineBurst invalid;
        assert(!invalid.parse(spec));
    }
    CourierLineBursts seq;
    assert(seq.parse("up:1:2:0,down:4:1:0,both:6:2:0"));
    for(int i=0;i<80;++i) {
        int up = seq.apply(1234,i,CourierLineBurst::Up);
        int dn = seq.apply(-2345,i,CourierLineBurst::Down);
        assert(up==((i>=8 && i<24)||(i>=48 && i<64)?0:1234));
        assert(dn==((i>=32 && i<40)||(i>=48 && i<64)?0:-2345));
    }
    assert(seq.events.size()==3 && seq.events[0].applied[0]==16
           && seq.events[1].applied[1]==8 && seq.events[2].applied[0]==16
           && seq.events[2].applied[1]==16);
    assert(!seq.parse("up:1:2:0,down:2:1:0"));
    assert(!seq.parse("up:1:2:0,"));
    assert(!seq.parse(",up:1:2:0"));
    assert(seq.events.size()==3); // invalid schedule does not replace valid one
    std::puts("PASS offline analogue burst boundary, direction, saturation and deterministic noise");
}
