// Lab send-side ARQ for the SUP0305 450 bit/s return channel. The peer
// keeps the 14400 bit/s direction and sends standalone or piggyback ACKs.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

namespace hst_probe {
class BackArq {
public:
    enum class Fault { none, bad_data_fcs, ignore_final_ack };
    static constexpr size_t payload = 64;
    static constexpr unsigned damaged_sequence = 5;
    // This is a local lab timer, in 8 kHz samples from HDLC queueing. It
    // allows a stuffed 64-byte frame on the slow link plus a peer ACK cycle.
    static constexpr unsigned timeout = 4*8000;

private:
    static constexpr unsigned window = 4, attempts_limit = 5;
    const std::string source;
    const Fault fault;
    const bool accept_piggyback;
    unsigned samples = 0, first_send = 0, base = 0, highest = 0, cursor = 1;
    struct Slot {
        unsigned when = 0, attempts = 0;
    };
    std::array<Slot, window> slots{};

    Slot& slot(unsigned seq) { return slots[(seq-1) % window]; }

public:
    unsigned sent = 0, retries = 0, peak = 0, suppressed_acks = 0, duration = 0;
    unsigned standalone_acks = 0, piggyback_acks = 0, ignored_piggyback = 0;
    bool failed = false;

    BackArq(std::string input, Fault test, bool piggyback = true)
        : source(std::move(input)), fault(test), accept_piggyback(piggyback) {
        // The lab proof doesn't qualify the handshake's zero ACK at a
        // back-channel sequence wrap. Don't alias it with carried data.
        failed = source.empty() || source.size() > 255*payload;
        if (fault == Fault::bad_data_fcs && frames() < damaged_sequence)
            failed = true;
    }
    unsigned frames() const { return static_cast<unsigned>((source.size()+payload-1)/payload); }
    unsigned acknowledged() const { return base; }
    bool complete() const { return !failed && base == frames(); }
    const std::string& input() const { return source; }

    // From the FCS-checked forward audio receiver. Never use the DSP's
    // diagnostic receive words or the DTE readback to advance this window.
    void receive(const uint8_t* body, int len) {
        const bool standalone = len == 3 && body[0] == 0x05 && body[2] == 0x08;
        const bool piggyback = len > 4 && body[0] == 0x08 && body[3] == 0x08;
        if (failed || (!standalone && !piggyback))
            return;
        const unsigned ack = body[standalone ? 1 : 2];
        if (ack <= base || ack > highest)
            return;
        if (piggyback && !accept_piggyback) {
            ++ignored_piggyback;
            return;
        }
        if (fault == Fault::ignore_final_ack && ack == frames() && slot(ack).attempts == 1) {
            // Model ACK loss at the local ARQ input until the last frame is
            // queued again. The intact audio ACKs remain visible in logs.
            ++suppressed_acks;
            return;
        }
        if (standalone)
            ++standalone_acks;
        else
            ++piggyback_acks;
        base = ack;
        cursor = std::max(cursor, base+1);
        if (complete())
            duration = samples-first_send;
    }

    // Queue accepts only one HDLC body at a time. The four-frame window
    // limits outstanding *unacknowledged* data, not PCM or DSP buffering.
    // Replay from the oldest outstanding frame after a timeout.
    template <class Queue>
    void tick(Queue queue) {
        ++samples;
        if (failed || complete())
            return;
        if (base < highest && cursor > base+1 && samples-slot(base+1).when >= timeout)
            cursor = base+1;
        if (cursor > base+window || cursor > frames())
            return;
        auto& pending = slot(cursor);
        const bool replay = cursor <= highest;
        const unsigned attempts = replay ? pending.attempts : 0;
        if (attempts >= attempts_limit) {
            failed = true;
            return;
        }
        const size_t offset = (cursor-1)*payload;
        const size_t count = std::min(payload, source.size()-offset);
        const auto* data = reinterpret_cast<const uint8_t*>(source.data()+offset);
        const bool corrupt = fault == Fault::bad_data_fcs && cursor == damaged_sequence && !replay;
        if (!queue(static_cast<uint8_t>(cursor), data, count, corrupt))
            return;
        pending = {samples, attempts+1};
        highest = std::max(highest, cursor);
        ++cursor;
        peak = std::max(peak, highest-base);
        if (++sent == 1)
            first_send = samples;
        if (replay)
            ++retries;
    }
};
} // namespace hst_probe
