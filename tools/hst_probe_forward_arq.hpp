// Lab receive-side ARQ for the SUP0305 fixed-rate, no-compression forward
// channel. This is a single-direction probe, not an engine data link.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace hst_probe {
class ForwardArq {
    static constexpr unsigned window = 8;      // Observed native transmit window.
    static constexpr unsigned idle = 800;     // Local partial ACK policy, 100 ms at 8 kHz.
    const bool inject_loss;
    std::array<std::string, window> recent;
    unsigned samples = 0, last_data = 0, last_queued = 0, damaged_at = 0;
    bool requested = false, waiting_retry = false;

public:
    unsigned contiguous = 0, duplicates = 0, conflicts = 0, out_of_order = 0;
    unsigned wraps = 0, queued = 0, retries = 0, replay_samples = 0;
    bool injected = false;
    std::string delivered;

    explicit ForwardArq(bool lose_first_ack) : inject_loss(lose_first_ack) {}

    // Inputs are frame bodies already checked for HDLC FCS. This simple
    // receiver discards future frames; it only acknowledges a prefix and
    // relies on the peer's retransmission for any hole.
    void receive(const uint8_t *p, int n) {
        if (n < 3)
            return;
        const int header = p[0] == 0x04 ? 2 : p[0] == 0x08 ? 4 : 0;
        if (!header || n <= header)
            return;
        const uint8_t seq = p[1];
        const auto* bytes = reinterpret_cast<const char*>(p+header);
        const auto len = static_cast<size_t>(n-header);
        if (seq == static_cast<uint8_t>(contiguous+1)) {
            ++contiguous;
            if (!seq)
                ++wraps;
            recent[seq % window].assign(bytes, len);
            delivered.append(bytes, len);
            last_data = samples;
            if (contiguous-last_queued >= window)
                requested = true;
            return;
        }
        const auto age = static_cast<uint8_t>(contiguous-seq);
        if (age < window && age < contiguous) {
            const auto& prior = recent[seq % window];
            if (prior.size() != len || std::memcmp(prior.data(), bytes, len)) {
                ++conflicts;
                return;
            }
            ++duplicates;
            if (waiting_retry) {
                waiting_retry = false;
                replay_samples = samples-damaged_at;
            }
            requested = true;
        } else {
            ++out_of_order;
        }
    }

    // The sender callable returns false if its HDLC slot is busy. Until then,
    // the pending ACK can advance to a newer contiguous sequence. The fault
    // arm sends a bad FCS once, then waits for real replay before retrying.
    template <class Queue>
    void tick(Queue queue_ack) {
        ++samples;
        if (!contiguous || waiting_retry)
            return;
        const bool damage = inject_loss && !injected;
        if (damage && contiguous < window)
            return;
        if (contiguous > last_queued && samples-last_data >= idle)
            requested = true;
        if (!requested || !queue_ack(static_cast<uint8_t>(contiguous), damage))
            return;
        ++queued;
        last_queued = contiguous;
        requested = false;
        if (damage) {
            injected = waiting_retry = true;
            damaged_at = samples;
        } else if (injected && replay_samples && !retries) {
            ++retries;
        }
    }
};
} // namespace hst_probe
