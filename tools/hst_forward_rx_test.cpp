// Feed the lab HST receiver little-endian PCM from stdin, one sample at a
// time. The Python regression supplies the original audio and its controls.
#include "hst_probe_forward_rx.hpp"
#include "hst_probe_forward_arq.hpp"
#include <cstdio>
#include <cstring>

struct Score {
    int samples = 0, first_frame = 0;
    unsigned frames = 0, matches = 0;
    static void frame(void *user, const uint8_t *p, int n, int ok) {
        auto& s = *static_cast<Score*>(user);
        if (!ok || !p || n <= 0)
            return;
        ++s.frames;
        static constexpr uint8_t expected[]{0x05, 0x00, 0x08};
        if (n == int(sizeof(expected)) && !std::memcmp(p, expected, sizeof(expected))) {
            ++s.matches;
            if (!s.first_frame)
                s.first_frame = s.samples;
        }
    }
};

static int check_arq() {
    hst_probe::ForwardArq rx(true);
    unsigned queued = 0;
    uint8_t last = 0;
    bool bad = false;
    auto queue = [&](uint8_t seq, bool corrupt) {
        ++queued;
        last = seq;
        bad = corrupt;
        return true;
    };
    auto feed = [&](uint8_t seq, uint8_t data) {
        const uint8_t body[]{0x08, seq, 3, 8, data};
        rx.receive(body, sizeof(body));
    };
    feed(2, 2); // Cannot deliver out of order or ACK past the hole.
    for (uint8_t i = 1; i <= 8; ++i)
        feed(i, i);
    rx.tick([](uint8_t, bool) { return false; }); // Busy HDLC slot.
    rx.tick(queue);
    if (queued != 1 || last != 8 || !bad || rx.out_of_order != 1)
        return 1;
    for (int i = 0; i < 1000; ++i)
        rx.tick(queue);
    feed(1, 0xff); // A conflicting old payload is not a replay trigger.
    rx.tick(queue);
    if (queued != 1 || rx.conflicts != 1 || rx.duplicates)
        return 1;
    feed(1, 1);
    rx.tick(queue);
    if (queued != 2 || last != 8 || bad || rx.retries != 1 || rx.duplicates != 1)
        return 1;
    feed(9, 9);
    for (int i = 0; i < 800; ++i)
        rx.tick(queue);
    if (queued != 3 || last != 9 || bad)
        return 1;
    for (unsigned i = 10; i <= 260; ++i) {
        feed(static_cast<uint8_t>(i), static_cast<uint8_t>(i));
        rx.tick(queue);
    }
    if (rx.delivered.size() != 260 || rx.wraps != 1)
        return 1;
    for (unsigned i = 1; i <= 260; ++i)
        if (static_cast<uint8_t>(rx.delivered[i-1]) != static_cast<uint8_t>(i))
            return 1;
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 2 && !std::strcmp(argv[1], "--arq"))
        return check_arq();
    const bool no_training = argc == 2 && !std::strcmp(argv[1], "--no-training");
    if (argc != 1 && !no_training)
        return 2;
    Score score;
    hst_probe::ForwardRx rx(Score::frame, &score);
    if (!rx.good())
        return 2;
    int lo, hi;
    while ((lo = std::getchar()) != EOF) {
        if ((hi = std::getchar()) == EOF)
            return 2;
        ++score.samples;
        rx.put(static_cast<int16_t>(lo | (hi << 8)));
    }
    if (std::ferror(stdin))
        return 2;
    std::printf("trained=%d errors=%u rms=%.3f ppm=%+.1f carrier=%.3fHz data=%u frames=%u exact=%u first=%d\n",
                rx.trained, rx.training_errors, rx.training_rms(), rx.clock_ppm(), rx.carrier_hz(),
                rx.data_symbols, score.frames, score.matches, score.first_frame);
    if (no_training)
        return rx.trained || rx.data_symbols || score.frames;
    return !(rx.trained && !rx.training_errors && rx.training_rms() < 0.20
             && score.frames == 1 && score.matches == 1 && score.first_frame < score.samples);
}
