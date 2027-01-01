// Feed the lab HST receiver little-endian PCM from stdin, one sample at a
// time. The Python regression supplies the original audio and its controls.
#include "hst_probe_forward_rx.hpp"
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

int main(int argc, char **argv) {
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
