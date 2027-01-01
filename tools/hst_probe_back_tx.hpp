// Lab-only 1991 HST 450 bit/s caller TX, for the 8 kHz V.22bis peer probe.
// Observed mapping and polynomial: docs/hst_implementation.md and the
// sibling courier-emu/docs/hst.md. This is not a complete HST datapump.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <string>

class HstProbeBackTx {
    static constexpr uint8_t dte[]{'H', 'E', 'L', 'L', 'O', 0x00, 0x7e, 0xff};
    // Contains NUL, all ones and a flag octet to exercise bit stuffing.
    static constexpr uint8_t marker[]{0x04, 0x01, 'H', 'S', 'T', 0x00, 0xff, 0x7e, 0xf1, 0x33};
    static constexpr double pi = 3.14159265358979323846;
    // 150/8000 = 3/160; 375/8000 = 3/64. No line sample is added or skipped.
    static constexpr int symbol_step = 3, symbol_modulus = 160, carrier_modulus = 64;
    unsigned scrambler = 0x1fd28, octant = 0;
    unsigned phase = 0, edge = 0, symbols = 0;
    std::array<std::complex<double>, 5> history{};
    std::array<std::array<double, 5>, symbol_modulus> pulse{};
    std::array<std::complex<double>, carrier_modulus> carrier{};
    std::array<std::complex<double>, 8> points{};
    hdlc_tx_state_t *tx = hdlc_tx_init(nullptr, false, 3, false, nullptr, nullptr);
    hdlc_rx_state_t *rx = hdlc_rx_init(nullptr, false, true, 2, frame, this);
    bool ready = false;

    static void frame(void *user, const uint8_t *p, int n, int ok) {
        auto& s = *static_cast<HstProbeBackTx*>(user);
        if (!p)
            return;
        if (n > 2 && p[0] == 0x04) {
            if (ok)
                ++s.valid_plain[p[1]];
            else
                ++s.bad_plain[p[1]];
        }
        if (n == int(sizeof(marker)) && !std::memcmp(p, marker, sizeof(marker))) {
            if (ok)
                ++s.valid_markers;
            else
                ++s.bad_markers;
        } else if (n == 3 && p[0] == 0x05 && p[2] == 0x08) {
            if (p[1] == 0 && ok)
                ++s.startup_acks;
            if (p[1] == 8) {
                if (ok)
                    ++s.window_acks;
                else
                    ++s.bad_window_acks;
            }
        } else if (n == int(4 + sizeof(dte)) && p[0] == 0x08 && p[1] == 1 && p[2] == 9
                   && p[3] == 8 && !std::memcmp(p+4, dte, sizeof(dte))) {
            if (ok)
                ++s.valid_dte;
            else
                ++s.bad_dte;
        }
    }
    bool send_frame(const uint8_t *body, size_t len, bool corrupt) {
        return !hdlc_tx_frame(tx, body, len) && (!corrupt || !hdlc_tx_corrupt_frame(tx));
    }
    static double rrc(double x) {
        // Approximate the transmit pulse with a short root-raised cosine;
        // beta is an experimental choice, not claimed to be a ROM constant.
        constexpr double beta = 0.75;
        if (std::abs(x) < 1e-8)
            return 1 + beta*(4/pi - 1);
        if (std::abs(std::abs(4*beta*x) - 1) < 1e-8)
            return beta/std::sqrt(2.) * ((1 + 2/pi)*std::sin(pi/(4*beta))
                                       + (1 - 2/pi)*std::cos(pi/(4*beta)));
        return (std::sin(pi*x*(1-beta)) + 4*beta*x*std::cos(pi*x*(1+beta)))
               / (pi*x*(1 - (4*beta*x)*(4*beta*x)));
    }
public:
    unsigned words = 0, valid_markers = 0, bad_markers = 0;
    unsigned startup_acks = 0, window_acks = 0, bad_window_acks = 0;
    unsigned valid_dte = 0, bad_dte = 0;
    std::array<unsigned, 256> valid_plain{}, bad_plain{};
    HstProbeBackTx(bool corrupt, bool send_marker) {
        for (unsigned i = 0; i < pulse.size(); ++i)
            for (unsigned j = 0; j < history.size(); ++j)
                pulse[i][j] = rrc(i/double(symbol_modulus) + j - 2.);
        for (unsigned i = 0; i < carrier.size(); ++i)
            carrier[i] = std::polar(8500., 2*pi*3*i/carrier_modulus);
        for (unsigned i = 0; i < points.size(); ++i)
            points[i] = std::polar(1., (i + .5)*pi/4);
        ready = tx && rx && (!send_marker || (!hdlc_tx_flags(tx, 60)
                && !hdlc_tx_frame(tx, marker, sizeof(marker)) && (!corrupt || !hdlc_tx_corrupt_frame(tx))));
    }
    HstProbeBackTx(const HstProbeBackTx&) = delete;
    HstProbeBackTx& operator=(const HstProbeBackTx&) = delete;
    ~HstProbeBackTx() {
        if (tx)
            hdlc_tx_free(tx);
        if (rx)
            hdlc_rx_free(rx);
    }
    bool good() const { return ready; }
    bool send_plain(uint8_t sequence, const uint8_t* data, size_t count, bool corrupt) {
        uint8_t body[66]{0x04, sequence};
        if (!count || count > sizeof(body)-2)
            return false;
        std::memcpy(body+2, data, count);
        return send_frame(body, count+2, corrupt);
    }
    bool send_ack(uint8_t sequence, bool corrupt) {
        const uint8_t body[]{0x05, sequence, 0x08};
        return send_frame(body, sizeof(body), corrupt);
    }
    bool send_dte(bool corrupt) {
        // Piggyback acknowledgment of the native answerer's ninth frame.
        uint8_t body[4 + sizeof(dte)]{0x08, 1, 9, 8};
        std::memcpy(body+4, dte, sizeof(dte));
        return send_frame(body, sizeof(body), corrupt);
    }
    static bool matches_dte(const std::string& received) {
        return received.size() == sizeof(dte) && !std::memcmp(received.data(), dte, sizeof(dte));
    }
    // Passive scoreboard: accept only fresh native RX words. Nothing read
    // here changes the transmitted waveform or the original DSP's state.
    void receive_word(int word) {
        if ((word & 0xfff8) != 0x3f40)
            return;
        ++words;
        for (int i = 0; i < 3; ++i)
            hdlc_rx_put_bit(rx, (word >> i) & 1);
    }
    int16_t advance() {
        if (!symbols || edge >= symbol_modulus) {
            if (symbols)
                edge -= symbol_modulus;
            unsigned tribit = 0;
            for (int i = 0; i < 3; ++i) {
                // A short mark lead-in followed by flags; experimental, not
                // the native training script. Self-synchronizing 1+D^14+D^17.
                unsigned bit = symbols < 12 ? 1 : hdlc_tx_get_bit(tx);
                unsigned out = (bit ^ scrambler ^ (scrambler >> 3)) & 1;
                scrambler = (scrambler >> 1) | (out << 16);
                tribit |= out << i;
            }
            static constexpr unsigned steps[]{1, 6, 2, 5, 0, 7, 3, 4};
            octant = (octant + steps[tribit]) & 7;
            for (size_t i = history.size() - 1; i > 0; --i)
                history[i] = history[i-1];
            history[0] = points[octant];
            ++symbols;
        }
        std::complex<double> baseband = 0;
        for (size_t i = 0; i < history.size(); ++i)
            baseband += pulse[edge][i] * history[i];
        const double out = (baseband * carrier[phase]).real();
        phase = (phase + 1) % carrier_modulus;
        edge += symbol_step;
        return static_cast<int16_t>(std::clamp(out, -32767., 32767.));
    }
};
