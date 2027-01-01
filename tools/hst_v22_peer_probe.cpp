// Isolated live audio probe of the 1991 Courier's HST startup and data.
// Requires the sibling courier-emu source and locally supplied SUP0305/DSP0529
// ROMs. The emulator and this endpoint exchange only line samples. The
// default trial stops at the codec switch; the back-channel trials continue.
#include "hst_supervisor.hpp"
#include "hst_codec.hpp"
extern "C" {
#define SPANDSP_EXPOSE_INTERNAL_STRUCTURES
#include <spandsp.h>
#include "hst_startup.h"
}

#include <memory>
#include "hst_probe_back_arq.hpp"
#include "hst_probe_back_tx.hpp"
#include "hst_probe_forward_arq.hpp"
#include "hst_probe_forward_rx.hpp"

namespace {
constexpr int fs = 8000;

bool write_forward_wav(const char *path, const std::vector<int16_t>& samples) {
    std::ofstream wav(path, std::ios::binary);
    auto le = [&](uint32_t n, int bytes) {
        for (int i = 0; i < bytes; ++i)
            wav.put(static_cast<char>((n >> (8*i)) & 0xff));
    };
    const auto length = static_cast<uint32_t>(samples.size()*2);
    wav.write("RIFF", 4);
    le(36 + length, 4);
    wav.write("WAVEfmt ", 8);
    le(16, 4); le(1, 2); le(1, 2); // PCM, mono
    le(fs, 4); le(fs*2, 4); le(2, 2); le(16, 2);
    wav.write("data", 4);
    le(length, 4);
    for (int16_t pcm : samples)
        le(static_cast<uint16_t>(pcm), 2);
    wav.close();
    return !wav.fail();
}

// V.42 §7.2.1, with the nine additional mark bits observed on SUP0305.
constexpr char odp[] = "01000100011111111110100010011111111111";
constexpr char adp[] = "01010001011111111110110000101111111111";
constexpr unsigned period = sizeof(odp) - 1;
static_assert(period == 38 && sizeof(odp) == sizeof(adp));
enum class Trial { normal, plain_xid, no_tone_kick, hold_carrier, omit_dm,
                   back_tx, back_pcmu, back_pcma, back_silent, back_bad_fcs,
                   duplex_dte, duplex_bad_data, forward_no_start_ack, forward_bad_ack,
                   long_forward, long_forward_loss, long_forward_gap,
                   long_back, long_back_bad_frame, long_back_ack_loss,
                   long_duplex, long_duplex_no_piggy };
constexpr char dte_marker[]{"FORWARD-PROOF-->19283\x7e\xff"};

std::string binary_dte_marker(size_t count, uint32_t state) {
    std::string bytes(count, '\0');
    for (auto& byte : bytes) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        byte = static_cast<char>(state >> 24);
    }
    return bytes;
}

// Lab-only gate: distinguish the forward onset from the tail of the
// answerer's 2400 bps carrier. Watch changes rather than level: the codec
// can sit at DC during the quiet interval. This does not decode forward QAM.
class ForwardOnset {
    int previous = 0, quiet = 0, activity = 0, wait = 0;
public:
    bool started = false;
    bool advance(int16_t sample) {
        const int change = std::abs(int(sample) - previous);
        previous = sample;
        if (started)
            return true;
        if (quiet < fs/40) {
            quiet = change < 100 ? quiet + 1 : 0;
        } else if (activity < 24) {
            activity = change > 400 ? activity + 1 : std::max(0, activity - 1);
        } else if (++wait > 60*fs/1000) {
            started = true;
        }
        return started;
    }
};

struct ForwardScore {
    unsigned frames = 0, startup = 0, sequence = 0, return_acks = 0;
    Trial trial = Trial::normal;
    HstProbeBackTx *return_tx = nullptr; // Non-null only in the DTE experiments.
    std::unique_ptr<hst_probe::ForwardArq> arq;
    std::unique_ptr<hst_probe::BackArq> back_arq;
    std::string delivered;
    bool failed = false, dropped_data = false;

    void ack(uint8_t seq, bool corrupt) {
        if (!return_tx->send_ack(seq, corrupt))
            failed = true;
        std::fprintf(stderr, "queue forward ACK %02x%s\n", seq, corrupt ? " (bad FCS control)" : "");
    }
    void tick() {
        // The two directions share one 450 bit/s HDLC slot. Prioritize a
        // pending forward ACK over filling the back-channel send window.
        if (arq) {
            arq->tick([&](uint8_t seq, bool corrupt) {
                if (!return_tx->send_ack(seq, corrupt))
                    return false;
                if (corrupt)
                    std::fprintf(stderr, "queue forward ACK %02x (bad FCS; wait for retransmission)\n", seq);
                return true;
            });
        }
        if (back_arq && startup) {
            back_arq->tick([&](uint8_t seq, const uint8_t* data, size_t count, bool corrupt) {
                if (!return_tx->send_plain(seq, data, count, corrupt))
                    return false;
                if (corrupt)
                    std::fprintf(stderr, "queue return data %02x (bad FCS control)\n", seq);
                return true;
            });
            failed |= back_arq->failed;
        }
    }
    static void frame(void *user, const uint8_t *p, int n, int ok) {
        auto& s = *static_cast<ForwardScore*>(user);
        if (!ok || !p || n <= 0)
            return;
        ++s.frames;
        if (s.back_arq) {
            const auto before = s.back_arq->suppressed_acks;
            s.back_arq->receive(p, n);
            if (s.back_arq->suppressed_acks != before)
                std::fprintf(stderr, "ignore return ACK %02x at local ARQ boundary\n", p[1]);
        }
        static constexpr uint8_t expected[]{0x05, 0x00, 0x08};
        if (n == int(sizeof(expected)) && !std::memcmp(p, expected, sizeof(expected))) {
            if (++s.startup == 1 && s.return_tx && s.trial != Trial::forward_no_start_ack)
                s.ack(0, false);
        } else if (n == 3 && p[0] == 0x05 && p[1] == 1 && p[2] == 0x08) {
            ++s.return_acks;
        } else if (s.arq) {
            // A separate control loses one FCS-valid frame at the local
            // ARQ boundary, after the waveform decoder, not in the DSP.
            if (s.trial == Trial::long_forward_gap && !s.dropped_data && n > 2
                && (p[0] == 0x04 || p[0] == 0x08) && p[1] == 5 && s.arq->contiguous == 4) {
                s.dropped_data = true;
                std::fprintf(stderr, "skip forward data 05 (ARQ loss control)\n");
            } else {
                s.arq->receive(p, n);
            }
        } else if (s.return_tx && n > 2 && p[0] == 0x04 && p[1] == s.sequence+1) {
            // Only contiguous data counts; retries are not appended twice.
            ++s.sequence;
            s.delivered.append(reinterpret_cast<const char*>(p+2), n-2);
            if (s.sequence == 8)
                s.ack(8, s.trial == Trial::forward_bad_ack);
            if (s.sequence == 9 && (s.trial == Trial::duplex_dte || s.trial == Trial::duplex_bad_data)) {
                if (!s.return_tx->send_dte(s.trial == Trial::duplex_bad_data))
                    s.failed = true;
            }
        }
        if (s.frames <= 16) {
            std::fprintf(stderr, "forward RX FCS-valid:");
            for (int i = 0; i < n; ++i)
                std::fprintf(stderr, " %02x", p[i]);
            std::fputc('\n', stderr);
        }
    }
};

class Peer {
    v22bis_state_t *modem;
    hdlc_rx_state_t *rx;
    hdlc_tx_state_t *tx;
    const bool caller;
    const Trial trial;
    bool flags = false, detection = false, failed = false;
    int sample = 0, bits = 0, hits = 0, last_hit = -100, age = 0, dm_bit = -1;
    uint64_t shift = 0, pattern = 0;
    unsigned tone_sample = 0, tone_blocks = 0;
    double tone_i = 0, tone_q = 0, tone_energy = 0;

    void queue(const uint8_t *frame, size_t len, int preamble) {
        if (hdlc_tx_flags(tx, preamble) || hdlc_tx_frame(tx, frame, len))
            failed = true;
    }
    void xid(int preamble) {
        uint8_t body[HST_STARTUP_XID_MAX];
        const hst_startup_offer_t offer{5, HST_RATE_14400, false};
        auto len = hst_startup_build_xid(body, sizeof(body), &offer);
        // Negative control: retain the ordinary LAPM group, omit the fixed
        // ten-octet SUP0305 group (ff ff 03 HST c0 02 options rates).
        if (trial == Trial::plain_xid && len > 10)
            len -= 10;
        if (!len)
            failed = true;
        else
            queue(body, len, preamble);
    }
    static void frame(void *user, const uint8_t *p, int n, int ok) {
        auto& s = *static_cast<Peer*>(user);
        if (!ok || n < 2)
            return;
        std::fprintf(stderr, "%.4f RX", s.sample/double(fs));
        for (int i = 0; i < n; ++i)
            std::fprintf(stderr, " %02x", p[i]);
        std::fputc('\n', stderr);
        if (n == 2 && p[0] == 0x03 && p[1] == 0x7f)
            s.got_sabme = true;
        hst_startup_offer_t o{};
        if (!s.got_xid && hst_startup_parse_xid(p, n, &o) && (o.rates & HST_RATE_14400)) {
            s.got_xid = true;
            if (!s.caller) {
                s.flags = true;
                s.xid(8);
            } else if (s.trial != Trial::plain_xid && s.flags) {
                if (s.trial != Trial::omit_dm) {
                    const uint8_t dm[] = {1, 15};
                    s.queue(dm, sizeof(dm), 16);
                }
                s.dm_bit = s.bits;
            }
        } else if (!s.caller && s.got_xid && hst_startup_is_dm(p, n)) {
            s.got_dm = true;
        }
    }
    static void put(void *user, int b) {
        auto& s = *static_cast<Peer*>(user);
        if (b == SIG_STATUS_TRAINING_SUCCEEDED) {
            s.trained = v22bis_get_current_bit_rate(s.modem) == 2400;
            std::fprintf(stderr, "%.4f trained at %d\n", s.sample/double(fs),
                         v22bis_get_current_bit_rate(s.modem));
        }
        if (b < 0 || !s.trained)
            return;
        ++s.age;
        s.shift = ((s.shift << 1) | b) & ((1ULL << period) - 1);
        if (!s.detection && s.shift == s.pattern) {
            s.hits = (s.age == s.last_hit + int(period)) ? s.hits + 1 : 1;
            s.last_hit = s.age;
            if (s.hits == 2) {
                s.detection = true;
                if (s.caller) {
                    s.flags = true;
                    s.xid(50);
                }
                std::fprintf(stderr, "%.4f RX %s\n", s.sample/double(fs), s.caller ? "ADP" : "ODP");
            }
        }
        hdlc_rx_put_bit(s.rx, b);
    }
    static int get(void *user) {
        auto& s = *static_cast<Peer*>(user);
        ++s.bits;
        // DM has address/control octets and a 16-bit FCS; 190 bits allows
        // the 16-flag lead-in, stuffed frame and trailing flags to drain.
        if (s.dm_bit >= 0 && s.bits - s.dm_bit >= 190) {
            s.sent_dm = s.trial != Trial::omit_dm;
            s.muted = s.trial != Trial::hold_carrier;
        }
        if (s.flags)
            return hdlc_tx_get_bit(s.tx);
        if (!s.caller && !s.detection)
            return 1;
        return (s.caller ? odp : adp)[(s.bits - 1) % period] - '0';
    }
    void watch_answer_tone(int16_t in) {
        if (!caller || trial == Trial::no_tone_kick || kicked || trained)
            return;
        // 40 ms contains exactly 89 periods of the Courier B1 answer tone.
        constexpr unsigned window = fs * 40 / 1000;
        const double phase = 2 * 3.14159265358979323846 * 2225 * tone_sample / fs;
        tone_i += in * std::cos(phase);
        tone_q += in * std::sin(phase);
        tone_energy += double(in) * in;
        if (++tone_sample != window)
            return;
        if (tone_energy > window * 100.0 * 100.0 &&
            2 * (tone_i*tone_i + tone_q*tone_q) > 0.85 * window * tone_energy)
            ++tone_blocks;
        else
            tone_blocks = 0;
        tone_sample = 0;
        tone_i = tone_q = tone_energy = 0;
        if (tone_blocks < 30 || modem->rx.training != V22BIS_RX_TRAINING_STAGE_UNSCRAMBLED_ONES_SUSTAINING)
            return;
        // Lab policy only: 2225 Hz is not V.22bis USB1 (2250 Hz). After
        // 1.2 s of it, start a standard 100 ms S1; restore the nominal
        // carrier before acquiring the answerer's modulated S1/ones.
        kicked = true;
        modem->tx.training = V22BIS_TX_TRAINING_STAGE_U0011;
        modem->tx.training_count = 0;
        modem->tx.timed_s11_after_s1 = true;
        modem->rx.carrier_phase_rate = dds_phase_rate(2400);
        modem->rx.training = V22BIS_RX_TRAINING_STAGE_SCRAMBLED_ONES_AT_1200;
        modem->rx.training_count = 0;
        modem->rx.pattern_repeats = 0;
        std::fprintf(stderr, "%.4f 2225 Hz -> V.22bis S1\n", sample/double(fs));
    }
public:
    bool trained = false, got_dm = false, got_xid = false, got_sabme = false;
    bool sent_dm = false, muted = false, kicked = false;
    Peer(bool call, Trial test) : caller(call), trial(test) {
        for (unsigned i = 0; i < period; ++i)
            pattern = (pattern << 1) | ((caller ? adp : odp)[i] - '0');
        rx = hdlc_rx_init(nullptr, false, false, 2, frame, this);
        tx = hdlc_tx_init(nullptr, false, 2, false, nullptr, nullptr);
        modem = v22bis_init(nullptr, 2400, V22BIS_GUARD_TONE_NONE, caller, get, this, put, this);
    }
    ~Peer() {
        if (modem)
            v22bis_free(modem);
        if (tx)
            hdlc_tx_free(tx);
        if (rx)
            hdlc_rx_free(rx);
    }
    bool good() const { return modem && rx && tx && !failed; }
    int16_t advance(int16_t in) {
        ++sample;
        // Simulated call supervision: wait for the native firmware to dial
        // or answer; its own V.22bis clock is not set by the probe.
        if (sample < 4240 * fs / 1000 || !good() || muted)
            return 0;
        watch_answer_tone(in);
        int16_t out = 0;
        v22bis_rx(modem, &in, 1);
        v22bis_tx(modem, &out, 1);
        return out;
    }
};
} // namespace

int main(int argc, char **argv) {
    if ((argc != 5 && argc != 6 && argc != 8)
        || (std::strcmp(argv[3], "caller") && std::strcmp(argv[3], "answerer"))
        || (argc == 8 && std::strcmp(argv[6], "--forward-wav"))) {
        std::fprintf(stderr, "usage: %s SUP-ROM DSP-ROM native-role trace.log "
                     "[--plain-xid|--no-2225-kick|--hold-carrier|--omit-dm|"
                     "--back-tx|--back-pcmu|--back-pcma|--back-silent|--back-bad-fcs|"
                     "--duplex-dte|--duplex-bad-data|--forward-no-start-ack|--forward-bad-ack|"
                     "--long-forward|--long-forward-loss|--long-forward-gap|"
                     "--long-back|--long-back-bad-frame|--long-back-ack-loss|"
                     "--long-duplex|--long-duplex-no-piggy] "
                     "[--forward-wav PATH (with HST waveform trials only)]\n", argv[0]);
        return 2;
    }
    const bool courier_calls = !std::strcmp(argv[3], "caller");
    Trial trial = Trial::normal;
    if (argc >= 6) {
        if (courier_calls && !std::strcmp(argv[5], "--plain-xid"))
            trial = Trial::plain_xid;
        else if (!courier_calls && !std::strcmp(argv[5], "--no-2225-kick"))
            trial = Trial::no_tone_kick;
        else if (!courier_calls && !std::strcmp(argv[5], "--hold-carrier"))
            trial = Trial::hold_carrier;
        else if (!courier_calls && !std::strcmp(argv[5], "--omit-dm"))
            trial = Trial::omit_dm;
        else if (!courier_calls && !std::strcmp(argv[5], "--back-tx"))
            trial = Trial::back_tx;
        else if (!courier_calls && !std::strcmp(argv[5], "--back-pcmu"))
            trial = Trial::back_pcmu;
        else if (!courier_calls && !std::strcmp(argv[5], "--back-pcma"))
            trial = Trial::back_pcma;
        else if (!courier_calls && !std::strcmp(argv[5], "--back-silent"))
            trial = Trial::back_silent;
        else if (!courier_calls && !std::strcmp(argv[5], "--back-bad-fcs"))
            trial = Trial::back_bad_fcs;
        else if (!courier_calls && !std::strcmp(argv[5], "--duplex-dte"))
            trial = Trial::duplex_dte;
        else if (!courier_calls && !std::strcmp(argv[5], "--duplex-bad-data"))
            trial = Trial::duplex_bad_data;
        else if (!courier_calls && !std::strcmp(argv[5], "--forward-no-start-ack"))
            trial = Trial::forward_no_start_ack;
        else if (!courier_calls && !std::strcmp(argv[5], "--forward-bad-ack"))
            trial = Trial::forward_bad_ack;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-forward"))
            trial = Trial::long_forward;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-forward-loss"))
            trial = Trial::long_forward_loss;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-forward-gap"))
            trial = Trial::long_forward_gap;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-back"))
            trial = Trial::long_back;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-back-bad-frame"))
            trial = Trial::long_back_bad_frame;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-back-ack-loss"))
            trial = Trial::long_back_ack_loss;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-duplex"))
            trial = Trial::long_duplex;
        else if (!courier_calls && !std::strcmp(argv[5], "--long-duplex-no-piggy"))
            trial = Trial::long_duplex_no_piggy;
        else
            return 2;
    }
    Peer peer(!courier_calls, trial);
    courier_hst::Hst board;
    if (!peer.good() || !board.load(argv[1]))
        return 2;
    std::ifstream in(argv[2], std::ios::binary);
    std::vector<uint8_t> rom(131072);
    if (!in.read(reinterpret_cast<char*>(rom.data()), rom.size()) || in.peek() != EOF)
        return 2;
    std::unique_ptr<FILE, decltype(&std::fclose)> log(std::fopen(argv[4], "w"), std::fclose);
    if (!log) {
        std::perror(argv[4]);
        return 2;
    }
    courier_hst::VariableDsp dsp;
    dsp.init(rom, log.get());
    dsp.use_line(fs);
    dsp.dialtone(courier_calls);
    dsp.highpass(100);
    dsp.run(26000);
    std::array<uint8_t, 512> profile;
    profile.fill(255);
    int last_reply = -1;
    bool acquired = false, switched = false, reversed = false;
    const char *wav_path = argc == 8 ? argv[7] : nullptr;
    std::vector<int16_t> forward;
    const bool duplex_trial = trial == Trial::long_duplex || trial == Trial::long_duplex_no_piggy;
    const bool long_trial = duplex_trial || trial == Trial::long_forward || trial == Trial::long_forward_loss
                         || trial == Trial::long_forward_gap;
    const bool slow_trial = duplex_trial || trial == Trial::long_back || trial == Trial::long_back_bad_frame
                         || trial == Trial::long_back_ack_loss;
    const bool dte_trial = long_trial || slow_trial || trial == Trial::duplex_dte || trial == Trial::duplex_bad_data
                        || trial == Trial::forward_no_start_ack || trial == Trial::forward_bad_ack;
    const std::string dte_input = long_trial ? binary_dte_marker(36*1024, 0xabcd0123) : dte_marker;
    ForwardOnset onset;
    std::unique_ptr<HstProbeBackTx> back;
    ForwardScore forward_score;
    std::unique_ptr<hst_probe::ForwardRx> forward_rx;
    if (trial == Trial::back_tx || trial == Trial::back_pcmu || trial == Trial::back_pcma
        || trial == Trial::back_silent || trial == Trial::back_bad_fcs || dte_trial) {
        back = std::make_unique<HstProbeBackTx>(trial == Trial::back_bad_fcs, !dte_trial);
        if (dte_trial) {
            forward_score.return_tx = back.get();
            forward_score.trial = trial;
            if (long_trial)
                forward_score.arq = std::make_unique<hst_probe::ForwardArq>(trial == Trial::long_forward_loss);
            if (slow_trial) {
                using Fault = hst_probe::BackArq::Fault;
                const auto fault = trial == Trial::long_back_bad_frame ? Fault::bad_data_fcs
                    : trial == Trial::long_back_ack_loss ? Fault::ignore_final_ack : Fault::none;
                forward_score.back_arq = std::make_unique<hst_probe::BackArq>(
                    binary_dte_marker(4096, 0x5712a9c3), fault, trial != Trial::long_duplex_no_piggy);
            }
            if (slow_trial && !duplex_trial) {
                board.set_hst_payload({}, 4800, true); // Receive-only native DTE.
            } else {
                board.set_hst_payload(dte_input, long_trial ? 19200 : 4800);
            }
        }
        forward_rx = std::make_unique<hst_probe::ForwardRx>(ForwardScore::frame, &forward_score);
        if (!back->good() || !forward_rx->good())
            return 2;
    }
    if (wav_path && !back)
        return 2;
    board.set_native_link([&](uint16_t word) {
        if (word != 0x7f3f)
            std::fprintf(log.get(), "%.4f send %04x\n", dsp.seconds(), word);
        if (courier_calls && word == 0x0d3f)
            dsp.dialtone(false);
        const int reply = dsp.exchange(word);
        if (reply != 0x3f7f && reply != last_reply) {
            std::fprintf(log.get(), "%.4f reply %04x\n", dsp.seconds(), reply);
            last_reply = reply;
        }
        if (back && onset.started) {
            if (!acquired && (reply & 0xfff8) == 0x0340) {
                acquired = true;
                std::fprintf(stderr, "%.4f native back RX reports training (%04x)\n", dsp.seconds(), reply);
            }
            if (acquired)
                back->receive_word(reply);
        }
        while (dsp.line_due()) {
            const int16_t heard = static_cast<int16_t>(std::clamp(dsp.say()*0.5, -32768., 32767.));
            if (wav_path && switched)
                forward.push_back(heard);
            int16_t out = peer.advance(heard);
            if (back && peer.muted) {
                // No codec state is needed to start streaming acquisition.
                // Only the local V.22bis mute starts the receive window.
                int16_t received = heard;
                if (trial == Trial::back_pcmu)
                    received = ulaw_to_linear(linear_to_ulaw(received));
                else if (trial == Trial::back_pcma)
                    received = alaw_to_linear(linear_to_alaw(received));
                forward_rx->put(received);
                forward_score.tick();
                const bool started = onset.started;
                if (onset.advance(heard)) {
                    if (!started)
                        std::fprintf(stderr, "%.4f back-channel trial starts (%s)\n", dsp.seconds(), argv[5]);
                    if (trial != Trial::back_silent)
                        out = back->advance();
                }
            }
            // One bearer quantization, only on the generated back channel.
            // This is a lab test; it does not touch the engine's G.711 path.
            if (onset.started && trial == Trial::back_pcmu)
                dsp.hear(ulaw_to_linear(linear_to_ulaw(out/2)));
            else if (onset.started && trial == Trial::back_pcma)
                dsp.hear(alaw_to_linear(linear_to_alaw(out/2)));
            else
                dsp.hear(out*0.5);
        }
        return reply;
    }, profile, log.get());
    char init[] = "ATX4&A3&N8&H1&K0", dial[] = "ATDT123", answer[] = "ATA";
    char *cmds[] = {init, courier_calls ? dial : answer};
    const unsigned instruction_limit = slow_trial ? 130000000 : long_trial ? 100000000
                                                           : dte_trial ? 15000000 : 9800000;
    const double deadline = slow_trial ? 115.0 : long_trial ? 100.0 : dte_trial ? 15.5 : 10.5;
    if (board.begin(board.message_period(), true, 2, cmds, instruction_limit))
        return 2;
    while (peer.good() && !forward_score.failed && !board.finished() && dsp.seconds() < deadline) {
        board.advance();
        const auto [tx, rx] = dsp.rates();
        if (switched && !courier_calls && tx == 3000 && rx == 7200)
            reversed = true;
        if (!switched && (courier_calls ? tx == 3000 && rx == 7200 : tx == 7200 && rx == 3000)) {
            switched = true;
            std::fprintf(stderr, "%.4f native HST codec %.0f/%.0f Hz\n", dsp.seconds(), tx, rx);
            if (!back)
                break;
        }
    }
    if (wav_path && (!switched || forward.empty() || !write_forward_wav(wav_path, forward))) {
        std::fprintf(stderr, "No forward capture written to %s\n", wav_path);
        return 2;
    }
    std::printf("native_switch=%d V22bis=%d XID=%d RX_DM=%d TX_DM=%d mute=%d 2225_kick=%d faults=%llu restarts=%u gaps=%llu\n",
                switched, peer.trained, peer.got_xid, peer.got_dm, peer.sent_dm, peer.muted, peer.kicked,
                static_cast<unsigned long long>(dsp.faults()), dsp.resets(),
                static_cast<unsigned long long>(dsp.gaps()));
    if (back) {
        std::printf("forward_trained=%d holdout_errors=%u rms=%.3f clock=%+.1fppm carrier=%.3fHz data_symbols=%u frames=%u startup_frames=%u\n",
                    forward_rx->trained, forward_rx->training_errors, forward_rx->training_rms(),
                    forward_rx->clock_ppm(), forward_rx->carrier_hz(), forward_rx->data_symbols,
                    forward_score.frames, forward_score.startup);
        const auto report = board.connect_result();
        std::printf("back_started=%d back_acquired=%d native_rx_words=%u valid_markers=%u bad_markers=%u report=%s\n",
                    onset.started, acquired, back->words, back->valid_markers, back->bad_markers,
                    report.empty() ? "(no CONNECT)" : report.c_str());
    }
    if (slow_trial) {
        const auto& s = *forward_score.back_arq;
        std::printf("back_dte=%zu exact=%d acked_frames=%u peak_window=%u attempts=%u retries=%u suppressed_acks=%u "
                    "standalone_acks=%u piggyback_acks=%u ignored_piggyback=%u bad_seq5=%u valid_seq5=%u "
                    "valid_final_frames=%u elapsed_to_final_ack=%.3fs\n",
                    board.hst_payload().size(), board.hst_payload() == s.input(), s.acknowledged(),
                    s.peak, s.sent, s.retries, s.suppressed_acks, s.standalone_acks, s.piggyback_acks, s.ignored_piggyback,
                    back->bad_plain[s.damaged_sequence], back->valid_plain[s.damaged_sequence],
                    back->valid_plain[s.frames()], s.duration/double(fs));
    }
    if (long_trial) {
        const auto& s = *forward_score.arq;
        std::printf("dte_sent=%zu forward_bytes=%zu exact=%d frames=%u wraps=%u duplicates=%u conflicts=%u "
                    "gaps=%u dropped_data=%d acks=%u retry_acks=%u retry_delay_ms=%.1f bad_window_acks=%u\n",
                    board.hst_transmitted(), s.delivered.size(), s.delivered == dte_input, s.contiguous,
                    s.wraps, s.duplicates, s.conflicts, s.out_of_order, forward_score.dropped_data, s.queued, s.retries,
                    1000.0*s.replay_samples/fs, back->bad_window_acks);
    } else if (dte_trial && !slow_trial) {
        std::printf("dte_sent=%zu forward_bytes=%zu seq=%u startup_acks=%u window_acks=%u bad_window_acks=%u "
                    "return_dte=%zu return_acks=%u return_data_frames=%u bad_return_data_frames=%u\n",
                    board.hst_transmitted(), forward_score.delivered.size(), forward_score.sequence,
                    back->startup_acks, back->window_acks, back->bad_window_acks, board.hst_payload().size(),
                    forward_score.return_acks, back->valid_dte, back->bad_dte);
    }
    if (!peer.good() || forward_score.failed || dsp.faults() || dsp.resets() || dsp.gaps())
        return 1;
    switch (trial) {
    case Trial::plain_xid:
        return !(peer.trained && peer.got_xid && peer.got_sabme
                 && !switched && !peer.got_dm && !peer.muted);
    case Trial::no_tone_kick:
        return switched || peer.trained || peer.kicked;
    case Trial::hold_carrier:
        return !(peer.trained && peer.got_xid && peer.sent_dm && !switched && !peer.muted);
    case Trial::omit_dm:
        return !(peer.trained && peer.got_xid && !peer.sent_dm && !switched && peer.muted);
    case Trial::long_back:
    case Trial::long_back_bad_frame:
    case Trial::long_back_ack_loss:
    case Trial::long_duplex:
    case Trial::long_duplex_no_piggy: {
        const auto& s = *forward_score.back_arq;
        if (!(peer.trained && switched && peer.got_xid && peer.sent_dm && peer.muted && onset.started
              && forward_rx->trained && forward_score.startup && acquired && back->startup_acks
              && !reversed && s.complete() && s.peak > 1 && board.hst_payload() == s.input()))
            return 1;
        if (duplex_trial) {
            const auto& r = *forward_score.arq;
            if (!(board.hst_transmitted() == dte_input.size() && r.delivered == dte_input && !r.conflicts))
                return 1;
            if (trial == Trial::long_duplex_no_piggy)
                return s.piggyback_acks || !s.ignored_piggyback;
            return !s.piggyback_acks;
        }
        if (trial == Trial::long_back_bad_frame)
            return !(s.retries && back->bad_plain[s.damaged_sequence] == 1 && back->valid_plain[s.damaged_sequence]);
        if (trial == Trial::long_back_ack_loss)
            return !(s.retries && s.suppressed_acks && back->valid_plain[s.frames()] >= 2);
        return s.retries || s.suppressed_acks || back->bad_plain[s.damaged_sequence];
    }
    case Trial::long_forward:
    case Trial::long_forward_loss:
    case Trial::long_forward_gap: {
        const auto& s = *forward_score.arq;
        if (!(peer.trained && switched && peer.got_xid && peer.sent_dm && peer.muted && onset.started
              && forward_rx->trained && forward_score.startup && acquired && back->startup_acks
              && board.hst_transmitted() == dte_input.size() && s.delivered == dte_input
              && s.wraps && !s.conflicts))
            return 1;
        if (trial == Trial::long_forward_loss)
            return !(s.injected && s.retries && s.duplicates && s.replay_samples
                     && back->bad_window_acks == 1 && back->window_acks);
        if (trial == Trial::long_forward_gap && !(forward_score.dropped_data && s.out_of_order))
            return 1;
        return s.injected || back->bad_window_acks;
    }
    case Trial::duplex_dte:
    case Trial::duplex_bad_data:
    case Trial::forward_no_start_ack:
    case Trial::forward_bad_ack: {
        const std::string expected(dte_marker);
        if (!(peer.trained && switched && peer.got_xid && peer.sent_dm && peer.muted && onset.started
              && forward_rx->trained && forward_score.startup && acquired
              && board.hst_transmitted() == expected.size()))
            return 1;
        if (trial == Trial::duplex_dte || trial == Trial::duplex_bad_data) {
            if (!(forward_score.delivered == expected && forward_score.sequence == 9
                  && back->startup_acks == 1 && back->window_acks == 1 && !back->bad_window_acks))
                return 1;
            if (trial == Trial::duplex_bad_data)
                return !board.hst_payload().empty() || forward_score.return_acks || back->valid_dte || back->bad_dte != 1;
            return !(HstProbeBackTx::matches_dte(board.hst_payload()) && forward_score.return_acks
                     && back->valid_dte == 1 && !back->bad_dte);
        }
        if (forward_score.delivered != expected.substr(0, 15) || forward_score.sequence != 8)
            return 1;
        if (trial == Trial::forward_no_start_ack)
            return back->startup_acks || back->window_acks != 1 || back->bad_window_acks;
        return back->startup_acks != 1 || back->window_acks || back->bad_window_acks != 1;
    }
    case Trial::back_tx:
    case Trial::back_pcmu:
    case Trial::back_pcma:
    case Trial::back_silent:
    case Trial::back_bad_fcs:
        if (!(peer.trained && switched && peer.got_xid && peer.sent_dm && peer.muted && onset.started
              && forward_rx->trained && forward_score.startup == 1))
            return 1;
        if (trial == Trial::back_silent)
            return acquired || back->valid_markers || back->bad_markers;
        if (trial == Trial::back_bad_fcs)
            return !acquired || back->valid_markers || back->bad_markers != 1;
        return !acquired || back->valid_markers != 1 || back->bad_markers;
    case Trial::normal:
        return !(peer.trained && switched && peer.got_xid
                 && (courier_calls ? peer.got_dm : peer.sent_dm && peer.muted));
    }
    return 2;
}
