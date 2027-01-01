// Lab-only 8 kHz streaming RX for the SUP0305/DSP0529 14400 HST forward
// profile. See docs/hst_implementation.md for the measured training script.
// Consumes PCM only; no peer DSP timing, labels or payload feed the RX.
#pragma once

extern "C" {
#include <spandsp.h>
}
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>

namespace hst_probe {
namespace detail {
#define FP_CONSTELLATION_SCALE(x) (x)
#include "v17_v32bis_tx_constellation_maps.h"
#undef FP_CONSTELLATION_SCALE
}

class ForwardRx {
    using C = std::complex<double>;
    static constexpr double fs = 8000., baud = 2400., carrier = 1800.;
    static constexpr double pi = 3.14159265358979323846, nominal = fs/baud;
    static constexpr int long_train = 3096, rate_probe = 24;
    static constexpr int fir_len = 63, half_taps = 10, taps = 2*half_taps + 1;
    static constexpr int ring_len = 16384, phases = 128, radius = 8;
    static constexpr int fit_end = 2048, check_begin = 2240, check_end = long_train - 12;
    static constexpr int corr_skip = 16, corr_len = 120;
    using Vector = std::array<C, taps>;

    std::array<C, fir_len> mixer_history{};
    std::array<C, 40> mixer{};
    std::array<double, fir_len> lowpass{};
    std::array<std::array<double, 2*radius>, phases + 1> interpolator{};
    std::array<C, ring_len> baseband{};
    std::array<C, long_train> reference{};
    Vector eq{};
    hdlc_rx_state_t *hdlc;
    int64_t count = 0, coarse = -1, search_until = -1;
    int mixer_index = 0, fir_index = 0, next = check_begin, diff = -1;
    uint32_t descramble = 0;
    double start = 0, step = nominal, phase_step = 0;
    double best_score = 0, holdout_error = 0;
    double timing_adjust = 0, phase_adjust = 0;
    bool fitted = false, rejected = false;

    static double sinc(double x) { return std::abs(x) < 1e-12 ? 1. : std::sin(pi*x)/(pi*x); }
    C sample(int64_t pos) const {
        if (pos < 0 || pos >= count || count - pos > ring_len)
            return {};
        return baseband[pos % ring_len];
    }
    C interp(double pos) const {
        const auto i = static_cast<int64_t>(std::floor(pos));
        const auto frac = static_cast<int>(std::lround((pos-i)*phases));
        const auto& w = interpolator[frac];
        C out{};
        for (int j = 0; j < 2*radius; ++j)
            out += w[j] * sample(i + j - radius + 1);
        return out;
    }
    C corr(double candidate, int first, int len, double& power) const {
        C sum{};
        power = 0;
        for (int s = first; s < first + len; ++s) {
            const C z = interp(candidate + s*nominal);
            sum += z * std::conj(reference[s]);
            power += std::norm(z);
        }
        return sum;
    }
    // Marks through the GPC scrambler, without the 4800 differential encoder.
    void make_reference() {
        uint32_t r = 0x1f7310;
        for (C& p : reference) {
            const unsigned d = (3 ^ r ^ (r >> 5)) & 3;
            r = (r >> 2) | (d << 21);
            const auto q = detail::v17_v32bis_4800_constellation[d];
            p = C(q.re, q.im);
        }
    }
    void search() {
        // Correlate each candidate once, as its last required sample arrives.
        const int64_t s = count - radius - 1 - int((corr_skip+corr_len-1)*nominal);
        if (s < 0 || (search_until >= 0 && s > search_until))
            return;
        double power;
        const C c = corr(s, corr_skip, corr_len, power);
        const double score = power > 1e-5 ? std::abs(c)/std::sqrt(40*corr_len*power) : 0;
        if (score > 0.82 && score > best_score) {
            if (search_until < 0)
                search_until = s + 7; // Span at least one full symbol at the peak.
            best_score = score;
            coarse = s;
        }
    }
    // The complex equalizer absorbs the phase intercept; remove only the
    // estimated phase slope here. The clock is fitted independently.
    Vector row(int symbol, double d, double c, double timing = 0) const {
        Vector v;
        const double first = symbol-half_taps*0.5;
        C phase = std::polar(1., -c*first);
        const C advance = std::polar(1., -c*0.5);
        for (int j = 0; j < taps; ++j) {
            v[j] = interp(start + timing + d*(first+j*0.5)) * phase;
            phase *= advance;
        }
        return v;
    }
    static C dot(const Vector& a, const Vector& b) {
        C z{};
        for (int i = 0; i < taps; ++i)
            z += a[i]*b[i];
        return z;
    }
    static bool solve(std::array<Vector, taps>& a, Vector& b) {
        // Ridge-regularized normal equations. Pivoting also bounds failures
        // if the signal is degenerate (e.g. dropout across the fit window).
        for (int i = 0; i < taps; ++i) {
            int pivot = i;
            for (int k = i+1; k < taps; ++k)
                if (std::norm(a[k][i]) > std::norm(a[pivot][i]))
                    pivot = k;
            if (std::norm(a[pivot][i]) < 1e-24)
                return false;
            std::swap(a[i], a[pivot]);
            std::swap(b[i], b[pivot]);
            for (int k = i+1; k < taps; ++k) {
                const C f = a[k][i]/a[i][i];
                for (int j = i+1; j < taps; ++j)
                    a[k][j] -= f*a[i][j];
                b[k] -= f*b[i];
            }
        }
        for (int i = taps-1; i >= 0; --i) {
            for (int j = i+1; j < taps; ++j)
                b[i] -= a[i][j]*b[j];
            b[i] /= a[i][i];
        }
        return true;
    }
    double equalize(double d, double c, Vector& coefficients) const {
        constexpr int from = 32, stride = 4;
        constexpr int n = (fit_end-from)/stride;
        std::array<Vector, n> rows;
        std::array<Vector, taps> a{};
        Vector b{};
        for (int i = 0; i < n; ++i) {
            const int s = from+i*stride;
            auto& v = rows[i];
            v = row(s, d, c);
            for (int k = 0; k < taps; ++k) {
                const C z = std::conj(v[k]);
                b[k] += z*reference[s];
                for (int j = k; j < taps; ++j)
                    a[k][j] += z*v[j];
            }
        }
        const double floor = 2e-6*a[half_taps][half_taps].real();
        for (int k = 0; k < taps; ++k) {
            a[k][k] += floor;
            for (int j = k+1; j < taps; ++j)
                a[j][k] = std::conj(a[k][j]);
        }
        if (!solve(a, b))
            return std::numeric_limits<double>::infinity();
        double loss = 0;
        for (int i = 0; i < n; ++i)
            loss += std::norm(dot(rows[i], b)-reference[from+i*stride]);
        coefficients = b;
        return loss/n;
    }
    bool fit() {
        // Local correlations over disjoint training blocks, spaced closely
        // enough to unwrap near-nominal carrier error. Linear regressions
        // seed the fixed clock and phase slopes, then the shared equalizer
        // refines them using only known training.
        double delay_sum = 0, t_delay = 0, t_phase = 0, tt = 0, prev = 0;
        for (int center = 240; center <= 1840; center += 200) {
            double best = 0, delay = 0, angle = 0;
            for (int j = -32; j <= 32; ++j) {
                double power;
                const C c = corr(coarse + j*0.125, center-60, 120, power);
                const double score = power > 0 ? std::norm(c)/power : 0;
                if (score > best) {
                    best = score;
                    delay = j*0.125;
                    angle = std::arg(c);
                }
            }
            if (best < 600) // <0.36 normalized correlation on these 120 symbols.
                return false;
            if (center != 240)
                angle = prev + std::remainder(angle-prev, 2*pi);
            prev = angle;
            const int t = center - 1040;
            delay_sum += delay;
            t_delay += t*delay;
            t_phase += t*angle;
            tt += t*t;
        }
        step = nominal + t_delay/tt;
        start = coarse + delay_sum/9 - 1040*(step-nominal);
        phase_step = t_phase/tt;
        double loss = equalize(step, phase_step, eq);
        // Search in units of accumulated drift, shrinking around the best.
        // Every candidate uses the same known symbols; no data or FCS here.
        for (double delta : {0.25, 0.125, 0.0625, 0.03125, 0.015625}) {
            for (int axis = 0; axis < 2; ++axis) {
                const double d = step, c = phase_step;
                for (int sign : {-1, 1}) {
                    const double trial_d = d + (axis == 0 ? sign*delta/fit_end : 0.);
                    const double trial_c = c + (axis == 1 ? sign*delta/fit_end : 0.);
                    Vector candidate;
                    const double v = equalize(trial_d, trial_c, candidate);
                    if (v < loss) {
                        eq = candidate;
                        step = trial_d;
                        phase_step = trial_c;
                        loss = v;
                    }
                }
            }
        }
        return loss < 0.5;
    }
    void input_symbol() {
        const C rotation = std::polar(1., -phase_adjust);
        const C z = dot(row(next, step, phase_step, timing_adjust), eq)*rotation;
        int label = 0;
        double dist = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 128; ++i) {
            const auto p = detail::v17_v32bis_14400_constellation[i];
            const double d = std::norm(z - C(p.re, p.im));
            if (d < dist) {
                dist = d;
                label = i;
            }
        }
        // Keep training slopes as feed-forward terms. Track residual
        // carrier phase and fractional sample timing using confident data
        // decisions only. The timing loop uses a symmetric derivative of
        // the same equalized sample, never adds/drops an input PCM sample.
        if (dist < 0.81) {
            const auto p = detail::v17_v32bis_14400_constellation[label];
            const C point(p.re, p.im);
            phase_adjust += 0.015*std::imag(z*std::conj(point))/(std::norm(point)+8);
            if (data_symbols % 4 == 0) {
                const C early = dot(row(next, step, phase_step, timing_adjust-0.25), eq);
                const C late = dot(row(next, step, phase_step, timing_adjust+0.25), eq);
                const C slope = (late-early)*rotation/0.5;
                timing_adjust -= 0.025*std::real((z-point)*std::conj(slope))/(std::norm(slope)+12);
            }
        }
        const int next_diff = (label >> 1) & 3;
        if (diff >= 0) {
            const unsigned bits = ((label >> 3) << 2) | ((next_diff-diff+4) & 3);
            for (int i = 0; i < 6; ++i) {
                const unsigned bit = (bits >> i) & 1;
                hdlc_rx_put_bit(hdlc, (bit ^ descramble ^ (descramble >> 5)) & 1);
                descramble = (descramble >> 1) | (bit << 22);
            }
        }
        diff = next_diff;
        ++data_symbols;
    }
public:
    unsigned training_errors = 0, data_symbols = 0;
    bool trained = false;
    explicit ForwardRx(hdlc_frame_handler_t frame, void *user)
        : hdlc(hdlc_rx_init(nullptr, false, false, 2, frame, user)) {
        // Causal image rejection before interpolation. 1800/8000 is 9/40.
        for (int i = 0; i < 40; ++i)
            mixer[i] = std::polar(1./16384., -2*pi*9*i/40);
        constexpr double cutoff = 1600./fs;
        for (int i = 0; i < fir_len; ++i)
            lowpass[i] = 2*cutoff*sinc(2*cutoff*(i-fir_len/2)) * (0.5-0.5*std::cos(2*pi*i/(fir_len-1)));
        for (int i = 0; i <= phases; ++i)
            for (int j = 0; j < 2*radius; ++j) {
                const double x = j - radius + 1 - i/double(phases);
                interpolator[i][j] = std::abs(x) < radius ? sinc(x)*sinc(x/radius) : 0.;
            }
        make_reference();
    }
    ForwardRx(const ForwardRx&) = delete;
    ForwardRx& operator=(const ForwardRx&) = delete;
    ~ForwardRx() { if (hdlc) hdlc_rx_free(hdlc); }
    bool good() const { return hdlc != nullptr; }
    double training_rms() const { return std::sqrt(holdout_error/(check_end-check_begin)); }
    double clock_ppm() const { return (step/nominal - 1)*1e6; }
    double carrier_hz() const { return carrier + phase_step*baud/(2*pi); }

    void put(int16_t pcm) {
        if (!hdlc || rejected)
            return;
        mixer_history[fir_index] = double(pcm)*mixer[mixer_index];
        mixer_index = (mixer_index + 1) % 40;
        C z{};
        for (int i = 0, at = fir_index; i < fir_len; ++i, at = (at ? at-1 : fir_len-1))
            z += lowpass[i]*mixer_history[at];
        fir_index = (fir_index + 1) % fir_len;
        baseband[count++ % ring_len] = z;
        if (!fitted) {
            // Lab acquisition is single-shot and bounded to the first half
            // second. The fit runs once, with <1 s of past PCM in the ring.
            if (count < fs/2)
                search();
            if (coarse < 0 && count >= fs/2) {
                rejected = true;
                return;
            }
            if (coarse >= 0 && count > coarse + (fit_end+16)*nominal) {
                fitted = fit();
                rejected = !fitted;
            }
            if (!fitted)
                return;
        }
        while (start + timing_adjust + step*(next+half_taps*0.5) + radius + 2 < count) {
            if (next < check_end) {
                const C q = dot(row(next, step, phase_step), eq);
                const double e = std::norm(q-reference[next]);
                holdout_error += e;
                // The training constellation has an 80-unit minimum
                // squared distance; use actual nearest-point decisions.
                for (int i = 0; i < 4; ++i) {
                    const auto p = detail::v17_v32bis_4800_constellation[i];
                    if (std::norm(q-C(p.re, p.im)) < e) {
                        ++training_errors;
                        break;
                    }
                }
            } else if (!trained) {
                trained = training_errors <= 8 && training_rms() < 1.;
                rejected = !trained;
                if (rejected)
                    return;
            } else if (next >= long_train + rate_probe) {
                input_symbol();
            }
            ++next;
        }
    }
};
} // namespace hst_probe
