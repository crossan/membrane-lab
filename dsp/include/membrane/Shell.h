#pragma once

// The drum's shell: a cylinder of wood or metal under the head, shaken by the
// head's pull on its rim, ringing with its own modes.
//
// The head is clamped to the rim, so as it moves it pulls on the rim along u
// with the force its slope carries there (CircularMembrane::forEachRimPoint):
// round the rim, F(theta). The shell's lowest modes go round it as cos(n
// theta) and sin(n theta), n >= 2 (n = 0 and 1 are the whole shell moving,
// which its mounting holds). Each is driven by F's share of that shape,
//   F_n = sum over rim links of F cos(n theta)  (and sin),
// and rings as a damped oscillator of mass M / 2 (M the shell's mass: the
// shape's mean square is a half).
//
// Two families of modes, for a short cylinder free at both ends (Rayleigh's
// and Love's, as in Blevins, Formulas for Natural Frequency and Mode Shape):
// - inextensional ("Rayleigh"): the shell bends as a ring would, the same
//   all the way down,
//     f_n = c t / (2 pi R^2 sqrt(12)) n (n^2 - 1) / sqrt(n^2 + 1),
//   c = sqrt(E / (rho (1 - nu^2))), t thickness, R radius;
// - with the ends tilting ("Love"): stiffer by the shell's shortness,
//     f_n sqrt(1 + 24 (1 - nu) R^2 / (n^2 L^2)),  L the height.
// Both are approximations, and here the rim's pull along the axis drives what
// in a real shell is mostly radial motion; it is the shell's colour that
// counts. Love's modes move the rim along the axis and take the full force;
// Rayleigh's take half.
//
// The shell does not push back on the head: a shell is tens of times heavier
// than the head, which hardly feels it. It is listened to at two places round
// its outside, as velocity (m/s) like the head's pickups.
//
// Each mode is the exact (impulse-invariant) discrete oscillator, stable at
// any frequency; modes above 0.45 of the sample rate are left out.

#include "membrane/CircularMembrane.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace membrane {

struct ShellParams {
    double youngsModulus = 12e9; // Pa (maple)
    double density = 650.0;      // kg/m^3
    double poisson = 0.3;
    double loss = 0.02;          // loss factor: each mode falls by 60 dB in ln(1000) / (pi f loss) s
    double thickness = 0.006;    // m
    double height = 0.14;        // m
};

// Materials, for a start.
enum class ShellMaterial { Maple, Birch, Acrylic, Brass, Steel };
inline ShellParams shellOf(ShellMaterial m, double thickness, double height) {
    ShellParams p;
    p.thickness = thickness;
    p.height = height;
    switch (m) {
    case ShellMaterial::Maple: p.youngsModulus = 12e9; p.density = 650; p.loss = 0.02; break;
    case ShellMaterial::Birch: p.youngsModulus = 14e9; p.density = 670; p.loss = 0.025; break;
    case ShellMaterial::Acrylic: p.youngsModulus = 3.2e9; p.density = 1180; p.loss = 0.04; p.poisson = 0.37; break;
    case ShellMaterial::Brass: p.youngsModulus = 100e9; p.density = 8500; p.loss = 0.002; p.poisson = 0.34; break;
    case ShellMaterial::Steel: p.youngsModulus = 200e9; p.density = 7850; p.loss = 0.001; break;
    }
    return p;
}

// A mode's frequency (Hz) for a shell of this radius (m): order n >= 2,
// family 0 Rayleigh's, 1 Love's (see above).
inline double shellModeFrequency(const ShellParams& p, double radius, int n, int family) {
    constexpr double pi = 3.141592653589793;
    const double c = std::sqrt(p.youngsModulus / (p.density * (1.0 - p.poisson * p.poisson)));
    const double ring = c * p.thickness / (2.0 * pi * radius * radius * std::sqrt(12.0));
    const double nn = n;
    const double rayleigh = ring * nn * (nn * nn - 1.0) / std::sqrt(nn * nn + 1.0);
    if (family == 0) return rayleigh;
    return rayleigh * std::sqrt(1.0 + 24.0 * (1.0 - p.poisson) * radius * radius / (nn * nn * p.height * p.height));
}

template <typename T>
class ModalShell {
public:
    static constexpr int kMaxOrder = 16; // n = 2..kMaxOrder

    // For heads up to maxSide points on a side; then nothing allocates.
    void reserve(std::size_t maxSide) {
        const std::size_t rim = 8 * maxSide;
        rimIdx_.reserve(rim);
        rimSort_.reserve(rim);
        rimNear_.reserve(rim);
        rimFar_.reserve(rim);
    }

    // Put the shell on (or change it), keeping how it rings.
    void setParams(const ShellParams& p) {
        if (!(p.youngsModulus > 0) || !(p.density > 0) || !(p.poisson >= 0 && p.poisson < 0.5) || !(p.loss >= 0) ||
            !(p.thickness > 0) || !(p.height > 0))
            throw std::invalid_argument("invalid shell parameters");
        params_ = p;
        on_ = true;
    }
    void remove() {
        on_ = false;
        reset();
    }
    bool on() const { return on_; }
    const ShellParams& params() const { return params_; }

    // Where it listens: two angles (rad) round the outside.
    void setMics(double left, double right) {
        micLeft_ = left;
        micRight_ = right;
        setMicWeights();
    }

    // Onto a head (a new grid, or the same one retuned): the rim's points and
    // the modes for this radius. The modes keep ringing.
    void attach(const CircularMembrane<T>& head) {
        if (!on_) return;
        constexpr double pi = 3.141592653589793;
        rimSort_.clear();
        head.forEachRimPoint([&](std::size_t idx, double x, double y, int links) {
            double at = std::atan2(y, x) / (2.0 * pi) * kSlots;
            if (at < 0) at += kSlots;
            rimSort_.push_back({std::min(at, kSlots - 1e-9), idx, links});
        });
        // In order round the rim, so each slot's points are one run.
        std::sort(rimSort_.begin(), rimSort_.end(), [](const RimPoint& a, const RimPoint& b) { return a.at < b.at; });
        rimIdx_.clear();
        rimNear_.clear();
        rimFar_.clear();
        int slot = 0;
        slotBegin_[0] = 0;
        for (const RimPoint& r : rimSort_) {
            const int s = static_cast<int>(r.at);
            while (slot < s) slotBegin_[++slot] = static_cast<int>(rimIdx_.size());
            // Shared between this slot and the next, by nearness.
            const double frac = r.at - s;
            rimIdx_.push_back(r.idx);
            rimNear_.push_back(static_cast<float>(r.links * (1.0 - frac)));
            rimFar_.push_back(static_cast<float>(r.links * frac));
        }
        while (slot < kSlots) slotBegin_[++slot] = static_cast<int>(rimIdx_.size());
        rim_ = rimIdx_.size();
        // Sharing between slots softens order n by sinc^2(pi n / slots): undone here.
        for (int o = 0; o < kOrders; ++o) {
            const double n = o + 2, a = pi * n / kSlots, soften = std::pow(std::sin(a) / a, 2.0);
            for (int j = 0; j < kSlots; ++j) {
                const double theta = 2.0 * pi * j / kSlots;
                basis_[j][2 * o] = static_cast<float>(std::cos(n * theta) / soften);
                basis_[j][2 * o + 1] = static_cast<float>(std::sin(n * theta) / soften);
            }
        }
        setModes(head.params().radius, head.timeStep());
    }

    // After the head's step: drive the modes with its pull on the rim now.
    void step(const CircularMembrane<T>& head) {
        if (!on_ || rim_ == 0) return;
        // The pull round the rim, gathered into evenly spaced slots.
        const T* u = head.displacement();
        float slots[kSlots];
        float carry = 0.0f; // the last slot's share in slot 0, round the circle
        for (int j = 0; j < kSlots; ++j) {
            float nearSum = 0.0f, farSum = 0.0f;
            for (int p = slotBegin_[j]; p < slotBegin_[j + 1]; ++p) {
                const float v = static_cast<float>(u[rimIdx_[p]]);
                nearSum += rimNear_[p] * v;
                farSum += rimFar_[p] * v;
            }
            slots[j] = nearSum + (j > 0 ? carry : 0.0f);
            carry = farSum;
        }
        slots[0] += carry;
        // Its share in each shape: cos and sin of each order.
        // All shapes at once, slot by slot (two slots at a time, to keep the
        // sums independent).
        alignas(64) float even[kShapes] = {}, odd[kShapes] = {};
        for (int j = 0; j < kSlots; j += 2) {
            const float a = slots[j], b = slots[j + 1];
            for (int i = 0; i < kShapes; ++i) {
                even[i] += basis_[j][i] * a;
                odd[i] += basis_[j + 1][i] * b;
            }
        }
        const double tension = head.tension();
        for (int i = 0; i < 2 * kOrders; ++i) share_[i] = tension * (even[i] + odd[i]); // N
        // Every oscillator, in one pass: mode i is driven by share_[source_[i]].
        double left = 0.0, right = 0.0;
        {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
            for (int i = 0; i < kOscillators; ++i) {
                const double next = a1_[i] * x_[i] - a2_[i] * xPrev_[i] + gain_[i] * share_[source_[i]];
                const double v = (next - x_[i]) * rate_;
                xPrev_[i] = x_[i];
                x_[i] = next;
                left += v * micL_[i];
                right += v * micR_[i];
            }
        }
        left_ = left;
        right_ = right;
    }

    // The shell's velocity at the two mics (m/s), after the last step.
    double left() const { return left_; }
    double right() const { return right_; }

    // Silence.
    void reset() {
        std::fill(std::begin(x_), std::end(x_), 0.0);
        std::fill(std::begin(xPrev_), std::end(xPrev_), 0.0);
        left_ = right_ = 0.0;
    }

    // The modes' frequencies (Hz), for tests and the window: family 0
    // (Rayleigh) or 1 (Love), n = 2..kMaxOrder; 0 when left out.
    double frequency(int n, int family) const { return frequency_[n - 2][family]; }
    // kg: the whole shell.
    double mass() const {
        constexpr double pi = 3.141592653589793;
        return params_.density * params_.thickness * params_.height * 2.0 * pi * radius_;
    }

private:
    // Oscillator i = ((order * 2 + family) * 2 + shape): shape 0 cos, 1 sin.
    static constexpr int kOrders = kMaxOrder - 1, kOscillators = kOrders * 4;
    static constexpr int kSlots = 64; // round the rim: orders up to 16 need more than 32

    void setModes(double radius, double k) {
        constexpr double pi = 3.141592653589793;
        radius_ = radius;
        rate_ = 1.0 / k;
        const ShellParams& p = params_;
        const double modalMass = 0.5 * mass();
        for (int o = 0; o < kOrders; ++o) {
            const double share[2] = {0.5, 1.0};
            for (int fam = 0; fam < 2; ++fam) {
                const double f = shellModeFrequency(p, radius, o + 2, fam);
                const bool on = f < 0.45 * rate_;
                frequency_[o][fam] = on ? f : 0.0;
                // x'' + 2 sigma x' + w^2 x = F / m, sigma = pi f loss; exact steps.
                const double w = 2.0 * pi * f, sigma = pi * f * p.loss;
                const double wd = std::sqrt(std::max(w * w - sigma * sigma, 0.0));
                const double r = std::exp(-sigma * k);
                for (int shape = 0; shape < 2; ++shape) {
                    const int i = (o * 2 + fam) * 2 + shape;
                    source_[i] = 2 * o + shape;
                    a1_[i] = on ? 2.0 * r * std::cos(wd * k) : 0.0;
                    a2_[i] = on ? r * r : 0.0;
                    gain_[i] = on ? share[fam] * k * k / modalMass : 0.0;
                    if (!on) x_[i] = xPrev_[i] = 0.0; // left out: silent
                }
            }
        }
        setMicWeights();
    }

    // The radial shape of each mode at the mics: cos(n phi), sin(n phi).
    void setMicWeights() {
        const double at[2] = {micLeft_, micRight_};
        for (int side = 0; side < 2; ++side)
            for (int o = 0; o < kMaxOrder - 1; ++o) {
                for (int i = o * 4; i < o * 4 + 4; ++i) {
                    const double w = (i & 1) ? std::sin((o + 2) * at[side]) : std::cos((o + 2) * at[side]);
                    (side ? micR_ : micL_)[i] = w;
                }
            }
    }

    ShellParams params_;
    bool on_ = false;
    double radius_ = 0.15, rate_ = 48000.0;
    double micLeft_ = 0.0, micRight_ = 0.0;
    double left_ = 0.0, right_ = 0.0;
    std::size_t rim_ = 0;
    std::vector<std::size_t> rimIdx_;
    struct RimPoint {
        double at; // slots round from the x axis
        std::size_t idx;
        int links;
    };
    std::vector<RimPoint> rimSort_;
    int slotBegin_[kSlots + 1] = {}; // slot j's points are slotBegin_[j] .. slotBegin_[j + 1]
    std::vector<float> rimNear_, rimFar_; // links, shared between slot and slot + 1
    static constexpr int kShapes = 32; // 2 * kOrders, padded
    alignas(64) float basis_[kSlots][kShapes] = {}; // cos and sin of each order at each slot
    double frequency_[kOrders][2] = {};
    int source_[kOscillators] = {};
    double share_[2 * kOrders] = {};
    double a1_[kOscillators] = {}, a2_[kOscillators] = {}, gain_[kOscillators] = {};
    double x_[kOscillators] = {}, xPrev_[kOscillators] = {}; // m, at n and n-1
    double micL_[kOscillators] = {}, micR_[kOscillators] = {};
};

} // namespace membrane
