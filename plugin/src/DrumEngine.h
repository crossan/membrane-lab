#pragma once

// The drum behind the CLAP plugin, with no plugin API in it, so it can be
// tested on its own. One membrane per instance, like a real drum: every note
// hits the same head, and a hit while it rings adds to the ringing.
//
// Threads: activate() allocates and belongs on the main thread. Everything
// else is for the audio thread and never allocates.

#include "membrane/CircularMembrane.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

namespace membrane {

// Parameter ids are saved in projects and presets: never renumber them, only add.
enum ParamId : uint32_t {
    kSize = 0,
    kTension = 1,
    kDecay = 2,
    kHfDamping = 3,
    kStiffness = 4,
    kStrike = 5,
    kPickup = 6,
    kPickupAngle = 7,
    kHardness = 8,
    kMalletMass = 9,
    kHitSpeed = 10,
    kGain = 11,
    kGridBudget = 12,
    kParamCount
};

enum class Applies { Live, NextHit };

struct ParamSpec {
    ParamId id;
    const char* name;
    const char* module; // groups parameters in the host's UI
    double min, max, def;
    Applies applies;
};

// Ranges are kept to drums that fit one core at 48 kHz; kGridBudget caps the
// grid for the rest (see DrumEngine::membraneParams).
inline constexpr ParamSpec kParams[kParamCount] = {
    {kSize, "Size", "Head", 5.0, 30.0, 15.0, Applies::NextHit},            // radius, cm
    {kTension, "Tension", "Head", 50.0, 300.0, 100.0, Applies::NextHit},   // wave speed, m/s
    {kDecay, "Decay", "Head", 0.05, 10.0, 1.5, Applies::Live},             // t60, s
    {kHfDamping, "HF Damping", "Head", 0.0, 10.0, 1.0, Applies::NextHit},  // sigma1, 1e-3 m^2/s
    {kStiffness, "Stiffness", "Head", 0.0, 2.0, 0.0, Applies::NextHit},    // kappa, m^2/s
    {kStrike, "Strike Position", "Mallet", 0.0, 0.95, 0.4, Applies::NextHit}, // fraction of radius from centre
    {kPickup, "Pickup Position", "Pickup", 0.0, 0.95, 0.3, Applies::Live},    // fraction of radius from centre
    {kPickupAngle, "Pickup Angle", "Pickup", 0.0, 180.0, 35.0, Applies::Live}, // degrees from the strike line
    {kHardness, "Mallet Hardness", "Mallet", 6.0, 10.0, 8.0, Applies::NextHit}, // log10 K
    {kMalletMass, "Mallet Mass", "Mallet", 2.0, 50.0, 10.0, Applies::NextHit},  // g
    {kHitSpeed, "Hit Speed", "Mallet", 0.5, 10.0, 4.0, Applies::NextHit},       // m/s at full velocity
    {kGain, "Output Gain", "Output", -36.0, 24.0, 0.0, Applies::Live},          // dB
    // Thousands of grid points at 48 kHz without stiffness; see effectivePointCap().
    {kGridBudget, "Grid Budget", "Quality", 2.0, 60.0, 20.0, Applies::NextHit},
};

class DrumEngine {
public:
    DrumEngine() {
        for (const auto& s : kParams) values_[s.id] = s.def;
    }

    // Main thread. Builds the membrane and reserves for the largest grid the
    // Grid Budget range allows, so the audio thread never allocates.
    void activate(double sampleRate) {
        sampleRate_ = sampleRate;
        drum_ = std::make_unique<CircularMembrane<float>>(membraneParams());
        drum_->reserve(cellsCap(effectivePointCap(kParams[kGridBudget].max, false)) + 3);
        rebuild();
    }

    void deactivate() { drum_.reset(); }
    bool active() const { return drum_ != nullptr; }

    double param(uint32_t id) const { return id < kParamCount ? values_[id] : 0.0; }

    // Audio thread. Live parameters apply at once; the rest at the next hit.
    void setParam(uint32_t id, double value) {
        if (id >= kParamCount) return;
        value = std::clamp(value, kParams[id].min, kParams[id].max);
        if (values_[id] == value) return;
        values_[id] = value;
        if (kParams[id].applies == Applies::NextHit) {
            dirty_ = true;
            return;
        }
        if (!drum_) return;
        if (id == kDecay) drum_->setT60(value);
        if (id == kPickup || id == kPickupAngle) applyPickup();
    }

    // Audio thread. velocity in 0..1.
    void noteOn(double velocity) {
        if (!drum_) return;
        if (dirty_) rebuild(); // a changed head starts from rest
        MalletParams m;
        m.stiffness = std::pow(10.0, values_[kHardness]);
        m.mass = values_[kMalletMass] * 1e-3;
        const double speed = values_[kHitSpeed] * std::max(velocity, 0.02);
        drum_->hitMallet(values_[kStrike], 0.0, speed, m);
        quietSamples_ = 0;
        asleep_ = false;
    }

    // Audio thread. Silence the head at once (a choke group, or a stop).
    void choke() {
        if (drum_) drum_->reset();
        asleep_ = true;
    }

    // Audio thread. Mono drum, written to both channels.
    void render(float* left, float* right, uint32_t frames) {
        if (!drum_ || asleep_) {
            std::fill(left, left + frames, 0.0f);
            std::fill(right, right + frames, 0.0f);
            return;
        }
        const float gain = static_cast<float>(kOutputScale * std::pow(10.0, values_[kGain] / 20.0));
        float peak = 0.0f;
        for (uint32_t n = 0; n < frames; ++n) {
            const float y = drum_->step() * gain;
            left[n] = right[n] = y;
            peak = std::max(peak, std::fabs(y));
        }
        // Once the mallet has gone and the head is below -120 dBFS for a
        // quarter of a second, stop computing until the next hit.
        if (!drum_->malletActive() && peak < 1e-6f) {
            quietSamples_ += frames;
            if (quietSamples_ > 0.25 * sampleRate_) {
                drum_->reset();
                asleep_ = true;
            }
        } else {
            quietSamples_ = 0;
        }
    }

    bool asleep() const { return asleep_; }

    // The membrane parameters the current settings ask for, with the grid made
    // coarser (gridScale > 1) when it would exceed effectivePointCap().
    MembraneParams membraneParams() const {
        MembraneParams p;
        p.radius = values_[kSize] * 1e-2;
        p.waveSpeed = values_[kTension];
        p.t60 = values_[kDecay];
        p.hfDamping = values_[kHfDamping] * 1e-3;
        p.bendingStiffness = values_[kStiffness];
        p.sampleRate = sampleRate_;
        const int cap = static_cast<int>(cellsCap(effectivePointCap(values_[kGridBudget], p.bendingStiffness > 0)));
        const int cells = CircularMembrane<float>::cellsFor(p);
        if (cells > cap) {
            p.gridScale = static_cast<double>(cells) / cap;
            while (CircularMembrane<float>::cellsFor(p) > cap) p.gridScale *= 1.001;
        }
        return p;
    }

    const CircularMembrane<float>* membrane() const { return drum_.get(); }

    // Membrane velocity in m/s to output. A default hit at full velocity
    // peaks near -6 dBFS with Output Gain at 0 dB.
    static constexpr double kOutputScale = 0.35;

    // Grid points allowed for a Grid Budget of `thousands`. The budget is a
    // CPU budget: cost is points x sample rate, and the stiffness pass about
    // doubles the cost per point. So the budget is points at 48 kHz without
    // stiffness, scaled down for higher rates and halved with stiffness.
    // The default, 20, is about a quarter of an M5 Ultra performance core.
    double effectivePointCap(double thousands, bool stiff) const {
        return thousands * 1000.0 * (48000.0 / std::max(sampleRate_, 48000.0)) / (stiff ? 2.0 : 1.0);
    }

private:
    // Cells across the diameter that keep a disc within `points`.
    static std::size_t cellsCap(double points) {
        return static_cast<std::size_t>(std::floor(std::sqrt(4.0 * points / 3.141592653589793)));
    }

    void rebuild() {
        drum_->configure(membraneParams());
        applyPickup();
        dirty_ = false;
    }

    void applyPickup() {
        const double r = values_[kPickup], a = values_[kPickupAngle] * 3.141592653589793 / 180.0;
        drum_->setPickup(r * std::cos(a), r * std::sin(a));
    }

    double values_[kParamCount] = {};
    double sampleRate_ = 48000.0;
    std::unique_ptr<CircularMembrane<float>> drum_;
    bool dirty_ = false;
    bool asleep_ = true;
    double quietSamples_ = 0;
};

} // namespace membrane
