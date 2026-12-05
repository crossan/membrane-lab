#pragma once

// The drum behind the CLAP plugin, with no plugin API in it, so it can be
// tested on its own. One membrane per instance, like a real drum: every note
// hits the same head, and a hit while it rings adds to the ringing.
//
// Every head parameter applies while the head rings. When the grid can stay
// (the same cells across the diameter) the head is retuned in place; when it
// cannot, a second, already-reserved membrane is built and takes over the
// vibration (CircularMembrane::resampleFrom). Building costs a few time steps
// and allocates nothing, so it happens right on the audio thread, at the
// sample the parameter changes: the same settings always give the same grid.
//
// Threads: activate() allocates and belongs on the main thread. Everything
// else is for the audio thread and never allocates.

#include "membrane/Drum.h"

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
    kPickupSpread = 13,
    kStretch = 14,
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
// grid for the rest (see DrumEngine::wantedCells). Live: applies at once, even
// while the head rings. NextHit: the mallet's settings, read at each hit.
inline constexpr ParamSpec kParams[kParamCount] = {
    {kSize, "Size", "Head", 5.0, 30.0, 15.0, Applies::Live},               // radius, cm
    {kTension, "Tension", "Head", 50.0, 300.0, 100.0, Applies::Live},      // wave speed, m/s
    {kDecay, "Decay", "Head", 0.05, 10.0, 1.5, Applies::Live},             // t60, s
    {kHfDamping, "HF Damping", "Head", 0.0, 10.0, 1.0, Applies::Live},     // sigma1, 1e-3 m^2/s
    {kStiffness, "Stiffness", "Head", 0.0, 2.0, 0.0, Applies::Live},       // kappa, m^2/s
    {kStrike, "Strike Position", "Mallet", 0.0, 0.95, 0.4, Applies::NextHit}, // fraction of radius from centre
    {kPickup, "Pickup Position", "Pickup", 0.0, 0.95, 0.3, Applies::Live},    // fraction of radius from centre
    // The default centres the pair across the drum from the strike line: balanced left and right.
    {kPickupAngle, "Pickup Angle", "Pickup", 0.0, 180.0, 90.0, Applies::Live}, // degrees from the strike line
    {kHardness, "Mallet Hardness", "Mallet", 6.0, 10.0, 8.0, Applies::NextHit}, // log10 K
    {kMalletMass, "Mallet Mass", "Mallet", 2.0, 50.0, 10.0, Applies::NextHit},  // g
    {kHitSpeed, "Hit Speed", "Mallet", 0.5, 10.0, 4.0, Applies::NextHit},       // m/s at full velocity
    {kGain, "Output Gain", "Output", -36.0, 24.0, 0.0, Applies::Live},          // dB
    // Thousands of grid points at 48 kHz without stiffness or stretch; see effectivePointCap().
    {kGridBudget, "Grid Budget", "Quality", 2.0, 60.0, 20.0, Applies::Live},
    // Left and right pickups sit this far apart, either side of Pickup Angle.
    {kPickupSpread, "Pickup Spread", "Pickup", 0.0, 180.0, 60.0, Applies::Live}, // degrees; 0 = mono
    // Tension rises as the head bulges, so hard hits start sharp and glide down. 0 = none,
    // about 22% = a real Mylar head, 100% = 100 times that; see stretchModulusFor().
    {kStretch, "Stretch", "Head", 0.0, 100.0, 0.0, Applies::Live},
};

class DrumEngine {
public:
    DrumEngine() {
        for (const auto& s : kParams) values_[s.id] = s.def;
    }

    // Main thread. Builds both membranes, reserved for the largest grid the
    // Grid Budget range allows, so the audio thread never allocates.
    void activate(double sampleRate) {
        sampleRate_ = sampleRate;
        const MembraneParams p = headParams();
        const std::size_t maxSide = cellsCap(effectivePointCap(kParams[kGridBudget].max, 1.0)) + 3;
        for (auto& head : heads_) {
            head = std::make_unique<CircularMembrane<float>>(p);
            head->reserve(maxSide);
        }
        live_ = 0;
        heads_[live_]->configure(p, wantedCells(p));
        scene_ = std::make_unique<Drum<float>>(*heads_[live_]);
        scene_->reserve(maxSide);
        applyPickup();
        gridPending_ = false;
        asleep_ = true;
    }

    void deactivate() {
        scene_.reset();
        for (auto& head : heads_) head.reset();
        gridPending_ = false;
    }
    bool active() const { return heads_[0] != nullptr; }

    double param(uint32_t id) const { return id < kParamCount ? values_[id] : 0.0; }

    // Audio thread. Mallet settings wait for the next hit; the rest apply now.
    void setParam(uint32_t id, double value) {
        if (id >= kParamCount) return;
        value = std::clamp(value, kParams[id].min, kParams[id].max);
        if (values_[id] == value) return;
        values_[id] = value;
        if (kParams[id].applies == Applies::NextHit || !active()) return;
        switch (id) {
        case kDecay: live().setT60(value); break;
        case kPickup:
        case kPickupAngle:
        case kPickupSpread: applyPickup(); break;
        case kSize:
        case kTension:
        case kHfDamping:
        case kStiffness:
        case kStretch:
        case kGridBudget: updateGrid(false); break;
        default: break; // Output Gain is read as each block renders
        }
    }

    // Audio thread. velocity in 0..1.
    void noteOn(double velocity) {
        if (!active()) return;
        if (gridPending_) updateGrid(true); // the new hit replaces the old mallet anyway
        MalletParams m;
        m.stiffness = std::pow(10.0, values_[kHardness]);
        m.mass = values_[kMalletMass] * 1e-3;
        const double speed = values_[kHitSpeed] * std::max(velocity, 0.02);
        scene_->hitMallet(values_[kStrike], 0.0, speed, m);
        quietSamples_ = 0;
        asleep_ = false;
    }

    // Audio thread. Silence the head at once (a choke group, or a stop).
    void choke() {
        if (active()) scene_->reset();
        asleep_ = true;
    }

    // Audio thread. Left and right from two pickups on the head.
    void render(float* left, float* right, uint32_t frames) {
        if (active() && gridPending_ && !scene_->malletActive()) updateGrid(false);
        if (!active() || asleep_) {
            std::fill(left, left + frames, 0.0f);
            std::fill(right, right + frames, 0.0f);
            return;
        }
        CircularMembrane<float>& drum = live();
        const float gain = static_cast<float>(kOutputScale * std::pow(10.0, values_[kGain] / 20.0));
        float peak = 0.0f;
        for (uint32_t n = 0; n < frames; ++n) {
            const float l = scene_->step() * gain;
            const float r = drum.velocityAt(right_) * gain;
            left[n] = l;
            right[n] = r;
            peak = std::max(peak, std::max(std::fabs(l), std::fabs(r)));
        }
        // Once the mallet has gone and the head is below -120 dBFS for a
        // quarter of a second, stop computing until the next hit.
        if (!scene_->malletActive() && peak < 1e-6f) {
            quietSamples_ += frames;
            if (quietSamples_ > 0.25 * sampleRate_) {
                scene_->reset();
                asleep_ = true;
            }
        } else {
            quietSamples_ = 0;
        }
    }

    bool asleep() const { return asleep_; }

    // The head the current settings describe (gridScale 1: the grid is chosen
    // by wantedCells()).
    MembraneParams headParams() const {
        MembraneParams p;
        p.radius = values_[kSize] * 1e-2;
        p.waveSpeed = values_[kTension];
        p.t60 = values_[kDecay];
        p.hfDamping = values_[kHfDamping] * 1e-3;
        p.bendingStiffness = values_[kStiffness];
        p.stretchModulus = stretchModulusFor(values_[kStretch]);
        p.stretchLimit = 1.0; // pitch can rise up to sqrt(2) times, a tritone
        p.sampleRate = sampleRate_;
        return p;
    }

    // Cells across the diameter for p: as fine as the stability limit allows,
    // but no more than effectivePointCap() points.
    int wantedCells(const MembraneParams& p) const {
        const int cap = static_cast<int>(cellsCap(effectivePointCap(values_[kGridBudget], costPerPoint(p))));
        return std::max(1, std::min(CircularMembrane<float>::cellsFor(p), cap));
    }

    // The membrane that is sounding.
    const CircularMembrane<float>* membrane() const { return heads_[live_].get(); }
    // A grid change waits for the mallet to leave the head; true until then.
    bool gridPending() const { return gridPending_; }

    // Membrane velocity in m/s to output. A default hit at full velocity
    // peaks near -7 dBFS with Output Gain at 0 dB.
    static constexpr double kOutputScale = 0.35;

    // Stretch knob (0-100%) to modulus: cubic, up to 100 times Mylar, so
    // the realistic range (Mylar at 21.5%) gets a good part of the knob and
    // the top is an exaggerated head whose pitch leaps up to the limit.
    static double stretchModulusFor(double percent) {
        const double x = percent / 100.0;
        return 100.0 * kMylarStretchModulus * x * x * x;
    }

    // Cost of a grid point relative to a plain one. Stiffness and stretch each
    // add about one more (measured on the M5 Ultra: stiff 1.8, stretch 2.0,
    // both 2.6).
    static double costPerPoint(const MembraneParams& p) {
        return 1.0 + (p.bendingStiffness > 0 ? 1.0 : 0.0) + (p.stretchModulus > 0 ? 1.0 : 0.0);
    }

    // Grid points allowed for a Grid Budget of `thousands`. The budget is a
    // CPU budget: cost is points x sample rate x costPerPoint(). So the budget
    // is plain points at 48 kHz, scaled down for higher rates and divided by
    // the cost per point. The default, 20, is about a quarter of an M5 Ultra
    // performance core.
    double effectivePointCap(double thousands, double costPerPoint) const {
        return thousands * 1000.0 * (48000.0 / std::max(sampleRate_, 48000.0)) / costPerPoint;
    }

private:
    // Cells across the diameter that keep a disc within `points`.
    static std::size_t cellsCap(double points) {
        return static_cast<std::size_t>(std::floor(std::sqrt(4.0 * points / 3.141592653589793)));
    }

    CircularMembrane<float>& live() { return *heads_[live_]; }

    // Bring the head in line with the head parameters. Same grid: retune in
    // place. New grid: build it in the spare membrane, hand the vibration
    // over, swap. A mallet still on the head finishes its hit on the old grid
    // first, unless `force` (a new hit is about to replace it).
    void updateGrid(bool force) {
        const MembraneParams p = headParams();
        const int cells = wantedCells(p);
        CircularMembrane<float>& old = live();
        if (cells == old.cells() && old.retune(p)) {
            gridPending_ = false;
            return;
        }
        if (!force && scene_->malletActive()) {
            gridPending_ = true;
            return;
        }
        CircularMembrane<float>& next = *heads_[1 - live_];
        next.configure(p, cells);
        if (!asleep_) next.resampleFrom(old);
        live_ = 1 - live_;
        scene_->setHead(live()); // the mallet, if any, was on the old grid
        applyPickup();
        gridPending_ = false;
    }

    // Left and right pickups at the same distance from the centre, spread
    // either side of Pickup Angle. Centring them on the strike line instead
    // would give mono: a hit on that line moves the head symmetrically about it.
    void applyPickup() {
        constexpr double deg = 3.141592653589793 / 180.0;
        const double r = values_[kPickup];
        const double half = 0.5 * values_[kPickupSpread];
        const double aL = (values_[kPickupAngle] - half) * deg, aR = (values_[kPickupAngle] + half) * deg;
        live().setPickup(r * std::cos(aL), r * std::sin(aL));
        right_ = live().pickupAt(r * std::cos(aR), r * std::sin(aR));
    }

    double values_[kParamCount] = {};
    double sampleRate_ = 48000.0;
    std::unique_ptr<CircularMembrane<float>> heads_[2]; // the live one and a spare for grid changes
    std::unique_ptr<Drum<float>> scene_;                 // the live head and the mallet
    int live_ = 0;
    CircularMembrane<float>::Pickup right_; // on the live head; the left one is the head's own
    bool gridPending_ = false;
    bool asleep_ = true;
    double quietSamples_ = 0;
};

} // namespace membrane
