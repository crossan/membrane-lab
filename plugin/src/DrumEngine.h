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
// Pitch: a note sets the head's tension (wave speed), as tuning a real drum
// does, scaled by Key Tracking about Root Key, and its size, scaled by Size
// Tracking. One head, so a note while it rings retunes the ringing too: with
// Glide, the ring slides to the new tension as the mallet lands. Pitch bend
// and per-note tuning (MPE) add to the tension.
//
// Exciter: a note strikes the head with the mallet, bows it for as long as
// the key is held, or both. The bow is monophonic, like the head: the newest
// held note plays it. Its force comes from the note's velocity until the note
// sends pressure (MPE, or aftertouch), which then takes over; MPE Y
// (brightness, CC 74) scales its speed about Bow Speed.
//
// Threads: activate() allocates and belongs on the main thread. Everything
// else is for the audio thread and never allocates.

#include "EditorBridge.h"
#include "membrane/Drum.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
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
    kKeyTrack = 15,
    kRootKey = 16,
    kGlide = 17,
    kBendRange = 18,
    kShellDepth = 19,
    kPortSize = 20,
    kPortMic = 21,
    kMarbleMass = 22,
    kMarblePos = 23,
    kMarbleAngle = 24,
    kTilt = 25,
    kTiltDirection = 26,
    kActDrive = 27,
    kActPos = 28,
    kActAngle = 29,
    kActPreload = 30,
    kActResonance = 31,
    kExciter = 32,
    kBowForce = 33,
    kBowSpeed = 34,
    kBowPos = 35,
    kBowAngle = 36,
    kBowRod = 37,
    kSizeTrack = 38,
    kSnarePress = 39,
    kSnareStrands = 40,
    kSnareWidth = 41,
    kSnareTension = 42,
    kSnareDecay = 43,
    kSnarePos = 44,
    kSnareAngle = 45,
    kShellMic = 46,
    kShellMaterial = 47,
    kShellThickness = 48,
    kBottomHead = 49,
    kBottomTune = 50,
    kBottomDecay = 51,
    kBottomMic = 52,
    kSnareSide = 53,
    kHeadType = 54,
    kPlateMaterial = 55,
    kPlateThickness = 56,
    kPlateDecay = 57,
    kPlateMount = 58,
    kPlateSwell = 59,
    kBowHand = 60,
    kBowSmoothing = 61,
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
    // Stored as twice the time to fall by 60 dB: until 0.4.0 the head fell by
    // 60 dB in half the time Decay said. Saved projects and automation keep
    // their values and so their sound; the plugin shows the true time,
    // decaySeconds() (0.025-5 s, 0.75 s by default).
    {kDecay, "Decay", "Head", 0.05, 10.0, 1.5, Applies::Live},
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
    // Semitones per key, in %: 0 = every note the same pitch (a drum machine pad), 100 = chromatic.
    {kKeyTrack, "Key Tracking", "Pitch", 0.0, 100.0, 0.0, Applies::Live},
    {kRootKey, "Root Key", "Pitch", 0.0, 127.0, 60.0, Applies::Live},     // the note that sounds at Tension
    {kGlide, "Glide", "Pitch", 0.0, 2000.0, 0.0, Applies::NextHit},        // ms for a ringing head to reach a new note
    {kBendRange, "Bend Range", "Pitch", 0.0, 24.0, 2.0, Applies::Live},   // semitones at full MIDI pitch bend
    // Air sealed under the head: volume = head area x depth. 0 = an open drum, no cavity.
    {kShellDepth, "Shell Depth", "Body", 0.0, 100.0, 0.0, Applies::Live}, // cm
    {kPortSize, "Port Size", "Body", 0.0, 10.0, 0.0, Applies::Live},      // radius of a hole in the shell, cm; 0 = sealed
    {kPortMic, "Port Mic", "Body", 0.0, 100.0, 0.0, Applies::Live},       // % of the port's sound in the mix
    // A ball resting on the head: it rattles when the head throws it and rolls downhill.
    // Moving Position or Angle puts it there. 0 g = no marble.
    {kMarbleMass, "Marble Mass", "Marble", 0.0, 50.0, 0.0, Applies::Live},    // g
    {kMarblePos, "Marble Position", "Marble", 0.0, 0.92, 0.5, Applies::Live}, // fraction of radius from centre
    {kMarbleAngle, "Marble Angle", "Marble", 0.0, 360.0, 180.0, Applies::Live}, // degrees from the strike line
    // The drum tilted from flat, so the marble rolls downhill. Only the marble feels it.
    {kTilt, "Tilt", "Marble", 0.0, 45.0, 0.0, Applies::Live},                     // degrees
    {kTiltDirection, "Tilt Direction", "Marble", 0.0, 360.0, 0.0, Applies::Live}, // downhill, degrees from the strike line
    // A voice coil on a spring against the head, driven by the sidechain input (left and
    // right summed to mono). Drive is the force at a full-scale signal. 0 N = no actuator.
    {kActDrive, "Actuator Drive", "Actuator", 0.0, 50.0, 0.0, Applies::Live},         // N at full scale
    {kActPos, "Actuator Position", "Actuator", 0.0, 0.92, 0.6, Applies::Live},        // fraction of radius from centre
    {kActAngle, "Actuator Angle", "Actuator", 0.0, 360.0, 90.0, Applies::Live},       // degrees from the strike line
    // How far the spring would push the tip past the head's surface: positive presses
    // it on, negative holds it off with a gap.
    {kActPreload, "Actuator Preload", "Actuator", -5.0, 5.0, 0.5, Applies::Live},     // mm
    {kActResonance, "Actuator Resonance", "Actuator", 20.0, 1000.0, 100.0, Applies::Live}, // Hz, the coil on its spring
    // What a note does: 0 strikes with the mallet, 1 bows for as long as the key is held, 2 both.
    {kExciter, "Exciter", "Exciter", 0.0, 2.0, 0.0, Applies::Live},
    // A rosined bow drawn through the head along its motion, as in a friction drum.
    {kBowForce, "Bow Force", "Bow", 0.1, 50.0, 10.0, Applies::Live},    // N at full velocity or pressure
    {kBowSpeed, "Bow Speed", "Bow", 0.01, 2.0, 0.2, Applies::Live},     // m/s; MPE Y at its middle
    {kBowPos, "Bow Position", "Bow", 0.0, 1.0, 0.0, Applies::Live},     // fraction of radius from centre
    {kBowAngle, "Bow Angle", "Bow", 0.0, 360.0, 0.0, Applies::Live},    // degrees from the strike line
    // A rod fixed to the head under the bow, the part the bow rubs. 0 = the bare head.
    {kBowRod, "Bow Rod Mass", "Bow", 0.0, 50.0, 5.0, Applies::Live},    // g
    // Semitones per key, in %, by changing the head's size: higher notes, smaller drums.
    {kSizeTrack, "Size Tracking", "Pitch", 0.0, 100.0, 0.0, Applies::Live},
    // Snare wires across the head: strands of wire pressed against it, which buzz when the
    // head throws them off. Press is how hard the strainer holds them on; 0 = no snares.
    {kSnarePress, "Snare Press", "Snares", 0.0, 20.0, 0.0, Applies::Live},       // N, all the wires together
    {kSnareStrands, "Snare Strands", "Snares", 4.0, 24.0, 8.0, Applies::Live},   // how many wires
    {kSnareWidth, "Snare Width", "Snares", 2.0, 15.0, 7.0, Applies::Live},       // cm, the band of wires
    {kSnareTension, "Wire Tension", "Snares", 5.0, 100.0, 30.0, Applies::Live},  // N, each wire
    {kSnareDecay, "Wire Decay", "Snares", 0.05, 2.0, 0.3, Applies::Live},        // s, the wires ringing on their own
    {kSnarePos, "Snare Position", "Snares", -0.8, 0.8, 0.0, Applies::Live},      // the band's middle from the centre, across it
    {kSnareAngle, "Snare Angle", "Snares", 0.0, 180.0, 90.0, Applies::Live},    // degrees from the strike line, the way they run
    // The shell ringing, rung by the head's pull on its rim (see ModalShell). Shell Mic is how
    // loud it is in the mix; 0 = no shell, and no CPU. Its height is Shell Depth's, or a 5 cm hoop.
    {kShellMic, "Shell Mic", "Shell", 0.0, 100.0, 0.0, Applies::Live},           // %
    {kShellMaterial, "Shell Material", "Shell", 0.0, 4.0, 0.0, Applies::Live},   // Maple, Birch, Acrylic, Brass, Steel
    {kShellThickness, "Shell Thickness", "Shell", 1.0, 15.0, 6.0, Applies::Live}, // mm, the wall
    // A second head closing the shell's other end, joined to the top one by the air inside (so it
    // needs Shell Depth). It has the top head's size and settings, tuned apart, with its own decay.
    {kBottomHead, "Bottom Head", "Bottom Head", 0.0, 1.0, 0.0, Applies::Live},       // Off, On
    {kBottomTune, "Bottom Tune", "Bottom Head", -24.0, 24.0, 2.0, Applies::Live},    // semitones from the top head
    {kBottomDecay, "Bottom Decay", "Bottom Head", 0.025, 10.0, 1.5, Applies::Live},  // s, its time to fall by 60 dB
    {kBottomMic, "Bottom Mic", "Bottom Head", 0.0, 100.0, 0.0, Applies::Live},       // %, the bottom head in the mix
    {kSnareSide, "Snares On", "Snares", 0.0, 1.0, 1.0, Applies::Live},               // Top, Bottom (when there is one)
    // A metal plate in place of the head: no tension, bending only, hanging free on soft cords
    // (a gong, a tam-tam). Size and HF Damping are shared with the head; notes move its pitch.
    {kHeadType, "Head Type", "Head", 0.0, 1.0, 0.0, Applies::Live},                  // Membrane, Plate
    {kPlateMaterial, "Plate Material", "Head", 0.0, 3.0, 0.0, Applies::Live},        // Bronze, Brass, Steel, Aluminium
    {kPlateThickness, "Plate Thickness", "Head", 0.5, 6.0, 1.5, Applies::Live},      // mm
    {kPlateDecay, "Plate Decay", "Head", 0.5, 60.0, 12.0, Applies::Live},            // s, to fall by 60 dB
    {kPlateMount, "Plate Mount", "Head", 0.0, 1.0, 0.0, Applies::Live},              // Hung (on cords), Stand (held at its centre)
    // The plate stretches as it bends (the tam-tam's swell): 0 = none, about 22% = the real metal,
    // 100% = 100 times that; see swellFor().
    {kPlateSwell, "Plate Swell", "Head", 0.0, 100.0, 0.0, Applies::Live},
    // A hand on the bow (the window's bow marker held, or this automated): 0 = off; above 0 the bow
    // presses with Bow Force and draws at this speed, m/s. The window writes it while you drag the
    // bow, so a host records hand bowing as automation. A still hand is kHandStill.
    {kBowHand, "Bow Hand", "Bow", 0.0, 2.0, 0.0, Applies::Live},
    // How the bow follows where it is sent and how fast it is drawn: 0 = at once (a mouse's steps
    // click on the head), more glides there over this time constant, ms.
    {kBowSmoothing, "Bow Smoothing", "Bow", 0.0, 100.0, 0.0, Applies::Live},
};

// Plate metals: Young's modulus (Pa), density (kg/m^3), Poisson's ratio.
struct PlateMetal {
    double youngsModulus, density, poisson;
};
inline constexpr PlateMetal kPlateMetals[4] = {
    {100e9, 8600.0, 0.34}, // bronze (bell and cymbal bronze)
    {100e9, 8500.0, 0.34}, // brass
    {200e9, 7850.0, 0.29}, // steel
    {69e9, 2700.0, 0.33},  // aluminium
};

// Decay's stored value to the head's time to fall by 60 dB, s; see kParams.
constexpr double decaySeconds(double stored) { return 0.5 * stored; }

// Parameters that take whole numbers: semitones, choices, wires.
constexpr bool isStepped(uint32_t id) {
    return id == kRootKey || id == kBendRange || id == kExciter || id == kSnareStrands || id == kShellMaterial || id == kBottomHead ||
           id == kSnareSide || id == kHeadType || id == kPlateMaterial || id == kPlateMount;
}
// Choices, shown by name.
constexpr bool isChoice(uint32_t id) {
    return id == kExciter || id == kShellMaterial || id == kBottomHead || id == kSnareSide || id == kHeadType || id == kPlateMaterial ||
           id == kPlateMount;
}

class DrumEngine {
public:
    DrumEngine() {
        for (const auto& s : kParams) values_[s.id] = s.def;
    }

    // Main thread. Builds both membranes, reserved for the largest grid the
    // Grid Budget range allows, so the audio thread never allocates.
    void activate(double sampleRate) {
        sampleRate_ = sampleRate;
        stopGlide(keyPitch());
        const MembraneParams p = headParams();
        const std::size_t maxSide = cellsCap(effectivePointCap(kParams[kGridBudget].max, 1.0)) + 3;
        // A swelling plate costs at least this much a point, so its grid is smaller.
        const std::size_t stressSide = cellsCap(effectivePointCap(kParams[kGridBudget].max, 5.5 + kStressCost)) + 3;
        for (auto& head : heads_) {
            head = std::make_unique<CircularMembrane<float>>(p);
            head->reserve(maxSide, stressSide);
        }
        for (auto& head : bottoms_) {
            head = std::make_unique<CircularMembrane<float>>(p);
            head->reserve(maxSide);
        }
        live_ = 0;
        heads_[live_]->configure(p, std::min(wantedCells(), CircularMembrane<float>::cellsFor(p)));
        scene_ = std::make_unique<Drum<float>>(*heads_[live_]);
        scene_->reserve(maxSide);
        scene_->setSnaresBelow(values_[kSnareSide] > 0.5);
        applyPickup();
        applyCavity();
        applyMarble();
        applyActuator(true);
        applyBow(true);
        applySnares();
        applyShell();
        asleep_ = true;
        updateGrid(true); // the bottom head, and the budget with the snares and the shell counted
        bowEase_ = 1.0 - std::exp(-1.0 / (kBowEaseTime * sampleRate_));
        bowForce_ = bowSpeed_ = glideSpeed_ = 0.0;
        setBowGlide();
        limitGain_ = 1.0f;
        limitRelease_ = static_cast<float>(1.0 - std::exp(-1.0 / (kLimitRelease * sampleRate_)));
        gridPending_ = false;
        asleep_ = true;
    }

    void deactivate() {
        scene_.reset();
        for (auto& head : heads_) head.reset();
        for (auto& head : bottoms_) head.reset();
        gridPending_ = false;
    }
    bool active() const { return heads_[0] != nullptr; }

    double param(uint32_t id) const { return id < kParamCount ? values_[id] : 0.0; }

    // Audio thread. Mallet settings wait for the next hit; the rest apply now.
    void setParam(uint32_t id, double value) {
        if (id >= kParamCount) return;
        value = std::clamp(value, kParams[id].min, kParams[id].max);
        if (isStepped(id)) value = std::round(value); // whole semitones, choices, wires
        if (values_[id] == value) return;
        values_[id] = value;
        if (kParams[id].applies == Applies::NextHit || !active()) return;
        switch (id) {
        case kDecay:
            if (!plate()) live().setT60(decaySeconds(value));
            break;
        case kPlateDecay:
            if (plate()) live().setT60(value);
            break;
        case kHeadType: // a new grid: the vibration carries over; a plate has no air or shell
            updateGrid(false);
            applyCavity();
            applyShell();
            break;
        case kPlateMaterial:
        case kPlateThickness:
        case kPlateMount:
        case kPlateSwell: updateGrid(false); break;
        case kPickup:
        case kPickupAngle:
        case kPickupSpread:
            applyPickup();
            applyShellMics();
            break;
        case kSize:
        case kTension:
        case kHfDamping:
        case kStiffness:
        case kStretch:
        case kBendRange:
        case kGridBudget: updateGrid(false); break;
        case kShellDepth: // the cavity is in the CPU budget, and the bottom head needs it: the grid may change too
            applyCavity();
            applyShell();
            updateGrid(false);
            break;
        case kPortSize: applyCavity(); break;
        case kMarbleMass:
        case kMarblePos:
        case kMarbleAngle: applyMarble(); break;
        case kActDrive: // on or off; otherwise read as each block renders
            if ((value > 0.0) != scene_->actuator().on()) applyActuator(true);
            break;
        case kActPos:
        case kActAngle: applyActuator(true); break;
        case kActPreload:
        case kActResonance: applyActuator(false); break;
        case kTilt:
        case kTiltDirection: // the marble stays where it is and starts rolling
            if (scene_->marble().on()) scene_->setTilt(values_[kTilt] * kDegree, values_[kTiltDirection] * kDegree);
            break;
        case kExciter:
        case kBowPos:
        case kBowAngle: applyBow(true); break;
        case kBowSmoothing: setBowGlide(); break;
        case kBowRod: applyBow(false); break;
        case kSnarePress:
        case kSnareStrands:
        case kSnareWidth:
        case kSnareTension:
        case kSnareDecay:
        case kSnarePos:
        case kSnareAngle:
            applySnares();
            updateGrid(false); // the wires' touch points are in the CPU budget
            break;
        case kShellMic: // on or off (and in the CPU budget); otherwise read as each block renders
            if ((value > 0.0) != scene_->shell().on()) {
                applyShell();
                updateGrid(false);
            }
            break;
        case kBottomHead:
        case kBottomTune: updateGrid(false); break;
        case kBottomDecay:
            if (CircularMembrane<float>* b = scene_->bottom()) b->setT60(value);
            break;
        case kSnareSide:
            scene_->setSnaresBelow(value > 0.5);
            updateGrid(false); // the wires' touch points may change
            break;
        case kShellMaterial:
        case kShellThickness: applyShell(); break;
        case kKeyTrack:
        case kSizeTrack:
        case kRootKey: // retune at once, no glide: a setting, not a note
            if (key_ >= 0) stopGlide(keyPitch());
            updateGrid(false);
            break;
        default: break; // Output Gain, Bow Force and Bow Speed are read as each block renders
        }
    }

    static constexpr int kNoKey = -1;

    // Audio thread. velocity in 0..1. key is a MIDI note number; kNoKey
    // leaves the pitch as it is. channel and id (the host's note id) let
    // noteOff() and expressions find the note; -1 when unknown.
    void noteOn(double velocity, int key = kNoKey, int channel = -1, int id = -1) {
        if (!active()) return;
        hold({key, channel, id, std::clamp(velocity, 0.0, 1.0)});
        if (key >= 0) {
            key_ = key;
            tuning_ = 0.0; // a new note's own tuning starts from zero
            const double target = keyPitch();
            const double glideSamples = values_[kGlide] * 1e-3 * sampleRate_;
            if (asleep_ || glideSamples < 1.0 || target == notePitch_) {
                stopGlide(target);
            } else { // the ring slides to the new note; the grid holds the highest pitch on the way
                glideTarget_ = target;
                glideTop_ = std::max(notePitch_, target);
                glideStep_ = (target - notePitch_) / glideSamples;
                gliding_ = true;
            }
            updateGrid(true); // the new hit replaces the old mallet anyway
        } else if (gridPending_) {
            updateGrid(true);
        }
        if (strikes()) {
            hit_.mallet.stiffness = std::pow(10.0, values_[kHardness]);
            hit_.mallet.mass = values_[kMalletMass] * 1e-3;
            hit_.speed = values_[kHitSpeed] * std::max(velocity, 0.02);
            hit_.strike = values_[kStrike];
            hit_.fresh = true;
            scene_->hitMallet(hit_.strike, 0.0, hit_.speed, hit_.mallet);
        }
        quietSamples_ = 0;
        asleep_ = false;
    }

    // Audio thread. The key is let go: the bow lifts once no key is held, or
    // the newest note still held takes it over. -1 matches any key, channel or id.
    void noteOff(int key = kNoKey, int channel = -1, int id = -1) {
        int kept = 0;
        const bool newest = heldCount_ > 0 && matches(held_[heldCount_ - 1], key, channel, id);
        for (int i = 0; i < heldCount_; ++i)
            if (!matches(held_[i], key, channel, id)) held_[kept++] = held_[i];
        heldCount_ = kept;
        if (newest) pressure_ = brightness_ = -1.0; // the next note's own, once it sends them
    }

    // Audio thread. Pressure (MPE, CLAP note expression, aftertouch), 0..1,
    // for the note it names: it sets the bow's force from now on.
    void setPressure(double value, int key = kNoKey, int channel = -1, int id = -1) {
        if (heldCount_ > 0 && matches(held_[heldCount_ - 1], key, channel, id)) pressure_ = std::clamp(value, 0.0, 1.0);
    }

    // Audio thread. MPE Y (brightness, CC 74), 0..1, for the note it names:
    // the bow's speed, Bow Speed at 0.5.
    void setBrightness(double value, int key = kNoKey, int channel = -1, int id = -1) {
        if (heldCount_ > 0 && matches(held_[heldCount_ - 1], key, channel, id)) brightness_ = std::clamp(value, 0.0, 1.0);
    }

    int heldNotes() const { return heldCount_; }
    // Bow Hand for a hand holding the bow still: on, pressing, hardly drawing.
    static constexpr double kHandStill = 0.001;
    // The bow's force (N) and speed (m/s) now, eased towards what the notes ask.
    double bowForce() const { return bowForce_; }
    double bowSpeed() const { return bowSpeed_; }

    // Audio thread. MIDI pitch bend, -1..1 (Bend Range semitones at the ends).
    void setPitchBend(double amount) {
        amount = std::clamp(amount, -1.0, 1.0);
        if (amount == bend_) return;
        bend_ = amount;
        if (active()) updateGrid(false);
    }

    // Audio thread. Per-note tuning (CLAP note expression, MPE), semitones.
    // One head, so it applies to whatever is ringing.
    void setTuning(double semitones) {
        semitones = std::clamp(semitones, -120.0, 120.0);
        if (semitones == tuning_) return;
        tuning_ = semitones;
        if (active()) updateGrid(false);
    }

    // Audio thread. Silence the head at once (a choke group, or a stop), and
    // forget the held notes.
    void choke() {
        heldCount_ = 0;
        pressure_ = brightness_ = -1.0;
        bowForce_ = 0.0;
        if (active()) {
            scene_->reset();
            if (gliding_) {
                stopGlide(glideTarget_);
                updateGrid(true);
            }
        }
        asleep_ = true;
    }

    // Semitones from Tension the head is tuned to now: note (gliding or
    // not), bend and tuning.
    double pitch() const { return notePitch_ + bend_ * values_[kBendRange] + tuning_; }
    bool gliding() const { return gliding_; }

    // Audio thread. Left and right from two pickups on the head. The
    // sidechain (either may be null) drives the actuator, if there is one;
    // sound on it wakes the drum.
    void render(float* left, float* right, uint32_t frames, const float* sideLeft = nullptr,
                const float* sideRight = nullptr) {
        if (active() && gridPending_ && !scene_->malletActive()) updateGrid(false);
        const bool driven = active() && scene_->actuator().on() && (sideLeft || sideRight);
        const bool bowed = active() && scene_->bowing().on();
        const double bowTarget = bowed ? bowForceWanted() : 0.0, speedTarget = bowSpeedWanted();
        if (bowTarget > 0.0 && asleep_) { // a held note, and the bow was put on since
            asleep_ = false;
            quietSamples_ = 0;
        }
        float sidePeak = 0.0f;
        if (driven) {
            for (uint32_t n = 0; n < frames; ++n) sidePeak = std::max(sidePeak, std::fabs(side(sideLeft, sideRight, n)));
            if (asleep_ && sidePeak > kQuiet) {
                asleep_ = false;
                quietSamples_ = 0;
            }
        }
        if (!active() || asleep_) {
            std::fill(left, left + frames, 0.0f);
            std::fill(right, right + frames, 0.0f);
            return;
        }
        const float gain = static_cast<float>(kOutputScale * std::pow(10.0, values_[kGain] / 20.0) * plateGain());
        float peak = 0.0f;
        bool broken = false;
        hit_.fresh = false;
        for (uint32_t done = 0; done < frames;) {
            // While gliding, retune every kGlideChunk samples.
            const uint32_t end = gliding_ ? std::min(frames, done + kGlideChunk) : frames;
            CircularMembrane<float>& drum = live();
            // The port's volume velocity over the head's area: on the same
            // scale as the head's velocity.
            const auto& air = scene_->cavity();
            const double headArea = 3.141592653589793 * radius() * radius();
            const float portGain = static_cast<float>(values_[kPortMic] * 1e-2 * air.portArea() / headArea);
            const bool port = portGain > 0.0f && air.on();
            const auto& shell = scene_->shell();
            const float shellGain = static_cast<float>(values_[kShellMic] * 1e-2 * kShellScale);
            const bool body = shell.on();
            const CircularMembrane<float>* bottom = scene_->bottom();
            const float bottomGain = static_cast<float>(values_[kBottomMic] * 1e-2);
            const bool below = bottom && bottomGain > 0.0f;
            const double force = values_[kActDrive];
            for (uint32_t n = done; n < end; ++n) {
                if (driven) scene_->drive(force * side(sideLeft, sideRight, n));
                if (bowed) easeBow(bowTarget, glideBow(speedTarget));
                const float head = scene_->step();
                const float mic = port ? portGain * static_cast<float>(air.portVelocity()) : 0.0f; // the same frame
                float l = head + mic, r = drum.velocityAt(right_) + mic;
                if (below) { // heard from the same side as the top head: its u points the other way
                    l -= bottomGain * scene_->bottomOut();
                    r -= bottomGain * bottom->velocityAt(bottomRight_);
                }
                if (body) {
                    l += shellGain * static_cast<float>(shell.left());
                    r += shellGain * static_cast<float>(shell.right());
                }
                l *= gain;
                r *= gain;
                const float level = std::max(std::fabs(l), std::fabs(r));
                if (!std::isfinite(level)) { // a fault, not a sound: never let it out
                    l = r = 0.0f;
                    broken = true;
                }
                // Safety limiter, both channels together: the gain drops at
                // once to keep the peak at the ceiling, then recovers.
                limitGain_ += limitRelease_ * (1.0f - limitGain_);
                if (level * limitGain_ > kCeiling) limitGain_ = kCeiling / level;
                if (broken) limitGain_ = 1.0f;
                l *= limitGain_;
                r *= limitGain_;
                minLimitGain_ = std::min(minLimitGain_, limitGain_);
                left[n] = l;
                right[n] = r;
                peak = std::max(peak, std::max(std::fabs(l), std::fabs(r)));
            }
            if (gliding_) advanceGlide(end - done);
            done = end;
            if (broken) { // silence the rest and start the head again from rest
                std::fill(left + done, left + frames, 0.0f);
                std::fill(right + done, right + frames, 0.0f);
                choke();
                return;
            }
        }
        if (driven) scene_->drive(0.0);
        // Once the mallet has gone, the bow has lifted, the sidechain is silent
        // and the head is below -120 dBFS for a quarter of a second, stop
        // computing until the next note.
        if (!scene_->malletActive() && bowForce_ == 0.0 && peak < kQuiet && sidePeak <= kQuiet) {
            quietSamples_ += frames;
            if (quietSamples_ > 0.25 * sampleRate_) {
                scene_->reset();
                asleep_ = true;
                if (gliding_) { // nothing left to hear: be at the note
                    stopGlide(glideTarget_);
                    updateGrid(true);
                }
            }
        } else {
            quietSamples_ = 0;
        }
    }

    bool asleep() const { return asleep_; }

    // Audio thread. The head as it is now, for the editor window: its shape,
    // size, tension and grid, and where the marble has rolled. Allocates
    // nothing. Meters and the limiter are the caller's.
    void picture(HeadPicture& p) const {
        p.awake = active() && !asleep_;
        if (!active()) {
            std::fill(std::begin(p.u), std::end(p.u), 0.0f);
            p.cells = 0;
            p.marbleOn = false;
            p.snareBuzz = 0;
            p.bottomOn = false;
            return;
        }
        const CircularMembrane<float>& head = *heads_[live_];
        if (p.awake) head.sampleDisplacement(HeadPicture::kSide, p.u);
        else std::fill(std::begin(p.u), std::end(p.u), 0.0f);
        if (p.awake && head.params().freeEdge && head.params().suspension > 0) withoutSwing(p.u); // on a stand it can't swing
        p.radius = static_cast<float>(head.params().radius);
        p.waveSpeed = static_cast<float>(head.params().waveSpeed);
        p.plate = head.params().freeEdge;
        p.stiffness = static_cast<float>(head.params().bendingStiffness);
        p.cells = head.cells();
        const auto& marble = scene_->marble();
        p.marbleOn = marble.on();
        p.marbleX = static_cast<float>(marble.x());
        p.marbleY = static_cast<float>(marble.y());
        const auto& wires = scene_->snares();
        p.snareBuzz = wires.on() && wires.touches() > 0 ? static_cast<float>(wires.apart()) / wires.touches() : 0.0f;
        const CircularMembrane<float>* bottom = scene_->bottom();
        p.bottomOn = bottom != nullptr;
        if (bottom && p.awake) bottom->sampleDisplacement(HeadPicture::kSide, p.bottomU);
        else std::fill(std::begin(p.bottomU), std::end(p.bottomU), 0.0f);
        p.bottomWaveSpeed = bottom ? static_cast<float>(bottom->params().waveSpeed) : 0.0f;
    }
    // A plate's picture without its swing on the cords (its rise and tilt,
    // fitted over the disc), which would hide the ringing.
    static void withoutSwing(float* u) {
        constexpr int n = HeadPicture::kSide;
        auto at = [](int i) { return (i + 0.5) * 2.0 / n - 1.0; };
        double s0 = 0, sx = 0, sy = 0, xx = 0, yy = 0;
        int count = 0;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double x = at(i), y = at(j);
                if (x * x + y * y >= 1.0) continue;
                const double v = u[j * n + i];
                s0 += v;
                sx += v * x;
                sy += v * y;
                xx += x * x;
                yy += y * y;
                ++count;
            }
        if (count == 0) return;
        const double a = s0 / count, b = sx / xx, c = sy / yy;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double x = at(i), y = at(j);
                if (x * x + y * y < 1.0) u[j * n + i] -= static_cast<float>(a + b * x + c * y);
            }
    }

    // The lowest gain the safety limiter has applied since the last call: 1
    // if it never acted. For tests.
    float takeMinLimitGain() {
        const float g = minLimitGain_;
        minLimitGain_ = 1.0f;
        return g;
    }

    // The head the current settings describe (gridScale 1: the grid is chosen
    // by wantedCells()).
    MembraneParams headParams() const {
        if (plate()) return plateParams(pitch());
        MembraneParams p;
        p.radius = radius();
        p.waveSpeed = waveSpeedAt(pitch());
        p.t60 = decaySeconds(values_[kDecay]);
        p.hfDamping = values_[kHfDamping] * 1e-3;
        p.bendingStiffness = values_[kStiffness];
        p.stretchModulus = stretchModulusFor(values_[kStretch]);
        p.stretchLimit = 1.0; // pitch can rise up to sqrt(2) times, a tritone
        p.sampleRate = sampleRate_;
        return p;
    }

    // The head the grid is built for: during a glide, the highest pitch it
    // will reach, so the glide itself only retunes. Otherwise headParams().
    MembraneParams gridParams() const {
        MembraneParams p = headParams();
        if (gliding_) {
            const double top = std::max(pitch(), pitch() - notePitch_ + glideTop_);
            if (plate()) p.bendingStiffness = plateParams(top).bendingStiffness;
            else p.waveSpeed = waveSpeedAt(top);
        }
        return p;
    }

    // Whether the head is a metal plate (Head Type).
    bool plate() const { return values_[kHeadType] > 0.5; }

    // The plate the settings describe, moved by `semitones` (its pitch goes
    // as its stiffness): the metal at Plate Thickness, hung on cords that
    // let it swing at 2 Hz or on a stand (Plate Mount), its loss Plate Decay
    // and HF Damping (gentler).
    MembraneParams plateParams(double semitones) const {
        const PlateMetal& m = kPlateMetals[std::clamp(static_cast<int>(std::lround(values_[kPlateMaterial])), 0, 3)];
        const double thickness = values_[kPlateThickness] * 1e-3;
        MembraneParams p;
        p.radius = radius();
        p.freeEdge = true;
        p.waveSpeed = 0.0;
        p.poisson = m.poisson;
        p.density = m.density * thickness;
        const double kappa = plateStiffnessOf(m.youngsModulus, thickness, m.poisson, m.density) * std::pow(2.0, semitones / 12.0);
        p.bendingStiffness = std::clamp(kappa, kPlateStiffnessMin, kPlateStiffnessMax);
        if (values_[kPlateMount] > 0.5) { // on a stand: clamped at the centre, no cords
            p.holdRadius = kStandClamp * p.radius;
        } else {
            p.suspension = 2.0;
            p.suspensionDamping = 0.3;
        }
        p.t60 = values_[kPlateDecay];
        p.hfDamping = values_[kHfDamping] * kPlateHfScale * p.bendingStiffness;
        p.stretchModulus = swellFor(values_[kPlateSwell]) * m.youngsModulus / m.density; // 0 = no stress
        p.stressCoarsening = 2;
        p.sampleRate = sampleRate_;
        return p;
    }
    // A plate's stiffness, m^2/s, within two octaves past the thinnest and
    // thickest plates: 0.5 mm of bronze (0.52) to 6 mm of aluminium (9.3).
    static constexpr double kPlateStiffnessMin = 0.13, kPlateStiffnessMax = 37.0;
    // A plate on a stand is clamped over this share of its radius (2 cm of a
    // 15 cm plate, a cymbal's felts). A fixed share keeps its modes in the
    // same ratios at every size: the lowest at lambda^2 about 3.6 on a fine
    // grid (3.0-3.4 on the plugin's), with another near 4.2, both below the
    // free plate's saddle (5.26).
    static constexpr double kStandClamp = 0.13;
    // HF Damping on a plate, per unit and per m^2/s of its stiffness. On a
    // plate a mode's frequency goes as stiffness x wavenumber^2, and this
    // loss as hfDamping x wavenumber^2, so scaled by the stiffness the loss
    // goes as the frequency alone, whatever the plate: at 1, about 0.4/s
    // per kHz (a 1 kHz mode would ring 17 s on this alone, 10 kHz 1.7 s).
    // The membrane's scale would take a 12 s plate down to about 5 s.
    static constexpr double kPlateHfScale = 6.4e-5;
    // A heavy plate hardly moves under the mallet: 6 mm of bronze would be
    // 27 dB below 0.5 mm. Its sound is scaled by its mass per area against
    // 1.5 mm of bronze, which leaves about 5 dB between them.
    double plateGain() const {
        if (!plate()) return 1.0;
        constexpr double reference = 8600.0 * 1.5e-3;
        const PlateMetal& m = kPlateMetals[std::clamp(static_cast<int>(std::lround(values_[kPlateMaterial])), 0, 3)];
        return m.density * values_[kPlateThickness] * 1e-3 / reference;
    }

    // The bottom head the settings describe: the top head's, tuned Bottom
    // Tune apart, with its own decay.
    MembraneParams bottomParams() const { return asBottom(headParams()); }
    // Whether there is a bottom head: switched on, and air to join it to the top.
    bool bottomOn() const { return values_[kBottomHead] > 0.5 && airOn(); }
    // Air under the head: a shell with depth, so not a plate, which hangs free.
    bool airOn() const { return values_[kShellDepth] > 0.0 && !plate(); }
    bool shellOn() const { return values_[kShellMic] > 0.0 && !plate(); }

    // Cells across the diameter, the same for both heads: as fine as the
    // stability limits allow, but within the Grid Budget (pointCap()).
    int wantedCells() const {
        const MembraneParams top = gridParams();
        int cells = CircularMembrane<float>::cellsFor(top);
        if (bottomOn()) cells = std::min(cells, CircularMembrane<float>::cellsFor(asBottom(top)));
        return std::max(1, std::min(cells, static_cast<int>(cellsCap(pointCap()))));
    }

    // Points each head may have. The Grid Budget pays first for the work
    // that doesn't scale with the grid (the snares' touch points, the shell),
    // then shares the rest between the heads by their cost per point. It
    // always leaves the heads at least a quarter of it.
    double pointCap() const {
        const bool air = airOn();
        double perPoint = costPerPoint(gridParams(), air);
        if (bottomOn()) perPoint += costPerPoint(asBottom(gridParams()), air);
        return effectivePointCap(values_[kGridBudget], perPoint, fixedWork());
    }

    // Work outside the grids, in plain grid points: kTouchCost for each of
    // the wires' touch points (counted as their nodes, which a fine grid
    // reaches), kShellCost for the shell.
    double fixedWork() const {
        double work = 0.0;
        if (scene_ && scene_->snares().on()) work += kTouchCost * scene_->snares().nodes(); // the most touch points any grid gives
        if (shellOn()) work += kShellCost;
        return work;
    }

    // The membrane that is sounding.
    const CircularMembrane<float>* membrane() const { return heads_[live_].get(); }
    // A grid change waits for the mallet to leave the head; true until then.
    bool gridPending() const { return gridPending_; }
    bool malletActive() const { return scene_ && scene_->malletActive(); }
    const Drum<float>* scene() const { return scene_.get(); }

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
    // Plate Swell (0-100%) to a multiple of the metal's own stretch, cubic
    // as Stretch is: the real metal at 21.5%, 100 times it at the top.
    static double swellFor(double percent) {
        const double x = percent / 100.0;
        return 100.0 * x * x * x;
    }

    // Measured on the M5 Ultra: a plain grid point costs 0.27 ns a sample, a
    // snare touch point about 6.3 ns (one Newton step of its own), the shell
    // about 250 ns whatever the grid.
    static constexpr double kTouchCost = 24.0, kShellCost = 940.0;
    // A plate's in-plane stress, per grid point: its grid passes and the
    // solve, measured at 15-21 plain points on plates of 20-80 cells.
    static constexpr double kStressCost = 18.0;

    // Cost of a grid point relative to a plain one. Stiffness and stretch each
    // add about one more (measured on the M5 Ultra: stiff 1.8, stretch 2.0,
    // both 2.6). The air cavity's even push on the whole head is one more
    // pass, about 0.3, except with stretch, whose pass it shares.
    static double costPerPoint(const MembraneParams& p, bool cavity) {
        // A free plate's fourth-order update, measured at 6.6-7.8 plain
        // points per point (5.2 without HF damping); the air adds nothing
        // there, the volume sum comes with the update.
        // Its in-plane stress (Plate Swell) adds kStressCost.
        if (p.freeEdge) return (p.hfDamping > 0 ? 7.0 : 5.5) + (p.stretchModulus > 0 ? kStressCost : 0.0);
        const bool stretch = p.stretchModulus > 0;
        return 1.0 + (p.bendingStiffness > 0 ? 1.0 : 0.0) + (stretch ? 1.0 : 0.0) + (cavity && !stretch ? 0.3 : 0.0);
    }

    // Grid points allowed for a Grid Budget of `thousands`. The budget is a
    // CPU budget: cost is points x sample rate x costPerPoint(). So the budget
    // is plain points at 48 kHz, scaled down for higher rates and divided by
    // the cost per point. The default, 20, is about a quarter of an M5 Ultra
    // performance core.
    // `fixed`: work outside the grid, in plain points (see fixedWork()).
    double effectivePointCap(double thousands, double costPerPoint, double fixed = 0.0) const {
        const double budget = thousands * 1000.0 * (48000.0 / std::max(sampleRate_, 48000.0));
        return std::max(budget - fixed, 0.25 * budget) / costPerPoint;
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
    // The bottom head comes and goes the same way, on the same grid.
    void updateGrid(bool force) {
        const MembraneParams p = headParams(), pb = asBottom(p);
        const int cells = wantedCells();
        const bool below = bottomOn();
        CircularMembrane<float>& old = live();
        CircularMembrane<float>* oldBottom = scene_->bottom();
        if (cells == old.cells() && below == (oldBottom != nullptr) && old.retune(p) && (!below || oldBottom->retune(pb))) {
            scene_->headRetuned(); // the marble's patch: the spacing changed
            applyCavity(); // the head's area and coefficients moved under the air
            gridPending_ = false;
            return;
        }
        // A hit that has not sounded yet is simply made again on the new grid,
        // as if the change came first (MPE tuning arrives just after its note).
        const bool rehit = scene_->malletActive() && hit_.fresh;
        if (!force && !rehit && scene_->malletActive()) {
            gridPending_ = true;
            return;
        }
        CircularMembrane<float>& next = *heads_[1 - live_];
        next.configure(p, cells);
        if (!asleep_) next.resampleFrom(old);
        CircularMembrane<float>* nextBottom = nullptr;
        if (below) {
            nextBottom = bottoms_[1 - live_].get();
            nextBottom->configure(pb, cells);
            if (!asleep_ && oldBottom) nextBottom->resampleFrom(*oldBottom);
        }
        live_ = 1 - live_;
        scene_->setHeads(live(), nextBottom); // the mallet, if any, was on the old grid
        applyCavity();
        if (rehit) scene_->hitMallet(hit_.strike, 0.0, hit_.speed, hit_.mallet);
        applyPickup();
        gridPending_ = false;
    }

    // The sidechain at frame n, summed to mono.
    static float side(const float* l, const float* r, uint32_t n) {
        if (l && r) return 0.5f * (l[n] + r[n]);
        return l ? l[n] : r[n];
    }

    // The actuator from its settings, or none when Drive is 0. `place`: put
    // it where Position and Angle say (its preload eases in again); otherwise
    // change its settings and leave it as it moves.
    void applyActuator(bool place) {
        if (values_[kActDrive] <= 0.0) {
            scene_->removeActuator();
            return;
        }
        ActuatorParams a;
        a.preload = values_[kActPreload] * 1e-3;
        a.resonance = values_[kActResonance];
        if (place || !scene_->actuator().on()) {
            const double r = values_[kActPos], angle = values_[kActAngle] * kDegree;
            scene_->setActuator(r * std::cos(angle), r * std::sin(angle), a);
        } else {
            scene_->setActuatorParams(a);
        }
    }

    // Strike with the mallet, bow, or both.
    bool strikes() const { return values_[kExciter] != 1.0; }
    bool bows() const { return values_[kExciter] >= 1.0; }

    // The bow and its rod from their settings, or none when Exciter is Mallet.
    // `place`: put it where Position and Angle say; otherwise just change the rod.
    void applyBow(bool place) {
        if (!bows()) {
            scene_->removeBow();
            bowForce_ = 0.0;
            return;
        }
        BowParams b;
        b.rodMass = values_[kBowRod] * 1e-3;
        const double r = values_[kBowPos], angle = values_[kBowAngle] * kDegree;
        bowToX_ = r * std::cos(angle);
        bowToY_ = r * std::sin(angle);
        if (!scene_->bowing().on() || (place && bowGlide_ >= 1.0)) { // new, or no smoothing: there at once
            scene_->setBow(bowToX_, bowToY_, b);
            bowX_ = bowToX_;
            bowY_ = bowToY_;
        } else {
            scene_->setBowParams(b); // with smoothing, render() slides it there
        }
    }
    // Bow Smoothing as a per-sample step: 1 = at once.
    void setBowGlide() {
        const double tau = values_[kBowSmoothing] * 1e-3;
        bowGlide_ = tau > 0.0 ? 1.0 - std::exp(-1.0 / (tau * sampleRate_)) : 1.0;
    }
    // One sample of the glide: the bow's place and the speed asked of it
    // move bowGlide_ of the way to where they are sent.
    double glideBow(double speedTarget) {
        if (bowGlide_ >= 1.0) return speedTarget;
        const double dx = bowToX_ - bowX_, dy = bowToY_ - bowY_;
        if (dx != 0.0 || dy != 0.0) {
            if (dx * dx + dy * dy < 1e-12) { // close enough: there
                bowX_ = bowToX_;
                bowY_ = bowToY_;
            } else {
                bowX_ += bowGlide_ * dx;
                bowY_ += bowGlide_ * dy;
            }
            scene_->moveBow(bowX_, bowY_);
        }
        glideSpeed_ += bowGlide_ * (speedTarget - glideSpeed_);
        return glideSpeed_;
    }

    // What the notes ask of the bow: force (N), 0 with no key held, and speed (m/s).
    // On a plate the bow presses kPlateBowScale times harder: a plate is
    // tens of times heavier than a head, and at Bow Force's default (10 N)
    // it would hardly speak.
    double bowForceWanted() const {
        const double force = values_[kBowForce] * (plate() ? kPlateBowScale : 1.0);
        const double hand = handOn() ? force : 0.0;
        if (heldCount_ == 0) return hand;
        return std::max(hand, force * (pressure_ >= 0.0 ? pressure_ : std::max(held_[heldCount_ - 1].velocity, 0.02)));
    }
    static constexpr double kPlateBowScale = 3.0;
    // A hand on the bow (Bow Hand): while on, the bow presses with Bow Force
    // (or a note's force, if more) and draws at Bow Hand's speed.
    bool handOn() const { return values_[kBowHand] > 0.0; }
    double bowSpeedWanted() const {
        if (handOn()) return values_[kBowHand];
        return values_[kBowSpeed] * (brightness_ >= 0.0 ? 2.0 * brightness_ : 1.0);
    }

    // One sample nearer what the notes ask: pressing on, lifting and MIDI's
    // steps all ease in over a few ms, so none clicks.
    void easeBow(double force, double speed) {
        bowForce_ += bowEase_ * (force - bowForce_);
        bowSpeed_ += bowEase_ * (speed - bowSpeed_);
        if (force == 0.0 && bowForce_ < 1e-3) bowForce_ = 0.0; // lifted: 1 mN is nothing
        scene_->bow(bowForce_, bowSpeed_);
    }

    struct HeldNote {
        int key, channel, id;
        double velocity;
    };
    static bool matches(const HeldNote& n, int key, int channel, int id) {
        if (id >= 0 && n.id >= 0) return id == n.id;
        return (key < 0 || key == n.key) && (channel < 0 || n.channel < 0 || channel == n.channel);
    }
    // The newest note goes on top; past kMaxHeld, the oldest is forgotten.
    void hold(const HeldNote& n) {
        if (heldCount_ == kMaxHeld) {
            std::copy(held_ + 1, held_ + kMaxHeld, held_);
            --heldCount_;
        }
        held_[heldCount_++] = n;
        pressure_ = brightness_ = -1.0; // until this note sends its own
    }

    // The snares from their settings, or none when Snare Press is 0. Wires
    // already on keep moving as they were.
    void applySnares() {
        if (values_[kSnarePress] <= 0.0) {
            scene_->removeSnares();
            return;
        }
        SnareParams s;
        s.press = values_[kSnarePress];
        s.strands = static_cast<int>(std::lround(values_[kSnareStrands]));
        s.width = values_[kSnareWidth] * 1e-2;
        s.tension = values_[kSnareTension];
        s.t60 = values_[kSnareDecay];
        s.offset = values_[kSnarePos];
        s.angle = values_[kSnareAngle] * kDegree;
        scene_->setSnares(s);
    }

    // The shell from its settings, or none when Shell Mic is 0 or the head
    // is a plate (hung free, it has no shell). A shell already on keeps ringing.
    void applyShell() {
        if (!shellOn()) {
            scene_->removeShell();
            return;
        }
        const auto material = static_cast<ShellMaterial>(std::clamp(static_cast<int>(std::lround(values_[kShellMaterial])), 0, 4));
        const double height = std::max(values_[kShellDepth] * 1e-2, kHoopHeight);
        scene_->setShell(shellOf(material, values_[kShellThickness] * 1e-3, height));
        applyShellMics();
    }

    // The shell's mics at the pickups' angles, outside the wall.
    void applyShellMics() {
        const double half = 0.5 * values_[kPickupSpread];
        scene_->setShellMics((values_[kPickupAngle] - half) * kDegree, (values_[kPickupAngle] + half) * kDegree);
    }

    // Put the marble where Marble Position and Angle say, or take it away.
    void applyMarble() {
        if (values_[kMarbleMass] <= 0.0) {
            scene_->removeMarble();
            return;
        }
        MarbleParams m;
        m.mass = values_[kMarbleMass] * 1e-3;
        m.tilt = values_[kTilt] * kDegree;
        m.tiltDirection = values_[kTiltDirection] * kDegree;
        const double r = values_[kMarblePos], a = values_[kMarbleAngle] * kDegree;
        scene_->setMarble(r * std::cos(a), r * std::sin(a), m);
    }

    // The air under the head, from Size, Shell Depth and Port Size. Keeps the
    // air's motion. Allocates nothing.
    void applyCavity() {
        CavityParams c;
        c.volume = airOn() ? 3.141592653589793 * radius() * radius() * values_[kShellDepth] * 1e-2 : 0.0;
        c.portRadius = values_[kPortSize] * 1e-2;
        c.portLength = 0.01; // a shell wall about 1 cm thick
        scene_->setCavity(c);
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
        if (CircularMembrane<float>* b = scene_->bottom()) { // the same places on the bottom head
            b->setPickup(r * std::cos(aL), r * std::sin(aL));
            bottomRight_ = b->pickupAt(r * std::cos(aR), r * std::sin(aR));
        }
    }

    MembraneParams asBottom(MembraneParams p) const {
        p.waveSpeed *= std::pow(2.0, values_[kBottomTune] / 12.0);
        p.t60 = values_[kBottomDecay];
        return p;
    }

    static constexpr uint32_t kGlideChunk = 32;
    // Shell Mic at 100%: a 14 cm maple shell under the default head comes
    // out about 10 dB under the head, the 5 cm hoop about 4 dB over it.
    // Lighter shells move more and are louder; metal ones are quieter.
    static constexpr double kShellScale = 32.0;
    static constexpr double kHoopHeight = 0.05; // m, the shell with no Shell Depth: a hoop
    static constexpr int kMaxHeld = 16;
    static constexpr double kBowEaseTime = 0.005; // s, time constant: settled in about 20 ms
    static constexpr float kQuiet = 1e-6f; // -120 dBFS
    // The safety limiter: a ceiling just under 0 dBFS, which a default hit
    // (-7 dBFS) never reaches, and a 50 ms recovery.
    static constexpr float kCeiling = 0.97f;     // -0.26 dBFS
    static constexpr double kLimitRelease = 0.05; // s, time constant
    static constexpr double kDegree = 3.141592653589793 / 180.0;

    // Tension's wave speed moved by `semitones`, kept within reach of the grid:
    // two octaves past either end of the Tension range.
    double waveSpeedAt(double semitones) const {
        const double c = values_[kTension] * std::pow(2.0, semitones / 12.0);
        return std::clamp(c, kParams[kTension].min / 4.0, kParams[kTension].max * 4.0);
    }

    // Semitones from Tension for the last note.
    double keyPitch() const {
        return key_ < 0 ? 0.0 : values_[kKeyTrack] * 1e-2 * (key_ - values_[kRootKey]);
    }

    // The head's radius (m): Size, made smaller for higher notes by Size
    // Tracking, within half the smallest and twice the largest Size.
    double radius() const {
        const double semitones = key_ < 0 ? 0.0 : values_[kSizeTrack] * 1e-2 * (key_ - values_[kRootKey]);
        const double cm = values_[kSize] * std::pow(2.0, -semitones / 12.0);
        return std::clamp(cm, kParams[kSize].min / 2.0, kParams[kSize].max * 2.0) * 1e-2;
    }

    void stopGlide(double at) {
        notePitch_ = at;
        gliding_ = false;
    }

    // `samples` further along the glide; retune, and once there, settle on
    // the grid the settings always get.
    void advanceGlide(uint32_t samples) {
        notePitch_ += glideStep_ * samples;
        if ((glideStep_ > 0) == (notePitch_ >= glideTarget_)) stopGlide(glideTarget_);
        updateGrid(false);
    }

    double values_[kParamCount] = {};
    int key_ = kNoKey;                 // the last note, if any
    double notePitch_ = 0;             // semitones from Tension, from the notes (gliding)
    double glideTarget_ = 0, glideTop_ = 0, glideStep_ = 0; // semitones, semitones per sample
    bool gliding_ = false;
    double bend_ = 0;                  // MIDI pitch bend, -1..1
    double tuning_ = 0;                // per-note tuning, semitones
    double sampleRate_ = 48000.0;
    std::unique_ptr<CircularMembrane<float>> heads_[2]; // the live one and a spare for grid changes
    std::unique_ptr<CircularMembrane<float>> bottoms_[2]; // the bottom heads, live with heads_[live_]
    std::unique_ptr<Drum<float>> scene_;                 // the live head and the mallet
    int live_ = 0;
    CircularMembrane<float>::Pickup right_; // on the live head; the left one is the head's own
    CircularMembrane<float>::Pickup bottomRight_; // the same on the bottom head
    struct Hit { // the last hit, to make it again if the grid changes before it sounds
        MalletParams mallet;
        double speed = 0, strike = 0;
        bool fresh = false; // no samples rendered since
    } hit_;
    bool gridPending_ = false;
    bool asleep_ = true;
    double quietSamples_ = 0;
    HeldNote held_[kMaxHeld] = {};
    int heldCount_ = 0;
    double pressure_ = -1.0, brightness_ = -1.0; // the newest note's, 0..1; -1 until it sends one
    double bowForce_ = 0.0, bowSpeed_ = 0.0;     // N, m/s, eased
    double bowEase_ = 1.0;                       // per sample
    double bowGlide_ = 1.0;                      // Bow Smoothing, per sample (1 = none)
    double bowX_ = 0, bowY_ = 0, bowToX_ = 0, bowToY_ = 0; // the bow's place and where it is sent, in radii
    double glideSpeed_ = 0.0;                    // the speed asked of the bow, smoothed
    float limitGain_ = 1.0f, limitRelease_ = 1.0f, minLimitGain_ = 1.0f;
};

} // namespace membrane
