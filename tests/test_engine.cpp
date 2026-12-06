// Tests for DrumEngine, the plugin's drum without the CLAP layer.

#include "DrumEngine.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

static std::atomic<long> g_allocations{0};
void* operator new(std::size_t n) {
    ++g_allocations;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

int failures = 0;

void check(bool ok, const char* name, double value) {
    std::printf("%s  %-52s %.6g\n", ok ? "PASS" : "FAIL", name, value);
    if (!ok) ++failures;
}

using membrane::DrumEngine;

double peakOfHit(DrumEngine& e, double velocity, double seconds = 0.5) {
    std::vector<float> l(512), r(512);
    e.noteOn(velocity);
    double peak = 0.0;
    for (int b = 0; b < seconds * 48000 / 512; ++b) {
        e.render(l.data(), r.data(), 512);
        for (std::size_t i = 0; i < l.size(); ++i)
            peak = std::max(peak, double(std::max(std::fabs(l[i]), std::fabs(r[i]))));
    }
    return peak;
}

// Default settings, full velocity: the level kOutputScale was set for.
void defaultHitLevel() {
    DrumEngine e;
    e.activate(48000.0);
    const double peak = peakOfHit(e, 1.0);
    const double db = 20.0 * std::log10(peak);
    check(db > -9.0 && db < -3.0, "default full-velocity hit peaks near -7 dBFS, both channels (dB)", db);
}

// Everything the audio thread does, after activate(), stays off the heap:
// every parameter swept to both ends, hits that rebuild the head, chokes, sleep.
void audioThreadDoesNotAllocate() {
    DrumEngine e;
    e.activate(48000.0);
    std::vector<float> l(256), r(256), side(256);
    for (int n = 0; n < 256; ++n) side[n] = 0.5f * std::sin(0.05f * n); // the sidechain, for the actuator
    const long before = g_allocations.load();
    for (int round = 0; round < 4; ++round) {
        for (uint32_t id = 0; id < membrane::kParamCount; ++id) {
            const auto& s = membrane::kParams[id];
            e.setParam(id, round % 2 ? s.max : s.min);
            if (id == membrane::kGridBudget) e.setParam(id, s.max); // the largest grid, the reserve's limit
        }
        e.setParam(membrane::kDecay, 0.1); // short, so the sleep path runs too
        e.noteOn(0.9);
        for (int b = 0; b < 40; ++b) e.render(l.data(), r.data(), 256, side.data(), b % 2 ? nullptr : side.data());
        e.noteOn(0.3);
        e.choke();
        e.render(l.data(), r.data(), 256);
        // Notes with pitch: a glide (Glide is at an end: 0 or 2 s), bends, tuning.
        e.setParam(membrane::kKeyTrack, 100.0);
        e.noteOn(0.9, 40);
        for (int b = 0; b < 10; ++b) e.render(l.data(), r.data(), 256);
        e.noteOn(0.9, 80);
        for (int b = 0; b < 10; ++b) {
            e.setPitchBend(b % 2 ? 1.0 : -0.5);
            e.setTuning(b - 5.0);
            e.render(l.data(), r.data(), 256);
        }
        e.choke();
        // The bow: held notes, pressure, brightness, legato, release.
        e.setParam(membrane::kExciter, 1.0 + round % 2);
        e.setParam(membrane::kSizeTrack, 100.0);
        e.noteOn(0.8, 60, 1, 7);
        e.setPressure(0.5, -1, 1);
        e.setBrightness(0.9, -1, -1, 7);
        for (int b = 0; b < 10; ++b) e.render(l.data(), r.data(), 256);
        e.noteOn(0.4, 67, 2);
        e.render(l.data(), r.data(), 256);
        e.noteOff(67, 2);
        e.noteOff(60, 1, 7);
        for (int b = 0; b < 10; ++b) e.render(l.data(), r.data(), 256);
        e.setParam(membrane::kBowHand, 0.5); // the window's hand on the bow
        for (int b = 0; b < 4; ++b) e.render(l.data(), r.data(), 256);
        e.setParam(membrane::kBowHand, 0.0);
        e.choke();
    }
    const long made = g_allocations.load() - before;
    check(made == 0, "audio thread allocates nothing after activate() (count)", double(made));
}

// The grid never exceeds the Grid Budget's point cap, whatever size and
// tension ask for, at any rate, with or without stiffness; and the cap scales
// so the work per second (points x rate x stiffness cost) stays the same.
void gridRespectsPointBudget() {
    double worst = 0.0, worstWork = 0.0;
    for (double rate : {48000.0, 96000.0, 192000.0}) {
        for (double kappa : {0.0, 0.3})
        for (double stretch : {0.0, 100.0})
        for (double depth : {0.0, 30.0}) {
            DrumEngine e;
            e.activate(rate);
            e.setParam(membrane::kSize, 30.0);
            e.setParam(membrane::kTension, 50.0);
            e.setParam(membrane::kStiffness, kappa);
            e.setParam(membrane::kStretch, stretch);
            e.setParam(membrane::kShellDepth, depth);
            const double cost = 1.0 + (kappa > 0 ? 1.0 : 0.0) + (stretch > 0 ? 1.0 : 0.0) + (depth > 0 && stretch == 0 ? 0.3 : 0.0);
            for (double budget : {2.0, 10.0, 20.0, 60.0}) {
                e.setParam(membrane::kGridBudget, budget);
                e.noteOn(0.5);
                const double points = double(e.membrane()->interiorPoints());
                worst = std::max(worst, points / e.effectivePointCap(budget, cost));
                // work relative to `budget` thousand plain points at 48 kHz
                const double work = points * rate / 48000.0 * cost / (budget * 1000.0);
                worstWork = std::max(worstWork, work);
            }
        }
    }
    check(worst <= 1.0, "interior points / point cap (worst)", worst);
    check(worstWork <= 1.0, "work per second / budget (worst)", worstWork);
}

std::vector<float> renderSeconds(DrumEngine& e, double seconds, double rate = 48000.0) {
    std::vector<float> out(static_cast<std::size_t>(seconds * rate)), r(out.size());
    for (std::size_t at = 0; at < out.size(); at += 256) {
        const auto n = static_cast<uint32_t>(std::min<std::size_t>(256, out.size() - at));
        e.render(out.data() + at, r.data() + at, n);
    }
    return out;
}

// Strongest frequency between lo and hi Hz (1 Hz steps, Hann window).
double peakFrequency(const std::vector<float>& x, double lo = 60.0, double hi = 1500.0, double rate = 48000.0) {
    const std::size_t n = x.size();
    std::vector<double> w(n);
    for (std::size_t i = 0; i < n; ++i) w[i] = x[i] * (0.5 - 0.5 * std::cos(2.0 * M_PI * double(i) / double(n - 1)));
    double best = 0.0, bestF = lo;
    for (double f = lo; f <= hi; f += 1.0) {
        // Goertzel
        const double c = 2.0 * std::cos(2.0 * M_PI * f / rate);
        double s1 = 0.0, s2 = 0.0;
        for (double v : w) { const double s0 = v + c * s1 - s2; s2 = s1; s1 = s0; }
        const double power = s1 * s1 + s2 * s2 - c * s1 * s2;
        if (power > best) { best = power; bestF = f; }
    }
    // refine with a parabola through the neighbours
    auto pw = [&](double f) {
        const double c = 2.0 * std::cos(2.0 * M_PI * f / rate);
        double s1 = 0.0, s2 = 0.0;
        for (double v : w) { const double s0 = v + c * s1 - s2; s2 = s1; s1 = s0; }
        return std::log(s1 * s1 + s2 * s2 - c * s1 * s2);
    };
    const double a = pw(bestF - 1.0), b = pw(bestF), cc = pw(bestF + 1.0);
    const double d = a - 2.0 * b + cc;
    return d < 0 ? bestF + 0.5 * (a - cc) / d : bestF;
}

double rms(const std::vector<float>& x, std::size_t from, std::size_t count) {
    double s = 0.0;
    for (std::size_t i = from; i < from + count; ++i) s += double(x[i]) * x[i];
    return std::sqrt(s / double(count));
}

// Hit, let it ring, change one setting, and compare the ring's pitch before
// and after. The ring must carry on (not restart from rest).
struct Bend { double ratio, continuity; bool swapped; };
Bend bendWhileRinging(DrumEngine& e, uint32_t id, double value) {
    e.noteOn(1.0);
    renderSeconds(e, 0.05);
    const auto before = renderSeconds(e, 0.25);
    const auto* head = e.membrane();
    e.setParam(id, value);
    const bool swapped = e.membrane() != head;
    const auto after = renderSeconds(e, 0.25);
    const std::size_t ms10 = 480;
    return {peakFrequency(after) / peakFrequency(before),
            rms(after, 0, ms10) / rms(before, before.size() - ms10, ms10), swapped};
}

// Size and Tension change the pitch of a head that is already ringing, by
// the ideal-membrane ratio, without restarting it.
void headSettingsBendTheRing() {
    {   // A new grid: 15 to 20 cm needs more cells. f ~ 1 / radius.
        DrumEngine e;
        e.activate(48000.0);
        const Bend b = bendWhileRinging(e, membrane::kSize, 20.0);
        check(b.swapped, "Size 15 -> 20 cm builds a new grid", b.swapped ? 1.0 : 0.0);
        check(std::fabs(b.ratio / 0.75 - 1.0) < 0.03, "Size 15 -> 20 cm: ring pitch ratio (0.75)", b.ratio);
        check(b.continuity > 0.5 && b.continuity < 2.0, "Size 15 -> 20 cm: ring carries on (rms after / before)", b.continuity);
    }
    {   // f ~ wave speed. Fewer cells allowed: a new, coarser grid.
        DrumEngine e;
        e.activate(48000.0);
        const Bend b = bendWhileRinging(e, membrane::kTension, 150.0);
        check(b.swapped, "Tension 100 -> 150 m/s builds a new grid", b.swapped ? 1.0 : 0.0);
        check(std::fabs(b.ratio / 1.5 - 1.0) < 0.03, "Tension 100 -> 150 m/s: ring pitch ratio (1.5)", b.ratio);
        check(b.continuity > 0.5 && b.continuity < 2.0, "Tension 100 -> 150: ring carries on (rms after / before)", b.continuity);
    }
    {   // At the Grid Budget cap both sizes get the same cells: retuned in place.
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kGridBudget, 2.0);
        const Bend b = bendWhileRinging(e, membrane::kSize, 20.0);
        check(!b.swapped, "Size at the grid cap retunes in place (no new grid)", b.swapped ? 1.0 : 0.0);
        check(std::fabs(b.ratio / 0.75 - 1.0) < 0.03, "Size retuned in place: ring pitch ratio (0.75)", b.ratio);
        check(b.continuity > 0.5 && b.continuity < 2.0, "Size retuned in place: ring carries on", b.continuity);
    }
}

// Decay applies at once. Mallet settings wait for the next hit and leave the
// ringing head alone.
void malletSettingsLeaveTheRingAlone() {
    DrumEngine e;
    e.activate(48000.0);
    e.noteOn(1.0);
    renderSeconds(e, 0.1);
    const double energy = e.membrane()->energy();
    const auto* head = e.membrane();
    e.setParam(membrane::kHardness, 10.0);
    e.setParam(membrane::kMalletMass, 40.0);
    e.setParam(membrane::kStrike, 0.8);
    e.setParam(membrane::kHitSpeed, 9.0);
    check(e.membrane() == head && e.membrane()->energy() == energy, "mallet settings leave the ringing head alone",
          e.membrane()->energy() / energy);
    e.setParam(membrane::kDecay, 0.2);
    check(e.membrane()->params().t60 == 0.1, "Decay applies at once (stored 0.2: t60 0.1 s)", e.membrane()->params().t60);
}

// A grid change while the mallet is on the head waits for it to leave; a new
// hit applies it at once, so a setting and a note at the same sample always
// give that note the new grid.
void gridChangeAndTheMallet() {
    DrumEngine e;
    e.activate(48000.0);
    std::vector<float> l(64), r(64);
    e.noteOn(1.0);
    e.render(l.data(), r.data(), 64); // the mallet is on the head
    e.setParam(membrane::kSize, 25.0);
    check(e.gridPending(), "grid change waits while the mallet is on the head", e.gridPending() ? 1.0 : 0.0);
    int blocks = 0;
    while (e.gridPending() && blocks < 100) { e.render(l.data(), r.data(), 64); ++blocks; }
    const double ms = blocks * 64 / 48.0;
    check(!e.gridPending() && ms < 20.0, "and applies once the mallet leaves (ms)", ms);

    e.setParam(membrane::kSize, 10.0);
    e.noteOn(1.0);
    e.render(l.data(), r.data(), 64);
    e.setParam(membrane::kSize, 20.0); // mallet on: pending
    e.noteOn(1.0);                     // same sample: the new hit gets the new grid
    const int want = e.wantedCells();
    check(!e.gridPending() && e.membrane()->cells() == want, "a hit applies a pending grid change (cells)",
          double(e.membrane()->cells()));

    // A change at the same sample as a hit, before it sounds: the hit is made
    // again on the new grid, exactly as if the change came first.
    DrumEngine a, b;
    a.activate(48000.0);
    b.activate(48000.0);
    a.noteOn(1.0);
    a.setParam(membrane::kSize, 25.0);
    b.setParam(membrane::kSize, 25.0);
    b.noteOn(1.0);
    const bool same = !a.gridPending() && a.malletActive() && renderSeconds(a, 0.2) == renderSeconds(b, 0.2);
    check(same, "a change at the hit's own sample: the hit is made on the new grid", same ? 1 : 0);
}

// Sweep Size and Tension across their whole range every 32 samples while the
// drum is hit four times a second: output stays finite and bounded, nothing
// allocates, and ending at the defaults gives exactly the default grid.
void sweepWhileRinging() {
    DrumEngine e;
    e.activate(48000.0);
    std::vector<float> l(32), r(32);
    double peak = 0.0;
    bool finite = true;
    const long before = g_allocations.load();
    const int blocks = 3 * 48000 / 32;
    for (int b = 0; b < blocks; ++b) {
        const double t = b * 32 / 48000.0;
        if (b % (48000 / 4 / 32) == 0) e.noteOn(0.8);
        e.setParam(membrane::kSize, 17.5 + 12.5 * std::sin(2.0 * M_PI * 0.7 * t));
        e.setParam(membrane::kTension, 175.0 + 125.0 * std::sin(2.0 * M_PI * 0.45 * t + 1.0));
        e.render(l.data(), r.data(), 32);
        for (float y : l) { finite = finite && std::isfinite(y); peak = std::max(peak, double(std::fabs(y))); }
    }
    const long made = g_allocations.load() - before;
    check(finite, "sweeping Size and Tension while ringing: finite output", finite ? 1.0 : 0.0);
    check(peak < 2.0, "sweeping Size and Tension: peak stays bounded", peak);
    check(made == 0, "sweeping Size and Tension: no allocations (count)", double(made));

    e.setParam(membrane::kSize, membrane::kParams[membrane::kSize].def);
    e.setParam(membrane::kTension, membrane::kParams[membrane::kTension].def);
    renderSeconds(e, 0.05);
    DrumEngine fresh;
    fresh.activate(48000.0);
    const bool same = e.membrane()->cells() == fresh.membrane()->cells() &&
                      e.membrane()->gridSpacing() == fresh.membrane()->gridSpacing() &&
                      e.membrane()->courant() == fresh.membrane()->courant();
    check(same, "back at the defaults: exactly the default grid", same ? 1.0 : 0.0);
}

std::pair<std::vector<float>, std::vector<float>> renderStereo(DrumEngine& e, double seconds) {
    std::vector<float> l(static_cast<std::size_t>(seconds * 48000.0)), r(l.size());
    for (std::size_t at = 0; at < l.size(); at += 256) {
        const auto n = static_cast<uint32_t>(std::min<std::size_t>(256, l.size() - at));
        e.render(l.data() + at, r.data() + at, n);
    }
    return {l, r};
}

double maxDiff(const std::vector<float>& a, const std::vector<float>& b) {
    double d = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) d = std::max(d, double(std::fabs(a[i] - b[i])));
    return d;
}

double peakOf(const std::vector<float>& x) {
    double p = 0.0;
    for (float v : x) p = std::max(p, double(std::fabs(v)));
    return p;
}

// Two pickups: Spread 0 is exact mono; the default spread gives two different
// signals at similar levels; pickups mirrored about the strike line hear the
// same thing (the hit is symmetric about it); and the right pickup follows
// the head through a grid change.
void stereoPickups() {
    {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kPickupSpread, 0.0);
        e.noteOn(1.0);
        auto [l, r] = renderStereo(e, 0.3);
        check(maxDiff(l, r) == 0.0, "Pickup Spread 0: left and right identical (max difference)", maxDiff(l, r));
        e.setParam(membrane::kSize, 22.0); // new grid while ringing
        auto [l2, r2] = renderStereo(e, 0.2);
        check(maxDiff(l2, r2) == 0.0, "right pickup follows a grid change (max difference)", maxDiff(l2, r2));
    }
    {
        DrumEngine e;
        e.activate(48000.0);
        e.noteOn(1.0);
        auto [l, r] = renderStereo(e, 0.5);
        double ll = 0, rr = 0, lr = 0;
        for (std::size_t i = 0; i < l.size(); ++i) { ll += double(l[i]) * l[i]; rr += double(r[i]) * r[i]; lr += double(l[i]) * r[i]; }
        const double corr = lr / std::sqrt(ll * rr);
        const double levelDb = 10.0 * std::log10(ll / rr);
        check(corr < 0.9, "default spread: left and right differ (correlation)", corr);
        check(std::fabs(levelDb) < 6.0, "default spread: similar levels (L/R dB)", levelDb);
        check(20.0 * std::log10(std::max(peakOf(l), peakOf(r))) < -1.0, "default spread: peak below -1 dBFS (dB)",
              20.0 * std::log10(std::max(peakOf(l), peakOf(r))));
    }
    {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kPickupAngle, 0.0); // centred on the strike line
        e.setParam(membrane::kPickupSpread, 70.0);
        e.noteOn(1.0);
        auto [l, r] = renderStereo(e, 0.3);
        const double rel = maxDiff(l, r) / peakOf(l);
        check(rel < 1e-3, "pickups mirrored about the strike line hear the same (relative difference)", rel);
    }
}

// A hit decays, the engine notices silence and stops computing.
void fallsAsleepAfterDecay() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kDecay, 0.5);
    std::vector<float> l(512), r(512);
    e.noteOn(1.0);
    int blocks = 0;
    while (!e.asleep() && blocks < 48000 * 5 / 512) {
        e.render(l.data(), r.data(), 512);
        ++blocks;
    }
    const double seconds = blocks * 512 / 48000.0;
    // -120 dB at 60 dB per t60, from about -7 dBFS: about 1 s, plus the 0.25 s wait.
    check(e.asleep() && seconds < 2.5, "sleeps after the hit dies away (s)", seconds);
}

// The sample rates clap-validator tries, 1 kHz to 768 kHz and fractional:
// finite output, and no allocation after activate().
void anySampleRate() {
    bool finite = true;
    long made = 0;
    std::vector<float> l(256), r(256);
    for (double rate : {1000.0, 1234.57, 8000.0, 22050.0, 44100.0, 88200.0, 192000.0, 384000.0, 768000.0}) {
        DrumEngine e;
        e.activate(rate);
        const long before = g_allocations.load();
        for (double size : {5.0, 30.0}) {
            e.setParam(membrane::kSize, size);
            e.noteOn(1.0);
            for (int b = 0; b < 40; ++b) {
                e.render(l.data(), r.data(), 256);
                for (float y : l) finite = finite && std::isfinite(y);
            }
        }
        made += g_allocations.load() - before;
    }
    check(finite, "finite output from 1 kHz to 768 kHz", finite ? 1.0 : 0.0);
    check(made == 0, "no allocations at any sample rate (count)", double(made));
}

} // namespace

// Stretch: a hard hit starts sharp and glides down as it decays; a soft hit,
// or no stretch, holds its pitch. Centre hits (only the (0, n) modes), with
// the pitch read around the fundamental: early on, (0, 2) is louder.
void stretchGlides() {
    auto glide = [](double stretch, double velocity) {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kTension, 60.0);
        e.setParam(membrane::kDecay, 4.0);
        e.setParam(membrane::kStrike, 0.0);
        e.setParam(membrane::kMalletMass, 30.0);
        e.setParam(membrane::kHitSpeed, 10.0);
        e.setParam(membrane::kStretch, stretch);
        e.noteOn(velocity);
        const auto y = renderSeconds(e, 1.6);
        const std::size_t ms = 48;
        const std::vector<float> early(y.begin() + 5 * ms, y.begin() + 105 * ms);
        const std::vector<float> late(y.begin() + 1400 * ms, y.begin() + 1600 * ms);
        // The fundamental is 153 Hz at rest and at most sqrt(2) times that.
        return peakFrequency(early, 120.0, 230.0) / peakFrequency(late, 120.0, 230.0);
    };
    const double hard = glide(100.0, 1.0), soft = glide(100.0, 0.05), mylar = glide(21.5, 1.0),
                 none = glide(0.0, 1.0);
    std::printf("      early / late pitch: hard %.4f, soft %.4f, Mylar %.4f, no stretch %.4f\n", hard, soft, mylar, none);
    check(hard > 1.2 && hard < std::sqrt(2.0), "Stretch 100%: a hard hit glides down, under sqrt 2", hard);
    check(soft < 1.0 + 0.2 * (hard - 1.0), "Stretch 100%: a soft hit glides far less", soft);
    check(mylar > 1.005 && mylar < 1.05, "Stretch 21.5% (Mylar): a gentle glide", mylar);
    check(std::fabs(none - 1.0) < 0.005, "Stretch 0: a hard hit holds its pitch", none);
}

// Ring pitch in a window of `seconds` starting at `from`, around `around` Hz.
double ringPitch(const std::vector<float>& y, double from, double seconds, double around) {
    const auto a = static_cast<std::size_t>(from * 48000.0), n = static_cast<std::size_t>(seconds * 48000.0);
    const std::vector<float> w(y.begin() + a, y.begin() + a + n);
    return peakFrequency(w, 0.75 * around, 1.3 * around);
}

// A drum set up to read pitch easily: centre strike (only (0, n) modes),
// long decay.
void pitchRig(DrumEngine& e, double keyTrack) {
    e.activate(48000.0);
    e.setParam(membrane::kStrike, 0.0);
    e.setParam(membrane::kDecay, 6.0);
    e.setParam(membrane::kKeyTrack, keyTrack);
}

// A note sets the tension: an octave up doubles the pitch, at 100% Key
// Tracking. 50% is half a semitone per key; 0 ignores the key.
void keyTrackingFollowsNotes() {
    const double f0 = 255.0; // 15 cm, 100 m/s
    auto ratio = [&](double track, int key) {
        DrumEngine a, b;
        pitchRig(a, track);
        pitchRig(b, track);
        a.noteOn(1.0, 60);
        b.noteOn(1.0, key);
        const double pa = ringPitch(renderSeconds(a, 0.4), 0.1, 0.3, f0);
        const double pb = ringPitch(renderSeconds(b, 0.4), 0.1, 0.3, f0 * std::pow(2.0, track * 1e-2 * (key - 60) / 12.0));
        return pb / pa;
    };
    const double octave = ratio(100.0, 72), fifthDown = ratio(100.0, 53), half = ratio(50.0, 72), none = ratio(0.0, 72);
    std::printf("      +12 keys: %.4f; -7 keys: %.4f; +12 at 50%%: %.4f; at 0%%: %.4f\n", octave, fifthDown, half, none);
    check(std::fabs(octave / 2.0 - 1.0) < 0.015, "Key Tracking 100%: an octave up doubles the pitch", octave);
    check(std::fabs(fifthDown / std::pow(2.0, -7.0 / 12.0) - 1.0) < 0.015, "Key Tracking 100%: a fifth down", fifthDown);
    check(std::fabs(half / std::sqrt(2.0) - 1.0) < 0.015, "Key Tracking 50%: +12 keys is a tritone", half);
    check(std::fabs(none - 1.0) < 0.002, "Key Tracking 0: the key changes nothing", none);
}

// A note on a ringing head slides the ring to the new pitch over Glide, and
// then the grid is the one those settings always get.
void glideSlidesTheRing() {
    const double f0 = 255.0, fifth = std::pow(2.0, 7.0 / 12.0);
    DrumEngine e;
    pitchRig(e, 100.0);
    e.setParam(membrane::kGlide, 200.0);
    e.noteOn(1.0, 60);
    renderSeconds(e, 0.3);
    e.noteOn(0.2, 67); // a soft hit: the ring carries the pitch
    const bool started = e.gliding();
    const auto y = renderSeconds(e, 0.7);
    const double mid = ringPitch(y, 0.06, 0.05, f0 * 1.2) / f0, end = ringPitch(y, 0.35, 0.3, f0 * fifth) / f0;
    std::printf("      85 ms into a 200 ms glide: %.4f (linear in semitones: %.4f); after: %.4f (%.4f)\n", mid,
                std::pow(2.0, 7.0 * 0.085 / 0.2 / 12.0), end, fifth);
    check(started && !e.gliding(), "glide starts on a ringing head and ends", started && !e.gliding() ? 1 : 0);
    check(mid > 1.08 && mid < 1.3, "glide: part way there at 85 ms (ratio)", mid);
    check(std::fabs(end / fifth - 1.0) < 0.015, "glide: arrives at the new note (ratio)", end);
    DrumEngine fresh;
    pitchRig(fresh, 100.0);
    fresh.noteOn(1.0, 67);
    check(e.membrane()->cells() == fresh.membrane()->cells(), "after a glide, the grid is the usual one for the note",
          e.membrane()->cells());
    DrumEngine asleep; // nothing ringing: no glide, straight to the note
    pitchRig(asleep, 100.0);
    asleep.setParam(membrane::kGlide, 200.0);
    asleep.noteOn(1.0, 67);
    check(!asleep.gliding(), "a note on a silent head does not glide", asleep.gliding() ? 1 : 0);
}

// Pitch bend (Bend Range at full bend) and per-note tuning move the ringing
// head; a new note's tuning starts again from zero.
void bendAndTuningMoveTheRing() {
    const double f0 = 255.0;
    auto measure = [&](DrumEngine& e, double expect) { return ringPitch(renderSeconds(e, 0.3), 0.05, 0.25, f0 * expect) / f0; };
    DrumEngine e;
    pitchRig(e, 100.0);
    e.noteOn(1.0, 60);
    const double base = measure(e, 1.0);
    e.setPitchBend(1.0);
    const double up2 = measure(e, std::pow(2.0, 2.0 / 12.0)) / base;
    e.setParam(membrane::kBendRange, 12.0);
    const double up12 = measure(e, 2.0) / base;
    e.setPitchBend(0.0);
    e.setTuning(-12.0);
    const double down12 = measure(e, 0.5) / base;
    e.noteOn(0.3, 60);
    const double reset = measure(e, 1.0) / base;
    std::printf("      bend +1 (2 st): %.4f; bend +1 (12 st): %.4f; tuning -12: %.4f; next note: %.4f\n", up2, up12,
                down12, reset);
    check(std::fabs(up2 / std::pow(2.0, 2.0 / 12.0) - 1.0) < 0.01, "full pitch bend, range 2: a whole tone up", up2);
    check(std::fabs(up12 / 2.0 - 1.0) < 0.015, "full pitch bend, range 12: an octave up", up12);
    check(std::fabs(down12 / 0.5 - 1.0) < 0.015, "tuning -12 semitones: an octave down", down12);
    check(std::fabs(reset - 1.0) < 0.01, "a new note starts with no tuning", reset);
}

// Goertzel power of x at f Hz.
double powerAt(const std::vector<float>& x, double f, double rate = 48000.0) {
    const double c = 2.0 * std::cos(2.0 * M_PI * f / rate);
    double s1 = 0.0, s2 = 0.0;
    for (float v : x) { const double s0 = v + c * s1 - s2; s2 = s1; s1 = s0; }
    return s1 * s1 + s2 * s2 - c * s1 * s2;
}

// Shell Depth seals air under the head: the fundamental rises, more for a
// shallower shell (a stiffer air spring). Open (0) is the drum as before.
void shellDepthRaisesThePitch() {
    auto pitchAt = [](double depth) {
        DrumEngine e;
        pitchRig(e, 0.0);
        e.setParam(membrane::kShellDepth, depth);
        e.noteOn(1.0);
        return ringPitch(renderSeconds(e, 0.4), 0.1, 0.3, depth > 0 ? 300.0 : 255.0);
    };
    const double open = pitchAt(0.0), deep = pitchAt(40.0), shallow = pitchAt(10.0);
    std::printf("      open %.1f Hz, 40 cm shell %.1f Hz, 10 cm shell %.1f Hz\n", open, deep, shallow);
    check(deep > 1.02 * open && shallow > 1.05 * deep, "Shell Depth raises the pitch, shallower more", shallow / open);
}

// A port in the shell is a Helmholtz resonator, and Port Mic puts its sound
// in the mix. The head is not a rigid wall: it gives under the pressure, so
// the "boom" mode sits below the rigid-wall Helmholtz frequency (95 Hz for a
// 15 cm head, 30 cm shell, 4 cm port). The port's own signal (mic on minus
// mic off: the engine is deterministic) must peak there, and the mic must
// lift the mix there.
void portMicAddsTheBoom() {
    const double pi = M_PI, V = pi * 0.15 * 0.15 * 0.30, S = pi * 0.04 * 0.04;
    const double helmholtz = 343.0 / (2.0 * pi) * std::sqrt(S / (V * (0.01 + 1.7 * 0.04)));
    auto render = [&](double mic) {
        DrumEngine e;
        pitchRig(e, 0.0);
        e.setParam(membrane::kShellDepth, 30.0);
        e.setParam(membrane::kPortSize, 4.0);
        e.setParam(membrane::kPortMic, mic);
        e.noteOn(1.0);
        return renderSeconds(e, 1.0);
    };
    const auto off = render(0.0), on = render(100.0);
    std::vector<float> port(on.size());
    for (std::size_t i = 0; i < on.size(); ++i) port[i] = on[i] - off[i];
    const double boom = peakFrequency(port, 30.0, 0.95 * helmholtz);
    const double gain = 10.0 * std::log10(powerAt(on, boom) / powerAt(off, boom));
    double peak = 0.0;
    for (float v : on) peak = std::max(peak, double(std::fabs(v)));
    std::printf("      rigid-wall Helmholtz %.1f Hz, boom %.1f Hz; Port Mic 100%% adds %.1f dB there; peak %.1f dBFS\n",
                helmholtz, boom, gain, 20 * std::log10(peak));
    check(boom > 0.6 * helmholtz && boom < 0.95 * helmholtz, "port boom sits below the rigid-wall Helmholtz (Hz)", boom);
    check(gain > 6.0, "Port Mic adds the boom (dB at its frequency)", gain);
    check(peak < 1.0, "Port Mic at 100% stays below full scale (peak)", peak);
}

// Sweeping Size and Tension with a ported cavity, while ringing: bounded,
// and the air follows the head through retunes and new grids.
void cavitySurvivesSweeps() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kShellDepth, 15.0);
    e.setParam(membrane::kPortSize, 3.0);
    e.setParam(membrane::kPortMic, 100.0);
    e.setParam(membrane::kStretch, 50.0);
    std::vector<float> l(64), r(64);
    double peak = 0.0;
    bool finite = true;
    for (int b = 0; b < 48000 * 2 / 64; ++b) {
        if (b % 150 == 0) e.noteOn(1.0);
        const double t = b * 64 / 48000.0;
        e.setParam(membrane::kSize, 17.5 + 12.5 * std::sin(2 * M_PI * 0.7 * t));
        e.setParam(membrane::kTension, 175 + 120 * std::sin(2 * M_PI * 0.5 * t));
        e.setParam(membrane::kShellDepth, 50 + 45 * std::sin(2 * M_PI * 0.3 * t));
        e.render(l.data(), r.data(), 64);
        for (int n = 0; n < 64; ++n) {
            finite = finite && std::isfinite(l[n]) && std::isfinite(r[n]);
            peak = std::max(peak, double(std::max(std::fabs(l[n]), std::fabs(r[n]))));
        }
    }
    check(finite && peak < 2.0, "cavity and port through sweeps of Size, Tension, depth (peak)", peak);
}

// The marble: where the parameters put it, rattling on a hard hit (and
// changing the sound), keeping its place through a new grid, and not
// keeping the drum awake.
void marbleInTheDrum() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kMarbleMass, 5.0);
    e.setParam(membrane::kMarblePos, 0.7);
    e.setParam(membrane::kMarbleAngle, 90.0);
    const auto& m = e.scene()->marble();
    check(m.on() && std::fabs(m.x()) < 1e-12 && std::fabs(m.y() - 0.7) < 1e-12, "the marble sits where Position and Angle say",
          m.y());

    e.noteOn(1.0);
    std::vector<float> l(8), r(8);
    int leaves = 0;
    bool was = true;
    std::vector<float> with;
    for (int b = 0; b < 48000 / 8; ++b) {
        e.render(l.data(), r.data(), 8);
        with.insert(with.end(), l.begin(), l.end());
        const bool touching = m.inContact();
        if (was && !touching) ++leaves;
        was = touching;
    }
    DrumEngine plain;
    plain.activate(48000.0);
    plain.noteOn(1.0);
    const auto without = renderSeconds(plain, 1.0);
    double diff = 0.0, peak = 0.0;
    for (std::size_t i = 0; i < without.size(); ++i) {
        diff = std::max(diff, double(std::fabs(with[i] - without[i])));
        peak = std::max(peak, double(std::fabs(with[i])));
    }
    std::printf("      the marble left the head %d times in 1 s; it changes the output by up to %.1f dB of peak\n", leaves,
                20 * std::log10(diff / peak));
    check(leaves > 3, "a full-velocity hit makes a 5 g marble rattle (times it leaves)", leaves);
    check(peak < 1.0, "with the marble, the output stays below full scale", peak);

    const double x = m.x(), y = m.y();
    const auto* head = e.membrane();
    e.setParam(membrane::kSize, 22.0);
    check(e.membrane() != head && e.scene()->marble().x() == x && e.scene()->marble().y() == y,
          "a new grid keeps the marble where it was", e.scene()->marble().y());

    int blocks = 0;
    while (!e.asleep() && blocks < 48000 * 20 / 8) { e.render(l.data(), r.data(), 8); ++blocks; }
    check(e.asleep(), "with a marble on it, the drum still falls asleep (s)", blocks * 8 / 48000.0);

    // Tilt rolls it downhill (here towards 0 degrees) without picking it up.
    e.setParam(membrane::kTilt, 20.0);
    e.setParam(membrane::kTiltDirection, 0.0);
    e.noteOn(0.3); // awake, so it computes
    const double before = e.scene()->marble().x();
    for (int b = 0; b < 48000 / 8; ++b) e.render(l.data(), r.data(), 8);
    std::printf("      tilted 20 deg: x %.3f -> %.3f radii in 1 s\n", before, e.scene()->marble().x());
    check(e.scene()->marble().x() > before + 0.3, "Tilt rolls the marble downhill", e.scene()->marble().x());
}

// The actuator, driven by the sidechain: it wakes the drum and plays the
// head with no note; settings move it smoothly; it survives grid changes;
// the drum sleeps once the sidechain stops.
void actuatorPlaysTheSidechain() {
    auto run = [](DrumEngine& e, double seconds, double hz, double amp, std::vector<float>* out = nullptr) {
        std::vector<float> l(64), r(64), side(64);
        static double phase = 0.0;
        for (int b = 0; b < int(seconds * 48000 / 64); ++b) {
            for (auto& x : side) {
                x = static_cast<float>(amp * std::sin(phase));
                phase += 2.0 * 3.141592653589793 * hz / 48000.0;
            }
            e.render(l.data(), r.data(), 64, side.data(), side.data());
            if (out) out->insert(out->end(), l.begin(), l.end());
        }
    };
    DrumEngine e;
    e.activate(48000.0);
    std::vector<float> off;
    run(e, 0.2, 150.0, 0.5, &off);
    check(e.asleep() && peakOf(off) == 0.0, "no actuator: the sidechain does nothing", peakOf(off));

    e.setParam(membrane::kActDrive, 10.0);
    const auto& a = e.scene()->actuator();
    check(a.on() && std::fabs(a.x() - 0.0) < 1e-12 && std::fabs(a.y() - 0.6) < 1e-12, "the actuator sits where Position and Angle say",
          a.y());
    std::vector<float> on;
    run(e, 1.0, 150.0, 0.5, &on);
    const std::vector<float> tail(on.begin() + 24000, on.end());
    const double f = peakFrequency(tail);
    std::printf("      10 N, half scale at 150 Hz: peak %.1f dBFS at %.1f Hz\n", 20 * std::log10(peakOf(tail)), f);
    check(!e.asleep() && std::fabs(f / 150.0 - 1.0) < 0.01, "the sidechain wakes the drum and plays the head at its frequency", f);

    // Turning Preload all the way, with the sidechain silent: a gentle push, no thump.
    run(e, 1.0, 150.0, 0.0); // let the ring die down
    std::vector<float> push;
    e.setParam(membrane::kActPreload, 5.0);
    run(e, 0.3, 150.0, 0.0, &push);
    std::printf("      Preload 0.5 -> 5 mm, nothing playing: peak %.1f dB below a default hit\n", 20 * std::log10(0.45 / peakOf(push)));
    check(peakOf(push) < 0.45 * 0.03, "turning Preload makes no thump (30 dB below a default hit)", peakOf(push));
    e.setParam(membrane::kActPreload, 3.0);

    // A new grid while driven: the actuator moves with it and keeps playing.
    const auto* head = e.membrane();
    e.setParam(membrane::kSize, 22.0);
    std::vector<float> bigger;
    run(e, 0.5, 150.0, 0.5, &bigger);
    check(e.membrane() != head && e.scene()->actuator().on() && std::fabs(e.scene()->actuator().y() - 0.6) < 1e-12 &&
              std::isfinite(peakOf(bigger)) && peakOf(bigger) > 1e-3 && peakOf(bigger) < 1.0,
          "a new grid keeps the actuator, playing", peakOf(bigger));

    // A gap: held off the head, a quiet signal never reaches it, a loud one does.
    e.setParam(membrane::kActPreload, -2.0);
    run(e, 1.0, 150.0, 0.0); // settle onto the gap
    std::vector<float> soft, loud;
    run(e, 0.3, 150.0, 0.01, &soft);
    run(e, 0.3, 40.0, 1.0, &loud);
    std::printf("      2 mm gap: soft signal peak %.2g, loud signal peak %.2g\n", peakOf(soft), peakOf(loud));
    check(peakOf(soft) < 1e-4 && peakOf(loud) > 1e-2, "with a gap, only a loud signal reaches the head", peakOf(loud));

    int blocks = 0;
    std::vector<float> l(64), r(64), silent(64);
    while (!e.asleep() && blocks < 48000 * 20 / 64) {
        e.render(l.data(), r.data(), 64, silent.data(), silent.data());
        ++blocks;
    }
    check(e.asleep(), "the drum sleeps once the sidechain stops (s)", blocks * 64 / 48000.0);
    e.setParam(membrane::kActDrive, 0.0);
    check(!e.scene()->actuator().on(), "Drive 0 takes the actuator away", 1);
}

// Exciter Bow: a held note bows a steady tone, letting go lifts the bow and
// the head rings out; pressure and MPE Y steer it, for the newest note only.
void bowPlaysWhileHeld() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kExciter, 1.0);
    check(e.scene()->bowing().on(), "Exciter Bow puts the bow on the head", 1);
    e.noteOn(0.8, 60, 0);
    const auto held = renderSeconds(e, 1.5);
    const double early = rms(held, 24000, 24000), late = rms(held, 48000, 24000);
    const double steady = 20.0 * std::log10(late / early);
    std::printf("      held: %.1f dBFS rms, %.2f dB from 0.5-1 s to 1-1.5 s, %.0f Hz\n", 20.0 * std::log10(late), steady,
                peakFrequency(std::vector<float>(held.begin() + 48000, held.end())));
    check(late > 1e-3 && std::fabs(steady) < 3.0, "a held note bows a steady tone (dB change)", steady);
    check(std::fabs(e.bowForce() - 8.0) < 1e-6, "velocity 0.8 presses with 0.8 x Bow Force (N)", e.bowForce());
    const double start = peakOf(std::vector<float>(held.begin(), held.begin() + 48)) / peakOf(held);
    check(!e.malletActive() && start < 0.05, "Exciter Bow: no mallet, a soft start (first ms / peak)", start);

    // A new grid while bowing: the bow moves with it and keeps playing.
    e.setParam(membrane::kSize, 22.0);
    const auto bigger = renderSeconds(e, 0.5);
    check(e.scene()->bowing().on() && std::isfinite(peakOf(bigger)) && rms(bigger, 12000, 12000) > 1e-3 && peakOf(bigger) < 1.5,
          "a new grid keeps the bow, playing", rms(bigger, 12000, 12000));

    // Pressure takes over from velocity; Y scales the speed about Bow Speed.
    e.setPressure(0.25);
    e.setBrightness(1.0);
    renderSeconds(e, 0.1);
    check(std::fabs(e.bowForce() - 2.5) < 1e-3 && std::fabs(e.bowSpeed() - 0.4) < 1e-3,
          "pressure 0.25 sets the force, Y at the top doubles the speed (N)", e.bowForce());
    e.setPressure(0.0);
    renderSeconds(e, 0.2);
    check(e.bowForce() == 0.0 && !e.asleep(), "pressure 0 lifts the bow while the key is held", e.bowForce());

    // Legato: the newest note plays the bow; only its expressions count.
    e.setPressure(1.0);
    e.noteOn(0.5, 64, 2);
    e.setPressure(0.1, -1, 0); // the older note's channel: ignored
    renderSeconds(e, 0.1);
    check(std::fabs(e.bowForce() - 5.0) < 1e-3, "a new note takes the bow at its velocity; old notes' pressure is ignored",
          e.bowForce());
    e.noteOff(64, 2);
    renderSeconds(e, 0.1);
    check(e.heldNotes() == 1 && std::fabs(e.bowForce() - 8.0) < 1e-3, "letting the newer go hands the bow back (N)", e.bowForce());

    // Letting go: the bow lifts within a few ms and the head rings out, then sleeps.
    e.noteOff(60, 0);
    const auto release = renderSeconds(e, 0.05);
    check(e.heldNotes() == 0 && e.bowForce() == 0.0 && rms(release, 1800, 480) > 1e-4, "letting go lifts the bow; the head rings on",
          rms(release, 1800, 480));
    int blocks = 0;
    std::vector<float> l(512), r(512);
    while (!e.asleep() && blocks < 48000 * 20 / 512) {
        e.render(l.data(), r.data(), 512);
        ++blocks;
    }
    check(e.asleep(), "and the drum sleeps once it dies away (s)", blocks * 512 / 48000.0);

    // Mallet + Bow strikes as the bow presses on; Mallet takes the bow away.
    e.setParam(membrane::kSize, 15.0);
    e.setParam(membrane::kExciter, 2.0);
    e.noteOn(0.8, 60);
    const auto both = renderSeconds(e, 0.6);
    check(peakOf(std::vector<float>(both.begin(), both.begin() + 480)) > 0.05 && rms(both, 19200, 9600) > 1e-3,
          "Mallet + Bow: a hit, then the bowed tone", rms(both, 19200, 9600));
    e.setParam(membrane::kExciter, 0.0);
    check(!e.scene()->bowing().on() && e.bowForce() == 0.0, "Exciter Mallet takes the bow away", 1);
    e.noteOff(60);
}

// Size Tracking: higher notes play smaller heads, an octave per 12 keys at 100%.
void sizeTrackingFollowsNotes() {
    DrumEngine a, b;
    pitchRig(a, 0.0);
    pitchRig(b, 0.0);
    b.setParam(membrane::kSizeTrack, 100.0);
    a.noteOn(1.0, 72);
    b.noteOn(1.0, 72);
    const double radius = b.membrane()->params().radius;
    const double ratio = ringPitch(renderSeconds(b, 0.4), 0.1, 0.3, 510.0) / ringPitch(renderSeconds(a, 0.4), 0.1, 0.3, 255.0);
    std::printf("      +12 keys at 100%%: radius %.2f cm, pitch x %.4f\n", radius * 100.0, ratio);
    check(std::fabs(radius - 0.075) < 1e-12 && std::fabs(ratio / 2.0 - 1.0) < 0.015,
          "Size Tracking 100%: an octave up halves the head, doubles the pitch", ratio);
    b.noteOn(1.0, 0); // far down: held at twice the largest Size
    check(std::fabs(b.membrane()->params().radius - 0.6) < 1e-12, "Size Tracking stops at 60 cm", b.membrane()->params().radius);

    // Far up, at the highest tension, with stretch: a head so small and fast
    // that its grid has no interior point, bowed hard with a heavy rod.
    DrumEngine c;
    c.activate(44100.0);
    for (auto [id, v] : {std::pair{membrane::kSizeTrack, 100.0}, {membrane::kKeyTrack, 100.0}, {membrane::kRootKey, 0.0},
                         {membrane::kTension, 300.0}, {membrane::kStretch, 100.0}, {membrane::kExciter, 2.0},
                         {membrane::kBowRod, 50.0}, {membrane::kBowForce, 50.0}})
        c.setParam(id, v);
    c.noteOn(1.0, 127);
    const auto tiny = renderSeconds(c, 0.1, 44100.0);
    bool finite = true;
    for (float y : tiny) finite = finite && std::isfinite(y);
    check(finite, "a bowed head too small for its grid stays finite (cells)", c.membrane()->cells());
}

// The safety limiter leaves ordinary playing alone and holds a deafening
// setting (a heavy, fast, hard mallet on a tiny head, +24 dB) under 0 dBFS,
// then lets go again.
void safetyLimiter() {
    DrumEngine e;
    e.activate(48000.0);
    peakOfHit(e, 1.0);
    const float ordinary = e.takeMinLimitGain();
    check(ordinary == 1.0f, "a full-velocity default hit never touches the limiter (gain)", ordinary);

    for (auto [id, v] : {std::pair{membrane::kSize, 5.0}, {membrane::kTension, 300.0}, {membrane::kMalletMass, 50.0},
                         {membrane::kHitSpeed, 10.0}, {membrane::kHardness, 10.0}, {membrane::kGain, 24.0},
                         {membrane::kDecay, 0.3}})
        e.setParam(id, v);
    const double loud = peakOfHit(e, 1.0, 0.3);
    const float squeezed = e.takeMinLimitGain();
    std::printf("      deafening hit: limited to %.2f dBFS, gain down to %.1f dB\n", 20 * std::log10(loud), 20 * std::log10(squeezed));
    check(loud <= 0.97 + 1e-6 && squeezed < 0.5f, "a deafening hit is held under the ceiling (peak)", loud);
    renderSeconds(e, 1.0);
    e.takeMinLimitGain();
    renderSeconds(e, 0.01);
    const float after = e.takeMinLimitGain();
    check(after > 0.999f, "and the limiter lets go once it has passed (gain)", after);
}

// Snare Press puts the snares on; a hit throws them off the head and they
// buzz; a new grid or size keeps them on; Press 0 takes them away.
void snaresInTheDrum() {
    DrumEngine e;
    e.activate(48000.0);
    check(!e.scene()->snares().on(), "no snares by default", 0);
    e.setParam(membrane::kSnareStrands, 7.6);
    check(e.param(membrane::kSnareStrands) == 8.0, "Snare Strands is a whole number", e.param(membrane::kSnareStrands));
    e.setParam(membrane::kSnarePress, 4.0);
    const int touches = e.scene()->snares().touches();
    check(e.scene()->snares().on() && touches > 50, "Snare Press puts them on (touch points)", touches);
    e.noteOn(1.0);
    std::vector<float> l(64), r(64);
    int apart = 0;
    bool finite = true;
    for (int b = 0; b < 48000 / 64; ++b) {
        e.render(l.data(), r.data(), 64);
        apart = std::max(apart, e.scene()->snares().apart());
        finite = finite && std::isfinite(l[0]) && std::isfinite(r[0]);
    }
    check(finite && apart > touches / 4, "a hit throws the wires off the head (most at once)", apart);
    // Moved and turned while ringing, a new grid, a note that resizes the head.
    e.noteOn(1.0);
    e.setParam(membrane::kSnarePos, 0.5);
    e.setParam(membrane::kSnareAngle, 30.0);
    e.setParam(membrane::kSnareStrands, 24.0);
    e.setParam(membrane::kSize, 25.0);
    e.setParam(membrane::kSizeTrack, 100.0);
    e.noteOn(1.0, 72);
    const auto after = renderSeconds(e, 0.3);
    check(e.scene()->snares().on() && e.scene()->snares().touches() > 0 && std::isfinite(peakOf(after)) && peakOf(after) < 1.0,
          "they stay on through moves, new grids and sizes, finite", peakOf(after));
    e.setParam(membrane::kSnarePress, 0.0);
    check(!e.scene()->snares().on(), "Snare Press 0 takes them away", 0);
}

// Shell Mic puts the shell in the mix; 0 takes it out. Its sound is the
// difference from the same hit without it: there, and not swamping the head.
void shellInTheDrum() {
    DrumEngine plain, shelled;
    plain.activate(48000.0);
    shelled.activate(48000.0);
    check(!shelled.scene()->shell().on(), "no shell by default", 0);
    shelled.setParam(membrane::kShellMaterial, 2.6);
    check(shelled.param(membrane::kShellMaterial) == 3.0, "Shell Material is a choice", shelled.param(membrane::kShellMaterial));
    shelled.setParam(membrane::kShellMaterial, 0.0);
    shelled.setParam(membrane::kShellMic, 100.0);
    check(shelled.scene()->shell().on(), "Shell Mic puts it on", 0);
    plain.noteOn(0.8);
    shelled.noteOn(0.8);
    const auto a = renderSeconds(plain, 0.5), b = renderSeconds(shelled, 0.5);
    std::vector<float> diff(a.size());
    for (std::size_t n = 0; n < a.size(); ++n) diff[n] = b[n] - a[n];
    const double ratio = rms(diff, 0, diff.size()) / rms(a, 0, a.size());
    std::printf("      shell at 100%%: %.1f dB against the head\n", 20.0 * std::log10(ratio));
    check(ratio > 0.03 && ratio < 2.0, "the shell is heard at 100% (rms ratio to the head)", ratio);
    // Changed while ringing: material, depth, a new grid, the pickups.
    shelled.noteOn(0.8);
    shelled.setParam(membrane::kShellMaterial, 4.0);
    shelled.setParam(membrane::kShellDepth, 30.0);
    shelled.setParam(membrane::kSize, 40.0);
    shelled.setParam(membrane::kPickupAngle, 20.0);
    const auto after = renderSeconds(shelled, 0.3);
    check(shelled.scene()->shell().on() && std::isfinite(peakOf(after)) && peakOf(after) < 1.0, "it stays on through changes, finite",
          peakOf(after));
    shelled.setParam(membrane::kShellMic, 0.0);
    check(!shelled.scene()->shell().on(), "Shell Mic 0 takes it away", 0);
}

// The bottom head: needs the air, shares the grid, is heard through Bottom
// Mic, and carries the snares when it's there.
void bottomHeadInTheDrum() {
    DrumEngine e;
    e.activate(48000.0);
    check(e.scene()->bottom() == nullptr, "no bottom head by default", 0);
    e.setParam(membrane::kBottomHead, 1.0);
    check(e.scene()->bottom() == nullptr, "an open drum has no bottom head (it needs the air)", 0);
    e.setParam(membrane::kShellDepth, 20.0);
    const auto* bottom = e.scene()->bottom();
    check(bottom && bottom->cells() == e.membrane()->cells(), "Shell Depth brings it, on the top head's grid", bottom ? bottom->cells() : 0);
    const double ratio = bottom ? bottom->params().waveSpeed / e.membrane()->params().waveSpeed : 0.0;
    check(std::fabs(ratio - std::pow(2.0, 2.0 / 12.0)) < 1e-9, "tuned Bottom Tune (2 st) above the top", ratio);
    // Heard: a hit with Bottom Mic up differs from one without.
    e.noteOn(0.8);
    const auto quiet = renderSeconds(e, 0.3);
    e.setParam(membrane::kBottomMic, 100.0);
    e.noteOn(0.8);
    const auto heard = renderSeconds(e, 0.3);
    std::vector<float> diff(heard.size());
    for (std::size_t n = 0; n < heard.size(); ++n) diff[n] = heard[n] - quiet[n];
    const double share = rms(diff, 0, diff.size()) / rms(quiet, 0, quiet.size());
    std::printf("      bottom head at 100%%: %.1f dB against the top\n", 20.0 * std::log10(share));
    check(share > 0.01 && std::isfinite(share), "Bottom Mic brings it into the mix (rms ratio)", share);
    // The snares go on it.
    e.setParam(membrane::kSnarePress, 4.0);
    check(e.scene()->snaresOnBottom(), "the snares lie on the bottom head (Snares On: Bottom)", 0);
    e.noteOn(1.0);
    int apart = 0;
    std::vector<float> l(64), r(64);
    for (int b = 0; b < 48000 / 64 / 2; ++b) {
        e.render(l.data(), r.data(), 64);
        apart = std::max(apart, e.scene()->snares().apart());
    }
    check(apart > 0, "a hit on the top head throws the wires off the bottom one", apart);
    e.setParam(membrane::kSnareSide, 0.0);
    check(!e.scene()->snaresOnBottom() && e.scene()->snares().on(), "Snares On: Top moves them up", 0);
    e.setParam(membrane::kSnareSide, 1.0);
    // Retuned, a new size and a note, while ringing.
    e.noteOn(1.0);
    e.setParam(membrane::kBottomTune, -12.0);
    e.setParam(membrane::kSize, 25.0);
    e.setParam(membrane::kKeyTrack, 100.0);
    e.noteOn(1.0, 72);
    const auto after = renderSeconds(e, 0.3);
    bottom = e.scene()->bottom();
    check(bottom && bottom->cells() == e.membrane()->cells() && e.scene()->snaresOnBottom() && std::isfinite(peakOf(after)) && peakOf(after) < 1.0,
          "it stays through retuning, new grids and notes, finite", peakOf(after));
    e.setParam(membrane::kBottomHead, 0.0);
    check(e.scene()->bottom() == nullptr && !e.scene()->snaresOnBottom() && e.scene()->snares().on(),
          "switched off, it goes and the snares move to the top", 0);
}

// Head Type: Plate swaps the membrane for a hung metal plate: a free edge,
// no air or shell, long ringing, notes that move its stiffness.
void plateInTheDrum() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kShellDepth, 20.0);
    e.setParam(membrane::kShellMic, 50.0);
    e.setParam(membrane::kBottomHead, 1.0);
    check(e.scene()->bottom() && e.scene()->cavity().on() && e.scene()->shell().on(), "a drum with air, a bottom head and a shell", 0);
    e.noteOn(0.8);
    renderSeconds(e, 0.1);
    e.setParam(membrane::kHeadType, 1.0);
    renderSeconds(e, 0.05);
    const auto* head = e.membrane();
    check(head->params().freeEdge && !e.scene()->bottom() && !e.scene()->cavity().on() && !e.scene()->shell().on(),
          "Plate: a free plate, no bottom head, air or shell", 0);
    // It rings for Plate Decay: 12 s by default, so 1 s on it has lost about 5 dB.
    e.noteOn(1.0);
    const auto ring = renderSeconds(e, 1.6);
    const double early = rms(ring, 4800, 9600), late = rms(ring, 72000, 4800);
    const double fall = 20.0 * std::log10(late / early);
    std::printf("      plate: %.1f dB from 0.1-0.3 s to 1.5-1.6 s, peak %.2f\n", fall, peakOf(ring));
    check(fall > -15.0 && fall < 0.0 && peakOf(ring) < 1.0, "a hit plate rings on (dB over 1.3 s), finite", fall);
    // Notes move its stiffness, as its pitch: 12 st up is twice as stiff.
    e.setParam(membrane::kKeyTrack, 100.0);
    e.noteOn(0.8, 60);
    renderSeconds(e, 0.05);
    const double low = e.membrane()->params().bendingStiffness;
    e.noteOn(0.8, 72);
    renderSeconds(e, 0.05);
    const double ratio = e.membrane()->params().bendingStiffness / low;
    check(std::fabs(ratio - 2.0) < 1e-6, "an octave up doubles the stiffness", ratio);
    // Thicker is stiffer, steel stiffer than bronze.
    const double before = e.membrane()->params().bendingStiffness;
    e.setParam(membrane::kPlateThickness, 3.0);
    e.setParam(membrane::kPlateMaterial, 2.0);
    renderSeconds(e, 0.6);
    check(e.membrane()->params().bendingStiffness > 2.0 * before, "thicker steel is stiffer", e.membrane()->params().bendingStiffness / before);
    // On a stand: clamped at the centre, no cords; bowed at the edge it rings
    // far more than hung, where the bow mostly drags the plate along.
    auto bowedRinging = [](double mount) {
        DrumEngine b;
        b.activate(48000.0);
        b.setParam(membrane::kHeadType, 1.0);
        b.setParam(membrane::kPlateMount, mount);
        b.setParam(membrane::kExciter, 1.0);
        b.setParam(membrane::kBowPos, 1.0);
        b.setParam(membrane::kBowForce, 30.0);
        b.noteOn(1.0, 60);
        const auto out = renderSeconds(b, 3.0);
        const double a = std::exp(-2.0 * 3.141592653589793 * 40.0 / 48000.0); // above 40 Hz: not the swing
        double low = 0.0, sum = 0.0;
        for (std::size_t n = 0; n < out.size(); ++n) {
            low = a * low + (1.0 - a) * out[n];
            if (n >= out.size() / 3) sum += (out[n] - low) * (out[n] - low);
        }
        const auto* head = b.membrane();
        return std::make_pair(std::sqrt(sum / (out.size() - out.size() / 3)), head->heldPoints() > 0 && head->params().suspension == 0.0);
    };
    const auto hung = bowedRinging(0.0), stand = bowedRinging(1.0);
    std::printf("      bowed at the edge, 30 N (x3 on a plate): hung %.1f dB, on a stand %.1f dB\n", 20.0 * std::log10(hung.first), 20.0 * std::log10(stand.first));
    check(stand.second && !hung.second && stand.first > 3.0 * hung.first, "on a stand it is held, and rings under the bow (ratio to hung)",
          stand.first / hung.first);
    // And back: the drum returns, with its air, bottom head and shell.
    e.setParam(membrane::kHeadType, 0.0);
    renderSeconds(e, 0.6);
    check(!e.membrane()->params().freeEdge && e.scene()->bottom() && e.scene()->cavity().on() && e.scene()->shell().on(),
          "Membrane again: air, bottom head and shell come back", 0);
}

// Plate Swell: the plate's in-plane stress (von Karman), which carries a
// hit's energy up into the high end as it rings. It costs more per grid
// point, so the Grid Budget gives it a coarser grid.
void plateSwells() {
    auto play = [](double swell, double size, double thickness, double mass, double speed, double budget) {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kHeadType, 1.0);
        e.setParam(membrane::kSize, size);
        e.setParam(membrane::kPlateThickness, thickness);
        e.setParam(membrane::kPlateSwell, swell);
        e.setParam(membrane::kMalletMass, mass);
        e.setParam(membrane::kHitSpeed, speed);
        e.setParam(membrane::kGridBudget, budget);
        e.noteOn(1.0);
        auto out = renderSeconds(e, 1.5);
        return std::make_tuple(out, e.membrane()->cells(), e.membrane()->params().stretchModulus, e.takeMinLimitGain());
    };
    // The share of the sound in its top octaves (the first difference against the signal), 1-1.5 s after the hit.
    auto bright = [](const std::vector<float>& y) {
        double d = 0.0, a = 0.0;
        for (std::size_t n = 48000; n < y.size(); ++n) {
            d += (y[n] - y[n - 1]) * (y[n] - y[n - 1]);
            a += y[n] * y[n];
        }
        return std::sqrt(d / a);
    };
    const auto [plain, plainCells, none, g0] = play(0.0, 30.0, 1.0, 10.0, 4.0, 60.0);
    const auto [metal, metalCells, real, g1] = play(21.5, 30.0, 1.0, 10.0, 4.0, 60.0);
    const auto [strong, strongCells, more, g2] = play(67.0, 30.0, 1.0, 10.0, 4.0, 60.0);
    std::printf("      30 cm, 1 mm of bronze at Grid Budget 60: %d cells plain, %d with swell; brightness %.3f, %.3f (real metal), %.3f (67%%)\n",
                plainCells, metalCells, bright(plain), bright(metal), bright(strong));
    check(none == 0.0 && std::fabs(real / (100e9 / 8600.0) - 1.0) < 0.01 && std::fabs(more / (100e9 / 8600.0) - 30.08) < 0.1,
          "Swell off is no stress, 21.5% the metal's own, 67% 30 times it", real / (100e9 / 8600.0));
    check(metalCells < plainCells, "a swelling plate gets a coarser grid for the same budget (cells)", metalCells);
    check(bright(strong) > 2.0 * bright(plain), "with swell the ringing plate brightens (ratio)", bright(strong) / bright(plain));
    // The hardest hit on the thinnest, biggest plate at full swell stays finite.
    const auto [hard, hardCells, hardS, hardGain] = play(100.0, 30.0, 0.5, 50.0, 10.0, 60.0);
    bool finite = true;
    for (float v : hard) finite = finite && std::isfinite(v);
    check(finite && peakOf(hard) <= 1.0f, "the hardest hit at full swell stays finite", peakOf(hard));
    // Moving Swell while it rings retunes the plate in place.
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kHeadType, 1.0);
    e.setParam(membrane::kPlateSwell, 40.0);
    e.noteOn(1.0);
    renderSeconds(e, 0.3);
    const int cells = e.membrane()->cells();
    e.setParam(membrane::kPlateSwell, 60.0);
    const auto after = renderSeconds(e, 0.3);
    check(e.membrane()->cells() == cells && rms(after, 9600, 4800) > 0.0, "Swell moves while the plate rings, on the same grid", cells);
}

// The Grid Budget counts everything: both heads, the snares' touch points
// and the shell.
void budgetCountsEverything() {
    double worst = 0.0;
    for (double budget : {10.0, 20.0, 60.0}) {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kSize, 30.0);
        e.setParam(membrane::kTension, 50.0);
        e.setParam(membrane::kShellDepth, 30.0);
        e.setParam(membrane::kBottomHead, 1.0);
        e.setParam(membrane::kSnarePress, 4.0);
        e.setParam(membrane::kSnareStrands, 24.0);
        e.setParam(membrane::kShellMic, 50.0);
        e.setParam(membrane::kGridBudget, budget);
        e.noteOn(0.5);
        const double points = double(e.membrane()->interiorPoints());
        const double work = 2.0 * 1.3 * points + DrumEngine::kTouchCost * e.scene()->snares().touches() + DrumEngine::kShellCost;
        const double share = work / (budget * 1000.0);
        std::printf("      budget %2.0fk: %.0f points a head, %d touch points: %.2f of it\n", budget, points, e.scene()->snares().touches(), share);
        worst = std::max(worst, budget >= 20.0 ? share : 0.0); // under 20k, 24 wires alone are over budget: the heads keep a quarter
    }
    check(worst <= 1.0, "two heads, 24 wires and the shell stay within the budget (worst share)", worst);
}

// A hand on the bow (Bow Hand, written by the window's bow marker or
// automated) plays the bow with no note: Bow Force, at the hand's speed;
// letting go lifts it.
void handBowPlays() {
    DrumEngine e;
    e.activate(48000.0);
    e.setParam(membrane::kExciter, 1.0);
    renderSeconds(e, 1.0); // silent long enough to sleep: automation must wake it
    e.setParam(membrane::kBowHand, 0.4);
    const auto bowed = renderSeconds(e, 0.5);
    check(rms(bowed, 12000, 12000) > 1e-3 && std::fabs(e.bowForce() - 10.0) < 1e-3 && std::fabs(e.bowSpeed() - 0.4) < 1e-3,
          "a hand on the bow plays it with no note (rms)", rms(bowed, 12000, 12000));
    e.setParam(membrane::kBowHand, 0.0);
    renderSeconds(e, 0.1);
    check(e.bowForce() == 0.0, "letting go lifts it", e.bowForce());
    // Held still, the bow presses and hardly draws.
    e.setParam(membrane::kBowHand, DrumEngine::kHandStill);
    renderSeconds(e, 0.1);
    check(std::fabs(e.bowForce() - 10.0) < 1e-3 && e.bowSpeed() < 0.01, "a still hand presses without drawing (m/s)", e.bowSpeed());
}

// Bow Smoothing: a jump of Bow Position mid-stroke kicks the head (a click)
// at 0; with smoothing the bow glides there and the kick is far smaller.
void bowSmoothingGlides() {
    auto jump = [](double smoothing, double& reachedX) {
        DrumEngine e;
        e.activate(48000.0);
        e.setParam(membrane::kExciter, 1.0);
        e.setParam(membrane::kBowSmoothing, smoothing);
        e.setParam(membrane::kBowHand, 0.3);
        renderSeconds(e, 0.5);
        const auto before = renderSeconds(e, 0.01);
        e.setParam(membrane::kBowPos, 0.6);
        const auto after = renderSeconds(e, 0.01);
        renderSeconds(e, 0.5);
        reachedX = e.scene()->bowing().x();
        auto edge = [](const std::vector<float>& y) { // the top end: the second difference
            double s = 0.0;
            for (std::size_t n = 2; n < y.size(); ++n) {
                const double d = y[n] - 2.0 * y[n - 1] + y[n - 2];
                s += d * d;
            }
            return std::sqrt(s / (y.size() - 2));
        };
        return edge(after) / edge(before);
    };
    double atOnce = 0.0, glided = 0.0;
    const double click = jump(0.0, atOnce), smooth = jump(30.0, glided);
    std::printf("      Bow Position 0 -> 60%% mid-stroke: top end after / before %.1f at once, %.2f with 30 ms\n", click, smooth);
    check(click > 2.0 * smooth && std::fabs(atOnce - 0.6) < 1e-9 && std::fabs(glided - 0.6) < 1e-6,
          "with Bow Smoothing the bow glides to a new place, with a far smaller kick (ratio)", click / smooth);
}

int main() {
    defaultHitLevel();
    safetyLimiter();
    audioThreadDoesNotAllocate();
    gridRespectsPointBudget();
    headSettingsBendTheRing();
    malletSettingsLeaveTheRingAlone();
    gridChangeAndTheMallet();
    sweepWhileRinging();
    stereoPickups();
    stretchGlides();
    keyTrackingFollowsNotes();
    glideSlidesTheRing();
    bendAndTuningMoveTheRing();
    shellDepthRaisesThePitch();
    portMicAddsTheBoom();
    cavitySurvivesSweeps();
    marbleInTheDrum();
    actuatorPlaysTheSidechain();
    bowPlaysWhileHeld();
    sizeTrackingFollowsNotes();
    fallsAsleepAfterDecay();
    anySampleRate();
    snaresInTheDrum();
    handBowPlays();
    bowSmoothingGlides();
    shellInTheDrum();
    bottomHeadInTheDrum();
    budgetCountsEverything();
    plateInTheDrum();
    plateSwells();
    std::printf(failures ? "%d test(s) failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
