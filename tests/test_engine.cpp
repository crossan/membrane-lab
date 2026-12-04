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
        for (float y : l) peak = std::max(peak, double(std::fabs(y)));
    }
    return peak;
}

// Default settings, full velocity: the level kOutputScale was set for.
void defaultHitLevel() {
    DrumEngine e;
    e.activate(48000.0);
    const double peak = peakOfHit(e, 1.0);
    const double db = 20.0 * std::log10(peak);
    check(db > -9.0 && db < -3.0, "default full-velocity hit peaks near -6 dBFS (dB)", db);
}

// Everything the audio thread does, after activate(), stays off the heap:
// every parameter swept to both ends, hits that rebuild the head, chokes, sleep.
void audioThreadDoesNotAllocate() {
    DrumEngine e;
    e.activate(48000.0);
    std::vector<float> l(256), r(256);
    const long before = g_allocations.load();
    for (int round = 0; round < 4; ++round) {
        for (uint32_t id = 0; id < membrane::kParamCount; ++id) {
            const auto& s = membrane::kParams[id];
            e.setParam(id, round % 2 ? s.max : s.min);
            if (id == membrane::kGridBudget) e.setParam(id, s.max); // the largest grid, the reserve's limit
        }
        e.setParam(membrane::kDecay, 0.1); // short, so the sleep path runs too
        e.noteOn(0.9);
        for (int b = 0; b < 40; ++b) e.render(l.data(), r.data(), 256);
        e.noteOn(0.3);
        e.choke();
        e.render(l.data(), r.data(), 256);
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
        for (double kappa : {0.0, 0.3}) {
            DrumEngine e;
            e.activate(rate);
            e.setParam(membrane::kSize, 30.0);
            e.setParam(membrane::kTension, 50.0);
            e.setParam(membrane::kStiffness, kappa);
            for (double budget : {2.0, 10.0, 20.0, 60.0}) {
                e.setParam(membrane::kGridBudget, budget);
                e.noteOn(0.5);
                const double points = double(e.membrane()->interiorPoints());
                worst = std::max(worst, points / e.effectivePointCap(budget, kappa > 0));
                // work relative to `budget` thousand plain points at 48 kHz
                const double work = points * rate / 48000.0 * (kappa > 0 ? 2.0 : 1.0) / (budget * 1000.0);
                worstWork = std::max(worstWork, work);
            }
        }
    }
    check(worst <= 1.0, "interior points / point cap (worst)", worst);
    check(worstWork <= 1.0, "work per second / budget (worst)", worstWork);
}

// Decay changes a ringing head at once; Size waits for the next hit.
void liveAndNextHitParams() {
    DrumEngine e;
    e.activate(48000.0);
    e.noteOn(1.0);
    const auto side = e.membrane()->gridSize();
    e.setParam(membrane::kSize, 25.0);
    check(e.membrane()->gridSize() == side, "Size does not rebuild a ringing head", double(e.membrane()->gridSize()));
    e.setParam(membrane::kDecay, 0.2);
    check(e.membrane()->params().t60 == 0.2, "Decay applies at once (t60)", e.membrane()->params().t60);
    e.noteOn(1.0);
    check(e.membrane()->gridSize() > side, "Size applies at the next hit (grid side)", double(e.membrane()->gridSize()));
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
    // -120 dB at 60 dB per t60, from about -6 dBFS: about 1 s, plus the 0.25 s wait.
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

int main() {
    defaultHitLevel();
    audioThreadDoesNotAllocate();
    gridRespectsPointBudget();
    liveAndNextHitParams();
    fallsAsleepAfterDecay();
    anySampleRate();
    std::printf(failures ? "%d test(s) failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
