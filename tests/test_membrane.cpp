// Plain tests with no framework: each check prints a line and the exit code
// reports failure. Run with `ctest` or directly.

#include "membrane/CircularMembrane.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const char* name, double value) {
    std::printf("%s  %-48s %.6g\n", ok ? "PASS" : "FAIL", name, value);
    if (!ok) ++failures;
}

membrane::MembraneParams smallDrum() {
    membrane::MembraneParams p;
    p.radius = 0.1;
    p.waveSpeed = 150.0;
    p.sampleRate = 48000.0;
    return p;
}

// A lossless membrane must conserve the scheme's discrete energy exactly
// (to rounding). If this fails, the update or the energy is wrong.
void losslessEnergyIsConserved() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.hfDamping = 0.0;
    membrane::CircularMembrane<double> d(p);
    d.strike(0.3, -0.2, 0.02);
    d.step();
    const double e0 = d.energy();
    double worst = 0.0;
    for (int n = 0; n < 20000; ++n) {
        d.step();
        worst = std::max(worst, std::fabs(d.energy() - e0) / e0);
    }
    check(worst < 1e-9, "lossless energy drift (relative)", worst);
}

// With loss switched on, energy may only go down.
void lossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.005;
    membrane::CircularMembrane<double> d(p);
    d.strike(0.1, 0.4, 0.015);
    d.step();
    double prev = d.energy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        d.step();
        const double e = d.energy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "lossy energy never rises (worst relative rise)", worstRise);
    check(prev < e0 * 0.5, "lossy energy decays (final / initial)", prev / e0);
}

// Float at the stability limit for several seconds must stay finite and bounded.
void floatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    membrane::CircularMembrane<float> d(p);
    d.strike(0.0, 0.0, 0.02);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = d.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 10.0f, "float lossless run stays bounded (peak m/s)", peak);
}

// The lowest mode should land near the analytic value j01 c / (2 pi a).
void fundamentalMatchesTheory() {
    auto p = smallDrum();
    p.t60 = 3.0;
    membrane::CircularMembrane<double> d(p);
    d.setPickup(0.1, 0.05);
    d.strike(0.0, 0.0, 0.03); // a centre strike excites only the (0,n) modes
    const int len = 48000;
    std::vector<double> y(len);
    for (int n = 0; n < len; ++n) y[n] = d.step();

    const double f0 = membrane::idealFundamental(p.radius, p.waveSpeed);
    double bestF = 0.0, bestP = -1.0;
    for (double f = 0.8 * f0; f <= 1.2 * f0; f += 0.0005 * f0) {
        // Goertzel power at f
        const double w = 2.0 * 3.141592653589793 * f / p.sampleRate;
        const double coeff = 2.0 * std::cos(w);
        double s1 = 0.0, s2 = 0.0;
        for (double x : y) { const double s = x + coeff * s1 - s2; s2 = s1; s1 = s; }
        const double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
        if (power > bestP) { bestP = power; bestF = f; }
    }
    const double err = std::fabs(bestF - f0) / f0;
    std::printf("      measured %.2f Hz, ideal %.2f Hz\n", bestF, f0);
    check(err < 0.02, "fundamental within 2% of theory (relative error)", err);
}

} // namespace

int main() {
    losslessEnergyIsConserved();
    lossyEnergyNeverIncreases();
    floatStaysStable();
    fundamentalMatchesTheory();
    std::printf(failures ? "%d test(s) failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
