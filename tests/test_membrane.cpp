// Plain tests with no framework: each check prints a line and the exit code
// reports failure. Run with `ctest` or directly.

#include "membrane/Drum.h"

#include <atomic>
#include <cmath>
#include <stdexcept>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

// Count every heap allocation, so a test can check the real-time path makes none.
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
    std::printf("%s  %-48s %.6g\n", ok ? "PASS" : "FAIL", name, value);
    if (!ok) ++failures;
}

// A membrane and the scene that strikes it.
template <typename T>
struct Rig {
    membrane::CircularMembrane<T> head;
    membrane::Drum<T> drum;
    explicit Rig(const membrane::MembraneParams& p) : head(p), drum(head) {}
    Rig(const Rig&) = delete;
};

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

// Membrane + mallet + felt energy, lossless: conserved to rounding through
// the whole contact, because the contact force uses the energy-conserving form.
// Run on a plain and on a stiff head.
void malletEnergyIsConserved() {
    for (double kappa : {0.0, 0.5}) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        p.bendingStiffness = kappa;
        Rig<double> rig(p);
        auto& d = rig.drum;
        d.hitMallet(0.3, -0.2, 3.0);
        d.step();
        const double e0 = d.totalEnergy();
        double worst = 0.0;
        for (int n = 0; n < 20000; ++n) {
            d.step();
            worst = std::max(worst, std::fabs(d.totalEnergy() - e0) / e0);
        }
        check(worst < 1e-9, kappa > 0 ? "mallet lossless energy drift, stiff head" : "mallet lossless energy drift (relative)",
              worst);
        check(!d.malletActive(), "mallet bounces clear and is dropped", d.malletActive() ? 1.0 : 0.0);
    }
}

// With loss on, total energy may only go down, mallet included.
void malletLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.005;
    Rig<double> rig(p);
    auto& d = rig.drum;
    d.hitMallet(-0.1, 0.5, 4.0);
    d.step();
    double prev = d.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        d.step();
        const double e = d.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "mallet lossy energy never rises (worst rise)", worstRise);
}

// A very heavy head is a rigid wall. A linear felt (alpha = 1) is then a mass
// on a spring for half a period: contact lasts pi sqrt(M / K) and the mallet
// leaves at the speed it arrived.
void malletOnRigidWallMatchesTheory() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.density = 1e7;
    Rig<double> rig(p);
    auto& d = rig.drum;
    membrane::MalletParams m;
    m.exponent = 1.0;
    m.stiffness = 1e5;
    const double v = 1.0;
    d.step();
    d.hitMallet(0.2, 0.1, v, m);
    int samples = 0;
    for (int n = 0; n < 48000 && d.malletActive(); ++n) {
        d.step();
        if (d.malletInContact()) ++samples;
    }
    const double contact = samples / p.sampleRate;
    const double theory = 3.141592653589793 * std::sqrt(m.mass / m.stiffness);
    const double rebound = std::sqrt(2.0 * d.malletEnergy() / m.mass);
    std::printf("      contact %.4f ms, theory %.4f ms, rebound %.5f m/s\n", contact * 1e3, theory * 1e3, rebound);
    check(std::fabs(contact - theory) <= 1.0 / p.sampleRate, "rigid-wall contact time within one sample (s)",
          std::fabs(contact - theory));
    check(std::fabs(rebound - v) < 1e-3 * v, "rigid-wall rebound speed (relative error)", std::fabs(rebound - v) / v);
}

// Mean squared slope over mean square: grows with the energy in high partials.
double brightness(membrane::Drum<double>& d, int len) {
    double y0 = d.step(), slope = 0.0, power = 0.0;
    for (int n = 0; n < len; ++n) {
        const double y = d.step();
        slope += (y - y0) * (y - y0);
        power += y * y;
        y0 = y;
    }
    return slope / power;
}

// Hertz felt stiffens as it compresses, so a harder hit is a shorter, sharper
// contact and a brighter sound. That is the point of the mallet.
void harderHitIsBrighter() {
    auto p = smallDrum();
    p.t60 = 1.0;
    p.hfDamping = 0.001;
    Rig<double> soft(p), hard(p);
    soft.drum.hitMallet(0.4, 0.0, 0.5);
    hard.drum.hitMallet(0.4, 0.0, 5.0);
    const double ratio = brightness(hard.drum, 4800) / brightness(soft.drum, 4800);
    check(ratio > 1.5, "5 m/s hit brighter than 0.5 m/s (ratio)", ratio);
}

// Float with a hard, fast hit at the stability limit stays finite and bounded.
void malletFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    Rig<float> rig(p);
    auto& d = rig.drum;
    membrane::MalletParams m;
    m.stiffness = 1e11;
    d.hitMallet(0.6, 0.3, 10.0, m);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = d.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 100.0f, "float hard mallet stays bounded (peak m/s)", peak);
}

// ---- Bending stiffness ----

// Stiffness adds a term to the energy; lossless, it must still be conserved.
void stiffEnergyIsConserved() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.hfDamping = 0.0;
    p.bendingStiffness = 1.0;
    membrane::CircularMembrane<double> d(p);
    d.strike(0.3, -0.2, 0.02);
    d.step();
    const double e0 = d.energy();
    double worst = 0.0;
    for (int n = 0; n < 20000; ++n) {
        d.step();
        worst = std::max(worst, std::fabs(d.energy() - e0) / e0);
    }
    check(worst < 1e-9, "stiff lossless energy drift (relative)", worst);
}

void stiffLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.005;
    p.bendingStiffness = 0.5;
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
    check(worstRise <= 1e-12, "stiff lossy energy never rises (worst rise)", worstRise);
}

// Float at the (stiffness-adjusted) stability limit stays finite and bounded.
void stiffFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.bendingStiffness = 0.3;
    membrane::CircularMembrane<float> d(p);
    d.strike(0.0, 0.0, 0.02);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = d.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 10.0f, "stiff float run stays bounded (peak m/s)", peak);
}

// Bessel functions for the stiff-membrane theory (libc++ has no std::cyl_bessel_j).
// Power series: accurate for the small arguments used here.
double besselJ(int nu, double x) {
    double t = nu ? 0.5 * x : 1.0, s = t;
    for (int m = 1; m < 80; ++m) {
        t *= -(0.25 * x * x) / (m * (m + nu));
        s += t;
    }
    return s;
}
double besselI1overI0(double x) {
    if (x > 40.0) return 1.0 - 0.5 / x - 0.125 / (x * x);
    double t0 = 1.0, s0 = 1.0, t1 = 0.5 * x, s1 = t1;
    for (int m = 1; m < 200; ++m) {
        t0 *= (0.25 * x * x) / (double(m) * m);
        s0 += t0;
        t1 *= (0.25 * x * x) / (double(m) * (m + 1));
        s1 += t1;
    }
    return s1 / s0;
}

// Axisymmetric mode (0, m) of a stiff membrane clamped at radius R (u = 0 and
// du/dr = 0). Modes are A J0(a r) + B I0(b r) with
//   omega^2 = c^2 a^2 + kappa^2 a^4 = kappa^2 b^4 - c^2 b^2,
// and the edge conditions give J0(aR) b I1(bR) + a J1(aR) I0(bR) = 0.
// jZero is the membrane's Bessel zero for that mode; stiffness only raises it.
double stiffClampedMode(double c, double kappa, double R, double jZero) {
    auto g = [&](double w) {
        const double q = std::sqrt(c * c * c * c + 4.0 * kappa * kappa * w * w);
        const double a = std::sqrt((q - c * c) / (2.0 * kappa * kappa));
        const double b = std::sqrt((q + c * c) / (2.0 * kappa * kappa));
        return besselJ(0, a * R) * b * besselI1overI0(b * R) + a * besselJ(1, a * R);
    };
    double lo = 0.999 * c * jZero / R, glo = g(lo), hi = lo;
    for (;;) { // walk up to the first sign change, then bisect
        hi = lo * 1.002;
        if ((g(hi) > 0) != (glo > 0)) break;
        lo = hi;
        glo = g(lo);
    }
    for (int i = 0; i < 100; ++i) {
        const double m = 0.5 * (lo + hi), gm = g(m);
        if ((gm > 0) == (glo > 0)) { lo = m; glo = gm; } else hi = m;
    }
    return 0.5 * (lo + hi) / (2.0 * 3.141592653589793);
}

double goertzelPeak(const std::vector<double>& y, double around, double rate) {
    double bestF = 0.0, bestP = -1.0;
    for (double f = 0.85 * around; f <= 1.15 * around; f += 0.0002 * around) {
        const double w = 2.0 * 3.141592653589793 * f / rate;
        const double coeff = 2.0 * std::cos(w);
        double s1 = 0.0, s2 = 0.0;
        for (double x : y) { const double s = x + coeff * s1 - s2; s2 = s1; s1 = s; }
        const double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
        if (power > bestP) { bestP = power; bestF = f; }
    }
    return bestF;
}

// A strongly stiff head: the two lowest axisymmetric modes against clamped
// theory, and the stretch between them that makes stiff heads inharmonic.
// Run at 192 kHz: stiffness coarsens the grid, and at 48 kHz the staircase
// edge would dominate the error. Errors shrink toward the clamped values as
// the grid is refined, which is also what shows the edge is clamped (a
// simply supported edge would be 7% lower here).
void stiffModesMatchTheory() {
    const double j01 = 2.404825557695773, j02 = 5.520078110286311;
    auto p = smallDrum();
    p.t60 = 3.0;
    p.bendingStiffness = 1.0;
    p.sampleRate = 192000.0;
    membrane::CircularMembrane<double> d(p);
    d.setPickup(0.1, 0.05);
    d.strike(0.0, 0.0, 0.03); // centre strike: only (0, m) modes
    std::vector<double> y(static_cast<std::size_t>(0.5 * p.sampleRate));
    for (double& v : y) v = d.step();

    const double t1 = stiffClampedMode(p.waveSpeed, p.bendingStiffness, p.radius, j01);
    const double t2 = stiffClampedMode(p.waveSpeed, p.bendingStiffness, p.radius, j02);
    const double m1 = goertzelPeak(y, t1, p.sampleRate), m2 = goertzelPeak(y, t2, p.sampleRate);
    std::printf("      (0,1) %.1f Hz, theory %.1f; (0,2) %.1f Hz, theory %.1f; ratio %.4f, theory %.4f, membrane %.4f\n",
                m1, t1, m2, t2, m2 / m1, t2 / t1, j02 / j01);
    const double err = std::max(std::fabs(m1 / t1 - 1.0), std::fabs(m2 / t2 - 1.0));
    check(err < 0.04, "stiff modes within 4% of clamped theory (worst)", err);
    const double ratioErr = std::fabs((m2 / m1) / (t2 / t1) - 1.0);
    check(ratioErr < 0.01, "stiff (0,2)/(0,1) stretch within 1% of theory", ratioErr);
}

// Stretch (tension modulation): about the stiffness of a Mylar head, and four
// times that, for the tests that want the effect large.
constexpr double kMylar = membrane::kMylarStretchModulus;

double stretchBeta(const membrane::MembraneParams& p) {
    return p.stretchModulus / (4.0 * 3.141592653589793 * p.radius * p.radius);
}

// With stretch, the lossless scheme still conserves its energy (now with
// psi^2 / 2) to rounding: struck, hit with the mallet, plain and stiff.
void stretchEnergyIsConserved() {
    for (double kappa : {0.0, 0.5}) {
        for (bool mallet : {false, true}) {
            auto p = smallDrum();
            p.t60 = 0.0;
            p.hfDamping = 0.0;
            p.bendingStiffness = kappa;
            p.stretchModulus = 4.0 * kMylar;
            Rig<double> rig(p);
            auto& d = rig.drum;
            if (mallet) d.hitMallet(0.3, -0.2, 8.0); else rig.head.strike(0.3, -0.2, 0.03, 8.0);
            d.step();
            const double e0 = d.totalEnergy();
            double worst = 0.0;
            for (int n = 0; n < 20000; ++n) {
                d.step();
                worst = std::max(worst, std::fabs(d.totalEnergy() - e0) / e0);
            }
            char name[96];
            std::snprintf(name, sizeof name, "stretch lossless drift, %s%s", mallet ? "mallet" : "strike",
                          kappa > 0 ? ", stiff" : "");
            check(worst < 1e-9, name, worst);
        }
    }
}

void stretchLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.005;
    p.bendingStiffness = 0.3;
    p.stretchModulus = 4.0 * kMylar;
    Rig<double> rig(p);
    auto& d = rig.drum;
    d.hitMallet(-0.1, 0.5, 8.0);
    d.step();
    double prev = d.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        d.step();
        const double e = d.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "stretch lossy energy never rises (worst rise)", worstRise);
}

// psi is carried by the scheme, not recomputed from u, so check it still
// matches the bulge: psi at n - 1/2 against sqrt(2 V(S)), S averaged over
// n - 1 and n, relative to the largest it gets. Once in the beta S regime,
// once on a slack head hit hard, where the tension has levelled off at its
// limit (and the grid's headroom is what keeps psi from draining away).
void stretchTracksTheBulge() {
    for (bool slack : {false, true}) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        p.stretchModulus = 4.0 * kMylar;
        if (slack) p.waveSpeed = 50.0;
        Rig<double> rig(p);
        auto& d = rig.drum;
        membrane::MalletParams heavy;
        heavy.mass = 0.05;
        d.hitMallet(0.2, 0.1, slack ? 10.0 : 8.0, heavy);
        const double beta = stretchBeta(p), limit = p.stretchLimit * p.waveSpeed * p.waveSpeed;
        auto psiOf = [&](double s) { return limit / std::sqrt(beta) * std::sqrt(std::log(std::cosh(beta * s / limit))); };
        double prevS = rig.head.bulge(), worst = 0.0, top = 0.0, rise = 0.0;
        for (int n = 0; n < 48000; ++n) {
            d.step();
            const double s = rig.head.bulge();
            const double want = psiOf(0.5 * (s + prevS));
            const double psi = std::sqrt(2.0 * rig.head.stretchEnergy());
            worst = std::max(worst, std::fabs(psi - want));
            top = std::max(top, want);
            rise = std::max(rise, beta * s / (p.waveSpeed * p.waveSpeed));
            prevS = s;
        }
        std::printf("      peak beta S / c0^2 = %.3g\n", rise);
        check(worst < 0.01 * top, slack ? "stretch psi tracks the bulge, levelled off (error / peak)"
                                        : "stretch psi tracks the bulge over 1 s (error / peak)",
              worst / top);
        if (slack) check(rise > 3.0 * p.stretchLimit, "slack head: the hit is far past the limit (beta S / L)", rise);
    }
}

// Large swings raise the pitch. For the (0,1) mode alone, stretch is a
// Duffing spring, q'' = -w0^2 q - g q^3, and by the Rayleigh quotient
// g A^2 / w0^2 = beta S / c^2, with S the bulge at the start. So the pitch
// rises by dw / w0 = (3 / 8) beta S / c^2. Released from rest in that mode,
// well below the stretch limit (beta S / c^2 = 0.05, against 1).
void stretchRaisesThePitchLikeDuffing() {
    const double j01 = 2.404825557695773;
    auto p = smallDrum();
    p.t60 = 0.0;
    p.hfDamping = 0.0;
    p.stretchModulus = kMylar;
    auto pitchAt = [&](double amplitude, double& bulge) {
        membrane::CircularMembrane<double> d(p);
        d.setPickup(0.1, 0.05);
        d.setShape([&](double x, double y) {
            const double r = std::hypot(x, y);
            return r < 1.0 ? amplitude * besselJ(0, j01 * r) : 0.0;
        });
        bulge = d.bulge();
        std::vector<double> y(static_cast<std::size_t>(0.25 * p.sampleRate));
        for (double& v : y) v = d.step();
        return goertzelPeak(y, membrane::idealFundamental(p.radius, p.waveSpeed), p.sampleRate);
    };
    double s0 = 0, s1 = 0;
    const double f0 = pitchAt(1e-6, s0), f1 = pitchAt(2.4e-3, s1);
    const double measured = f1 / f0 - 1.0;
    const double theory = 0.375 * stretchBeta(p) * s1 / (p.waveSpeed * p.waveSpeed);
    std::printf("      small %.2f Hz, large %.2f Hz: +%.2f%%, Duffing +%.2f%%\n", f0, f1, 100 * measured,
                100 * theory);
    check(std::fabs(measured / theory - 1.0) < 0.1, "stretch pitch rise within 10% of Duffing",
          measured / theory - 1.0);
}

// Float, lossless, a hard hit on a strongly stretchy head: stays bounded.
void stretchFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.stretchModulus = 4.0 * kMylar;
    Rig<float> rig(p);
    membrane::MalletParams hard;
    hard.stiffness = 1e10;
    rig.drum.hitMallet(0.0, 0.0, 10.0, hard);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 20.0f, "stretch float hard hit stays bounded (peak m/s)", peak);
}

// Air cavity: membrane + mallet + air + port energy is conserved (lossless)
// for a sealed and a ported cavity, on a plain head and a stiff, stretchy one.
void cavityEnergyIsConserved() {
    for (bool ported : {false, true}) {
        for (bool fancy : {false, true}) {
            auto p = smallDrum();
            p.t60 = 0.0;
            p.hfDamping = 0.0;
            if (fancy) {
                p.bendingStiffness = 0.5;
                p.stretchModulus = 4.0 * kMylar;
            }
            Rig<double> rig(p);
            membrane::CavityParams c;
            c.volume = 0.004;
            c.portQ = 0.0; // lossless
            if (ported) c.portRadius = 0.02;
            rig.drum.setCavity(c);
            rig.drum.hitMallet(0.3, -0.2, 6.0);
            rig.drum.step();
            const double e0 = rig.drum.totalEnergy();
            double worst = 0.0, air = 0.0;
            for (int n = 0; n < 20000; ++n) {
                rig.drum.step();
                worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
                air = std::max(air, rig.drum.cavity().energy() / e0);
            }
            char name[96];
            std::snprintf(name, sizeof name, "cavity lossless drift, %s%s", ported ? "ported" : "sealed",
                          fancy ? ", stiff + stretch" : "");
            check(worst < 1e-9, name, worst);
            if (!ported && !fancy) check(air > 0.01, "the air holds a real share of the energy (peak)", air);
        }
    }
}

void cavityLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.005;
    p.stretchModulus = kMylar;
    Rig<double> rig(p);
    membrane::CavityParams c;
    c.volume = 0.004;
    c.portRadius = 0.02;
    c.portQ = 5.0;
    rig.drum.setCavity(c);
    rig.drum.hitMallet(-0.1, 0.5, 6.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "cavity lossy energy never rises (worst rise)", worstRise);
}

// A sealed cavity of stiffness K = rho_air c_air^2 / V raises the (0,1) mode
// of a clamped head (a kettledrum). Exact theory: modes J0(kr) - J0(kR), with
//   c^2 k^2 J0(kR) + (K / rho) * integral of the mode over the head = 0.
// The measured rise against an open head is compared with the theory's rise,
// which cancels the staircase edge's own small error.
void cavityRaisesTheFundamentalLikeTheory() {
    const double j01 = 2.404825557695773;
    auto p = smallDrum();
    p.t60 = 3.0;
    membrane::CavityParams c;
    c.volume = 0.004;
    const double K = c.airDensity * c.soundSpeed * c.soundSpeed / c.volume;
    const double R = p.radius, pi = 3.141592653589793;
    auto g = [&](double k) {
        const double x = k * R;
        const double integral = 2.0 * pi * R * R * besselJ(1, x) / x - pi * R * R * besselJ(0, x);
        return p.waveSpeed * p.waveSpeed * k * k * besselJ(0, x) + K / p.density * integral;
    };
    double lo = j01 / R, hi = 5.1356 / R; // the root lies between j01 and the first zero of J2
    for (int i = 0; i < 200; ++i) {
        const double m = 0.5 * (lo + hi);
        if ((g(m) > 0) == (g(lo) > 0)) lo = m; else hi = m;
    }
    const double theory = 0.5 * (lo + hi) * R / j01;
    auto pitch = [&](bool sealed) {
        Rig<double> rig(p);
        if (sealed) rig.drum.setCavity(c);
        rig.head.setPickup(0.1, 0.05);
        rig.head.strike(0.0, 0.0, 0.03);
        std::vector<double> y(48000);
        for (double& v : y) v = rig.drum.step();
        return goertzelPeak(y, membrane::idealFundamental(p.radius, p.waveSpeed) * (sealed ? theory : 1.0), p.sampleRate);
    };
    const double open = pitch(false), sealed = pitch(true);
    std::printf("      open %.2f Hz, sealed %.2f Hz: x%.4f, theory x%.4f\n", open, sealed, sealed / open, theory);
    check(std::fabs((sealed / open) / theory - 1.0) < 0.01, "cavity raises (0,1) as theory says, within 1%",
          (sealed / open) / theory - 1.0);
}

// Two identical heads on a sealed shell: the (0,1) splits in two. Moving
// opposite ways (u counts into the air on both) the volume stays put, so that
// mode rings at the open head's pitch; moving together, each head feels the
// air twice as stiff, so that one rises as theory says for 2K.
void twoHeadsSplitTheFundamental() {
    const double j01 = 2.404825557695773;
    auto p = smallDrum();
    p.t60 = 3.0;
    membrane::CavityParams c;
    c.volume = 0.004;
    const double K = 2.0 * c.airDensity * c.soundSpeed * c.soundSpeed / c.volume;
    const double R = p.radius, pi = 3.141592653589793;
    auto g = [&](double k) {
        const double x = k * R;
        const double integral = 2.0 * pi * R * R * besselJ(1, x) / x - pi * R * R * besselJ(0, x);
        return p.waveSpeed * p.waveSpeed * k * k * besselJ(0, x) + K / p.density * integral;
    };
    double lo = j01 / R, hi = 5.1356 / R;
    for (int i = 0; i < 200; ++i) {
        const double m = 0.5 * (lo + hi);
        if ((g(m) > 0) == (g(lo) > 0)) lo = m; else hi = m;
    }
    const double theory = 0.5 * (lo + hi) * R / j01;
    // The open head's (0,1), measured on this grid.
    Rig<double> open(p);
    open.head.setPickup(0.1, 0.05);
    open.head.strike(0.0, 0.0, 0.03);
    std::vector<double> y(48000);
    for (double& v : y) v = open.drum.step();
    const double f0 = goertzelPeak(y, membrane::idealFundamental(p.radius, p.waveSpeed), p.sampleRate);
    Rig<double> rig(p);
    membrane::CircularMembrane<double> bottom(p);
    rig.drum.setBottom(&bottom);
    rig.drum.setCavity(c);
    rig.head.setPickup(0.1, 0.05);
    rig.head.strike(0.0, 0.0, 0.03);
    for (double& v : y) v = rig.drum.step();
    const double apart = goertzelPeak(y, f0, p.sampleRate), together = goertzelPeak(y, f0 * theory, p.sampleRate);
    std::printf("      open %.2f Hz; two heads %.2f Hz (x%.4f) and %.2f Hz (x%.4f, theory x%.4f)\n", f0, apart, apart / f0, together,
                together / f0, theory);
    check(std::fabs(apart / f0 - 1.0) < 0.002, "two heads: the opposite-ways mode stays at the open pitch", apart / f0 - 1.0);
    check(std::fabs((together / f0) / theory - 1.0) < 0.01, "two heads: the together mode rises as theory says for 2K, within 1%",
          (together / f0) / theory - 1.0);
}

// Two lossless heads through the air, with everything on them: energy holds.
// The bottom head is tuned lower, on the top head's grid; in the second
// variant it carries the snares, the port is open and both heads stretch.
void twoHeadEnergyIsConserved() {
    for (int variant = 0; variant < 2; ++variant) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        if (variant == 1) p.stretchModulus = membrane::kMylarStretchModulus;
        auto pb = p;
        pb.waveSpeed = 120.0;
        Rig<double> rig(p);
        membrane::CircularMembrane<double> bottom(pb);
        bottom.configure(pb, rig.head.cells());
        rig.drum.setBottom(&bottom);
        membrane::CavityParams c;
        c.volume = 0.004;
        c.portQ = 0.0;
        if (variant == 1) {
            c.portRadius = 0.01;
            membrane::SnareParams sp;
            sp.t60 = 0.0;
            sp.hfDamping = 0.0;
            rig.drum.setSnaresBelow(true);
            rig.drum.setSnares(sp);
            membrane::MarbleParams m;
            m.settleTime = 0.0;
            m.rollingLoss = 1e12;
            rig.drum.setMarble(-0.4, 0.3, m);
            membrane::ActuatorParams a;
            a.q = 0.0;
            a.settleTime = 0.0;
            rig.drum.setActuator(0.4, -0.4, a);
        }
        rig.drum.setCavity(c);
        rig.drum.hitMallet(0.05, 0.0, 6.0);
        rig.drum.step();
        const double e0 = rig.drum.totalEnergy();
        double worst = 0.0, share = 0.0;
        int apart = 0;
        for (int n = 0; n < 20000; ++n) {
            rig.drum.step();
            worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
            share = std::max(share, p.density * bottom.energy() / e0);
            apart = std::max(apart, rig.drum.snares().apart());
        }
        check(worst < 1e-9, variant ? "two heads lossless drift, snares below, port, stretch, marble, actuator" : "two heads lossless drift",
              worst);
        check(share > 0.01, "the hit reaches the bottom head through the air (its peak share)", share);
        if (variant == 1) check(rig.drum.snaresOnBottom() && apart > 0, "the snares buzz on the bottom head (most apart)", apart);
    }
}

// No air, no coupling: the bottom head stays still.
void bottomHeadNeedsTheAir() {
    auto p = smallDrum();
    Rig<double> rig(p);
    membrane::CircularMembrane<double> bottom(p);
    rig.drum.setBottom(&bottom);
    rig.drum.hitMallet(0.2, 0.0, 4.0);
    double most = 0.0;
    for (int n = 0; n < 4000; ++n) {
        rig.drum.step();
        most = std::max(most, std::fabs(static_cast<double>(rig.drum.bottomOut())));
    }
    check(most == 0.0, "with no air the bottom head doesn't move", most);
}

void twoHeadLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.002;
    auto pb = p;
    pb.t60 = 2.0;
    Rig<double> rig(p);
    membrane::CircularMembrane<double> bottom(pb);
    rig.drum.setBottom(&bottom);
    membrane::CavityParams c;
    c.volume = 0.004;
    c.portRadius = 0.015;
    rig.drum.setCavity(c);
    rig.drum.setSnaresBelow(true);
    rig.drum.setSnares(membrane::SnareParams{});
    rig.drum.hitMallet(-0.3, 0.0, 4.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "two heads lossy energy never rises (worst rise)", worstRise);
}

// Float, hard hit, stretch, snares on the bottom: bounded. Then the bottom
// head goes away and comes back with the snares on it, ringing.
void twoHeadFloatStaysStable() {
    auto p = smallDrum();
    p.stretchModulus = membrane::kMylarStretchModulus;
    Rig<float> rig(p);
    membrane::CircularMembrane<float> bottom(p);
    rig.drum.setBottom(&bottom);
    membrane::CavityParams c;
    c.volume = 0.002;
    c.portRadius = 0.01;
    rig.drum.setCavity(c);
    rig.drum.setSnaresBelow(true);
    rig.drum.setSnares(membrane::SnareParams{});
    membrane::MalletParams hard;
    hard.stiffness = 1e10;
    rig.drum.hitMallet(0.0, 0.0, 10.0, hard);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 2; ++n) {
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y) && std::isfinite(rig.drum.bottomOut());
        peak = std::max(peak, std::fabs(y));
        if (n == 30000) rig.drum.setBottom(nullptr);   // the snares go to the top head
        if (n == 40000) rig.drum.setBottom(&bottom);   // and back below
    }
    check(finite && peak < 20.0f && rig.drum.snaresOnBottom(), "two heads float hard hits stay bounded (peak m/s)", peak);
}

// A free plate (a gong): no tension, bending only, a free edge.
membrane::MembraneParams freePlate() {
    membrane::MembraneParams p;
    p.radius = 0.1;
    p.waveSpeed = 0.0;
    p.freeEdge = true;
    p.bendingStiffness = 1.0;
    p.poisson = 0.33;
    p.density = 15.7; // 2 mm of bronze, kg/m^2
    p.t60 = 0.0;
    p.sampleRate = 192000.0;
    return p;
}

// The strongest frequency within +-band of `around` (Goertzel scan).
double peakWithin(const std::vector<double>& y, double around, double band, double rate) {
    double bestF = 0.0, bestP = -1.0;
    for (double f = (1.0 - band) * around; f <= (1.0 + band) * around; f += 0.0005 * around) {
        const double coeff = 2.0 * std::cos(2.0 * 3.141592653589793 * f / rate);
        double s1 = 0.0, s2 = 0.0;
        for (double x : y) { const double v = x + coeff * s1 - s2; s2 = s1; s1 = v; }
        const double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
        if (power > bestP) { bestP = power; bestF = f; }
    }
    return bestF;
}

// The free plate's lowest modes against Kirchhoff theory: lambda^2 for nu =
// 0.33 from the frequency equation (Leissa, Vibration of Plates, eq. 2.17),
// solved numerically: (2,0) 5.2620, (0,1) 9.0689, (3,0) 12.2439, (1,1) 20.5131;
// f = lambda^2 kappa / (2 pi a^2). A clamped edge would put (0,1) at 10.2158
// and have no (2,0) below it: the order alone shows the edge is free.
void plateModesMatchTheory() {
    auto p = freePlate();
    membrane::CircularMembrane<double> plate(p);
    plate.setPickup(0.55, 0.3);
    plate.strike(0.45, -0.25, 0.02);
    std::vector<double> y(static_cast<std::size_t>(0.4 * p.sampleRate));
    for (double& v : y) v = plate.step();
    const double unit = p.bendingStiffness / (2.0 * 3.141592653589793 * p.radius * p.radius);
    const double lambda2[4] = {5.2620, 9.0689, 12.2439, 20.5131};
    const char* name[4] = {"(2,0)", "(0,1)", "(3,0)", "(1,1)"};
    double worst = 0.0;
    std::printf("      plate on %d cells:", plate.cells());
    for (int m = 0; m < 4; ++m) {
        const double theory = lambda2[m] * unit, measured = peakWithin(y, theory, 0.04, p.sampleRate);
        std::printf(" %s %.1f/%.1f Hz", name[m], measured, theory);
        worst = std::max(worst, std::fabs(measured / theory - 1.0));
    }
    std::printf("\n");
    check(worst < 0.03, "free plate: the four lowest modes within 3% of theory (worst)", worst);
}

// Lossless plate, held by springy cords, struck by a mallet, with air under
// it and snares on it: energy holds.
void plateEnergyIsConserved() {
    for (int variant = 0; variant < 2; ++variant) {
        auto p = freePlate();
        p.sampleRate = 48000.0;
        p.radius = 0.2;
        p.suspension = 3.0;
        p.suspensionDamping = 0.0;
        Rig<double> rig(p);
        if (variant == 1) {
            membrane::CavityParams c;
            c.volume = 0.01;
            c.portQ = 0.0;
            rig.drum.setCavity(c);
            membrane::SnareParams sp;
            sp.t60 = 0.0;
            sp.hfDamping = 0.0;
            rig.drum.setSnares(sp);
        }
        rig.drum.hitMallet(0.3, 0.1, 5.0);
        rig.drum.step();
        const double e0 = rig.drum.totalEnergy();
        double worst = 0.0;
        for (int n = 0; n < 20000; ++n) {
            rig.drum.step();
            worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
        }
        check(worst < 1e-9, variant ? "plate lossless drift, with air and snares" : "plate lossless drift, mallet and cords", worst);
    }
}

void plateLossyEnergyNeverIncreases() {
    auto p = freePlate();
    p.sampleRate = 48000.0;
    p.radius = 0.2;
    p.t60 = 3.0;
    p.hfDamping = 0.002;
    p.suspension = 3.0;
    p.suspensionDamping = 0.5;
    Rig<double> rig(p);
    rig.drum.hitMallet(-0.2, 0.4, 5.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 40000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "plate lossy energy never rises (worst rise)", worstRise);
}

// A hit pushes the plate away as a whole; the cords bring it back: no drift,
// no lasting offset at the pickup.
void plateHangsStill() {
    auto p = freePlate();
    p.sampleRate = 48000.0;
    p.radius = 0.2;
    p.t60 = 20.0;
    p.suspension = 2.0;
    p.suspensionDamping = 0.3;
    Rig<double> rig(p);
    rig.drum.hitMallet(0.0, 0.0, 5.0);
    membrane::CircularMembrane<double>::Patch whole;
    rig.head.makeWholePatch(whole);
    double early = 0.0, late = 0.0;
    for (int n = 0; n < 48000 * 3; ++n) {
        rig.drum.step();
        const double u = std::fabs(rig.head.average(whole, membrane::CircularMembrane<double>::When::Now)); // the whole plate's rise
        if (n < 48000 / 2) early = std::max(early, u);
        if (n > 48000 * 5 / 2) late = std::max(late, u);
    }
    std::printf("      the plate's rise: %.3g mm in the first half second, %.3g mm after 2.5 s\n", early * 1e3, late * 1e3);
    check(late < 0.01 * early, "the cords bring a struck plate back (late / early rise)", late / early);
}

// A plate clamped at its centre, as on a stand: the held points never move,
// and energy holds with a mallet, snares (whose wires cross the centre), a
// marble on it and a bow at the edge, each step changing by the bow's work.
void heldPlateEnergyIsConserved() {
    auto p = freePlate();
    p.sampleRate = 48000.0;
    p.radius = 0.2;
    p.holdRadius = 0.025;
    Rig<double> rig(p);
    membrane::SnareParams sp;
    sp.t60 = 0.0;
    sp.hfDamping = 0.0;
    rig.drum.setSnares(sp);
    membrane::MarbleParams m;
    m.settleTime = 0.0;
    m.rollingLoss = 1e12;
    rig.drum.setMarble(0.02, 0.0, m); // on the held centre: the patch goes round it
    rig.drum.setBow(0.98, 0.0);
    rig.drum.hitMallet(0.3, 0.1, 5.0);
    rig.drum.bow(20.0, 0.3);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worst = 0.0, top = prev, still = 0.0;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.bow(20.0, 0.3);
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worst = std::max(worst, std::fabs(e - prev - rig.drum.bowing().work()));
        top = std::max(top, e);
        prev = e;
        still = std::max(still, rig.head.heldMotion());
    }
    check(still == 0.0 && rig.head.heldPoints() > 0, "a held plate's centre never moves (m)", still);
    check(worst / top < 1e-12, "held plate: energy = the bow's work, with mallet, snares and marble (worst step)", worst / top);
}

// Bowed at the edge, a plate on cords is dragged away whole (the bow just
// carries it); a held one can't be, so the bow has to make it ring.
void bowedHeldPlateRings() {
    double drift[2], ringing[2];
    for (int held = 0; held < 2; ++held) {
        auto p = freePlate();
        p.sampleRate = 48000.0;
        p.radius = 0.15;
        p.bendingStiffness = 1.5;
        p.density = 12.9;
        p.t60 = 12.0;
        if (held) p.holdRadius = 0.02;
        else p.suspension = 2.0;
        Rig<double> rig(p);
        rig.drum.setBow(0.98, 0.0);
        membrane::CircularMembrane<double>::Patch rim;
        rig.head.makePatch(-0.9, 0.0, 0.02, rim); // across from the bow
        double meanV = 0.0, ac = 0.0, top = 0.0;
        std::vector<double> v(48000);
        for (int n = 0; n < 48000 * 2; ++n) {
            rig.drum.bow(20.0, 0.3);
            const double before = rig.head.average(rim, membrane::CircularMembrane<double>::When::Now);
            rig.drum.step();
            const double vel = (rig.head.average(rim, membrane::CircularMembrane<double>::When::Now) - before) * p.sampleRate;
            if (n >= 48000) v[n - 48000] = vel;
            top = std::max(top, std::fabs(rig.head.average(rim, membrane::CircularMembrane<double>::When::Now)));
        }
        // Above 40 Hz only: the swing on the cords is not ringing.
        const double a1 = std::exp(-2.0 * 3.141592653589793 * 40.0 / p.sampleRate);
        double low = v[0];
        for (double x : v) {
            low = a1 * low + (1.0 - a1) * x;
            ac += (x - low) * (x - low) / v.size();
        }
        (void)meanV;
        drift[held] = top;
        ringing[held] = std::sqrt(ac);
    }
    std::printf("      bowed at the edge: on cords it moves %.3g mm, ringing (above 40 Hz) %.3g m/s; held, %.3g mm, ringing %.3g m/s\n", drift[0] * 1e3,
                ringing[0], drift[1] * 1e3, ringing[1]);
    check(drift[1] < 0.2 * drift[0] && ringing[1] > ringing[0], "a held plate isn't dragged away, and rings more (ringing ratio)",
          ringing[1] / ringing[0]);
}

// The tam-tam's in-plane stress (von Karman, AiryStress.h): energy holds
// with it on, a hard mallet and the cords, on a fine and a coarse stress grid.
// A medium hit keeps psi within its band, so the energy holds exactly; a hard
// one is held to the band, which only ever takes energy away.
void vonKarmanEnergyIsConserved() {
    for (int coarse : {1, 2})
        for (double speed : {1.0, 8.0}) {
            auto p = freePlate();
            p.sampleRate = 48000.0;
            p.radius = 0.2;
            p.suspension = 3.0;
            p.suspensionDamping = 0.0;
            p.stretchModulus = 100e9 / 8600.0; // bronze, E / rho
            p.stressCoarsening = coarse;
            Rig<double> rig(p);
            membrane::MalletParams hard;
            hard.stiffness = 1e9;
            hard.mass = 0.3;
            rig.drum.hitMallet(0.3, 0.1, speed, hard);
            rig.drum.step();
            const double e0 = rig.drum.totalEnergy();
            double worst = 0.0, rise = 0.0, prev = e0, stretch = 0.0, top = 0.0, off = 0.0;
            for (int n = 0; n < 12000; ++n) {
                rig.drum.step();
                const double e = rig.drum.totalEnergy();
                worst = std::max(worst, std::fabs(e - e0) / e0);
                rise = std::max(rise, (e - prev) / e0);
                prev = e;
                stretch = std::max(stretch, rig.head.stretchEnergy() / e0);
                if (n % 16 == 0) {
                    const double root = std::sqrt(2.0 * rig.head.stressEnergyNow());
                    top = std::max(top, root);
                    off = std::max(off, std::fabs(rig.head.stretchVariable() - root));
                }
            }
            std::printf("      stress grid 1/%d, %.0f m/s: up to %.1f%% of the energy in the stretch, %.2f%% taken by psi's band, psi within %.1f%%\n",
                        coarse, speed, 100.0 * stretch, 100.0 * worst, 100.0 * off / top);
            if (speed < 2.0)
                check(worst < 1e-9 && stretch > 1e-3, coarse == 1 ? "von Karman plate: energy holds, fine stress grid"
                                                                  : "von Karman plate: energy holds, stress on a grid 2x coarser",
                      worst);
            else
                check(rise < 1e-9 && off < 0.03 * top, coarse == 1 ? "von Karman plate hit hard: energy never rises, psi tracks (fine grid)"
                                                                   : "von Karman plate hit hard: energy never rises, psi tracks (2x coarser)",
                      off / top);
        }
}

// A gentle hit hardly stretches the plate: it sounds as the linear plate does.
void vonKarmanGentleIsLinear() {
    auto p = freePlate();
    p.sampleRate = 48000.0;
    p.radius = 0.2;
    p.t60 = 5.0;
    auto q = p;
    q.stretchModulus = 100e9 / 8600.0;
    // The stress gets a little headroom in the grid: give the linear plate the same grid.
    while (membrane::CircularMembrane<double>::cellsFor(p) > membrane::CircularMembrane<double>::cellsFor(q)) p.gridScale *= 1.001;
    membrane::CircularMembrane<double> lin(p), vk(q);
    lin.strike(0.3, 0.1, 0.02, 1e-4);
    vk.strike(0.3, 0.1, 0.02, 1e-4);
    double diff = 0.0, ref = 0.0;
    for (int n = 0; n < 24000; ++n) {
        const double a = lin.step(), b = vk.step();
        diff += (a - b) * (a - b);
        ref += a * a;
    }
    check(std::sqrt(diff / ref) < 1e-3, "von Karman plate: a gentle hit sounds as the linear one (rms difference)", std::sqrt(diff / ref));
}

void plateFloatStaysStable() {
    auto p = freePlate();
    p.sampleRate = 48000.0;
    p.radius = 0.3;
    p.bendingStiffness = 2.0;
    p.t60 = 10.0;
    p.hfDamping = 0.0005;
    p.suspension = 2.0;
    Rig<float> rig(p);
    membrane::MalletParams hard;
    hard.stiffness = 1e10;
    hard.mass = 0.2;
    rig.drum.hitMallet(0.7, 0.0, 10.0, hard);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 20.0f, "plate float hard hits stay bounded (peak m/s)", peak);
}

// A ported cavity behind a heavy (near rigid) head is a Helmholtz resonator:
// f = (c / 2 pi) sqrt(S / (V L_eff)), L_eff = L + 1.7 r.
void portMatchesHelmholtz() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.density = 1e3; // tension rises with it, so the head is a stiff wall to the air
    Rig<double> rig(p);
    membrane::CavityParams c;
    c.volume = 0.02;
    c.portRadius = 0.02;
    c.portLength = 0.01;
    c.portQ = 0.0;
    rig.drum.setCavity(c);
    const double pi = 3.141592653589793, S = pi * c.portRadius * c.portRadius;
    const double helmholtz = c.soundSpeed / (2.0 * pi) * std::sqrt(S / (c.volume * (c.portLength + 1.7 * c.portRadius)));
    membrane::MalletParams heavy;
    heavy.mass = 5.0;
    rig.drum.hitMallet(0.0, 0.0, 2.0, heavy);
    std::vector<double> v(48000);
    for (double& x : v) { rig.drum.step(); x = rig.drum.cavity().portVelocity(); }
    const double measured = goertzelPeak(v, 1.1 * helmholtz, p.sampleRate); // off-centre: the scan must find it
    std::printf("      port %.2f Hz, Helmholtz %.2f Hz\n", measured, helmholtz);
    check(std::fabs(measured / helmholtz - 1.0) < 0.02, "port rings at the Helmholtz frequency, within 2%",
          measured / helmholtz - 1.0);
}

// Float, hard hit, a small stiff cavity and a port, with stretch: bounded.
void cavityFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.stretchModulus = 4.0 * kMylar;
    Rig<float> rig(p);
    membrane::CavityParams c;
    c.volume = 0.0005; // a very stiff air spring
    c.portRadius = 0.01;
    c.portQ = 0.0;
    rig.drum.setCavity(c);
    membrane::MalletParams hard;
    hard.stiffness = 1e10;
    rig.drum.hitMallet(0.0, 0.0, 10.0, hard);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 4; ++n) {
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y) && std::isfinite(rig.drum.cavity().portVelocity());
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 20.0f, "cavity float hard hit stays bounded (peak m/s)", peak);
}

// A marble held in place (no rolling) conserves the whole scene's energy,
// gravity included, as it rattles: alone, and with a sealed cavity.
void marbleEnergyIsConserved() {
    for (bool air : {false, true}) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        Rig<double> rig(p);
        if (air) {
            membrane::CavityParams c;
            c.volume = 0.004;
            rig.drum.setCavity(c);
        }
        membrane::MarbleParams m;
        m.settleTime = 0.0;
        m.rollingLoss = 1e12; // held in place
        rig.drum.setMarble(-0.4, 0.3, m);
        rig.drum.hitMallet(0.4, -0.2, 5.0);
        rig.drum.step();
        const double e0 = rig.drum.totalEnergy();
        double worst = 0.0;
        int leaves = 0;
        bool was = true;
        for (int n = 0; n < 20000; ++n) {
            rig.drum.step();
            worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
            const bool touching = rig.drum.marble().inContact();
            if (was && !touching) ++leaves;
            was = touching;
        }
        std::printf("      the marble left the head %d times\n", leaves);
        check(worst < 1e-9, air ? "marble lossless energy drift, with a cavity" : "marble lossless energy drift (held in place)",
              worst);
    }
}

// Rolling moves the patch between steps, which is not exactly
// energy-conserving; with the drum's losses, energy must still only fall
// (to within a little) and end far lower.
void marbleRollingLossyEnergy() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.002;
    Rig<double> rig(p);
    membrane::MarbleParams m;
    m.settleTime = 0.0;
    rig.drum.setMarble(0.2, 0.1, m);
    rig.drum.hitMallet(-0.3, 0.2, 6.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    double travelled = 0.0, x0 = rig.drum.marble().x(), y0 = rig.drum.marble().y();
    for (int n = 0; n < 48000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
        travelled = std::max(travelled, std::hypot(rig.drum.marble().x() - x0, rig.drum.marble().y() - y0));
    }
    std::printf("      the marble moved up to %.2g radii from where it started\n", travelled);
    check(worstRise < 1e-6, "rolling marble: energy rises at most a trace (worst rise)", worstRise);
    // The mallet flies off with its energy (kept in the total): look at the drum's.
    const double drum0 = e0 - rig.drum.malletEnergy(), drumEnd = prev - rig.drum.malletEnergy();
    check(drumEnd < 0.1 * drum0, "rolling marble: the drum's energy decays (final / initial)", drumEnd / drum0);
}

// At rest the contact carries the marble's weight: K eta^1.5 = M g.
void marbleRestsOnItsWeight() {
    auto p = smallDrum();
    p.t60 = 0.1; // settled within the second
    p.hfDamping = 0.002;
    Rig<double> rig(p);
    membrane::MarbleParams m;
    rig.drum.setMarble(0.3, 0.0, m);
    for (int n = 0; n < 48000; ++n) rig.drum.step();
    const auto& b = rig.drum.marble();
    const double eta = b.height() - rig.head.average(b.patch(), membrane::CircularMembrane<double>::When::Now);
    const double force = m.stiffness * std::pow(std::max(eta, 0.0), m.exponent);
    std::printf("      contact force %.5f N, weight %.5f N\n", force, m.mass * m.gravity);
    check(std::fabs(force / (m.mass * m.gravity) - 1.0) < 1e-3, "marble at rest: contact carries its weight", force);
}

// A hard hit throws the marble off and it lands again (a rattle); a soft
// one leaves it sitting.
void marbleRattles() {
    auto leaves = [](double speed) {
        auto p = smallDrum();
        p.t60 = 1.0;
        Rig<double> rig(p);
        rig.drum.setMarble(-0.3, 0.2);
        for (int n = 0; n < 4800; ++n) rig.drum.step(); // settle
        rig.drum.hitMallet(0.4, 0.0, speed);
        int count = 0;
        bool was = true;
        for (int n = 0; n < 24000; ++n) {
            rig.drum.step();
            const bool touching = rig.drum.marble().inContact();
            if (was && !touching) ++count;
            was = touching;
        }
        return count;
    };
    const int hard = leaves(5.0), soft = leaves(0.0005);
    std::printf("      leaves the head: %d times after a 5 m/s hit, %d after 0.5 mm/s\n", hard, soft);
    check(hard > 3, "a hard hit makes the marble rattle (times it leaves)", hard);
    check(soft == 0, "a very soft hit leaves it sitting", soft);
}

// The slope pushes the marble downhill: on a head pressed into a bowl
// (deepest at the centre), a marble off-centre starts towards the centre.
void marbleRollsDownhill() {
    const double j01 = 2.404825557695773;
    auto p = smallDrum();
    p.t60 = 0.0;
    Rig<double> rig(p);
    rig.head.setShape([&](double x, double y) {
        const double r = std::hypot(x, y);
        return r < 1.0 ? 2e-3 * besselJ(0, j01 * r) : 0.0;
    });
    membrane::MarbleParams m;
    m.settleTime = 0.0;
    m.rollingLoss = 0.0;
    rig.drum.setMarble(0.5, 0.0, m);
    for (int n = 0; n < 20; ++n) rig.drum.step();
    std::printf("      after 20 samples: x %.6f (started at 0.5)\n", rig.drum.marble().x());
    check(rig.drum.marble().x() < 0.5 && std::fabs(rig.drum.marble().y()) < 1e-9, "marble rolls downhill, towards the centre",
          rig.drum.marble().x());
}

// Float, hard hits, a rolling marble with a cavity and stretch, 4 s:
// finite, bounded, and the marble never leaves the head's area.
void marbleFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.stretchModulus = kMylar;
    Rig<float> rig(p);
    membrane::CavityParams c;
    c.volume = 0.004;
    c.portRadius = 0.01;
    rig.drum.setCavity(c);
    membrane::MarbleParams m;
    m.rollingLoss = 0.0;
    rig.drum.setMarble(0.6, 0.3, m);
    float peak = 0.0f;
    bool finite = true;
    double furthest = 0.0;
    for (int n = 0; n < 48000 * 4; ++n) {
        if (n % 24000 == 0) rig.drum.hitMallet(0.0, 0.0, 10.0);
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y) && std::isfinite(rig.drum.marble().height());
        peak = std::max(peak, std::fabs(y));
        furthest = std::max(furthest, std::hypot(rig.drum.marble().x(), rig.drum.marble().y()));
    }
    std::printf("      furthest from the centre: %.3f radii\n", furthest);
    check(finite && peak < 20.0f && furthest <= membrane::Marble<float>::kEdge + 1e-9,
          "marble float run stays bounded and on the head", peak);
}

// Tilted 10 degrees, a marble on a quiet head rolls downhill as a rolling
// ball should, a = (5/7) g sin(tilt), then rests against the rim.
void marbleRollsOnATilt() {
    const double pi = 3.141592653589793, tilt = 10.0 * pi / 180.0;
    auto p = smallDrum();
    p.t60 = 0.5;
    Rig<double> rig(p);
    membrane::MarbleParams m;
    m.settleTime = 0.0;
    m.rollingLoss = 0.0;
    m.tilt = tilt;
    m.tiltDirection = 0.0; // downhill along +x
    rig.drum.setMarble(0.0, 0.0, m);
    for (int n = 0; n < 4800; ++n) rig.drum.step(); // 0.1 s
    const double rolled = rig.drum.marble().x() * p.radius;
    const double theory = 0.5 * (5.0 / 7.0) * m.gravity * std::sin(tilt) * 0.1 * 0.1;
    std::printf("      rolled %.3f mm in 0.1 s, rolling ball %.3f mm\n", 1e3 * rolled, 1e3 * theory);
    check(std::fabs(rolled / theory - 1.0) < 0.02, "a tilted drum rolls the marble downhill, within 2%", rolled / theory);
    for (int n = 0; n < 48000 * 2; ++n) rig.drum.step();
    check(rig.drum.marble().x() > 0.9 * membrane::Marble<double>::kEdge, "and it ends against the low side of the rim",
          rig.drum.marble().x());
}

// The voice-coil actuator: with no drive and no suspension loss, the whole
// scene's energy is conserved, here with a mallet, a marble held in place
// and a sealed cavity too (three contacts and the air, solved together).
void actuatorEnergyIsConserved() {
    for (bool everything : {false, true}) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        Rig<double> rig(p);
        membrane::ActuatorParams a;
        a.q = 0.0;
        a.settleTime = 0.0;
        a.preload = 0.0005; // the spring pushes it in: it oscillates against the head
        rig.drum.setActuator(0.3, 0.3, a);
        if (everything) {
            membrane::CavityParams c;
            c.volume = 0.004;
            rig.drum.setCavity(c);
            membrane::MarbleParams m;
            m.settleTime = 0.0;
            m.rollingLoss = 1e12;
            rig.drum.setMarble(-0.4, 0.3, m);
            rig.drum.hitMallet(0.3, -0.3, 4.0);
        }
        rig.drum.step();
        const double e0 = rig.drum.totalEnergy();
        double worst = 0.0;
        for (int n = 0; n < 20000; ++n) {
            rig.drum.step();
            worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
        }
        check(worst < 1e-9, everything ? "actuator lossless drift, with mallet, marble and air" : "actuator lossless energy drift",
              worst);
    }
}

void actuatorLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.002;
    Rig<double> rig(p);
    membrane::ActuatorParams a;
    a.settleTime = 0.0;
    rig.drum.setActuator(0.3, 0.3, a);
    rig.drum.hitMallet(-0.3, 0.0, 4.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "actuator lossy energy never rises (worst rise)", worstRise);
}

// Drive a sine through the actuator: pressed firmly on, it stays in contact
// and the head sounds at the drive frequency; pressed lightly and driven hard,
// it leaves the head and slaps back about once a cycle; held off with a gap,
// it touches only when driven hard enough.
struct Driven { int leaves; bool everTouched; double peakHz; };
Driven driveActuator(double preload, double force, double hz) {
    auto p = smallDrum();
    p.t60 = 1.0;
    Rig<double> rig(p);
    membrane::ActuatorParams a;
    a.preload = preload;
    rig.drum.setActuator(0.3, 0.2, a);
    for (int n = 0; n < 4800; ++n) rig.drum.step(); // settle the preload
    Driven d{0, false, 0.0};
    bool was = rig.drum.actuator().inContact();
    std::vector<double> y(24000);
    for (std::size_t n = 0; n < y.size(); ++n) {
        rig.drum.drive(force * std::sin(2.0 * 3.141592653589793 * hz * double(n) / p.sampleRate));
        y[n] = rig.drum.step();
        const bool touching = rig.drum.actuator().inContact();
        if (was && !touching) ++d.leaves;
        d.everTouched = d.everTouched || touching;
        was = touching;
    }
    d.peakHz = goertzelPeak(y, hz, p.sampleRate);
    return d;
}

void actuatorDrivesTheHead() {
    const Driven firm = driveActuator(0.002, 0.5, 200.0);
    const Driven slap = driveActuator(0.00002, 5.0, 80.0);
    const Driven gapQuiet = driveActuator(-0.001, 0.0, 80.0);
    const Driven gapHard = driveActuator(-0.001, 20.0, 80.0);
    std::printf("      firm: %d leaves, head at %.1f Hz; light + hard: %d leaves in 40 cycles; gap: %s / %s\n", firm.leaves,
                firm.peakHz, slap.leaves, gapQuiet.everTouched ? "touches" : "never touches",
                gapHard.everTouched ? "touches when driven" : "never touches when driven");
    check(firm.leaves == 0 && std::fabs(firm.peakHz / 200.0 - 1.0) < 0.002, "firmly pressed: stays on, plays the drive", firm.peakHz);
    check(slap.leaves >= 30, "lightly pressed, driven hard: leaves and slaps back about once a cycle", slap.leaves);
    check(!gapQuiet.everTouched && gapHard.everTouched, "held off with a gap: touches only when driven", gapHard.everTouched);
}

void actuatorFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.stretchModulus = kMylar;
    Rig<float> rig(p);
    membrane::ActuatorParams a;
    a.preload = -0.0005;
    rig.drum.setActuator(0.0, 0.0, a);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 2; ++n) {
        rig.drum.drive((n / 120) % 2 ? 30.0 : -30.0); // a hard square wave
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 50.0f, "actuator float hard square drive stays bounded (peak m/s)", peak);
}

// The bow: friction with true sticking. With a lossless head, the head's
// energy changes each step by exactly the work the bow did on it, alone and
// with a mallet, a marble, an actuator and the air all solved together.
void bowEnergyBalances() {
    for (bool everything : {false, true}) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        Rig<double> rig(p);
        rig.drum.setBow(0.4, 0.2);
        if (everything) {
            membrane::CavityParams c;
            c.volume = 0.004;
            rig.drum.setCavity(c);
            membrane::MarbleParams m;
            m.settleTime = 0.0;
            m.rollingLoss = 1e12;
            rig.drum.setMarble(-0.4, 0.3, m);
            membrane::ActuatorParams a;
            a.q = 0.0;
            a.settleTime = 0.0;
            rig.drum.setActuator(0.0, -0.5, a);
            rig.drum.hitMallet(0.3, -0.3, 4.0);
        }
        rig.drum.bow(1.0, 0.2);
        rig.drum.step();
        double prev = rig.drum.totalEnergy(), worst = 0.0, top = prev, work = 0.0;
        int slips = 0;
        bool was = rig.drum.bowing().sticking();
        for (int n = 0; n < 20000; ++n) {
            rig.drum.bow(1.0, 0.2);
            rig.drum.step();
            const double e = rig.drum.totalEnergy();
            worst = std::max(worst, std::fabs(e - prev - rig.drum.bowing().work()));
            work += rig.drum.bowing().work();
            top = std::max(top, e);
            prev = e;
            const bool sticks = rig.drum.bowing().sticking();
            if (was && !sticks) ++slips;
            was = sticks;
        }
        std::printf("      %s: bow did %.3g J, head peaked at %.3g J, %d slips in %.2f s\n", everything ? "with everything" : "alone",
                    work, top, slips, 20000 / p.sampleRate);
        check(worst / top < 1e-12, everything ? "bow energy = its work, with mallet, marble, actuator and air (worst step)"
                                              : "bow energy = its work, each step (worst step)",
              worst / top);
    }
}

// Bowed steadily, the head settles into stick-slip and keeps sounding. What
// you hear (its main frequency, and how much of the time the bow grips) is the
// same at 48 and 96 kHz: the rod keeps it from depending on the grid.
struct Bowed { double early, late, stuck, peakHz; };
Bowed bowSteadily(double force, double velocity, double rate) {
    auto p = smallDrum();
    p.t60 = 1.0;
    p.sampleRate = rate;
    Rig<double> rig(p);
    rig.drum.setBow(0.0, 0.0);
    const int total = int(1.5 * rate);
    std::vector<double> y;
    int stuck = 0;
    for (int n = 0; n < total; ++n) {
        rig.drum.bow(force, velocity);
        y.push_back(rig.drum.step());
        if (n >= total / 3) stuck += rig.drum.bowing().sticking();
    }
    auto rmsOf = [&](int from, int to) {
        double s = 0.0;
        for (int n = from; n < to; ++n) s += y[n] * y[n];
        return std::sqrt(s / (to - from));
    };
    double bestF = 0.0, bestP = 0.0;
    for (double f = 50.0; f < 5000.0; f *= 1.002) {
        const double w = 2.0 * 3.141592653589793 * f / rate, c = 2.0 * std::cos(w);
        double s1 = 0.0, s2 = 0.0;
        for (int n = total / 3; n < total; ++n) { const double v = y[n] + c * s1 - s2; s2 = s1; s1 = v; }
        const double power = s1 * s1 + s2 * s2 - c * s1 * s2;
        if (power > bestP) { bestP = power; bestF = f; }
    }
    return {rmsOf(total / 3, 2 * total / 3), rmsOf(2 * total / 3, total), double(stuck) / (total - total / 3), bestF};
}

void bowSustainsATone() {
    for (double force : {0.5, 2.0, 8.0}) {
        const Bowed a = bowSteadily(force, 0.2, 48000.0), b = bowSteadily(force, 0.2, 96000.0);
        std::printf("      %.1f N at 0.2 m/s: %.0f Hz, stuck %.0f%% of the time (96 kHz: %.0f Hz, %.0f%%); level %.3g then %.3g m/s\n",
                    force, a.peakHz, 100 * a.stuck, b.peakHz, 100 * b.stuck, a.early, a.late);
        check(std::fabs(a.late / a.early - 1.0) < 0.1 && a.late > 0.01, "steady bowing keeps the drum sounding", a.late / a.early);
        check(std::fabs(b.peakHz / a.peakHz - 1.0) < 0.08 && std::fabs(b.stuck - a.stuck) < 0.05,
              "bowed tone and grip the same at 48 and 96 kHz", b.peakHz / a.peakHz);
    }
}

// No force: the bow is lifted and does nothing. Held still and pressed on, it
// only takes energy out.
void bowWithoutForceIsSilentAndHeldBowDamps() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.hfDamping = 0.0;
    Rig<double> rig(p);
    rig.drum.setBow(0.3, 0.0);
    double peak = 0.0;
    for (int n = 0; n < 2000; ++n) {
        rig.drum.bow(0.0, 0.5);
        peak = std::max(peak, std::fabs(rig.drum.step()));
    }
    check(peak == 0.0, "a bow with no force makes no sound", peak);

    rig.drum.hitMallet(-0.3, 0.2, 4.0);
    rig.drum.step();
    const double e0 = rig.drum.totalEnergy();
    double prev = e0, worstRise = 0.0;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.bow(0.5, 0.0);
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "a bow held still never adds energy (it grips or slides)", worstRise);
}

void bowFloatStaysStable() {
    auto p = smallDrum();
    p.t60 = 0.0;
    p.stretchModulus = kMylar;
    Rig<float> rig(p);
    rig.drum.setBow(0.5, 0.3);
    float peak = 0.0f;
    bool finite = true;
    for (int n = 0; n < 48000 * 2; ++n) {
        rig.drum.bow(30.0, (n / 4000) % 2 ? 2.0 : -2.0); // hard, fast, changing direction
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 50.0f, "bow float hard bowing stays bounded (peak m/s)", peak);
}

// What the plugin relies on: after reserve(), reconfiguring (to any grid that
// fits), hitting, changing decay and stepping never touch the heap.
void realTimePathDoesNotAllocate() {
    auto big = smallDrum();
    big.radius = 0.2;
    big.waveSpeed = 80.0;
    big.bendingStiffness = 0.2;
    big.stretchModulus = 5e6;
    membrane::CircularMembrane<float> d(big);
    d.reserve(membrane::CircularMembrane<float>::gridSideFor(big));
    membrane::Drum<float> drum(d);
    drum.reserve(membrane::CircularMembrane<float>::gridSideFor(big));
    membrane::CavityParams air;
    air.volume = 0.01;
    air.portRadius = 0.02;

    auto small = smallDrum();
    small.hfDamping = 0.002;
    small.stretchModulus = 5e6; // stretch without stiffness: the other update
    membrane::MalletParams wide;
    wide.width = 0.05;
    const long before = g_allocations.load();
    for (int round = 0; round < 3; ++round) {
        d.configure(round == 1 ? small : big);
        drum.setHead(d); // a new grid: patches on the old one are gone
        air.volume = round == 2 ? 0.0 : 0.01;
        drum.setCavity(air);
        drum.setMarble(0.2 * round - 0.3, 0.1);
        drum.setActuator(0.1, -0.4);
        drum.drive(1.0);
        drum.setBow(-0.2 * round, 0.3);
        membrane::SnareParams wires;
        wires.strands = 4 + 8 * round;
        drum.setSnares(wires);
        drum.setShell(membrane::shellOf(round == 1 ? membrane::ShellMaterial::Brass : membrane::ShellMaterial::Maple, 0.004, 0.1));
        drum.bow(1.0, 0.3);
        drum.hitMallet(0.3, 0.1, 2.0);
        for (int n = 0; n < 2000; ++n) drum.step();
        d.setT60(0.5);
        drum.hitMallet(-0.6, 0.2, 4.0, wide);
        d.strike(0.1, 0.1);
        for (int n = 0; n < 2000; ++n) drum.step();
        drum.reset();
    }
    const long made = g_allocations.load() - before;
    check(made == 0, "no allocations after reserve() (count)", static_cast<double>(made));
}

// setT60 on a ringing head changes the decay from then on, and matches a head
// configured with that t60 from the start when applied before any step.
// t60 is the time to fall by 60 dB: the energy (amplitude squared) is down
// by 60 dB after t60, with no other loss.
void t60IsSixtyDecibels() {
    auto p = smallDrum();
    p.t60 = 0.25;
    p.hfDamping = 0.0;
    membrane::CircularMembrane<double> d(p);
    d.strike(0.3, 0.1, 0.03);
    d.step();
    const double e0 = d.energy();
    const int steps = static_cast<int>(p.t60 * p.sampleRate);
    for (int n = 0; n < steps; ++n) d.step();
    const double db = 10.0 * std::log10(d.energy() / e0);
    check(std::fabs(db + 60.0) < 0.5, "after t60 the head is 60 dB down (dB)", db);
}

void setT60MatchesConfigure() {
    auto p = smallDrum();
    p.t60 = 0.4;
    membrane::CircularMembrane<double> a(p);
    auto q = p;
    q.t60 = 3.0;
    membrane::CircularMembrane<double> b(q);
    b.setT60(0.4);
    membrane::Drum<double> da(a), db(b);
    da.hitMallet(0.2, 0.0, 2.0);
    db.hitMallet(0.2, 0.0, 2.0);
    double worst = 0.0;
    for (int n = 0; n < 5000; ++n) worst = std::max(worst, std::fabs(da.step() - db.step()));
    check(worst == 0.0, "setT60 matches configure (max sample difference)", worst);
}

// However small the drum is for the sample rate, the grid is never finer than
// the stability limit: output stays finite, down to a drum with no points at
// all. (clap-validator found a 30 cm head blowing up at 1234.57 Hz.)
void tinyGridsStayStable() {
    bool finite = true;
    double worstCourant = 0.0;
    for (double rate : {500.0, 1000.0, 1234.57, 2000.0, 4000.0, 8000.0}) {
        for (double radius : {0.05, 0.15, 0.3}) {
            for (double kappa : {0.0, 1.0}) {
                membrane::MembraneParams p;
                p.radius = radius;
                p.sampleRate = rate;
                p.t60 = 0.0;
                p.bendingStiffness = kappa;
                membrane::CircularMembrane<float> d(p);
                // One cell across has no point inside the circle, so nothing is
                // updated and the limit does not apply; any drum with points obeys it.
                if (d.interiorPoints() > 0) worstCourant = std::max(worstCourant, d.courant());
                membrane::Drum<float> drum(d);
                drum.hitMallet(0.4, 0.0, 5.0);
                d.strike(0.0, 0.0, 0.05);
                for (int n = 0; n < int(rate) * 2; ++n) finite = finite && std::isfinite(drum.step());
            }
        }
    }
    check(finite, "tiny grids at very low sample rates stay finite", finite ? 1.0 : 0.0);
    check(worstCourant <= 1.0 / std::sqrt(2.0) + 1e-12, "Courant never above 1/sqrt(2) on a drum with points", worstCourant);
}

// retune() keeps the grid and changes the coefficients. Retuned before any
// step it matches a head built for the new settings on that grid; retuned to
// the same settings mid-ring it changes nothing; past the stability limit it
// refuses and leaves the head as it was.
void retuneKeepsTheGrid() {
    auto p1 = smallDrum();
    auto p2 = p1;
    p2.waveSpeed = p1.waveSpeed * 1.2; // allows fewer cells
    p2.radius = p1.radius * 1.1;
    p2.hfDamping = 2e-3;
    p2.bendingStiffness = 0.5;
    const int cells = membrane::CircularMembrane<double>::cellsFor(p2);
    membrane::CircularMembrane<double> a(p1), b(p1);
    a.configure(p2, cells);
    b.configure(p1, cells);
    const bool ok = b.retune(p2);
    membrane::Drum<double> da(a), db(b);
    da.hitMallet(0.3, 0.1, 2.0);
    db.hitMallet(0.3, 0.1, 2.0);
    double worst = 0.0;
    for (int n = 0; n < 4000; ++n) worst = std::max(worst, std::fabs(da.step() - db.step()));
    check(ok && worst == 0.0, "retune matches configure on the same grid (max difference)", worst);

    membrane::CircularMembrane<double> c(p1), d(p1);
    membrane::Drum<double> dc(c), dd(d);
    dc.hitMallet(0.3, 0.1, 2.0);
    dd.hitMallet(0.3, 0.1, 2.0);
    for (int n = 0; n < 1000; ++n) { dc.step(); dd.step(); }
    d.retune(p1); // mid-contact: the mallet carries on, its patch is on the same grid
    worst = 0.0;
    for (int n = 0; n < 4000; ++n) worst = std::max(worst, std::fabs(dc.step() - dd.step()));
    check(worst == 0.0, "retune to the same settings mid-ring changes nothing", worst);

    auto tooFast = p1;
    tooFast.waveSpeed = p1.waveSpeed * 1.5;
    const double h = d.gridSpacing();
    const bool refused = !d.retune(tooFast);
    check(refused && d.gridSpacing() == h && d.params().waveSpeed == p1.waveSpeed,
          "retune past the stability limit is refused", refused ? 1.0 : 0.0);

    bool threw = false;
    try { d.configure(p1, membrane::CircularMembrane<double>::cellsFor(p1) + 1); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "configure refuses a grid finer than the limit", threw ? 1.0 : 0.0);
}

// resampleFrom() onto an identical grid is an exact copy: the copy then plays
// on sample for sample. Onto a different grid it keeps the ringing and does
// not add energy beyond what interpolation can.
void resampleCarriesTheRing() {
    auto p = smallDrum();
    p.t60 = 2.0;
    membrane::CircularMembrane<double> a(p), b(p);
    membrane::Drum<double> da(a);
    da.hitMallet(0.3, 0.1, 2.0);
    for (int n = 0; n < 2000; ++n) da.step();
    b.resampleFrom(a);
    double worst = 0.0;
    for (int n = 0; n < 4000; ++n) worst = std::max(worst, std::fabs(da.step() - b.step()));
    check(!da.malletActive() && worst == 0.0, "resample onto the same grid is exact (max difference)", worst);

    // Same head, a coarser grid: energy is about the same.
    const int cells = membrane::CircularMembrane<double>::cellsFor(p);
    membrane::CircularMembrane<double> coarse(p);
    coarse.configure(p, cells * 3 / 4);
    coarse.resampleFrom(a);
    const double ratio = coarse.energy() / a.energy();
    check(ratio > 0.7 && ratio < 1.1, "resample to a 3/4 grid keeps the energy (ratio)", ratio);
}

// Snare wires: lossless head and wires, energy conserved through the touches
// leaving and landing, alone and with everything else on the head (stretch,
// air, mallet over the wires, marble, actuator, bow).
void snareEnergyIsConserved() {
    for (int variant = 0; variant < 3; ++variant) {
        auto p = smallDrum();
        p.t60 = 0.0;
        p.hfDamping = 0.0;
        if (variant == 2) p.stretchModulus = membrane::kMylarStretchModulus;
        Rig<double> rig(p);
        membrane::SnareParams sp;
        sp.t60 = 0.0;
        sp.hfDamping = 0.0;
        rig.drum.setSnares(sp);
        if (variant >= 1) {
            membrane::CavityParams c;
            c.volume = 0.004;
            c.portRadius = variant == 1 ? 0.0 : 0.01;
            c.portQ = 0.0;
            rig.drum.setCavity(c);
            membrane::MarbleParams m;
            m.settleTime = 0.0;
            m.rollingLoss = 1e12;
            rig.drum.setMarble(-0.4, 0.3, m);
            membrane::ActuatorParams a;
            a.q = 0.0;
            a.settleTime = 0.0;
            rig.drum.setActuator(0.4, -0.4, a);
        }
        rig.drum.hitMallet(0.05, 0.0, 4.0); // on the wires
        rig.drum.step();
        const double e0 = rig.drum.totalEnergy();
        double worst = 0.0;
        int apart = 0;
        for (int n = 0; n < 20000; ++n) {
            rig.drum.step();
            worst = std::max(worst, std::fabs(rig.drum.totalEnergy() - e0) / e0);
            apart = std::max(apart, rig.drum.snares().apart());
        }
        const char* name[] = {"snares lossless energy drift (relative)", "snares lossless drift, with air, marble, actuator",
                              "snares lossless drift, with stretch and a port too"};
        check(worst < 1e-9 && apart > 0, name[variant], worst);
    }
}

void snareLossyEnergyNeverIncreases() {
    auto p = smallDrum();
    p.t60 = 0.8;
    p.hfDamping = 0.002;
    p.stretchModulus = membrane::kMylarStretchModulus;
    Rig<double> rig(p);
    membrane::CavityParams c;
    c.volume = 0.004;
    rig.drum.setCavity(c);
    rig.drum.setSnares(membrane::SnareParams{});
    rig.drum.hitMallet(-0.3, 0.0, 4.0);
    rig.drum.step();
    double prev = rig.drum.totalEnergy(), worstRise = 0.0;
    const double e0 = prev;
    for (int n = 0; n < 20000; ++n) {
        rig.drum.step();
        const double e = rig.drum.totalEnergy();
        worstRise = std::max(worstRise, (e - prev) / e0);
        prev = e;
    }
    check(worstRise <= 1e-12, "snares lossy energy never rises (worst rise)", worstRise);
    const double drum = prev - rig.drum.malletEnergy(); // the mallet bounced off
    check(drum < 1e-6 * e0, "and the drum falls silent (final / initial)", drum / e0);
}

// The buzz: how many touch-point landings a hit makes, and for how long.
struct Buzz {
    long landings = 0;
    double last = 0; // s, the last landing
};
Buzz snareBuzz(double rate, double hit, double press) {
    auto p = smallDrum();
    p.radius = 0.17;
    p.waveSpeed = 120.0;
    p.sampleRate = rate;
    Rig<double> rig(p);
    membrane::SnareParams sp;
    sp.press = press;
    rig.drum.setSnares(sp);
    rig.drum.hitMallet(0.3, 0.2, hit);
    Buzz b;
    int apart = 0;
    for (int n = 0; n < static_cast<int>(rate); ++n) {
        rig.drum.step();
        const int now = rig.drum.snares().apart();
        if (now < apart) { b.landings += apart - now; b.last = n / rate; }
        apart = now;
    }
    return b;
}

void snaresBuzz() {
    const Buzz hard = snareBuzz(48000.0, 3.0, 4.0), soft = snareBuzz(48000.0, 0.3, 4.0), tight = snareBuzz(48000.0, 3.0, 40.0);
    const Buzz fine = snareBuzz(96000.0, 3.0, 4.0);
    std::printf("      landings: hard %ld (to %.3f s), soft %ld (to %.3f s), tight %ld (to %.3f s), at 96 kHz %ld (to %.3f s)\n",
                hard.landings, hard.last, soft.landings, soft.last, tight.landings, tight.last, fine.landings, fine.last);
    check(hard.landings > 100 && hard.last > 0.05, "a hit makes the wires buzz (landings)", hard.landings);
    check(soft.last < hard.last, "a soft hit buzzes for less time (s)", soft.last);
    check(tight.last < hard.last, "pressed harder, they buzz for less time (s)", tight.last);
    check(std::fabs(fine.last / hard.last - 1.0) < 0.3, "the buzz lasts about as long at 96 kHz (ratio)", fine.last / hard.last);
}

void snareFloatStaysStable() {
    auto p = smallDrum();
    p.stretchModulus = membrane::kMylarStretchModulus;
    Rig<float> rig(p);
    membrane::CavityParams c;
    c.volume = 0.004;
    rig.drum.setCavity(c);
    membrane::SnareParams sp;
    sp.strands = 24;
    sp.width = 0.15;
    sp.stiffness = 1e8;
    rig.drum.setSnares(sp);
    bool finite = true;
    float peak = 0.0f;
    for (int n = 0; n < 48000; ++n) {
        if (n % 12000 == 0) rig.drum.hitMallet(0.02, 0.0, 10.0);
        const float y = rig.drum.step();
        finite = finite && std::isfinite(y);
        peak = std::max(peak, std::fabs(y));
    }
    check(finite && peak < 50.0f, "snares float hard hits stay bounded (peak m/s)", peak);
}

// Where near `guess` (within 3%) a signal is strongest: a fine Goertzel scan.
double strongestNear(const std::vector<double>& x, double rate, double guess) {
    double best = 0.0, at = guess;
    for (double f = 0.97 * guess; f <= 1.03 * guess; f += guess * 2e-4) {
        const double w = 2.0 * 3.141592653589793 * f / rate, c = 2.0 * std::cos(w);
        double s1 = 0.0, s2 = 0.0;
        for (double v : x) {
            const double s0 = v + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        const double power = s1 * s1 + s2 * s2 - c * s1 * s2;
        if (power > best) { best = power; at = f; }
    }
    return at;
}

// The shell rings on its own at its modes' frequencies, at any sample rate.
void shellRingsAtItsModes() {
    for (double rate : {48000.0, 96000.0}) {
        auto p = smallDrum();
        p.radius = 0.15;
        p.sampleRate = rate;
        Rig<double> rig(p);
        auto shell = membrane::shellOf(membrane::ShellMaterial::Maple, 0.006, 0.14);
        shell.loss = 0.0; // sharp peaks, close modes apart
        rig.drum.setShell(shell);
        rig.drum.setShellMics(0.3, 1.1);
        rig.drum.hitMallet(0.9, 0.1, 3.0); // near the rim
        for (int n = 0; n < static_cast<int>(0.05 * rate); ++n) rig.drum.step();
        rig.drum.head().reset(); // the head silent: the shell rings on alone
        std::vector<double> ring;
        for (int n = 0; n < static_cast<int>(rate); ++n) {
            rig.drum.step();
            ring.push_back(rig.drum.shell().left());
        }
        double worst = 0.0;
        for (auto [n, family] : {std::pair{2, 0}, {4, 0}, {3, 1}, {6, 1}}) {
            const double f = rig.drum.shell().frequency(n, family);
            worst = std::max(worst, std::fabs(strongestNear(ring, rate, f) / f - 1.0));
        }
        check(worst < 1e-3, rate > 50000 ? "shell rings at its modes at 96 kHz (worst relative error)"
                                        : "shell rings at its modes (worst relative error)", worst);
    }
}

// The shell listens to the head and doesn't touch it; a retuned head moves
// its modes (radius^-2 for the ring-like ones).
void shellLeavesTheHeadAlone() {
    auto p = smallDrum();
    Rig<double> plain(p), shelled(p);
    shelled.drum.setShell(membrane::ShellParams{});
    plain.drum.hitMallet(0.4, 0.1, 3.0);
    shelled.drum.hitMallet(0.4, 0.1, 3.0);
    double worst = 0.0, loudest = 0.0;
    for (int n = 0; n < 20000; ++n) {
        worst = std::max(worst, std::fabs(plain.drum.step() - shelled.drum.step()));
        loudest = std::max(loudest, std::fabs(shelled.drum.shell().left()));
    }
    check(worst == 0.0 && loudest > 0.0, "the shell rings and leaves the head as it was (difference)", worst);
    const double before = shelled.drum.shell().frequency(2, 0);
    auto bigger = p;
    bigger.radius = 0.12;
    shelled.head.retune(bigger);
    shelled.drum.headRetuned();
    const double ratio = before / shelled.drum.shell().frequency(2, 0);
    check(std::fabs(ratio / (1.2 * 1.2) - 1.0) < 1e-9, "a bigger head lowers the shell's ring modes as 1/R^2 (ratio)", ratio);
}

void shellFloatStaysStable() {
    auto p = smallDrum();
    Rig<float> rig(p);
    rig.drum.setShell(membrane::shellOf(membrane::ShellMaterial::Steel, 0.001, 0.05)); // light, ringing, low
    bool finite = true;
    double peak = 0.0;
    for (int n = 0; n < 96000; ++n) {
        if (n % 24000 == 0) rig.drum.hitMallet(0.95, 0.0, 10.0);
        rig.drum.step();
        finite = finite && std::isfinite(rig.drum.shell().left()) && std::isfinite(rig.drum.shell().right());
        peak = std::max(peak, std::fabs(rig.drum.shell().left()));
    }
    check(finite && peak < 10.0, "shell float hard hits stay bounded (peak m/s)", peak);
}

} // namespace

int main() {
    losslessEnergyIsConserved();
    lossyEnergyNeverIncreases();
    floatStaysStable();
    fundamentalMatchesTheory();
    malletEnergyIsConserved();
    malletLossyEnergyNeverIncreases();
    malletOnRigidWallMatchesTheory();
    harderHitIsBrighter();
    malletFloatStaysStable();
    stiffEnergyIsConserved();
    stiffLossyEnergyNeverIncreases();
    stiffFloatStaysStable();
    stiffModesMatchTheory();
    realTimePathDoesNotAllocate();
    t60IsSixtyDecibels();
    setT60MatchesConfigure();
    tinyGridsStayStable();
    retuneKeepsTheGrid();
    resampleCarriesTheRing();
    stretchEnergyIsConserved();
    stretchLossyEnergyNeverIncreases();
    stretchTracksTheBulge();
    stretchRaisesThePitchLikeDuffing();
    stretchFloatStaysStable();
    cavityEnergyIsConserved();
    cavityLossyEnergyNeverIncreases();
    cavityRaisesTheFundamentalLikeTheory();
    portMatchesHelmholtz();
    cavityFloatStaysStable();
    twoHeadsSplitTheFundamental();
    twoHeadEnergyIsConserved();
    bottomHeadNeedsTheAir();
    twoHeadLossyEnergyNeverIncreases();
    twoHeadFloatStaysStable();
    plateModesMatchTheory();
    plateEnergyIsConserved();
    plateLossyEnergyNeverIncreases();
    plateHangsStill();
    plateFloatStaysStable();
    vonKarmanEnergyIsConserved();
    vonKarmanGentleIsLinear();
    heldPlateEnergyIsConserved();
    bowedHeldPlateRings();
    marbleEnergyIsConserved();
    marbleRollingLossyEnergy();
    marbleRestsOnItsWeight();
    marbleRattles();
    marbleRollsDownhill();
    marbleFloatStaysStable();
    marbleRollsOnATilt();
    actuatorEnergyIsConserved();
    actuatorLossyEnergyNeverIncreases();
    actuatorDrivesTheHead();
    actuatorFloatStaysStable();
    bowEnergyBalances();
    bowSustainsATone();
    bowWithoutForceIsSilentAndHeldBowDamps();
    bowFloatStaysStable();
    snareEnergyIsConserved();
    snareLossyEnergyNeverIncreases();
    snaresBuzz();
    snareFloatStaysStable();
    shellRingsAtItsModes();
    shellLeavesTheHeadAlone();
    shellFloatStaysStable();
    std::printf(failures ? "%d test(s) failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
