#pragma once

// A drum as objects and connections.
//
// Objects have their own motion: the membrane (CircularMembrane), and lumped
// masses (PointMass) such as a mallet. Connections pass force between two of
// them; HertzContact is a one-sided felt spring. Every connection either
// conserves energy exactly or only removes it, so no combination of objects
// can make the drum blow up, and the total energy is a test of the lot.
//
// One step of the scene (Drum::step):
//   1. the membrane writes u[n+1] without external forces (beginStep),
//   2. each connection solves for its force from what both sides would do
//      without it, then pushes both sides (Mallet::interact),
//   3. the membrane advances time (endStep).
// Connections are solved one after another. That is exact while their
// patches do not overlap; overlapping ones will need solving together.
//
// The mallet (Mallet) is a PointMass of mass M joined to a patch J on the
// membrane by a HertzContact: F = K [eta]_+^alpha, where eta = z - <J, u> is
// how far the mallet position z has pressed into the membrane, averaged over
// the patch. F pushes the membrane (+k^2 J F / rho on the right-hand side of
// the membrane's update) and slows the mallet (M (z[n+1] - 2 z[n] + z[n-1]) =
// -k^2 F). F uses the energy-conserving form of Bilbao (2009, sec. 4.2.2):
//
//   F = (Phi(eta[n+1]) - Phi(eta[n-1])) / (eta[n+1] - eta[n-1]),
//   Phi(eta) = K / (alpha + 1) [eta]_+^(alpha + 1)
//
// so membrane + mallet + felt energy is conserved exactly when lossless, and a
// stiff felt cannot make the scheme unstable. It is implicit in eta[n+1] only
// through one scalar, solved with a safeguarded Newton iteration each sample.
//
// The air cavity (AirCavity) is the air sealed under the head: a spring on the
// volume the head sweeps, acting on the whole head at once. Pushing the head
// in by volume V raises the pressure by p = K V, K = rho_air c_air^2 / V0,
// and p pushes back evenly over the head. Only motion that changes the volume
// feels it, mostly the (0,1) mode, which it raises (as in a kettledrum). An
// optional port is a plug of air of mass m = rho_air S L_eff in a hole of
// area S, which the pressure pushes out: a Helmholtz resonator. With x the
// plug's outward displacement, V = (volume the head pushed in) - S x, and
//   p[n] = K (V[n+1] + V[n-1]) / 2,
// the energy-conserving form for a linear spring (stable for any K), with
// energy K (V[n]^2 + V[n-1]^2) / 4. The port loses energy to a resistance R
// set from its Q. The cavity's patch is the whole head, so it overlaps the
// mallet's: the two are solved together. The cavity is linear, so the mallet
// sees it as a shift in its free compression and its compliance, and both
// stay exact.

#include "membrane/CircularMembrane.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace membrane {

// A felt mallet, for Drum::hitMallet.
struct MalletParams {
    double mass = 0.01;       // kg
    double stiffness = 1e8;   // K, N/m^alpha: harder felt = higher. Much above 1e9 the felt
                              // is far stiffer than the head and hit speed stops changing the tone
    double exponent = 2.5;    // alpha: about 2-3 for felt, 1.5 for a hard sphere (Hertz)
    double width = 0.015;     // m, diameter of the contact patch on the head
};

// A mass moving along the axis normal to the head; z in metres, positive the
// same way as the head's displacement. M (z[n+1] - 2 z[n] + z[n-1]) = k^2 F.
struct PointMass {
    double mass = 0.01; // kg
    double z = 0, zPrev = 0; // position at n, n-1

    double next() const { return 2.0 * z - zPrev; } // z[n+1] with no force
    double forceToPosition(double k) const { return k * k / mass; } // z[n+1] per newton
    void advance(double zNext) {
        zPrev = z;
        z = zNext;
    }
    // Between z[n-1] and z[n], on the same time grid as the membrane's energy().
    double kineticEnergy(double k) const {
        const double v = (z - zPrev) / k;
        return 0.5 * mass * v * v;
    }
};

// A one-sided Hertz spring, F = K [eta]_+^alpha, where eta is how far it is
// compressed. It pushes only while compressed, so the two sides can come apart
// and collide again.
struct HertzContact {
    double stiffness = 1e8; // K, N/m^alpha
    double exponent = 2.5;  // alpha
    double eta = 0, etaPrev = 0; // compression at n, n-1 (m)

    double potential(double e) const { // Phi(eta)
        if (e <= 0.0) return 0.0;
        return stiffness / (exponent + 1.0) * std::pow(e, exponent + 1.0);
    }
    double force(double e) const { // Phi'(eta)
        if (e <= 0.0) return 0.0;
        return stiffness * std::pow(e, exponent);
    }
    double stiffnessAt(double e) const { // Phi''(eta)
        if (e <= 0.0) return 0.0;
        return stiffness * exponent * std::pow(e, exponent - 1.0);
    }

    // One step. `free` is eta[n+1] if there were no force; `compliance` is
    // how much eta[n+1] falls per newton (both sides together). Finds the
    // energy-conserving force, advances eta, and returns the force.
    double solve(double free, double compliance) {
        const double e0 = etaPrev; // eta[n-1]
        const double target = free - e0;

        // With r = eta[n+1] - eta[n-1], the update is G(r) = 0, where
        //   G(r) = r + compliance * F(r) - target,  F(r) = (Phi(e0 + r) - Phi(e0)) / r.
        // Phi is convex, so F rises with r and G has exactly one root.
        const double phi0 = potential(e0);
        auto secant = [&](double r, double& slope) {
            if (std::fabs(r) < 1e-15) {
                slope = 0.5 * stiffnessAt(e0);
                return force(e0);
            }
            const double f = (potential(e0 + r) - phi0) / r;
            slope = (force(e0 + r) - f) / r;
            return f;
        };
        double slope = 0.0;
        double r = target, f = secant(r, slope);
        if (f > 0.0) {
            // G(target) = compliance * F >= 0, so the root is at or below target.
            // Step down until G <= 0 to bracket it, then Newton with bisection.
            double hi = target, lo = target, step = std::max(std::fabs(target), 1e-9);
            for (int i = 0; i < 200; ++i) {
                lo = hi - step;
                double sl;
                if (lo + compliance * secant(lo, sl) - target <= 0.0) break;
                step *= 2.0;
            }
            r = 0.5 * (lo + hi);
            for (int it = 0; it < 100; ++it) {
                f = secant(r, slope);
                const double g = r + compliance * f - target;
                if (g > 0.0) hi = r; else lo = r;
                if (hi - lo <= 1e-15 * std::max(1.0, std::fabs(r)) || g == 0.0) break;
                double next = r - g / (1.0 + compliance * slope);
                if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
                r = next;
            }
            f = secant(r, slope);
        }
        etaPrev = eta;
        eta = e0 + r;
        return f;
    }

    // Clear of the other side and moving away.
    bool separating() const { return eta < 0.0 && eta < etaPrev; }

    // Averaged over eta[n-1] and eta[n], on the membrane's energy() time grid.
    double energy() const { return 0.5 * (potential(eta) + potential(etaPrev)); }
};

// A felt mallet: a PointMass joined to a patch of the membrane by a
// HertzContact. It starts just touching the head and is dropped once it
// bounces clear, as if the player lifts the stick, so it cannot hit twice.
template <typename T>
class Mallet {
public:
    // Patch buffers for up to `points` grid points (the whole grid at most).
    void reserve(std::size_t points) { patch_.reserve(points); }

    // Arrive at `velocity` m/s (positive pushes the head the same way as
    // strike()) at x, y in units of the radius. Allocates nothing after reserve().
    void hit(const CircularMembrane<T>& head, double x, double y, double velocity, const MalletParams& m) {
        if (m.mass <= 0 || m.stiffness <= 0 || m.exponent < 1 || m.width <= 0)
            throw std::invalid_argument("invalid mallet parameters");
        clear();
        head.makePatch(x, y, m.width, patch_);
        if (patch_.empty()) return; // no head to hit
        params_ = m;
        k_ = head.timeStep();
        body_.mass = m.mass;
        felt_.stiffness = m.stiffness;
        felt_.exponent = m.exponent;
        // Just touching now (eta[n] = 0), moving at `velocity`.
        using When = typename CircularMembrane<T>::When;
        body_.z = head.average(patch_, When::Now);
        body_.zPrev = body_.z - k_ * velocity;
        felt_.eta = 0.0;
        felt_.etaPrev = body_.zPrev - head.average(patch_, When::Before);
        active_ = true;
    }

    // What another (linear) connection on the same head adds: the felt's
    // compression at n+1 is free - compliance * F, and these add to both.
    struct Load {
        double free = 0, compliance = 0;
    };

    // Between the head's beginStep() and endStep(): solve the felt force,
    // push the head, move the mallet.
    void interact(CircularMembrane<T>& head, Load load = {}) {
        using When = typename CircularMembrane<T>::When;
        const double forceToU = head.forceToDisplacement();
        const double forceToZ = body_.forceToPosition(k_);
        const double compliance = forceToU * head.patchW2(patch_) + forceToZ + load.compliance;
        const double zFree = body_.next();
        const double force = felt_.solve(zFree - head.average(patch_, When::Next) + load.free, compliance);
        head.push(patch_, force, forceToU);
        body_.advance(zFree - forceToZ * force);
        // Clear of the head and moving away: the player lifts the stick.
        if (felt_.separating()) active_ = false;
    }

    bool active() const { return active_; }
    bool inContact() const { return active_ && felt_.eta > 0.0; }

    // Mallet and felt energy, on the membrane's energy() time grid. Kept,
    // unchanged, after the mallet is dropped; zero after clear().
    double energy() const {
        if (patch_.empty()) return 0.0;
        return body_.kineticEnergy(k_) + felt_.energy();
    }

    // No mallet, keeping the buffers' capacity.
    void clear() {
        active_ = false;
        patch_.clear();
        body_ = PointMass{};
        felt_ = HertzContact{};
    }

    const MalletParams& params() const { return params_; }
    const typename CircularMembrane<T>::Patch& patch() const { return patch_; }

private:
    typename CircularMembrane<T>::Patch patch_;
    PointMass body_;
    HertzContact felt_;
    MalletParams params_;
    double k_ = 0;
    bool active_ = false;
};

// The air under the head, for Drum::setCavity.
struct CavityParams {
    double volume = 0;          // m^3; 0 = no cavity (an open drum)
    double portRadius = 0;      // m; 0 = sealed
    double portLength = 0.01;   // m, the hole's depth (the shell's thickness)
    double portQ = 10;          // how long the port rings: higher = less loss; 0 = lossless
    double airDensity = 1.2;    // kg/m^3
    double soundSpeed = 343;    // m/s
};

// Air sealed under the head, with an optional port. See the notes at the top.
template <typename T>
class AirCavity {
public:
    using Patch = typename CircularMembrane<T>::Patch;
    using When = typename CircularMembrane<T>::When;
    using Load = typename Mallet<T>::Load;

    bool on() const { return params_.volume > 0; }

    // New settings, keeping the port's motion. Call attach() after.
    void setParams(const CavityParams& c) {
        if (!(c.volume >= 0) || !(c.portRadius >= 0) || !(c.portLength >= 0) || !(c.portQ >= 0) ||
            !(c.airDensity > 0) || !(c.soundSpeed > 0))
            throw std::invalid_argument("invalid cavity parameters");
        params_ = c;
        if (!on()) { x_ = xPrev_ = 0; return; }
        constexpr double pi = 3.141592653589793;
        stiffness_ = c.airDensity * c.soundSpeed * c.soundSpeed / c.volume;
        portArea_ = pi * c.portRadius * c.portRadius;
        // Each end of the hole carries some air with it: about 0.85 radius (flanged).
        const double effective = c.portLength + 1.7 * c.portRadius;
        portMass_ = portArea_ > 0 ? c.airDensity * portArea_ * effective : 0.0;
        const double helmholtz = portArea_ > 0 ? c.soundSpeed * std::sqrt(portArea_ / (c.volume * effective)) : 0.0;
        portLoss_ = portArea_ > 0 && c.portQ > 0 ? portMass_ * helmholtz / c.portQ : 0.0;
        if (portArea_ == 0) x_ = xPrev_ = 0;
    }
    const CavityParams& params() const { return params_; }

    // Join the cavity to a head (again, after a new grid): read the volume it
    // holds now. The port carries on.
    void attach(CircularMembrane<T>& head) {
        head.setVolumeTracking(on());
        if (!on()) return;
        head.makeWholePatch(whole_);
        k_ = head.timeStep();
        area_ = head.interiorArea();
        volume_ = area_ * head.average(whole_, When::Now) - portArea_ * x_;
        volumePrev_ = area_ * head.average(whole_, When::Before) - portArea_ * xPrev_;
    }

    // After the head's beginStep(), before the mallet: the cavity's response.
    void prepare(CircularMembrane<T>& head) {
        forceToU_ = head.forceToDisplacement();
        // Port at n+1 with no pressure, and per pascal.
        if (portMass_ > 0) {
            const double a = portMass_ / (k_ * k_), r = portLoss_ / (2.0 * k_);
            xFree_ = (a * (2.0 * x_ - xPrev_) + r * xPrev_) / (a + r);
            xPerPa_ = portArea_ / (a + r);
        } else {
            xFree_ = xPerPa_ = 0.0;
        }
        // V[n+1] falls by `compliance_` per pascal: the head gives (a force of
        // p times the area over the whole head) and the port gives.
        compliance_ = area_ * area_ * forceToU_ * head.patchW2(whole_) + portArea_ * xPerPa_;
        gain_ = 0.5 * stiffness_ / (1.0 + 0.5 * stiffness_ * compliance_);
    }

    // The cavity as the mallet on `patch` sees it, for a joint solve: a
    // force F on the patch moves the head's volume, so the pressure becomes
    // p0 + dp F, and the pressure moves the patch back.
    Load loadOn(const CircularMembrane<T>& head, const Patch& patch) const {
        const double cross = forceToU_ * head.crossW2(patch, whole_); // patch average per newton on the other
        const double p0 = pressureNow(head);
        const double dp = gain_ * area_ * cross;                       // pressure per newton of mallet force
        // The patch's average at n+1 gains -cross * area * p.
        return {cross * area_ * p0, -cross * area_ * dp};
    }

    // Solve the pressure, push the head, move the port.
    void interact(CircularMembrane<T>& head) {
        const double p = pressureNow(head);
        head.push(whole_, -area_ * p, forceToU_);
        const double xNext = xFree_ + xPerPa_ * p;
        xPrev_ = x_;
        x_ = xNext;
        volumePrev_ = volume_;
        volume_ = area_ * head.average(whole_, When::Next) - portArea_ * x_; // = free - compliance p
        pressure_ = p;
    }

    // Air and port energy, on the membrane's energy() time grid (n - 1/2).
    double energy() const {
        if (!on()) return 0.0;
        const double v = (x_ - xPrev_) / k_;
        return 0.25 * stiffness_ * (volume_ * volume_ + volumePrev_ * volumePrev_) + 0.5 * portMass_ * v * v;
    }

    double pressure() const { return pressure_; }                // Pa, the last step's
    double portVelocity() const { return k_ > 0 ? (x_ - xPrev_) / k_ : 0.0; } // m/s, outward
    double portArea() const { return portArea_; }

    // Silence: air at rest.
    void reset() {
        x_ = xPrev_ = volume_ = volumePrev_ = pressure_ = 0.0;
    }

private:
    double freeVolume(const CircularMembrane<T>& head) const {
        return area_ * head.average(whole_, When::Next) - portArea_ * xFree_;
    }
    // p = K (V[n+1] + V[n-1]) / 2 with V[n+1] = free - compliance p.
    double pressureNow(const CircularMembrane<T>& head) const {
        return gain_ * (freeVolume(head) + volumePrev_);
    }

    CavityParams params_;
    Patch whole_;
    double stiffness_ = 0, portArea_ = 0, portMass_ = 0, portLoss_ = 0;
    double k_ = 0, area_ = 0;
    double x_ = 0, xPrev_ = 0;               // port plug, outward, at n and n-1 (m)
    double volume_ = 0, volumePrev_ = 0;     // V at n and n-1 (m^3)
    double pressure_ = 0;
    // This step's response.
    double forceToU_ = 0, xFree_ = 0, xPerPa_ = 0, compliance_ = 0, gain_ = 0;
};

// The scene: a membrane and what is attached to it. The membrane is not owned,
// so a player can swap heads (a grid change) with setHead().
template <typename T>
class Drum {
public:
    explicit Drum(CircularMembrane<T>& head) : head_(&head) {}

    // Buffers for heads up to maxSide points on a side. After this, and the
    // head's own reserve(), hits and steps allocate nothing.
    void reserve(std::size_t maxSide) { mallet_.reserve(maxSide * maxSide); }

    // Attach to another membrane, such as one with a new grid that has taken
    // over the vibration. Patches belong to a grid, so the mallet is dropped.
    void setHead(CircularMembrane<T>& head) {
        head_->setVolumeTracking(false);
        head_ = &head;
        mallet_.clear();
        cavity_.attach(head);
    }

    // Air under the head (volume 0: none). Applies at once, to a ringing head too.
    void setCavity(const CavityParams& c) {
        cavity_.setParams(c);
        cavity_.attach(*head_);
    }
    const AirCavity<T>& cavity() const { return cavity_; }

    // After head().retune(): the head's area and coefficients changed under
    // the cavity, so it reads the head again.
    void headRetuned() { cavity_.attach(*head_); }

    CircularMembrane<T>& head() { return *head_; }
    const CircularMembrane<T>& head() const { return *head_; }

    void hitMallet(double x, double y, double velocity, const MalletParams& m = MalletParams{}) {
        mallet_.hit(*head_, x, y, velocity, m);
    }

    // Advance one sample. Returns the membrane velocity at the pickup, in m/s.
    T step() {
        head_->beginStep();
        if (cavity_.on()) {
            cavity_.prepare(*head_);
            if (mallet_.active()) mallet_.interact(*head_, cavity_.loadOn(*head_, mallet_.patch()));
            cavity_.interact(*head_);
        } else if (mallet_.active()) {
            mallet_.interact(*head_);
        }
        return head_->endStep();
    }

    // Silence: the head at rest and no mallet.
    void reset() {
        head_->reset();
        mallet_.clear();
        cavity_.reset();
    }

    // Membrane (its energy() is per unit density) plus mallet, in joules.
    double totalEnergy() const {
        return head_->params().density * head_->energy() + mallet_.energy() + cavity_.energy();
    }
    double malletEnergy() const { return mallet_.energy(); }
    bool malletInContact() const { return mallet_.inContact(); }
    bool malletActive() const { return mallet_.active(); }

private:
    CircularMembrane<T>* head_;
    Mallet<T> mallet_;
    AirCavity<T> cavity_;
};

} // namespace membrane
