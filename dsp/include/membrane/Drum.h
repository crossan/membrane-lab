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

    // Between the head's beginStep() and endStep(): solve the felt force,
    // push the head, move the mallet.
    void interact(CircularMembrane<T>& head) {
        using When = typename CircularMembrane<T>::When;
        const double forceToU = head.forceToDisplacement();
        const double forceToZ = body_.forceToPosition(k_);
        const double compliance = forceToU * head.patchW2(patch_) + forceToZ;
        const double zFree = body_.next();
        const double force = felt_.solve(zFree - head.average(patch_, When::Next), compliance);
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

private:
    typename CircularMembrane<T>::Patch patch_;
    PointMass body_;
    HertzContact felt_;
    MalletParams params_;
    double k_ = 0;
    bool active_ = false;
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
        head_ = &head;
        mallet_.clear();
    }

    CircularMembrane<T>& head() { return *head_; }
    const CircularMembrane<T>& head() const { return *head_; }

    void hitMallet(double x, double y, double velocity, const MalletParams& m = MalletParams{}) {
        mallet_.hit(*head_, x, y, velocity, m);
    }

    // Advance one sample. Returns the membrane velocity at the pickup, in m/s.
    T step() {
        head_->beginStep();
        if (mallet_.active()) mallet_.interact(*head_);
        return head_->endStep();
    }

    // Silence: the head at rest and no mallet.
    void reset() {
        head_->reset();
        mallet_.clear();
    }

    // Membrane (its energy() is per unit density) plus mallet, in joules.
    double totalEnergy() const { return head_->params().density * head_->energy() + mallet_.energy(); }
    double malletEnergy() const { return mallet_.energy(); }
    bool malletInContact() const { return mallet_.inContact(); }
    bool malletActive() const { return mallet_.active(); }

private:
    CircularMembrane<T>* head_;
    Mallet<T> mallet_;
};

} // namespace membrane
