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
//
// The marble (Marble) is a ball resting on the head: a PointMass pulled into
// the head by gravity, touching it through a HertzContact (alpha = 1.5, a
// sphere), so the head can throw it up and it lands again (a rattle). The
// slope of the head under it pushes it sideways (F grad u), so it rolls
// downhill, slowed by rolling resistance, and bounces off the rim. Its patch
// moves with it, rebuilt each sample. Gravity's potential is -M g z, so a
// marble that is not rolling conserves energy exactly; rolling moves the
// patch between steps, which is not exactly energy-conserving, so rolling
// resistance keeps it on the safe side.
//
// The voice-coil actuator (Actuator) is a mass (coil and cone) on a
// suspension spring to a frame fixed to the drum, driven by a force (the
// sidechain), touching the head through a HertzContact tip. Preload is where
// the spring rests: pressed into the head, or held off it with a gap, so the
// tip can leave the head and slap back. The spring uses the same
// energy-conserving form as the air, k ((z[n+1] + z[n-1]) / 2 - rest), so a
// stiff suspension cannot make the scheme unstable; energy
// k ((z[n] - rest)^2 + (z[n-1] - rest)^2) / 4.
//
// Snare wires (Snares) are strings pressed against the head at many points
// at once, each a contact of its own; see Snares and Drum::solveWithSnares.

#include "membrane/CircularMembrane.h"
#include "membrane/Shell.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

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
        double next;
        const double f = forceFor(free, compliance, next);
        commit(next);
        return f;
    }

    // The force solve() would find, and eta[n+1], changing nothing.
    double forceFor(double free, double compliance, double& etaNext) const {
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
            const double x = r / e0;
            if (e0 > 0.0 && x > -1.0 && std::fabs(x) < 0.5) {
                // Compressed before and after, by nearly the same: Phi(e0 + r) - Phi(e0)
                // would lose most of its digits (a contact pressed on steadily, as
                // it settles), so take it as phi0 ((1 + x)^(alpha+1) - 1) instead.
                const double f = phi0 * std::expm1((exponent + 1.0) * std::log1p(x)) / r;
                slope = std::fabs(x) < 1e-6 ? 0.5 * stiffnessAt(e0 + 0.5 * r) : (force(e0 + r) - f) / r;
                return f;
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
        etaNext = e0 + r;
        return f;
    }

    void commit(double etaNext) {
        etaPrev = eta;
        eta = etaNext;
    }

    // Clear of the other side and moving away.
    bool separating() const { return eta < 0.0 && eta < etaPrev; }

    // Averaged over eta[n-1] and eta[n], on the membrane's energy() time grid.
    double energy() const { return 0.5 * (potential(eta) + potential(etaPrev)); }
};

// One contact's share of a step, for Drum's joint solve: with forces F on
// every contact, this contact's compression at n+1 is
//   free - sum over contacts j of C_ij F_j,
// where C_ii is `compliance` (both sides giving to its own force) and the
// rest come from shared patches and shared air.
template <typename T>
struct Contact {
    HertzContact* felt; // or, for a bow, null and:
    const typename CircularMembrane<T>::Patch* patch;
    double free, compliance;
    const struct Friction* friction = nullptr;
};

// Rosin-like friction between a bow and the head, with true sticking: the
// friction coefficient is mu_s at rest and falls towards mu_d as the bow
// slides faster, mu(w) = mu_d + (mu_s - mu_d) / (1 + |w| / v0). While the
// head's pull is less than mu_s times the bow's force, the point under the
// bow moves with the bow (sticks); past that it slips back, until grabbed
// again: stick-slip, as on a violin string (Friedlander, McIntyre and
// Woodhouse).
//
// The bow moves along u, as if a rosined string were pulled through the head
// (a friction drum such as the lion's roar, or the cuica's stick). The friction
// acts on a rod of mass m fixed to the head under the bow (the cuica's stick,
// the lion's roar's knot and string): the rod moves with the head's average
// there, z = u. Its mass keeps the grid's finest ripples from chattering
// against the grip. m = 0 is bare friction on the head.
//
// In the joint solve the bow's "compression" is -u at n+1 under the patch, so
// it fits the same equations as the Hertz contacts, with no body of its own.
struct Friction {
    double staticFriction = 0.8;  // mu_s
    double dynamicFriction = 0.3; // mu_d
    double stribeck = 0.2;        // v0, m/s: how fast the grip falls off with sliding speed

    // Set by Bow::begin for this step.
    double k = 0, normal = 0, bowVelocity = 0;
    double uBefore = 0;          // u[n-1] under the bow (= the rod's z[n-1])
    double rodFree = 0;          // the rod's z[n+1] with no force on it: 2 z[n] - z[n-1]
    double rodCompliance = 0;    // k^2 / m: how far a newton moves the rod in a step (0: no rod)
    bool slipping = false;       // last step's state, which picks the branch where two exist

    double mu(double x) const { // x = |sliding speed|
        return dynamicFriction + (staticFriction - dynamicFriction) / (1.0 + x / stribeck);
    }

    // The force on the head (N, along u) for this step, given the compression
    // it would have with no force (`free` = -u[n+1] there) and how much a force
    // on the head moves it; and that compression.
    double forceFor(double free, double compliance, double& etaNext) const {
        const double headFree = -free;
        // Rod and head move together: under friction F, u[n+1] = start + reach F.
        double start = headFree, reach = compliance;
        if (rodCompliance > 0.0) {
            const double sum = compliance + rodCompliance;
            start = (compliance * rodFree + rodCompliance * headFree) / sum;
            reach = compliance * rodCompliance / sum;
        }
        double friction = 0.0;
        if (normal > 0.0) {
            // w, the sliding speed (rod minus bow), is a + reach F / 2k, and F = -normal m(w).
            const double a = (start - uBefore) / (2.0 * k) - bowVelocity;
            const double beta = reach * normal / (2.0 * k); // w = a - beta m(w)
            const double size = std::fabs(a), side = a < 0.0 ? -1.0 : 1.0;
            // Slipping on a's side: x + beta mu(x) = |a| for x = |w| > 0. h(x) = x + beta mu(x)
            // is convex (mu falls ever more slowly), lowest at x0.
            const double fall = beta * (staticFriction - dynamicFriction) / stribeck;
            const double x0 = fall > 1.0 ? stribeck * (std::sqrt(fall) - 1.0) : 0.0;
            const auto h = [&](double x) { return x + beta * mu(x); };
            const bool canStick = size <= beta * staticFriction;
            const bool canSlip = h(x0) < size;
            if (canSlip && (!canStick || slipping)) {
                // The larger root, in [x0, |a|] where h rises: Newton with bisection.
                double lo = x0, hi = size, x = 0.5 * (lo + hi);
                for (int it = 0; it < 100; ++it) {
                    const double g = h(x) - size;
                    if (g > 0.0) hi = x; else lo = x;
                    if (hi - lo <= 1e-15 * std::max(1.0, hi) || g == 0.0) break;
                    const double q = 1.0 + x / stribeck;
                    const double slope = 1.0 - beta * (staticFriction - dynamicFriction) / (stribeck * q * q);
                    double next = slope > 0.0 ? x - g / slope : 0.5 * (lo + hi);
                    if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
                    x = next;
                }
                friction = -normal * side * mu(x); // against the sliding
            } else {
                friction = -a / beta * normal; // stuck: w = 0, |friction| <= mu_s normal
            }
        }
        const double next = start + reach * friction;
        etaNext = -next;
        return rodCompliance > 0.0 ? (next - headFree) / compliance : friction; // on the head
    }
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

    // Between the head's beginStep() and endStep(), with Drum solving: the
    // felt's compression at n+1 with no force on it, and how far it falls per
    // newton of its own force (head and mallet both give).
    Contact<T> begin(CircularMembrane<T>& head) {
        using When = typename CircularMembrane<T>::When;
        zFree_ = body_.next();
        forceToZ_ = body_.forceToPosition(k_);
        return {&felt_, &patch_, zFree_ - head.average(patch_, When::Next),
                head.forceToDisplacement() * head.patchW2(patch_) + forceToZ_};
    }

    // The force found: push the head, move the mallet.
    void finish(CircularMembrane<T>& head, double force, double etaNext) {
        head.push(patch_, force, head.forceToDisplacement());
        body_.advance(zFree_ - forceToZ_ * force);
        felt_.commit(etaNext);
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
    double k_ = 0, zFree_ = 0, forceToZ_ = 0;
    bool active_ = false;
};

// A ball on the head, for Drum::setMarble.
struct MarbleParams {
    double mass = 0.005;        // kg (a 5 g glass marble)
    double stiffness = 5e8;     // K, N/m^1.5: glass on a Mylar head, roughly
    double exponent = 1.5;      // Hertz, sphere on a flat
    double width = 0.01;        // m, the patch it presses on (at least 3 grid cells)
    double gravity = 9.81;      // m/s^2, into the head
    double rollingLoss = 2.0;   // 1/s: how fast rolling slows
    double rimBounce = 0.5;     // speed kept when it bounces off the rim
    double settleTime = 0.05;   // s: gravity eases in when placed, so placing it makes no thump
    double tilt = 0;            // rad: the drum tilted this far from flat. Gravity into the head is g cos(tilt);
                                // g sin(tilt) pulls the marble downhill along the head
    double tiltDirection = 0;   // rad: which way is downhill, from the head's x axis (the strike line)
};

// A ball resting on, rattling on and rolling over the head.
template <typename T>
class Marble {
public:
    using Patch = typename CircularMembrane<T>::Patch;
    using When = typename CircularMembrane<T>::When;
    void reserve(std::size_t points) { patch_.reserve(points); }

    // Put it at rest on the head at x, y (units of the radius), just touching.
    void place(CircularMembrane<T>& head, double x, double y, const MarbleParams& m) {
        validate(m);
        params_ = m;
        x_ = x;
        y_ = y;
        vx_ = vy_ = 0.0;
        body_.mass = m.mass;
        felt_.stiffness = m.stiffness;
        felt_.exponent = m.exponent;
        on_ = true;
        settle(head);
    }

    void remove() {
        on_ = false;
        patch_.clear();
    }

    // New tilt, leaving the marble where it is and as it moves.
    void setTilt(double tilt, double direction) {
        MarbleParams m = params_;
        m.tilt = tilt;
        m.tiltDirection = direction;
        validate(m);
        params_ = m;
    }
    bool on() const { return on_; }

    // At rest on the head as it is now (after a reset, or placing): just
    // touching, with gravity easing in again.
    void settle(CircularMembrane<T>& head) {
        if (!on_) return;
        attach(head);
        body_.z = body_.zPrev = head.average(patch_, When::Now);
        felt_.eta = felt_.etaPrev = 0.0;
        vx_ = vy_ = 0.0;
        settled_ = 0.0;
    }

    // Onto another grid (or the same one retuned): the ball keeps its place
    // and motion; the compression is read from the new head.
    void attach(CircularMembrane<T>& head) {
        if (!on_) return;
        k_ = head.timeStep();
        radius_ = head.params().radius;
        rebuild(head);
        felt_.eta = body_.z - head.average(patch_, When::Now);
        felt_.etaPrev = body_.zPrev - head.average(patch_, When::Before);
        moved_ = false;
    }

    const Patch& patch() const { return patch_; }

    // Between the head's beginStep() and endStep(), with Drum solving; see Mallet::begin.
    Contact<T> begin(CircularMembrane<T>& head) {
        if (moved_) { // the patch moved last step: compression at n and n-1 under it now
            felt_.eta = body_.z - head.average(patch_, When::Now);
            felt_.etaPrev = body_.zPrev - head.average(patch_, When::Before);
            moved_ = false;
        }
        const double ease = params_.settleTime > 0 ? std::min(1.0, settled_ / params_.settleTime) : 1.0;
        settled_ += k_;
        gravityNow_ = ease * params_.gravity * std::cos(params_.tilt);
        downhill_ = ease * params_.gravity * std::sin(params_.tilt);
        zFree_ = body_.next() + k_ * k_ * gravityNow_;
        forceToZ_ = body_.forceToPosition(k_);
        return {&felt_, &patch_, zFree_ - head.average(patch_, When::Next),
                head.forceToDisplacement() * head.patchW2(patch_) + forceToZ_};
    }

    // The force found: push the head, move the ball up and down, then roll it.
    void finish(CircularMembrane<T>& head, double force, double etaNext) {
        head.push(patch_, force, head.forceToDisplacement());
        body_.advance(zFree_ - forceToZ_ * force);
        felt_.commit(etaNext);

        // Sideways: the contact force along the slope (towards larger u, downhill),
        // the tilt's share of gravity, rolling resistance; a rolling ball's
        // inertia is 7/5 of its mass.
        double gx, gy;
        head.slope(patch_, When::Now, gx, gy);
        const double inertia = 1.4 * params_.mass;
        const double damp = std::exp(-params_.rollingLoss * k_);
        const double pullX = params_.mass * downhill_ * std::cos(params_.tiltDirection);
        const double pullY = params_.mass * downhill_ * std::sin(params_.tiltDirection);
        vx_ = (vx_ + k_ * (force * gx + pullX) / inertia) * damp;
        vy_ = (vy_ + k_ * (force * gy + pullY) / inertia) * damp;
        double px = x_ * radius_ + k_ * vx_, py = y_ * radius_ + k_ * vy_;
        // The rim: bounce back inside, keeping part of the speed.
        const double edge = kEdge * radius_, r = std::hypot(px, py);
        if (r > edge) {
            const double nx = px / r, ny = py / r, vn = vx_ * nx + vy_ * ny;
            if (vn > 0) {
                vx_ -= (1.0 + params_.rimBounce) * vn * nx;
                vy_ -= (1.0 + params_.rimBounce) * vn * ny;
            }
            px = nx * edge;
            py = ny * edge;
        }
        if (px != x_ * radius_ || py != y_ * radius_) {
            x_ = px / radius_;
            y_ = py / radius_;
            rebuild(head); // the next step reads the head where the ball now is
            moved_ = true;
        }
    }

    // Kinetic (up-down and rolling), contact, and gravity (-M g z, and
    // downhill along the head with a tilt), on the membrane's energy() time grid.
    double energy() const {
        if (!on_) return 0.0;
        const double vr2 = vx_ * vx_ + vy_ * vy_;
        const double along = (x_ * std::cos(params_.tiltDirection) + y_ * std::sin(params_.tiltDirection)) * radius_;
        return body_.kineticEnergy(k_) + felt_.energy() + 0.7 * params_.mass * vr2 -
               params_.mass * gravityNow_ * 0.5 * (body_.z + body_.zPrev) - params_.mass * downhill_ * along;
    }

    bool inContact() const { return on_ && felt_.eta > 0.0; }
    double x() const { return x_; } // units of the radius
    double y() const { return y_; }
    double height() const { return body_.z; } // m, along u (positive is into the head)
    const MarbleParams& params() const { return params_; }

    // How far from the centre it can go: its patch must stay on the head.
    static constexpr double kEdge = 0.92;

private:
    static void validate(const MarbleParams& m) {
        if (m.mass <= 0 || m.stiffness <= 0 || m.exponent < 1 || m.width <= 0 || m.gravity < 0 || m.rollingLoss < 0 ||
            m.rimBounce < 0 || m.settleTime < 0 || !(std::fabs(m.tilt) <= 1.5707963267948966) || !std::isfinite(m.tiltDirection))
            throw std::invalid_argument("invalid marble parameters");
    }

    void rebuild(const CircularMembrane<T>& head) {
        const double width = std::max(params_.width, 3.0 * head.gridSpacing());
        head.makePatch(x_, y_, width, patch_);
    }

    Patch patch_;
    PointMass body_;
    HertzContact felt_;
    MarbleParams params_;
    double x_ = 0, y_ = 0, vx_ = 0, vy_ = 0; // place in units of the radius; velocity in m/s
    double k_ = 0, radius_ = 1, settled_ = 0, gravityNow_ = 0, downhill_ = 0, zFree_ = 0, forceToZ_ = 0;
    bool on_ = false, moved_ = false;
};

// A voice-coil actuator, for Drum::setActuator.
struct ActuatorParams {
    double mass = 0.01;         // kg, coil and cone
    double resonance = 100;     // Hz, the mass on its suspension
    double q = 1.0;             // the suspension's damping: higher = less; 0 = none
    double preload = 0.0005;    // m: the spring rests this far into the head (negative: held off, a gap)
    double stiffness = 1e7;     // K, N/m^1.5: a rubber tip
    double exponent = 1.5;
    double width = 0.015;       // m, the tip's patch on the head
    double settleTime = 0.05;   // s: the preload eases in (and follows changes) over this, so it makes no thump
};

// A voice coil on a spring, pressed against (or held off) the head and
// driven by a force each sample (Drum::drive).
template <typename T>
class Actuator {
public:
    using Patch = typename CircularMembrane<T>::Patch;
    using When = typename CircularMembrane<T>::When;

    void reserve(std::size_t points) { patch_.reserve(points); }

    // Mount it over x, y (units of the radius), the tip just touching the
    // head as it is now and at rest.
    void place(CircularMembrane<T>& head, double x, double y, const ActuatorParams& a) {
        validate(a);
        params_ = a;
        x_ = x;
        y_ = y;
        on_ = true;
        attach(head);
        base_ = head.average(patch_, When::Now);
        body_.z = body_.zPrev = base_;
        felt_.eta = felt_.etaPrev = 0.0;
        preloadNow_ = preloadMid_ = params_.settleTime > 0 ? 0.0 : params_.preload;
        rest_ = base_ + preloadNow_;
    }

    // New settings, leaving it where it is and as it moves.
    void setParams(const ActuatorParams& a) {
        validate(a);
        params_ = a;
        setCoefficients();
    }

    void remove() {
        on_ = false;
        patch_.clear();
    }
    bool on() const { return on_; }

    // Onto another grid (or the same one retuned): read the head again.
    void attach(CircularMembrane<T>& head) {
        if (!on_) return;
        k_ = head.timeStep();
        head.makePatch(x_, y_, params_.width, patch_);
        felt_.eta = body_.z - head.average(patch_, When::Now);
        felt_.etaPrev = body_.zPrev - head.average(patch_, When::Before);
        setCoefficients();
    }

    // Silence: at rest with the head (the frame and preload stay).
    void settle(CircularMembrane<T>& head) {
        if (!on_) return;
        base_ = head.average(patch_, When::Now);
        body_.z = body_.zPrev = base_;
        felt_.eta = felt_.etaPrev = 0.0;
        preloadNow_ = preloadMid_ = params_.settleTime > 0 ? 0.0 : params_.preload;
        rest_ = base_ + preloadNow_;
    }

    const Patch& patch() const { return patch_; }

    // Between the head's beginStep() and endStep(), with Drum solving; see
    // Mallet::begin. `drive` is the coil's force this step (N, into the head).
    Contact<T> begin(CircularMembrane<T>& head, double drive) {
        // The preload follows its setting smoothly, through two one-pole stages so
        // it starts gently too (98% of the way in settleTime): placing it, waking
        // it or turning Preload makes no thump.
        if (params_.settleTime > 0) {
            const double c = std::min(1.0, 6.0 * k_ / params_.settleTime);
            preloadMid_ += (params_.preload - preloadMid_) * c;
            preloadNow_ += (preloadMid_ - preloadNow_) * c;
        } else {
            preloadNow_ = preloadMid_ = params_.preload;
        }
        rest_ = base_ + preloadNow_;
        // m (z+ - 2z + z-) / k^2 = -s ((z+ + z-) / 2 - rest) - r (z+ - z-) / 2k + drive - F
        const double a = params_.mass / (k_ * k_), r = damping_ / (2.0 * k_);
        const double d = a + 0.5 * spring_ + r;
        zFree_ = (a * (2.0 * body_.z - body_.zPrev) - spring_ * (0.5 * body_.zPrev - rest_) + r * body_.zPrev + drive) / d;
        forceToZ_ = 1.0 / d;
        return {&felt_, &patch_, zFree_ - head.average(patch_, When::Next),
                head.forceToDisplacement() * head.patchW2(patch_) + forceToZ_};
    }

    void finish(CircularMembrane<T>& head, double force, double etaNext) {
        head.push(patch_, force, head.forceToDisplacement());
        body_.advance(zFree_ - forceToZ_ * force);
        felt_.commit(etaNext);
    }

    // Moving mass, suspension spring and tip, on the membrane's energy() time grid.
    double energy() const {
        if (!on_) return 0.0;
        const double a = body_.z - rest_, b = body_.zPrev - rest_;
        return body_.kineticEnergy(k_) + 0.25 * spring_ * (a * a + b * b) + felt_.energy();
    }

    bool inContact() const { return on_ && felt_.eta > 0.0; }
    double position() const { return body_.z; } // m, the tip, along u
    double x() const { return x_; }
    double y() const { return y_; }
    const ActuatorParams& params() const { return params_; }

private:
    static void validate(const ActuatorParams& a) {
        if (!(a.mass > 0) || !(a.resonance > 0) || !(a.q >= 0) || !std::isfinite(a.preload) || !(a.stiffness > 0) ||
            !(a.exponent >= 1) || !(a.width > 0) || !(a.settleTime >= 0))
            throw std::invalid_argument("invalid actuator parameters");
    }
    void setCoefficients() {
        constexpr double pi = 3.141592653589793;
        const double w = 2.0 * pi * params_.resonance;
        spring_ = params_.mass * w * w;
        damping_ = params_.q > 0 ? params_.mass * w / params_.q : 0.0;
        body_.mass = params_.mass;
        felt_.stiffness = params_.stiffness;
        felt_.exponent = params_.exponent;
    }

    Patch patch_;
    PointMass body_;
    HertzContact felt_;
    ActuatorParams params_;
    double x_ = 0, y_ = 0, k_ = 0, base_ = 0, rest_ = 0, preloadNow_ = 0, preloadMid_ = 0;
    double spring_ = 0, damping_ = 0, zFree_ = 0, forceToZ_ = 0;
    bool on_ = false;
};

// A bow (or a rosined string pulled through the head) at a point, for
// Drum::setBow; see Friction. It has no mass: whoever plays it sets, each
// step, how hard it presses (the normal force) and how fast it moves along u
// (Drum::bow). What it rubs, the rod, is part of the head while the bow is on.
struct BowParams {
    double rodMass = 0.005;       // kg, fixed to the head under the bow; 0 = bare head
    double width = 0.01;          // m, the bow's patch on the head
    double staticFriction = 0.8;  // rosin's grip at rest...
    double dynamicFriction = 0.3; // ...and sliding fast
    double stribeck = 0.2;        // m/s: how fast the grip falls off with sliding speed
};

template <typename T>
class Bow {
public:
    using Patch = typename CircularMembrane<T>::Patch;
    using When = typename CircularMembrane<T>::When;

    void reserve(std::size_t points) { patch_.reserve(points); }

    void place(CircularMembrane<T>& head, double x, double y, const BowParams& b) {
        setParams(b);
        x_ = x;
        y_ = y;
        on_ = true;
        friction_.slipping = false;
        work_ = 0.0;
        attach(head); // the rod starts moving with the head there
    }
    void setParams(const BowParams& b) {
        if (!(b.rodMass >= 0) || !(b.width > 0) || !(b.staticFriction >= b.dynamicFriction) || !(b.dynamicFriction >= 0) ||
            !(b.stribeck > 0))
            throw std::invalid_argument("invalid bow parameters");
        params_ = b;
        friction_.staticFriction = b.staticFriction;
        friction_.dynamicFriction = b.dynamicFriction;
        friction_.stribeck = b.stribeck;
    }
    void remove() {
        on_ = false;
        patch_.clear();
    }
    bool on() const { return on_; }

    // Slide the bow to (x, y) on the same head while it plays: only where it
    // touches changes; the rod keeps its motion and the friction its state,
    // so a glide in small steps is smooth (place() starts the bow afresh).
    void moveTo(CircularMembrane<T>& head, double x, double y) {
        if (!on_) return;
        x_ = x;
        y_ = y;
        head.makePatch(x_, y_, params_.width, patch_);
    }
    // Onto another grid (or the same one retuned): the rod moves with the head there.
    void attach(CircularMembrane<T>& head) {
        if (!on_) return;
        k_ = head.timeStep();
        head.makePatch(x_, y_, params_.width, patch_);
        z_ = head.average(patch_, When::Now);
        zPrev_ = head.average(patch_, When::Before);
    }
    // The head is at rest (Drum::reset), and so is the rod.
    void settle() {
        friction_.slipping = false;
        work_ = 0.0;
        z_ = zPrev_ = 0.0;
    }

    // See Mallet::begin. `force` presses the bow on (N, >= 0); `velocity` is
    // its speed along u (m/s).
    Contact<T> begin(CircularMembrane<T>& head, double force, double velocity) {
        friction_.k = k_;
        friction_.normal = std::max(0.0, force);
        friction_.bowVelocity = velocity;
        friction_.uBefore = zPrev_;
        friction_.rodFree = 2.0 * z_ - zPrev_;
        friction_.rodCompliance = params_.rodMass > 0.0 ? k_ * k_ / params_.rodMass : 0.0;
        Contact<T> c{nullptr, &patch_, -head.average(patch_, When::Next), head.forceToDisplacement() * head.patchW2(patch_)};
        c.friction = &friction_;
        return c;
    }

    void finish(CircularMembrane<T>& head, double force, double etaNext) {
        head.push(patch_, force, head.forceToDisplacement());
        const double next = -etaNext;
        // The friction, from the rod's own equation: m (z+ - 2z + z-) / k^2 = friction - force.
        const double friction =
            params_.rodMass > 0.0 ? params_.rodMass * (next - 2.0 * z_ + zPrev_) / (k_ * k_) + force : force;
        const double v = (next - zPrev_) / (2.0 * k_);
        const double w = v - friction_.bowVelocity;
        // Stuck steps solve w = 0; rounding leaves it tiny against the bow's speed.
        const bool stuck = std::fabs(w) <= 1e-9 * (1.0 + std::fabs(friction_.bowVelocity));
        friction_.slipping = friction_.normal > 0.0 && !stuck;
        slipVelocity_ = friction_.slipping ? w : 0.0;
        work_ = k_ * friction * v; // J: what the bow did to head and rod this step
        zPrev_ = z_;
        z_ = next;
    }

    // The rod's kinetic energy, on the membrane's energy() time grid.
    double energy() const {
        if (!on_ || params_.rodMass <= 0.0) return 0.0;
        const double v = (z_ - zPrev_) / k_;
        return 0.5 * params_.rodMass * v * v;
    }

    double work() const { return work_; }                 // J, by the bow, last step
    double slipVelocity() const { return slipVelocity_; } // m/s, rod minus bow; 0 while stuck
    bool sticking() const { return on_ && friction_.normal > 0.0 && !friction_.slipping; }
    double x() const { return x_; }
    double y() const { return y_; }
    const BowParams& params() const { return params_; }
    const Patch& patch() const { return patch_; }

private:
    Patch patch_;
    Friction friction_;
    BowParams params_;
    double x_ = 0, y_ = 0, k_ = 0, work_ = 0, slipVelocity_ = 0, z_ = 0, zPrev_ = 0;
    bool on_ = false;
};

// Snare wires, for Drum::setSnares: strands of coiled wire stretched across
// the head along parallel chords, pressed against it. Each strand is a string
// (fixed at the rim, tension T, mass per metre mu, with loss) touching the
// head at points along it. When the head moves away faster than the wires
// can follow, they leave it and slap back: the buzz.
//
// The strainer presses the wires into the head with a force F0 at each touch
// point, which in a real drum holds the head slightly bent. Here the drum is
// modelled as motion about that bent shape, so at rest the head is flat and
// the wires lie on it, and the touch is
//   Psi(e) = Phi(e + e0) - Phi(e0) - F0 e,   Phi(x) = K/2 [x]_+^2,  F0 = K e0,
// where e = u - w is how far the head has moved into the wire. Psi is K/2 e^2
// while touching (e >= -e0) and a steady pull -F0 e once the head has pulled
// away by more than e0: the wire's press, which the head no longer feels,
// leaves the bent head's pull. Psi is convex with its least at e = 0, so it
// takes the energy-conserving form of HertzContact,
//   F = (Psi(e[n+1]) - Psi(e[n-1])) / (e[n+1] - e[n-1]),
// solved in closed form (Psi is quadratic or linear on each side of -e0).
//
// Every touch point is one grid point of the head (no two share one), so a
// step's touches are independent but for what couples them all at once (the
// air, the stretch) and for the few patches (mallet, marble...) on top of
// them: Drum solves them together.
struct SnareParams {
    int strands = 8;
    double width = 0.07;          // m: the band of wires, across them
    double offset = 0.0;          // the band's middle from the head's, across the wires, units of the radius
    double angle = 0.0;           // rad: the wires run this way (0 = along x)
    double press = 4.0;           // N: all the wires together, pressing on the head
    double tension = 30.0;        // N, each strand
    double linearDensity = 0.004; // kg/m, each strand
    double t60 = 0.3;             // s: how long the wires ring on their own (0 = lossless)
    double hfDamping = 1e-4;      // m^2/s, sigma1: the wires' high-frequency loss
    double stiffness = 1e5;       // K, N/m: each touch point
    double spacing = 0.01;        // m: touch points along a strand, at least this far apart
};

template <typename T>
class Snares {
public:
    static constexpr int kMaxStrands = 24;
    static constexpr int kMaxSegments = 64; // per strand: the touch points are the nodes between
    static constexpr int kMaxTouches = kMaxStrands * (kMaxSegments - 1);

    Snares()
        : w_(kStride * kMaxStrands), w1_(kStride * kMaxStrands), w2_(kStride * kMaxStrands), scratch_(kStride),
          idx_(kMaxTouches), node_(kMaxTouches), give_(kMaxTouches), e_(kMaxTouches), ePrev_(kMaxTouches),
          free_(kMaxTouches), next_(kMaxTouches), force_(kMaxTouches) {}

    // For heads up to maxSide points on a side; then nothing allocates.
    void reserve(std::size_t maxSide) {
        touchAt_.reserve(maxSide * maxSide);
    }

    // Lay the wires on the head, at rest.
    void place(CircularMembrane<T>& head, const SnareParams& p) {
        validate(p);
        params_ = p;
        if (!on_) { // from nothing: the wires at rest
            for (auto* v : {&w_, &w1_, &w2_}) std::fill(v->begin(), v->end(), 0.0);
            for (auto& s : strands_) s.segments = 0;
            touches_ = 0;
        }
        on_ = true;
        attach(head);
    }
    void remove() {
        on_ = false;
        touches_ = 0;
        touchAt_.clear();
    }
    bool on() const { return on_; }
    const SnareParams& params() const { return params_; }

    // Onto another grid (or the same one retuned): lay the strands out again
    // (a strand with a new number of segments keeps its shape) and read the
    // head under them.
    void attach(CircularMembrane<T>& head) {
        if (!on_) return;
        constexpr double ln1000 = 6.907755278982137;
        k_ = head.timeStep();
        const double radius = head.params().radius;
        const double c2 = params_.tension / params_.linearDensity;
        const double s0 = params_.t60 > 0 ? ln1000 / params_.t60 : 0.0;
        const double s1 = params_.hfDamping;
        const double hMin = std::sqrt(c2 * k_ * k_ + 4.0 * s1 * k_);
        const double ux = std::cos(params_.angle), uy = std::sin(params_.angle); // along
        const double vx = -uy, vy = ux;                                          // across
        const int count = params_.strands;
        for (int s = 0; s < kMaxStrands; ++s) {
            Strand& st = strands_[s];
            int segments = 0;
            double half = 0;
            if (s < count) {
                const double across = params_.offset +
                    (count > 1 ? (static_cast<double>(s) / (count - 1) - 0.5) * params_.width / radius : 0.0);
                if (std::fabs(across) < 0.995) {
                    half = std::sqrt(1.0 - across * across);
                    const double length = 2.0 * half * radius;
                    const double h = std::max({hMin, params_.spacing, length / kMaxSegments});
                    segments = static_cast<int>(std::floor(length / h));
                    if (segments < 2) segments = 0;
                    st.across = across;
                }
            }
            if (segments != st.segments) resample(s, st.segments, segments);
            st.segments = segments;
            st.half = half;
            if (segments == 0) continue;
            const double h = 2.0 * half * radius / segments;
            const double denom = 1.0 + s0 * k_;
            st.a = 2.0 / denom;
            st.b = (1.0 - s0 * k_) / denom;
            st.lam2 = c2 * k_ * k_ / (h * h) / denom;
            st.sig = 2.0 * s1 * k_ / (h * h) / denom;
            st.give = k_ * k_ / (params_.linearDensity * h * denom);
            st.h = h;
        }
        // The touch points: one per node, one per head point.
        const std::size_t points = head.gridSize() * head.gridSize();
        touchAt_.assign(points, -1);
        touches_ = 0;
        for (int s = 0; s < count && s < kMaxStrands; ++s) {
            const Strand& st = strands_[s];
            for (int m = 1; m < st.segments; ++m) {
                const double along = (2.0 * m / st.segments - 1.0) * st.half;
                const double x = along * ux + st.across * vx, y = along * uy + st.across * vy;
                const std::size_t p = head.pointNear(x, y);
                if (p == CircularMembrane<T>::npos || touchAt_[p] >= 0) continue;
                touchAt_[p] = touches_;
                idx_[touches_] = p;
                node_[touches_] = s * kStride + m;
                give_[touches_] = st.give;
                ++touches_;
            }
        }
        const double each = touches_ > 0 ? params_.press / touches_ : 0.0;
        press_ = each;
        stiffness_ = params_.stiffness;
        gap_ = each / stiffness_;
        for (int t = 0; t < touches_; ++t) {
            e_[t] = head.at(idx_[t], When::Now) - w_[node_[t]];
            ePrev_[t] = head.at(idx_[t], When::Before) - w1_[node_[t]];
            force_[t] = 0.0;
        }
    }

    // Silence: the wires at rest on the head (at rest too).
    void settle(CircularMembrane<T>& head) {
        if (!on_) return;
        for (auto* v : {&w_, &w1_, &w2_}) std::fill(v->begin(), v->end(), 0.0);
        for (int t = 0; t < touches_; ++t) {
            e_[t] = head.at(idx_[t], When::Now);
            ePrev_[t] = head.at(idx_[t], When::Before);
        }
    }

    int touches() const { return touches_; }
    // The wires' nodes, whatever the grid: at most this many touch points
    // (nodes on the same grid point share it).
    int nodes() const {
        int n = 0;
        for (const Strand& st : strands_) n += std::max(st.segments - 1, 0);
        return on_ ? n : 0;
    }

    // After the head's beginStep(): the wires without the head, and each
    // touch's e[n+1] if there were no force (free) and how much e[n+1] falls
    // per newton (give, plus the head's).
    void begin(const CircularMembrane<T>& head) {
        for (int s = 0; s < params_.strands && s < kMaxStrands; ++s) {
            const Strand& st = strands_[s];
            if (st.segments == 0) continue;
            const double* __restrict w = w_.data() + s * kStride;
            const double* __restrict w1 = w1_.data() + s * kStride;
            double* __restrict out = w2_.data() + s * kStride;
            for (int m = 1; m < st.segments; ++m) {
                const double lap = w[m - 1] - 2.0 * w[m] + w[m + 1];
                const double lap1 = w1[m - 1] - 2.0 * w1[m] + w1[m + 1];
                out[m] = st.a * w[m] - st.b * w1[m] + st.lam2 * lap + st.sig * (lap - lap1);
            }
        }
        for (int t = 0; t < touches_; ++t) free_[t] = head.at(idx_[t], When::Next) - w2_[node_[t]];
    }

    // The energy-conserving force at a touch, for e[n+1] = free - compliance
    // F (F > 0 presses the head back and the wire on), and e[n+1].
    // `slope` is dF/dfree.
    double solve(int t, double free, double compliance, double& eNext, double& slope) const {
        const double K = stiffness_, F0 = press_, b = -gap_, y = ePrev_[t], C = compliance;
        double x, a, dHdx;
        if (y >= b) { // touching at n-1
            a = 1.0 + 0.5 * C * K;
            x = (free - 0.5 * C * K * y) / a;
            if (x >= b) { eNext = x; slope = 0.5 * K / a; return 0.5 * K * (x + y); }
            // Pulled away by n+1: the smaller root of
            //   x^2 - (free + y + C F0) x + free y + C F0 b + C K/2 (b - y)(b + y) = 0.
            const double B = -(free + y + C * F0);
            x = std::min(root(1.0, B, free * y + C * F0 * b + 0.5 * C * K * (b - y) * (b + y), false), b);
            dHdx = 2.0 * x + B;
        } else { // apart at n-1
            x = free + C * F0;
            if (x < b) { eNext = x; slope = 0.0; return -F0; }
            // Touching by n+1: the larger root of
            //   (1 + C K/2) x^2 - (free + y) x + free y - C K/2 b^2 - C F0 (b - y) = 0.
            a = 1.0 + 0.5 * C * K;
            x = std::max(root(a, -(free + y), free * y - 0.5 * C * K * b * b - C * F0 * (b - y), true), b);
            dHdx = 2.0 * a * x - (free + y);
        }
        eNext = x;
        // dH/dfree = y - x, so dx/dfree = (x - y) / dH/dx.
        const double dx = dHdx != 0.0 ? std::clamp((x - y) / dHdx, 0.0, 1.0) : 1.0;
        slope = (1.0 - dx) / C;
        return (free - x) / C;
    }

    // Push the head and the wires with the forces Drum solved, and advance.
    void finish(CircularMembrane<T>& head) {
        const double forceToU = head.forceToDisplacement();
        for (int t = 0; t < touches_; ++t) {
            const double f = force_[t];
            head.pushAt(idx_[t], -f, forceToU);
            w2_[node_[t]] += give_[t] * f;
            ePrev_[t] = e_[t];
            e_[t] = next_[t];
        }
        std::swap(w1_, w_);
        std::swap(w_, w2_);
    }

    // Wires and touches, on the membrane's energy() time grid.
    double energy() const {
        if (!on_) return 0.0;
        double sum = 0.0;
        for (int s = 0; s < params_.strands && s < kMaxStrands; ++s) {
            const Strand& st = strands_[s];
            if (st.segments == 0) continue;
            const double* w = w_.data() + s * kStride;
            const double* w1 = w1_.data() + s * kStride;
            double kinetic = 0.0, potential = 0.0;
            for (int m = 1; m < st.segments; ++m) {
                const double v = (w[m] - w1[m]) / k_;
                kinetic += v * v;
            }
            for (int m = 0; m < st.segments; ++m) potential += (w[m + 1] - w[m]) * (w1[m + 1] - w1[m]);
            sum += 0.5 * params_.linearDensity * st.h * kinetic + 0.5 * params_.tension / st.h * potential;
        }
        for (int t = 0; t < touches_; ++t) sum += 0.5 * (psi(e_[t]) + psi(ePrev_[t]));
        return sum;
    }

    // How many touch points are off the head now.
    int apart() const {
        int n = 0;
        for (int t = 0; t < touches_; ++t) n += e_[t] < -gap_;
        return n;
    }

    // For Drum's solve.
    std::size_t point(int t) const { return idx_[t]; }
    int touchAt(std::size_t point) const { return point < touchAt_.size() ? touchAt_[point] : -1; }
    double give(int t) const { return give_[t]; }
    double& free(int t) { return free_[t]; }
    double& force(int t) { return force_[t]; }
    double& next(int t) { return next_[t]; }

    // A strand's displacement, for tests and pictures: nodes 0..segments.
    int segments(int strand) const { return strands_[strand].segments; }
    double wire(int strand, int node) const { return w_[strand * kStride + node]; }

private:
    using When = typename CircularMembrane<T>::When;
    static constexpr int kStride = kMaxSegments + 1;

    struct Strand {
        int segments = 0;
        double half = 0, across = 0, h = 0;
        double a = 0, b = 0, lam2 = 0, sig = 0, give = 0;
    };

    static void validate(const SnareParams& p) {
        if (p.strands < 1 || p.strands > kMaxStrands || !(p.width >= 0) || !std::isfinite(p.offset) ||
            !std::isfinite(p.angle) || !(p.press >= 0) || !(p.tension > 0) || !(p.linearDensity > 0) || !(p.t60 >= 0) ||
            !(p.hfDamping >= 0) || !(p.stiffness > 0) || !(p.spacing >= 0))
            throw std::invalid_argument("invalid snare parameters");
    }

    // Psi, above.
    double psi(double e) const {
        if (e >= -gap_) return 0.5 * stiffness_ * e * e;
        return -0.5 * press_ * gap_ - press_ * e;
    }

    // A root of a x^2 + b x + c, the larger or the smaller (a > 0).
    static double root(double a, double b, double c, bool larger) {
        const double disc = std::max(0.0, b * b - 4.0 * a * c);
        const double q = -0.5 * (b + std::copysign(std::sqrt(disc), b));
        const double r1 = q / a, r2 = q != 0.0 ? c / q : r1;
        return larger ? std::max(r1, r2) : std::min(r1, r2);
    }

    // A strand's shape onto a new number of segments, its ends fixed.
    void resample(int s, int from, int to) {
        for (auto* v : {&w_, &w1_}) {
            double* w = v->data() + s * kStride;
            if (from < 2 || to < 2) { std::fill(w, w + kStride, 0.0); continue; }
            for (int m = 0; m <= from; ++m) scratch_[m] = w[m];
            for (int m = 0; m <= to; ++m) {
                const double x = static_cast<double>(m) * from / to;
                const int i = std::min(static_cast<int>(x), from - 1);
                const double f = x - i;
                w[m] = (1.0 - f) * scratch_[i] + f * scratch_[i + 1];
            }
            std::fill(w + to + 1, w + kStride, 0.0);
        }
    }

    SnareParams params_;
    bool on_ = false;
    double k_ = 0, press_ = 0, stiffness_ = 1, gap_ = 0;
    Strand strands_[kMaxStrands];
    std::vector<double> w_, w1_, w2_, scratch_; // wires at n, n-1, n+1 (m), strand s from s * kStride
    // The touch points: the head's grid point and the wire's node, and this step's numbers.
    int touches_ = 0;
    std::vector<int> touchAt_; // grid point -> touch, or -1
    std::vector<std::size_t> idx_;
    std::vector<int> node_;
    std::vector<double> give_, e_, ePrev_, free_, next_, force_;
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
// A second head (the bottom, resonant head) closes the other end: the volume
// is what both heads push in, so the pressure one makes pushes on the other.
// Each head's u counts into the cavity as positive.
template <typename T>
class AirCavity {
public:
    using Patch = typename CircularMembrane<T>::Patch;
    using When = typename CircularMembrane<T>::When;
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

    // Join the cavity to its heads (again, after a new grid): read the volume
    // they hold now. `bottom` may be null: one head. The port carries on.
    void attach(CircularMembrane<T>& top, CircularMembrane<T>* bottom = nullptr) {
        CircularMembrane<T>* heads[2] = {&top, bottom};
        sides_ = bottom ? 2 : 1;
        top.setVolumeTracking(on());
        if (bottom) bottom->setVolumeTracking(on());
        if (!on()) return;
        double now = -portArea_ * x_, before = -portArea_ * xPrev_;
        for (int s = 0; s < sides_; ++s) {
            Side& d = side_[s];
            d.head = heads[s];
            d.head->makeWholePatch(d.whole);
            d.area = d.head->interiorArea();
            now += d.area * d.head->average(d.whole, When::Now);
            before += d.area * d.head->average(d.whole, When::Before);
        }
        k_ = top.timeStep();
        volume_ = now;
        volumePrev_ = before;
    }

    // After the heads' beginStep(), before the contacts: the cavity's response.
    void prepare() {
        // Port at n+1 with no pressure, and per pascal.
        if (portMass_ > 0) {
            const double a = portMass_ / (k_ * k_), r = portLoss_ / (2.0 * k_);
            xFree_ = (a * (2.0 * x_ - xPrev_) + r * xPrev_) / (a + r);
            xPerPa_ = portArea_ / (a + r);
        } else {
            xFree_ = xPerPa_ = 0.0;
        }
        // V[n+1] falls by `compliance_` per pascal: each head gives (a force of
        // p times its area over the whole head) and the port gives.
        compliance_ = portArea_ * xPerPa_;
        for (int s = 0; s < sides_; ++s) {
            Side& d = side_[s];
            d.forceToU = d.head->forceToDisplacement();
            compliance_ += d.area * d.area * d.forceToU * d.head->patchW2(d.whole);
        }
        gain_ = 0.5 * stiffness_ / (1.0 + 0.5 * stiffness_ * compliance_);
    }

    // For the joint solve. A force F_j on a patch j of either head raises the
    // volume by reach_j F_j, so the pressure is pressureNow() + gain() sum
    // reach_j F_j; a pressure p lowers a patch i's average by reach_i p.
    double reach(const CircularMembrane<T>& head, const Patch& patch) const {
        const Side& d = sideOf(head);
        return d.area * d.forceToU * head.crossW2(patch, d.whole);
    }
    // reach() for a single grid point.
    double reachAt(const CircularMembrane<T>& head, std::size_t idx) const {
        const Side& d = sideOf(head);
        const double n = static_cast<double>(head.interiorPoints());
        return d.area * d.forceToU * (1.0 / n - head.stretchCoupling() * head.lapAt(idx) * head.stretchReach(d.whole));
    }
    double gain() const { return gain_; }
    // p = K (V[n+1] + V[n-1]) / 2 with V[n+1] = free - compliance p, for the
    // heads as they are now.
    double pressureNow() const { return gain_ * (freeVolume() + volumePrev_); }

    // Solve the pressure, push the heads, move the port.
    void interact() {
        const double p = pressureNow();
        for (int s = 0; s < sides_; ++s) side_[s].head->push(side_[s].whole, -side_[s].area * p, side_[s].forceToU);
        const double xNext = xFree_ + xPerPa_ * p;
        xPrev_ = x_;
        x_ = xNext;
        volumePrev_ = volume_;
        volume_ = -portArea_ * x_; // = free - compliance p
        for (int s = 0; s < sides_; ++s) volume_ += side_[s].area * side_[s].head->average(side_[s].whole, When::Next);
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
    struct Side {
        CircularMembrane<T>* head = nullptr;
        Patch whole;
        double area = 0, forceToU = 0;
    };
    const Side& sideOf(const CircularMembrane<T>& head) const { return sides_ > 1 && side_[1].head == &head ? side_[1] : side_[0]; }
    double freeVolume() const {
        double v = -portArea_ * xFree_;
        for (int s = 0; s < sides_; ++s) v += side_[s].area * side_[s].head->average(side_[s].whole, When::Next);
        return v;
    }

    CavityParams params_;
    Side side_[2];
    int sides_ = 1;
    double stiffness_ = 0, portArea_ = 0, portMass_ = 0, portLoss_ = 0;
    double k_ = 0;
    double x_ = 0, xPrev_ = 0;               // port plug, outward, at n and n-1 (m)
    double volume_ = 0, volumePrev_ = 0;     // V at n and n-1 (m^3)
    double pressure_ = 0;
    // This step's response.
    double xFree_ = 0, xPerPa_ = 0, compliance_ = 0, gain_ = 0;
};

// The scene: a membrane and what is attached to it. The membrane is not owned,
// so a player can swap heads (a grid change) with setHead().
template <typename T>
class Drum {
public:
    explicit Drum(CircularMembrane<T>& head) : head_(&head) {
        for (auto* v : {&touchA1_, &touchA2_, &touchC_, &touchBase_}) v->reserve(Snares<T>::kMaxTouches);
        overlaps_.reserve(kMaxContacts * Snares<T>::kMaxTouches);
    }

    // Buffers for heads up to maxSide points on a side. After this, and the
    // head's own reserve(), hits and steps allocate nothing.
    void reserve(std::size_t maxSide) {
        mallet_.reserve(maxSide * maxSide);
        marble_.reserve(maxSide * maxSide);
        actuator_.reserve(maxSide * maxSide);
        bow_.reserve(maxSide * maxSide);
        snares_.reserve(maxSide);
        shell_.reserve(maxSide);
    }

    // Attach to other membranes, such as ones with a new grid that have taken
    // over the vibration (`bottom` null: no bottom head). Patches belong to a
    // grid, so the mallet is dropped.
    void setHeads(CircularMembrane<T>& head, CircularMembrane<T>* bottom) {
        head_->setVolumeTracking(false);
        if (bottom_) bottom_->setVolumeTracking(false);
        const bool wasBelow = snaresOnBottom();
        head_ = &head;
        bottom_ = bottom;
        if (!bottom_) bottomOut_ = 0;
        mallet_.clear();
        cavity_.attach(head, bottom_);
        marble_.attach(head);
        actuator_.attach(head);
        bow_.attach(head);
        if (snares_.on() && wasBelow != snaresOnBottom()) snares_.place(wires(), snareParams_); // moved to the other head
        else snares_.attach(wires());
        shell_.attach(head);
    }
    void setHead(CircularMembrane<T>& head) { setHeads(head, nullptr); }

    // A second head closing the shell's other end (the bottom, resonant head),
    // joined to the top one through the air: with no cavity they don't touch.
    // Null takes it away. The top head keeps its motion; the bottom one keeps
    // whatever motion it has. Snares on the bottom move with it.
    void setBottom(CircularMembrane<T>* bottom) {
        if (bottom == bottom_) return;
        if (bottom_) bottom_->setVolumeTracking(false);
        bottom_ = bottom;
        bottomOut_ = 0;
        cavity_.attach(*head_, bottom_);
        if (snaresBelow_ && snares_.on()) snares_.place(wires(), snareParams_);
    }
    CircularMembrane<T>* bottom() { return bottom_; }
    const CircularMembrane<T>* bottom() const { return bottom_; }
    // The bottom head's velocity at its pickup for the last step, m/s.
    T bottomOut() const { return bottomOut_; }

    // Air under the head (volume 0: none). Applies at once, to a ringing head too.
    void setCavity(const CavityParams& c) {
        cavity_.setParams(c);
        cavity_.attach(*head_, bottom_);
    }
    const AirCavity<T>& cavity() const { return cavity_; }

    // After head().retune(): the head's area and coefficients changed under
    // the cavity, so it reads the head again.
    // Call it after retuning the bottom head too.
    void headRetuned() {
        cavity_.attach(*head_, bottom_);
        marble_.attach(*head_);
        actuator_.attach(*head_);
        bow_.attach(*head_);
        snares_.attach(wires());
        shell_.attach(*head_);
    }

    // The shell under the head (see ModalShell), or new settings for it,
    // keeping it ringing. It listens at two angles (rad) round its outside.
    void setShell(const ShellParams& s) {
        shell_.setParams(s);
        shell_.attach(*head_);
    }
    void setShellMics(double left, double right) { shell_.setMics(left, right); }
    void removeShell() { shell_.remove(); }
    const ModalShell<T>& shell() const { return shell_; }

    // Snare wires under the head (see Snares), or new settings for them,
    // keeping them as they move.
    void setSnares(const SnareParams& s) {
        snareParams_ = s;
        snares_.place(wires(), s);
    }
    void removeSnares() { snares_.remove(); }
    const Snares<T>& snares() const { return snares_; }
    // Which head the snares lie on: the bottom one, when there is one, or the top.
    void setSnaresBelow(bool below) {
        if (below == snaresBelow_) return;
        CircularMembrane<T>& was = wires();
        snaresBelow_ = below;
        if (&wires() != &was && snares_.on()) snares_.place(wires(), snareParams_);
    }
    bool snaresOnBottom() const { return snaresBelow_ && bottom_; }

    // A voice-coil actuator mounted over x, y (units of the radius), or moved there.
    void setActuator(double x, double y, const ActuatorParams& a = ActuatorParams{}) { actuator_.place(*head_, x, y, a); }
    // New actuator settings without moving it.
    void setActuatorParams(const ActuatorParams& a) { actuator_.setParams(a); }
    void removeActuator() { actuator_.remove(); }

    // A bow at x, y (units of the radius), or moved there; see Bow.
    void setBow(double x, double y, const BowParams& b = BowParams{}) { bow_.place(*head_, x, y, b); }
    void setBowParams(const BowParams& b) { bow_.setParams(b); }
    // Slide the bow while it plays (see Bow::moveTo).
    void moveBow(double x, double y) { bow_.moveTo(*head_, x, y); }
    void removeBow() { bow_.remove(); }
    const Bow<T>& bowing() const { return bow_; }
    // How hard the bow presses (N) and how fast it moves along u (m/s), for the
    // next step(). Force 0 lifts it off.
    void bow(double force, double velocity) {
        bowForce_ = force;
        bowVelocity_ = velocity;
    }
    const Actuator<T>& actuator() const { return actuator_; }
    // The coil's force for the next step(), N (positive pushes into the head).
    void drive(double force) { drive_ = force; }

    // A marble resting on the head at x, y (units of the radius), or move it there.
    void setMarble(double x, double y, const MarbleParams& m = MarbleParams{}) { marble_.place(*head_, x, y, m); }
    void removeMarble() { marble_.remove(); }
    // Tilt the drum: `tilt` rad from flat, downhill towards `direction` rad from
    // the x axis. Only the marble feels it. Leaves the marble where it is.
    void setTilt(double tilt, double direction) { marble_.setTilt(tilt, direction); }
    const Marble<T>& marble() const { return marble_; }

    CircularMembrane<T>& head() { return *head_; }
    const CircularMembrane<T>& head() const { return *head_; }

    void hitMallet(double x, double y, double velocity, const MalletParams& m = MalletParams{}) {
        mallet_.hit(*head_, x, y, velocity, m);
    }

    // Advance one sample. Returns the membrane velocity at the pickup, in m/s.
    T step() {
        head_->beginStep();
        if (bottom_) bottom_->beginStep();
        const bool air = cavity_.on();
        if (air) cavity_.prepare();
        Contact<T> c[kMaxContacts];
        int n = 0, malletAt = -1, marbleAt = -1, actuatorAt = -1, bowAt = -1;
        if (mallet_.active()) { malletAt = n; c[n++] = mallet_.begin(*head_); }
        if (marble_.on()) { marbleAt = n; c[n++] = marble_.begin(*head_); }
        if (actuator_.on()) { actuatorAt = n; c[n++] = actuator_.begin(*head_, drive_); }
        // A grid too coarse to have a point under the bow (one with no interior) has nothing to bow.
        if (bow_.on() && !bow_.patch().empty()) { bowAt = n; c[n++] = bow_.begin(*head_, bowForce_, bowVelocity_); }
        const bool wires = snares_.on() && snares_.touches() > 0;
        if (wires) snares_.begin(this->wires());
        double force[kMaxContacts] = {}, next[kMaxContacts] = {};
        if (wires) solveWithSnares(c, n, air, force, next);
        else if (n > 0) solveContacts(c, n, air, force, next);
        if (malletAt >= 0) mallet_.finish(*head_, force[malletAt], next[malletAt]);
        if (marbleAt >= 0) marble_.finish(*head_, force[marbleAt], next[marbleAt]);
        if (actuatorAt >= 0) actuator_.finish(*head_, force[actuatorAt], next[actuatorAt]);
        if (bowAt >= 0) bow_.finish(*head_, force[bowAt], next[bowAt]);
        if (wires) snares_.finish(this->wires());
        if (air) cavity_.interact(); // the pressure the solve assumed
        const T out = head_->endStep();
        if (bottom_) bottomOut_ = bottom_->endStep();
        if (shell_.on()) shell_.step(*head_);
        return out;
    }

    // Silence: the head at rest and no mallet.
    void reset() {
        head_->reset();
        if (bottom_) bottom_->reset();
        bottomOut_ = 0;
        mallet_.clear();
        cavity_.reset();
        marble_.settle(*head_); // stays where it is, at rest
        actuator_.settle(*head_);
        bow_.settle();
        snares_.settle(wires());
        shell_.reset();
    }

    // Membrane (its energy() is per unit density) plus mallet, in joules.
    double totalEnergy() const {
        return head_->params().density * head_->energy() + (bottom_ ? bottom_->params().density * bottom_->energy() : 0.0) +
               mallet_.energy() + cavity_.energy() + marble_.energy() + actuator_.energy() + bow_.energy() + snares_.energy();
    }
    double malletEnergy() const { return mallet_.energy(); }
    bool malletInContact() const { return mallet_.inContact(); }
    bool malletActive() const { return mallet_.active(); }

private:
    // The contacts' forces together. Through the head (shared patches) and
    // the air, each compression depends on every force:
    //   eta_i = free_i - sum_j C_ij F_j,
    // C_ij = forceToU crossW2(i, j) - reach_i gain reach_j (+ the body's own
    // give on the diagonal). Each contact's force is solved in turn with the
    // others held, until they agree (block Gauss-Seidel: the coupling between
    // separate patches is weak, so it settles in a few rounds).
    void solveContacts(Contact<T>* c, int n, bool air, double* force, double* next) {
        const double forceToU = head_->forceToDisplacement();
        double reach[kMaxContacts] = {}, C[kMaxContacts][kMaxContacts] = {};
        if (air) {
            const double p0 = cavity_.pressureNow();
            for (int i = 0; i < n; ++i) {
                reach[i] = cavity_.reach(*head_, *c[i].patch);
                c[i].free += reach[i] * p0;
            }
        }
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
                C[i][j] = (i == j ? c[i].compliance : forceToU * head_->crossW2(*c[i].patch, *c[j].patch)) -
                          reach[i] * cavity_.gain() * reach[j];
        for (int round = 0; round < 50; ++round) {
            double change = 0.0, size = 0.0;
            for (int i = 0; i < n; ++i) {
                double free = c[i].free;
                for (int j = 0; j < n; ++j)
                    if (j != i) free -= C[i][j] * force[j];
                const double f = c[i].felt ? c[i].felt->forceFor(free, C[i][i], next[i])
                                           : c[i].friction->forceFor(free, C[i][i], next[i]);
                change = std::max(change, std::fabs(f - force[i]));
                size = std::max(size, std::fabs(f));
                force[i] = f;
            }
            if (n == 1 || change <= 1e-14 * size) break;
        }
    }

    // solveContacts() with the snares' touch points too. A touch's force
    // presses the head the other way (its compression is u - w, not z - u),
    // and touches share no grid point, so the coupling between touches is
    // only the air's and the stretch's (each a product, a_i g a_j), and
    // between a touch and a patch also the patch's weight at the touch:
    //   C_ij = s_i s_j (forceToU W_ij - g1 a1_i a1_j - g2 a2_i a2_j),
    // s = 1 for a patch and -1 for a touch, a1 = lapAverage (the stretch),
    // a2 = reach (the air). So with the patches' forces held, touch t's
    //   e[n+1] = base_t + g1 a1_t P1 + g2 a2_t P2 - (give_t + forceToU) F_t,
    // where P_r = sum over touches of a_r F: given P1 and P2 the touches
    // are independent, and Newton finds the P that agrees with their forces,
    // in a pass or two over them. The patches and the touches take turns.
    void solveWithSnares(Contact<T>* c, int n, bool air, double* force, double* next) {
        CircularMembrane<T>& head = *head_;
        // The wires' head: the top one (shared with the patches), or the
        // bottom one, which meets the top only through the air.
        CircularMembrane<T>& under = wires();
        const bool shared = &under == &head;
        const double forceToU = head.forceToDisplacement(), wireForceToU = under.forceToDisplacement();
        const double g1 = wireForceToU * under.stretchCoupling(), g2 = air ? cavity_.gain() : 0.0;
        const bool stretch = g1 != 0.0;
        const double p0 = air ? cavity_.pressureNow() : 0.0;
        // The patches, as solveContacts(). a1: how a patch's force reaches the
        // wires through the stretch, only on the same head.
        double a1[kMaxContacts] = {}, a2[kMaxContacts] = {}, C[kMaxContacts][kMaxContacts] = {};
        for (int i = 0; i < n; ++i) {
            if (air) {
                a2[i] = cavity_.reach(head, *c[i].patch);
                c[i].free += a2[i] * p0;
            }
            a1[i] = shared ? head.stretchReach(*c[i].patch) : 0.0;
        }
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
                C[i][j] = (i == j ? c[i].compliance : forceToU * head.crossW2(*c[i].patch, *c[j].patch)) - a2[i] * g2 * a2[j];
        // The touches.
        Snares<T>& sn = snares_;
        const int m = sn.touches();
        touchA1_.resize(m);
        touchA2_.resize(m);
        touchC_.resize(m);
        touchBase_.resize(m);
        for (int t = 0; t < m; ++t) {
            const std::size_t p = sn.point(t);
            const double r = air ? cavity_.reachAt(under, p) : 0.0;
            touchA1_[t] = stretch ? under.lapAt(p) : 0.0;
            touchA2_[t] = r;
            sn.free(t) -= r * p0;
            touchC_[t] = sn.give(t) + wireForceToU;
            sn.force(t) = 0.0;
        }
        // Touches under a patch: (patch, touch, weight).
        overlaps_.clear();
        for (int i = 0; i < n && shared; ++i) {
            const auto& patch = *c[i].patch;
            for (std::size_t l = 0; l < patch.idx.size(); ++l) {
                const int t = sn.touchAt(patch.idx[l]);
                if (t >= 0) overlaps_.push_back({i, t, patch.w[l]});
            }
        }
        double S1 = 0.0, S2 = 0.0; // sum over touches of a1 F, a2 F
        for (int round = 0; round < 50; ++round) {
            // The patches, the touches held.
            double change = 0.0, size = 0.0;
            if (n > 0) {
                double underTouches[kMaxContacts] = {};
                for (const auto& o : overlaps_) underTouches[o.patch] += o.w * sn.force(o.touch);
                for (int i = 0; i < n; ++i) {
                    double free = c[i].free + forceToU * underTouches[i] - g1 * a1[i] * S1 - g2 * a2[i] * S2;
                    for (int j = 0; j < n; ++j)
                        if (j != i) free -= C[i][j] * force[j];
                    const double f = c[i].felt ? c[i].felt->forceFor(free, C[i][i], next[i])
                                               : c[i].friction->forceFor(free, C[i][i], next[i]);
                    change = std::max(change, std::fabs(f - force[i]));
                    size = std::max(size, std::fabs(f));
                    force[i] = f;
                }
                // The touches were solved for patch forces this close to these.
                if (round > 0 && change <= 1e-14 * size) break;
            }
            // The touches, the patches held.
            double D1 = 0.0, D2 = 0.0; // sum over patches of a1 F, a2 F
            for (int i = 0; i < n; ++i) {
                D1 += a1[i] * force[i];
                D2 += a2[i] * force[i];
            }
            for (int t = 0; t < m; ++t) touchBase_[t] = sn.free(t) - g1 * touchA1_[t] * D1 - g2 * touchA2_[t] * D2;
            for (const auto& o : overlaps_) touchBase_[o.touch] += forceToU * o.w * force[o.patch];
            solveTouches(g1, g2, S1, S2);
            if (n == 0) break;
        }
    }

    // The touches with the patches held: P1 and P2 by Newton, from the last
    // ones. Leaves each touch's force and e[n+1], and their sums S.
    void solveTouches(double g1, double g2, double& S1, double& S2) {
        Snares<T>& sn = snares_;
        const int m = sn.touches();
        const double* a1 = touchA1_.data();
        const double* a2 = touchA2_.data();
        double P1 = S1, P2 = S2;
        for (int iteration = 0; iteration < 50; ++iteration) {
            double s1 = 0.0, s2 = 0.0, scale1 = 0.0, scale2 = 0.0, j11 = 0.0, j12 = 0.0, j22 = 0.0;
            for (int t = 0; t < m; ++t) {
                double slope;
                const double f = sn.solve(t, touchBase_[t] + g1 * a1[t] * P1 + g2 * a2[t] * P2, touchC_[t], sn.next(t), slope);
                sn.force(t) = f;
                s1 += a1[t] * f;
                s2 += a2[t] * f;
                scale1 += std::fabs(a1[t] * f);
                scale2 += std::fabs(a2[t] * f);
                j11 += a1[t] * slope * a1[t];
                j12 += a1[t] * slope * a2[t];
                j22 += a2[t] * slope * a2[t];
            }
            S1 = s1;
            S2 = s2;
            const double r1 = P1 - s1, r2 = P2 - s2;
            if (std::fabs(r1) <= 1e-14 * scale1 && std::fabs(r2) <= 1e-14 * scale2) break;
            // J = I - [a1; a2] diag(slope) [g1 a1, g2 a2]; P -= J^-1 r.
            const double A = 1.0 - j11 * g1, B = -j12 * g2, Cc = -j12 * g1, D = 1.0 - j22 * g2;
            const double det = A * D - B * Cc;
            if (!(det > 0.0)) { P1 = s1; P2 = s2; continue; } // can't happen; fall back to a plain step
            P1 -= (D * r1 - B * r2) / det;
            P2 -= (A * r2 - Cc * r1) / det;
        }
    }

    struct Overlap {
        int patch, touch;
        double w;
    };

    // The head the snares lie on.
    CircularMembrane<T>& wires() { return snaresBelow_ && bottom_ ? *bottom_ : *head_; }

    CircularMembrane<T>* head_;
    CircularMembrane<T>* bottom_ = nullptr;
    T bottomOut_ = 0;
    bool snaresBelow_ = false;
    SnareParams snareParams_;
    static constexpr int kMaxContacts = 4;
    Mallet<T> mallet_;
    Marble<T> marble_;
    Actuator<T> actuator_;
    Bow<T> bow_;
    AirCavity<T> cavity_;
    Snares<T> snares_;
    ModalShell<T> shell_;
    std::vector<double> touchA1_, touchA2_, touchC_, touchBase_;
    std::vector<Overlap> overlaps_;
    double drive_ = 0, bowForce_ = 0, bowVelocity_ = 0;
};

} // namespace membrane
