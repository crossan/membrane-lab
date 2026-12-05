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

    // For the joint solve. A force F_j on a patch j raises the volume by
    // reach_j F_j, so the pressure is pressureNow() + gain() sum reach_j F_j;
    // a pressure p lowers a patch i's average by reach_i p.
    double reach(const CircularMembrane<T>& head, const Patch& patch) const {
        return area_ * forceToU_ * head.crossW2(patch, whole_);
    }
    double gain() const { return gain_; }
    // p = K (V[n+1] + V[n-1]) / 2 with V[n+1] = free - compliance p, for the
    // head as it is now.
    double pressureNow(const CircularMembrane<T>& head) const { return gain_ * (freeVolume(head) + volumePrev_); }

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
    void reserve(std::size_t maxSide) {
        mallet_.reserve(maxSide * maxSide);
        marble_.reserve(maxSide * maxSide);
        actuator_.reserve(maxSide * maxSide);
        bow_.reserve(maxSide * maxSide);
    }

    // Attach to another membrane, such as one with a new grid that has taken
    // over the vibration. Patches belong to a grid, so the mallet is dropped.
    void setHead(CircularMembrane<T>& head) {
        head_->setVolumeTracking(false);
        head_ = &head;
        mallet_.clear();
        cavity_.attach(head);
        marble_.attach(head);
        actuator_.attach(head);
        bow_.attach(head);
    }

    // Air under the head (volume 0: none). Applies at once, to a ringing head too.
    void setCavity(const CavityParams& c) {
        cavity_.setParams(c);
        cavity_.attach(*head_);
    }
    const AirCavity<T>& cavity() const { return cavity_; }

    // After head().retune(): the head's area and coefficients changed under
    // the cavity, so it reads the head again.
    void headRetuned() {
        cavity_.attach(*head_);
        marble_.attach(*head_);
        actuator_.attach(*head_);
        bow_.attach(*head_);
    }

    // A voice-coil actuator mounted over x, y (units of the radius), or moved there.
    void setActuator(double x, double y, const ActuatorParams& a = ActuatorParams{}) { actuator_.place(*head_, x, y, a); }
    // New actuator settings without moving it.
    void setActuatorParams(const ActuatorParams& a) { actuator_.setParams(a); }
    void removeActuator() { actuator_.remove(); }

    // A bow at x, y (units of the radius), or moved there; see Bow.
    void setBow(double x, double y, const BowParams& b = BowParams{}) { bow_.place(*head_, x, y, b); }
    void setBowParams(const BowParams& b) { bow_.setParams(b); }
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
        const bool air = cavity_.on();
        if (air) cavity_.prepare(*head_);
        Contact<T> c[kMaxContacts];
        int n = 0, malletAt = -1, marbleAt = -1, actuatorAt = -1, bowAt = -1;
        if (mallet_.active()) { malletAt = n; c[n++] = mallet_.begin(*head_); }
        if (marble_.on()) { marbleAt = n; c[n++] = marble_.begin(*head_); }
        if (actuator_.on()) { actuatorAt = n; c[n++] = actuator_.begin(*head_, drive_); }
        // A grid too coarse to have a point under the bow (one with no interior) has nothing to bow.
        if (bow_.on() && !bow_.patch().empty()) { bowAt = n; c[n++] = bow_.begin(*head_, bowForce_, bowVelocity_); }
        double force[kMaxContacts] = {}, next[kMaxContacts] = {};
        if (n > 0) solveContacts(c, n, air, force, next);
        if (malletAt >= 0) mallet_.finish(*head_, force[malletAt], next[malletAt]);
        if (marbleAt >= 0) marble_.finish(*head_, force[marbleAt], next[marbleAt]);
        if (actuatorAt >= 0) actuator_.finish(*head_, force[actuatorAt], next[actuatorAt]);
        if (bowAt >= 0) bow_.finish(*head_, force[bowAt], next[bowAt]);
        if (air) cavity_.interact(*head_); // the pressure the solve assumed
        return head_->endStep();
    }

    // Silence: the head at rest and no mallet.
    void reset() {
        head_->reset();
        mallet_.clear();
        cavity_.reset();
        marble_.settle(*head_); // stays where it is, at rest
        actuator_.settle(*head_);
        bow_.settle();
    }

    // Membrane (its energy() is per unit density) plus mallet, in joules.
    double totalEnergy() const {
        return head_->params().density * head_->energy() + mallet_.energy() + cavity_.energy() + marble_.energy() +
               actuator_.energy() + bow_.energy();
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
            const double p0 = cavity_.pressureNow(*head_);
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

    CircularMembrane<T>* head_;
    static constexpr int kMaxContacts = 4;
    Mallet<T> mallet_;
    Marble<T> marble_;
    Actuator<T> actuator_;
    Bow<T> bow_;
    AirCavity<T> cavity_;
    double drive_ = 0, bowForce_ = 0, bowVelocity_ = 0;
};

} // namespace membrane
