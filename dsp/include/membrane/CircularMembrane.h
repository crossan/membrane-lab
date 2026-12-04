#pragma once

// A struck circular membrane simulated with an explicit finite-difference
// time-domain (FDTD) scheme for the 2D wave equation with loss.
//
// The scheme follows Bilbao, "Numerical Sound Synthesis" (2009), ch. 11:
//
//   d2u/dt2 = c^2 Lap(u) - kappa^2 Lap(Lap(u)) - 2 sigma0 du/dt + 2 sigma1 d/dt Lap(u)
//
// discretised as
//
//   (1 + sigma0 k) u[n+1] = 2 u[n] - (1 - sigma0 k) u[n-1]
//                           + lambda^2 L(u[n])
//                           - mu^2 L(L(u[n]))
//                           + (2 sigma1 k / h^2) (L(u[n]) - L(u[n-1]))
//
// where L is the 5-point Laplacian (without the 1/h^2), k = 1/sampleRate,
// h is the grid spacing, lambda = c k / h and mu = kappa k / h^2. The kappa
// term is bending stiffness (kappa = sqrt(D / density), D the head's flexural
// rigidity); it is zero for an ideal membrane. The grid spacing is chosen as
// the smallest value that keeps the scheme stable, so the grid is as fine as
// the sample rate allows.
//
// The boundary is a clamped circle drawn as a staircase on the square grid:
// u = 0 outside the radius. With stiffness, L(u) is also taken at the points
// just outside (where it is not zero), which makes the edge clamped for bending
// too: the head cannot pivot about the rim.
//
// A felt mallet (hitMallet) is a mass M on a nonlinear spring. The force is
// Hertz's law, F = K [eta]_+^alpha, where eta = z - <J, u> is how far the mallet
// position z has pressed into the membrane, averaged over the contact patch J.
// It pushes the membrane (+k^2 J F / rho on the right-hand side above) and slows
// the mallet (M (z[n+1] - 2 z[n] + z[n-1]) = -k^2 F). F uses the energy-
// conserving form of Bilbao (2009, sec. 4.2.2):
//
//   F = (Phi(eta[n+1]) - Phi(eta[n-1])) / (eta[n+1] - eta[n-1]),
//   Phi(eta) = K / (alpha + 1) [eta]_+^(alpha + 1)
//
// so membrane + mallet + felt energy is conserved exactly when lossless, and a
// stiff felt cannot make the scheme unstable. It is implicit in eta[n+1] only
// through one scalar, solved with a safeguarded Newton iteration each sample.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace membrane {

struct MembraneParams {
    double radius = 0.15;        // m (a 30 cm drum head)
    double waveSpeed = 100.0;    // m/s, sqrt(tension / surface density)
    double t60 = 1.5;            // s, decay time of the frequency-independent loss (0 = lossless)
    double hfDamping = 0.0;      // m^2/s, sigma1: extra damping of high frequencies
    double sampleRate = 48000.0; // Hz
    double gridScale = 1.0;      // >= 1 makes the grid coarser than the stability limit (cheaper, lower bandwidth)
    double density = 0.26;       // kg/m^2, surface density (about a 0.19 mm Mylar head); tension = density * waveSpeed^2
    double bendingStiffness = 0; // kappa, m^2/s = sqrt(D / density); 0 = ideal membrane. See bendingStiffnessOf()
};

// kappa for a head of uniform material: D = E H^3 / (12 (1 - nu^2)), kappa = sqrt(D / density).
// E in Pa, thickness H in m, density in kg/m^2. Mylar is about E = 4.5e9, nu = 0.38.
inline double bendingStiffnessOf(double youngsModulus, double thickness, double poissonRatio, double density) {
    const double d = youngsModulus * thickness * thickness * thickness / (12.0 * (1.0 - poissonRatio * poissonRatio));
    return std::sqrt(d / density);
}

// A felt mallet, for CircularMembrane::hitMallet.
struct MalletParams {
    double mass = 0.01;       // kg
    double stiffness = 1e8;   // K, N/m^alpha: harder felt = higher. Much above 1e9 the felt
                              // is far stiffer than the head and hit speed stops changing the tone
    double exponent = 2.5;    // alpha: about 2-3 for felt, 1.5 for a hard sphere (Hertz)
    double width = 0.015;     // m, diameter of the contact patch on the head
};

// Lowest mode (0,1) of an ideal clamped circular membrane: j01 * c / (2 pi a).
inline double idealFundamental(double radius, double waveSpeed) {
    constexpr double j01 = 2.404825557695773;
    constexpr double pi = 3.141592653589793;
    return j01 * waveSpeed / (2.0 * pi * radius);
}

template <typename T>
class CircularMembrane {
public:
    explicit CircularMembrane(const MembraneParams& p) { configure(p); }

    // Cells across the diameter for these parameters: the finest grid the
    // stability limit allows. The grid is (cells + 3) points on a side.
    static int cellsFor(const MembraneParams& p) {
        const double k = 1.0 / p.sampleRate;
        const double c = p.waveSpeed, sigma1 = p.hfDamping, kappa = p.bendingStiffness;
        // Stability (von Neumann) for this scheme in 2D, with a = c^2 k^2 + 4 sigma1 k:
        //   h^2 >= a + sqrt(a^2 + 16 kappa^2 k^2)
        // which is h >= sqrt(2 a) for a membrane and h >= 2 sqrt(kappa k) for a plate.
        const double a = c * c * k * k + 4.0 * sigma1 * k;
        const double hMin = std::sqrt(a + std::sqrt(a * a + 16.0 * kappa * kappa * k * k)) * p.gridScale;
        // Whole number of cells across the diameter, rounded down so h >= hMin.
        // Never more: a finer grid is unstable. A drum too small for the sample
        // rate gets very few points rather than blowing up. Below 2 cells there
        // is no point inside the circle at all, so nothing is updated and it is silent.
        return std::max(1, static_cast<int>(std::floor(2.0 * p.radius / hMin)));
    }
    // Points on a side of the grid configure(p) would build. Allocates nothing.
    static std::size_t gridSideFor(const MembraneParams& p) { return static_cast<std::size_t>(cellsFor(p)) + 3; }

    // Allocate every buffer for grids up to maxSide points on a side. After
    // this, configure() with gridSideFor(p) <= maxSide, hitMallet(), strike()
    // and step() never allocate, so they are safe on a real-time thread.
    void reserve(std::size_t maxSide) {
        const std::size_t total = maxSide * maxSide;
        for (auto* g : {&u_, &u1_, &u2_, &lapU_}) g->reserve(total);
        for (auto* v : {&rowBegin_, &rowEnd_, &lapBegin_, &lapEnd_}) v->reserve(maxSide);
        mallet_.idx.reserve(total); // a patch can never be bigger than the grid
        mallet_.w.reserve(total);
    }

    // Build the grid for p, at rest: the finest grid the stability limit allows.
    void configure(const MembraneParams& p) { configure(p, cellsFor(p)); }

    // Build the grid for p with `cells` cells across the diameter, at rest.
    // cells may be fewer than cellsFor(p) (coarser, cheaper) but never more.
    void configure(const MembraneParams& p, int cells) {
        validate(p);
        if (cells < 1 || cells > cellsFor(p)) throw std::invalid_argument("grid finer than the stability limit");

        params_ = p;
        k_ = 1.0 / p.sampleRate;
        cells_ = cells;
        h_ = 2.0 * p.radius / cells;
        n_ = static_cast<std::size_t>(cells) + 3; // one clamped cell of margin on each side
        setCoefficients();

        const std::size_t total = n_ * n_;
        u_.assign(total, T(0));
        u1_.assign(total, T(0));
        u2_.assign(total, T(0));
        lapU_.assign(p.bendingStiffness > 0 ? total : 0, T(0));

        // The circle is convex, so its interior on each row is one contiguous
        // run [rowBegin_[j], rowEnd_[j]). Points outside it start at zero and
        // are never written, which is what clamps the boundary.
        rowBegin_.assign(n_, 0);
        rowEnd_.assign(n_, 0);
        interior_ = 0;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        for (std::size_t j = 1; j + 1 < n_; ++j) {
            std::size_t begin = 0, end = 0;
            for (std::size_t i = 1; i + 1 < n_; ++i) {
                const double x = (static_cast<double>(i) - centre) * h_;
                const double y = (static_cast<double>(j) - centre) * h_;
                if (x * x + y * y < p.radius * p.radius) {
                    if (end == 0) begin = i;
                    end = i + 1;
                }
            }
            rowBegin_[j] = begin;
            rowEnd_[j] = end;
            interior_ += end - begin;
        }
        // Points inside, or next to a point inside: where L(u) can be non-zero
        // and so must be computed for the stiffness term. The interior never
        // reaches rows or columns 0, 1, n-2, n-1, so these stay in 1..n-2.
        lapBegin_.assign(n_, 0);
        lapEnd_.assign(n_, 0);
        for (std::size_t j = 1; j + 1 < n_; ++j) {
            std::size_t begin = n_, end = 0;
            for (std::size_t jj = j - 1; jj <= j + 1; ++jj) {
                if (rowBegin_[jj] == rowEnd_[jj]) continue;
                begin = std::min(begin, rowBegin_[jj] - 1);
                end = std::max(end, rowEnd_[jj] + 1);
            }
            if (begin < end) { lapBegin_[j] = begin; lapEnd_[j] = end; }
        }
        mallet_.clear();
        setPickup(0.3, 0.2);
    }

    // Change size, wave speed, damping and stiffness while the head rings,
    // keeping the grid: the same cells across the diameter, so the same points
    // and the same vibration, now with spacing 2 radius / cells and the new
    // coefficients. Like changing a real head's tension: the ringing bends in
    // pitch. Returns false, and changes nothing, if the grid would be finer
    // than p's stability limit; build a new grid then (configure, resampleFrom).
    // The sample rate must not change. Allocates nothing after reserve().
    bool retune(const MembraneParams& p) {
        validate(p);
        MembraneParams unscaled = p;
        unscaled.gridScale = 1.0;
        if (p.sampleRate != params_.sampleRate || cells_ > cellsFor(unscaled)) return false;
        params_ = p;
        h_ = 2.0 * p.radius / cells_;
        setCoefficients();
        if (p.bendingStiffness > 0 && lapU_.size() != n_ * n_) lapU_.assign(n_ * n_, T(0));
        return true;
    }

    // Take over another membrane's vibration: this grid's displacement at the
    // last two steps, sampled from `src` at the same place on the head (in
    // units of the radius), bilinearly. Both may have any grid; the shape of
    // the motion carries over and its pitch follows this membrane's size and
    // tension. Any mallet is dropped. Allocates nothing after reserve().
    void resampleFrom(const CircularMembrane& src) {
        if (&src == this) return;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double srcCentre = 0.5 * static_cast<double>(src.n_ - 1);
        const double scale = static_cast<double>(src.cells_) / static_cast<double>(cells_);
        const double maxIdx = static_cast<double>(src.n_ - 2);
        for (std::size_t j = 0; j < n_; ++j) {
            const double y = std::clamp(srcCentre + (static_cast<double>(j) - centre) * scale, 0.0, maxIdx);
            const std::size_t sj = static_cast<std::size_t>(y);
            const double fy = y - static_cast<double>(sj);
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const double x = std::clamp(srcCentre + (static_cast<double>(i) - centre) * scale, 0.0, maxIdx);
                const std::size_t si = static_cast<std::size_t>(x);
                const double fx = x - static_cast<double>(si);
                const std::size_t a = si + src.n_ * sj, c = i + n_ * j;
                auto sample = [&](const std::vector<T>& g) {
                    const double top = static_cast<double>(g[a]) * (1.0 - fx) + static_cast<double>(g[a + 1]) * fx;
                    const double bottom = static_cast<double>(g[a + src.n_]) * (1.0 - fx) +
                                          static_cast<double>(g[a + src.n_ + 1]) * fx;
                    return static_cast<T>(top * (1.0 - fy) + bottom * fy);
                };
                u_[c] = sample(src.u_);
                u1_[c] = sample(src.u1_);
            }
        }
        mallet_.clear();
    }

    // Overall decay time in seconds (0 = no frequency-independent loss). Safe
    // to change while the head rings; it changes no grid, only coefficients.
    void setT60(double t60) {
        params_.t60 = t60;
        const double sigma0 = t60 > 0 ? 6.0 * std::log(10.0) / t60 : 0.0;
        invDenom_ = static_cast<T>(1.0 / (1.0 + sigma0 * k_));
        prevCoeff_ = static_cast<T>(1.0 - sigma0 * k_);
        if (!mallet_.idx.empty()) { // the mallet's force passes through the same 1 / (1 + sigma0 k)
            mallet_.forceToU = k_ * k_ * static_cast<double>(invDenom_) / (params_.density * h_ * h_);
            mallet_.compliance = mallet_.forceToU * mallet_.sumW2 + mallet_.forceToZ;
        }
    }

    // Excite the membrane with a raised-cosine velocity bump.
    // x, y are in units of the radius (-1..1, 0 = centre); width is in metres.
    void strike(double x, double y, double width = 0.02, double velocity = 1.0) {
        if (interior_ == 0) return;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double sx = x * params_.radius, sy = y * params_.radius;
        const double halfWidth = 0.5 * width;
        constexpr double pi = 3.141592653589793;
        for (std::size_t j = 0; j < n_; ++j) {
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t idx = i + n_ * j;
                const double px = (static_cast<double>(i) - centre) * h_;
                const double py = (static_cast<double>(j) - centre) * h_;
                const double r = std::hypot(px - sx, py - sy);
                if (r >= halfWidth) continue;
                const double v = velocity * 0.5 * (1.0 + std::cos(pi * r / halfWidth));
                // u[n] - u[n-1] = k v  (an initial velocity)
                u1_[idx] -= static_cast<T>(k_ * v);
            }
        }
    }

    // Hit the membrane with a felt mallet arriving at `velocity` m/s (positive
    // pushes the head the same way as strike()). x, y are in units of the radius.
    // The mallet starts just touching the head; it is dropped once it bounces
    // clear, as if the player lifts the stick, so it cannot hit twice.
    void hitMallet(double x, double y, double velocity, const MalletParams& m = MalletParams{}) {
        if (m.mass <= 0 || m.stiffness <= 0 || m.exponent < 1 || m.width <= 0)
            throw std::invalid_argument("invalid mallet parameters");
        if (interior_ == 0) { mallet_.clear(); return; } // no head to hit

        // Contact patch: raised-cosine weights over interior points, summing to 1.
        // Reuses the patch buffers, so it allocates nothing after reserve().
        MalletState& s = mallet_;
        s.clear();
        s.params = m;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double sx = x * params_.radius, sy = y * params_.radius;
        const double halfWidth = 0.5 * m.width;
        constexpr double pi = 3.141592653589793;
        double sum = 0.0, nearest = 1e300;
        std::size_t nearestIdx = 0;
        // Only the rows and columns the patch can reach (plus a cell, for the
        // nearest point when the patch is narrower than the grid).
        auto span = [&](double centreM, std::size_t& lo, std::size_t& hi) {
            const double a = std::floor(centre + (centreM - halfWidth) / h_) - 1.0;
            const double b = std::ceil(centre + (centreM + halfWidth) / h_) + 2.0;
            lo = static_cast<std::size_t>(std::clamp(a, 0.0, static_cast<double>(n_)));
            hi = static_cast<std::size_t>(std::clamp(b, 0.0, static_cast<double>(n_)));
        };
        std::size_t jLo, jHi, iLo, iHi;
        span(sy, jLo, jHi);
        span(sx, iLo, iHi);
        for (std::size_t j = jLo; j < jHi; ++j) {
            const std::size_t begin = std::max(rowBegin_[j], iLo), end = std::min(rowEnd_[j], iHi);
            for (std::size_t i = begin; i < end; ++i) {
                const double px = (static_cast<double>(i) - centre) * h_;
                const double py = (static_cast<double>(j) - centre) * h_;
                const double r = std::hypot(px - sx, py - sy);
                if (r < nearest) { nearest = r; nearestIdx = i + n_ * j; }
                if (r >= halfWidth) continue;
                const double w = 0.5 * (1.0 + std::cos(pi * r / halfWidth));
                s.idx.push_back(i + n_ * j);
                s.w.push_back(w);
                sum += w;
            }
        }
        if (s.idx.empty()) { // patch narrower than the grid: use the nearest point
            if (nearest == 1e300) { // the box around the hit holds no interior point: search the lot
                for (std::size_t j = 0; j < n_; ++j)
                    for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                        const double r = std::hypot((static_cast<double>(i) - centre) * h_ - sx,
                                                    (static_cast<double>(j) - centre) * h_ - sy);
                        if (r < nearest) { nearest = r; nearestIdx = i + n_ * j; }
                    }
            }
            s.idx.push_back(nearestIdx);
            s.w.push_back(1.0);
            sum = 1.0;
        }
        double ww = 0.0;
        for (double& w : s.w) { w /= sum; ww += w * w; }
        s.sumW2 = ww;

        // u[n+1] gains forceToU * w_l * F at each patch point (J = w / h^2,
        // divided by rho, times k^2, then by (1 + sigma0 k) like every term).
        s.forceToU = k_ * k_ * static_cast<double>(invDenom_) / (params_.density * h_ * h_);
        s.forceToZ = k_ * k_ / m.mass;
        s.compliance = s.forceToU * ww + s.forceToZ;

        // Just touching now (eta[n] = 0), moving at `velocity`.
        s.z = average(s, u_);
        s.zPrev = s.z - k_ * velocity;
        s.eta = 0.0;
        s.etaPrev = s.zPrev - average(s, u1_);
        s.active = true;
    }

    // A place to listen on the head: grid indices and bilinear weights. Valid
    // for this grid (and after retune(), which keeps it), not after configure().
    struct Pickup {
        std::size_t i = 0, j = 0;
        T fx{}, fy{};
    };

    // Pickup at x, y in units of the radius (-1..1).
    Pickup pickupAt(double x, double y) const {
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double gx = centre + x * params_.radius / h_;
        const double gy = centre + y * params_.radius / h_;
        const double maxIdx = static_cast<double>(n_ - 2);
        const double cx = std::clamp(gx, 0.0, maxIdx);
        const double cy = std::clamp(gy, 0.0, maxIdx);
        Pickup p;
        p.i = static_cast<std::size_t>(cx);
        p.j = static_cast<std::size_t>(cy);
        p.fx = static_cast<T>(cx - static_cast<double>(p.i));
        p.fy = static_cast<T>(cy - static_cast<double>(p.j));
        return p;
    }

    // The pickup step() reads, in units of the radius (-1..1).
    void setPickup(double x, double y) { pickup_ = pickupAt(x, y); }

    // Membrane velocity in m/s at another pickup, for the step just taken.
    T velocityAt(const Pickup& p) const {
        const std::size_t n = n_;
        const std::size_t c = p.i + n * p.j;
        auto vel = [&](std::size_t idx) { return u_[idx] - u1_[idx]; };
        const T a = vel(c) * (T(1) - p.fx) + vel(c + 1) * p.fx;
        const T b = vel(c + n) * (T(1) - p.fx) + vel(c + n + 1) * p.fx;
        return (a * (T(1) - p.fy) + b * p.fy) * static_cast<T>(params_.sampleRate);
    }

    // Advance one sample. Returns the membrane velocity at the pickup, in m/s.
    T step() {
        // Without high-frequency damping the L(u[n-1]) term is multiplied by
        // zero, so a loop that skips it gives the same samples with about 40%
        // fewer instructions.
        const bool damped = s1_ != T(0), stiff = mu2_ != T(0);
        if (stiff) {
            computeLaplacian();
            if (damped) updateGrid<true, true>(); else updateGrid<false, true>();
        } else {
            if (damped) updateGrid<true, false>(); else updateGrid<false, false>();
        }
        if (mallet_.active) applyMallet();

        // rotate: u[n-1] <- u[n], u[n] <- u[n+1]
        std::swap(u1_, u_);
        std::swap(u_, u2_);

        return pickupVelocity();
    }

    // Discrete energy of the lossless part of the scheme, measured between
    // u[n] (previous) and u[n+1] (current). For a lossless membrane this is
    // conserved to rounding error; with loss it never increases. Used by tests.
    double energy() const {
        const std::size_t n = n_;
        const double c2 = params_.waveSpeed * params_.waveSpeed;
        double kinetic = 0.0, potential = 0.0;
        for (std::size_t j = 0; j < n; ++j) {
            for (std::size_t i = 0; i < n; ++i) {
                const std::size_t c = i + n * j;
                const double v = (static_cast<double>(u_[c]) - static_cast<double>(u1_[c])) / k_;
                kinetic += v * v;
                if (i + 1 < n) {
                    const double a = static_cast<double>(u_[c + 1]) - static_cast<double>(u_[c]);
                    const double b = static_cast<double>(u1_[c + 1]) - static_cast<double>(u1_[c]);
                    potential += a * b;
                }
                if (j + 1 < n) {
                    const double a = static_cast<double>(u_[c + n]) - static_cast<double>(u_[c]);
                    const double b = static_cast<double>(u1_[c + n]) - static_cast<double>(u1_[c]);
                    potential += a * b;
                }
            }
        }
        // Bending: kappa^2 / 2 times <L(u[n+1]), L(u[n])> / h^4, over every point
        // where L can be non-zero (inside the drum and the ring just outside).
        double bending = 0.0;
        if (params_.bendingStiffness > 0) {
            auto lap = [&](const std::vector<T>& g, std::size_t c) {
                return static_cast<double>(g[c - 1]) + static_cast<double>(g[c + 1]) +
                       static_cast<double>(g[c - n]) + static_cast<double>(g[c + n]) -
                       4.0 * static_cast<double>(g[c]);
            };
            for (std::size_t j = 1; j + 1 < n; ++j)
                for (std::size_t i = 1; i + 1 < n; ++i) bending += lap(u_, i + n * j) * lap(u1_, i + n * j);
        }
        const double kappa2 = params_.bendingStiffness * params_.bendingStiffness;
        const double area = h_ * h_;
        return area * (0.5 * kinetic + 0.5 * c2 * potential / (h_ * h_) + 0.5 * kappa2 * bending / (h_ * h_ * h_ * h_));
    }

    // Energy of the mallet and its felt, on the same time grid as energy():
    // kinetic between z[n] and z[n+1], and the felt potential averaged over
    // eta[n] and eta[n+1]. Kept, unchanged, after the mallet is dropped.
    double malletEnergy() const {
        const MalletState& s = mallet_;
        if (s.idx.empty()) return 0.0;
        const double v = (s.z - s.zPrev) / k_;
        return 0.5 * s.params.mass * v * v + 0.5 * (feltPotential(s.eta) + feltPotential(s.etaPrev));
    }

    // Membrane (energy() is per unit density) plus mallet, in joules.
    double totalEnergy() const { return params_.density * energy() + malletEnergy(); }

    bool malletInContact() const { return mallet_.active && mallet_.eta > 0.0; }
    bool malletActive() const { return mallet_.active; }

    void reset() {
        std::fill(u_.begin(), u_.end(), T(0));
        std::fill(u1_.begin(), u1_.end(), T(0));
        std::fill(u2_.begin(), u2_.end(), T(0));
        mallet_.clear();
    }

    std::size_t gridSize() const { return n_; }
    int cells() const { return cells_; }
    std::size_t interiorPoints() const { return interior_; }
    double gridSpacing() const { return h_; }
    double courant() const { return params_.waveSpeed * k_ / h_; }
    const MembraneParams& params() const { return params_; }

private:
    static void validate(const MembraneParams& p) {
        if (!(p.radius > 0) || !(p.waveSpeed > 0) || !(p.sampleRate > 0) || !(p.gridScale >= 1.0) ||
            !(p.hfDamping >= 0) || !(p.density > 0) || !(p.bendingStiffness >= 0))
            throw std::invalid_argument("invalid membrane parameters");
    }

    // Every coefficient that depends on h, c, sigma0, sigma1 and kappa.
    void setCoefficients() {
        const double lambda = params_.waveSpeed * k_ / h_;
        lambda2_ = static_cast<T>(lambda * lambda);
        setT60(params_.t60); // also the mallet's, which depend on h
        s1_ = static_cast<T>(2.0 * params_.hfDamping * k_ / (h_ * h_));
        const double kappa = params_.bendingStiffness;
        mu2_ = static_cast<T>(kappa * kappa * k_ * k_ / (h_ * h_ * h_ * h_));
    }

    struct MalletState {
        bool active = false;
        MalletParams params;
        std::vector<std::size_t> idx; // contact patch points
        std::vector<double> w;        // their weights, summing to 1
        double sumW2 = 0;             // sum of w^2
        double forceToU = 0, forceToZ = 0, compliance = 0;
        double z = 0, zPrev = 0;      // mallet position at n, n-1 (m)
        double eta = 0, etaPrev = 0;  // felt compression at n, n-1 (m)

        // Back to no mallet, keeping the buffers' capacity.
        void clear() {
            active = false;
            idx.clear();
            w.clear();
            sumW2 = forceToU = forceToZ = compliance = 0;
            z = zPrev = eta = etaPrev = 0;
        }
    };

    double average(const MalletState& s, const std::vector<T>& g) const {
        double a = 0.0;
        for (std::size_t l = 0; l < s.idx.size(); ++l) a += s.w[l] * static_cast<double>(g[s.idx[l]]);
        return a;
    }

    double feltPotential(double eta) const {
        if (eta <= 0.0) return 0.0;
        const MalletParams& m = mallet_.params;
        return m.stiffness / (m.exponent + 1.0) * std::pow(eta, m.exponent + 1.0);
    }
    double feltForce(double eta) const { // Phi'(eta)
        if (eta <= 0.0) return 0.0;
        const MalletParams& m = mallet_.params;
        return m.stiffness * std::pow(eta, m.exponent);
    }
    double feltStiffness(double eta) const { // Phi''(eta)
        if (eta <= 0.0) return 0.0;
        const MalletParams& m = mallet_.params;
        return m.stiffness * m.exponent * std::pow(eta, m.exponent - 1.0);
    }

    // u2_ holds u[n+1] without the mallet force. Solve for the force, add it to
    // the membrane, move the mallet.
    void applyMallet() {
        MalletState& s = mallet_;
        const double e0 = s.etaPrev;                  // eta[n-1]
        const double zFree = 2.0 * s.z - s.zPrev;     // z[n+1] with no force
        const double target = zFree - average(s, u2_) - e0;

        // With r = eta[n+1] - eta[n-1], the update is G(r) = 0, where
        //   G(r) = r + compliance * F(r) - target,  F(r) = (Phi(e0 + r) - Phi(e0)) / r.
        // Phi is convex, so F rises with r and G has exactly one root.
        const double phi0 = feltPotential(e0);
        auto secant = [&](double r, double& slope) {
            if (std::fabs(r) < 1e-15) {
                slope = 0.5 * feltStiffness(e0);
                return feltForce(e0);
            }
            const double f = (feltPotential(e0 + r) - phi0) / r;
            slope = (feltForce(e0 + r) - f) / r;
            return f;
        };
        double slope = 0.0;
        double r = target, force = secant(r, slope);
        if (force > 0.0) {
            // G(target) = compliance * F >= 0, so the root is at or below target.
            // Step down until G <= 0 to bracket it, then Newton with bisection.
            double hi = target, lo = target, step = std::max(std::fabs(target), 1e-9);
            for (int i = 0; i < 200; ++i) {
                lo = hi - step;
                double sl;
                if (lo + s.compliance * secant(lo, sl) - target <= 0.0) break;
                step *= 2.0;
            }
            r = 0.5 * (lo + hi);
            for (int it = 0; it < 100; ++it) {
                force = secant(r, slope);
                const double g = r + s.compliance * force - target;
                if (g > 0.0) hi = r; else lo = r;
                if (hi - lo <= 1e-15 * std::max(1.0, std::fabs(r)) || g == 0.0) break;
                double next = r - g / (1.0 + s.compliance * slope);
                if (!(next > lo && next < hi)) next = 0.5 * (lo + hi);
                r = next;
            }
            force = secant(r, slope);
        }

        for (std::size_t l = 0; l < s.idx.size(); ++l)
            u2_[s.idx[l]] += static_cast<T>(s.forceToU * s.w[l] * force);

        s.zPrev = s.z;
        s.z = zFree - s.forceToZ * force;
        s.etaPrev = s.eta;
        s.eta = e0 + r;

        // Clear of the head and moving away: the player lifts the stick.
        if (s.eta < 0.0 && s.eta < s.etaPrev) s.active = false;
    }

    // One time step over every point inside the drum, writing u[n+1] into u2_.
    // L(u[n]) into lapU_, wherever it can be non-zero. For the stiffness term.
    void computeLaplacian() {
        const std::size_t n = n_;
        const T* __restrict u = u_.data();
        T* __restrict lu = lapU_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            const std::size_t end = lapEnd_[j];
            for (std::size_t i = lapBegin_[j]; i < end; ++i) {
                const std::size_t c = row + i;
                lu[c] = u[c - 1] + u[c + 1] + u[c - n] + u[c + n] - T(4) * u[c];
            }
        }
    }

    template <bool HfDamping, bool Stiff>
    void updateGrid() {
        const std::size_t n = n_;
        const T l2 = lambda2_, s1 = s1_, pc = prevCoeff_, inv = invDenom_, mu2 = mu2_;
        const T* __restrict lu = lapU_.data();
        const T* __restrict u = u_.data();
        const T* __restrict u1 = u1_.data();
        T* __restrict out = u2_.data();

        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            const std::size_t end = rowEnd_[j];
            for (std::size_t i = rowBegin_[j]; i < end; ++i) {
                const std::size_t c = row + i;
                T lap, next;
                if constexpr (Stiff) {
                    lap = lu[c];
                    const T bilap = lu[c - 1] + lu[c + 1] + lu[c - n] + lu[c + n] - T(4) * lu[c];
                    next = T(2) * u[c] - pc * u1[c] + l2 * lap - mu2 * bilap;
                } else {
                    lap = u[c - 1] + u[c + 1] + u[c - n] + u[c + n] - T(4) * u[c];
                    next = T(2) * u[c] - pc * u1[c] + l2 * lap;
                }
                if constexpr (HfDamping) {
                    const T lap1 = u1[c - 1] + u1[c + 1] + u1[c - n] + u1[c + n] - T(4) * u1[c];
                    next += s1 * (lap - lap1);
                }
                out[c] = next * inv;
            }
        }
    }

    T pickupVelocity() const { return velocityAt(pickup_); }

    MembraneParams params_;
    double k_ = 0, h_ = 0;
    int cells_ = 0;
    std::size_t n_ = 0, interior_ = 0;
    T lambda2_{}, invDenom_{}, prevCoeff_{}, s1_{}, mu2_{};
    std::vector<T> u_, u1_, u2_;
    std::vector<std::size_t> rowBegin_, rowEnd_;
    std::vector<T> lapU_;                         // L(u[n]), only with stiffness
    std::vector<std::size_t> lapBegin_, lapEnd_;  // where L(u) can be non-zero
    MalletState mallet_;
    Pickup pickup_;
};

} // namespace membrane
