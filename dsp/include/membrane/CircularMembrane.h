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
// Stretch (tension modulation): a head that bulges grows in area, and its
// tension with it. Averaged over the head this adds beta S to c^2, where
// S = integral of |grad u|^2 dA and beta = stretchModulus / (4 area), with
// stretchModulus = E / ((1 - nu) rho_material) for the head's material. A
// slack head hit hard would raise c^2 a hundredfold, so here the rise levels
// off at stretchLimit times c^2:
//   c^2 = c0^2 + L tanh(beta S / L),  L = stretchLimit c0^2,
// which is beta S for small swings. The extra potential energy is
// V(S) = (L^2 / 2 beta) ln cosh(beta S / L), (beta / 4) S^2 for small swings.
// It is discretised with a scalar auxiliary variable (SAV; Bilbao and
// Ducceschi): psi = sqrt(2 V), carried alongside u and updated by
//   psi[n+1/2] - psi[n-1/2] = <g, u[n+1] - u[n-1]> / 2,  g = d psi / du at u[n],
// and the force on the head is -g (psi[n+1/2] + psi[n-1/2]) / 2. The update
// is implicit only through one scalar (a rank-one system, solved exactly),
// costs two more passes over the grid, and conserves energy exactly with
// psi^2 / 2 counted in, so it cannot blow up. It is only accurate, though,
// while the raised c^2 stays inside the grid's stability limit, so the grid
// is built for c0^2 (1 + stretchLimit): past it, psi would drain away.
//
// A plate (freeEdge): no tension, only bending, and an edge that hangs free,
// as a gong or a tam-tam. Its bending energy is Kirchhoff's,
//   V = D/2 integral of u_xx^2 + u_yy^2 + 2 nu u_xx u_yy + 2 (1 - nu) u_xy^2,
// summed on the grid with each second difference counted only where all its
// points are on the plate (u_xx where the row's neighbours are, u_xy on each
// cell whose four corners are). The update is the gradient of that sum, so
// the edge is free with no boundary condition written down, energy is
// conserved exactly, and inside the plate it is the same L(L(u)) as above
// (with the same stability limit: the sum is at most 64 |u|^2, as L(L)'s).
// A free plate can also move as a whole (rise and tilt) at no cost; soft
// cords hold it (suspension): a spring and a damper on those three motions
// only, which the plate's ringing never feels.
//
// Other objects (a mallet, and later marbles, bows, actuators, air) couple to
// the membrane through patches: weights J over a few points, summing to 1. A
// force F on a patch adds +k^2 J F / rho to the right-hand side above. Each
// step is split so the forces can be solved in between: beginStep() writes
// u[n+1] without them, the connections read it (average) and push forces
// into it (push), and endStep() advances time. See Drum.h.

#include "AiryStress.h"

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
    double stretchModulus = 0;   // m^2/s^2, E / ((1 - nu) rho_material): tension rises as the head bulges.
                                 // 0 = linear head. See stretchModulusOf()
    double stretchLimit = 1.0;   // the most stretch can add to c^2, as a fraction of waveSpeed^2 (1 = pitch
                                 // up to sqrt(2) times). The grid is built for that wave speed
    bool freeEdge = false;       // a plate hanging free: no tension (waveSpeed 0), no stretch, bending only
    double poisson = 0.3;        // the plate's Poisson's ratio, for its free edge
    double suspension = 0.0;     // Hz: the cords holding a free plate let it rise and tilt this slowly (0 = no cords)
    double suspensionDamping = 0.3; // the cords' damping ratio
    double holdRadius = 0.0;     // m: a free plate clamped at its centre, as on a stand: the points this close
                                 // to the centre stay still (at least the centre point). 0 = not held. Not with cords
    // On a free plate, stretchModulus is E / rho_material (m^2/s^2) and turns on its in-plane stress (von
    // Karman: the tam-tam's swell), solved on the plate's grid (1) or one twice as coarse (2). See AiryStress.h.
    int stressCoarsening = 2;
    // The stress stiffens the plate no further once it would carry waves at this fraction of the plate
    // grid's own speed, 2 sqrt(kappa / k): past that the stretch acts as a fixed tension, so the scheme
    // can follow it on hard hits. The grid gets that much headroom.
    double stressLimit = 0.3;
};


// kappa for a head of uniform material: D = E H^3 / (12 (1 - nu^2)), kappa = sqrt(D / density).
// E in Pa, thickness H in m, density in kg/m^2. Mylar is about E = 4.5e9, nu = 0.38.
inline double bendingStiffnessOf(double youngsModulus, double thickness, double poissonRatio, double density) {
    const double d = youngsModulus * thickness * thickness * thickness / (12.0 * (1.0 - poissonRatio * poissonRatio));
    return std::sqrt(d / density);
}

// A plate's bending stiffness kappa = sqrt(D / (rho H)), D = E H^3 / (12 (1 - nu^2)),
// for a plate of material density rho (kg/m^3) and thickness H (m).
inline double plateStiffnessOf(double youngsModulus, double thickness, double poissonRatio, double materialDensity) {
    return bendingStiffnessOf(youngsModulus, thickness, poissonRatio, materialDensity * thickness);
}
// stretchModulus for a head of uniform material: E / ((1 - nu) rho_material),
// E in Pa, rho_material in kg/m^3. Mylar (E = 4.5e9, nu = 0.38, 1390 kg/m^3)
// gives about 5.2e6.
constexpr double stretchModulusOf(double youngsModulus, double poissonRatio, double materialDensity) {
    return youngsModulus / ((1.0 - poissonRatio) * materialDensity);
}

// A Mylar head (E 4.5 GPa, nu 0.38, 1390 kg/m^3): about 5.2e6 m^2/s^2.
inline constexpr double kMylarStretchModulus = stretchModulusOf(4.5e9, 0.38, 1390.0);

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
        // With stretch, the fastest the waves can get.
        const double c = p.waveSpeed * (p.stretchModulus > 0 ? std::sqrt(1.0 + p.stretchLimit) : 1.0);
        const double sigma1 = p.hfDamping, kappa = p.bendingStiffness;
        // Stability (von Neumann) for this scheme in 2D, with a = c^2 k^2 + 4 sigma1 k:
        //   h^2 >= a + sqrt(a^2 + 16 kappa^2 k^2)
        // which is h >= sqrt(2 a) for a membrane and h >= 2 sqrt(kappa k) for a plate.
        double a = c * c * k * k + 4.0 * sigma1 * k;
        if (p.freeEdge && p.stretchModulus > 0) a += 4.0 * p.stressLimit * p.stressLimit * kappa * k; // (stressLimit 2 sqrt(kappa / k))^2 k^2
        const double hMin = std::sqrt(a + std::sqrt(a * a + 16.0 * kappa * kappa * k * k)) * p.gridScale;
        // Whole number of cells across the diameter, rounded down so h >= hMin.
        // Never more: a finer grid is unstable. A drum too small for the sample
        // rate gets very few points rather than blowing up. Below 2 cells there
        // is no point inside the circle at all, so nothing is updated and it is silent.
        return std::max(1, static_cast<int>(std::floor(2.0 * p.radius / hMin)));
    }
    // Points on a side of the grid configure(p) would build. Allocates nothing.
    static std::size_t gridSideFor(const MembraneParams& p) { return static_cast<std::size_t>(cellsFor(p)) + 3; }

    // Allocate every buffer for grids up to maxSide points on a side, and a
    // plate's in-plane stress (stressCoarsening 2) up to stressSide. After
    // this, configure() with gridSideFor(p) <= maxSide (stressSide with
    // stress), retune(), strike() and step() never allocate, so they are
    // safe on a real-time thread.
    void reserve(std::size_t maxSide, std::size_t stressSide = 0) {
        if (stressSide > 0) airy_.reserve(stressSide, 2);
        const std::size_t total = maxSide * maxSide;
        for (auto* g : {&u_, &u1_, &u2_, &lapU_, &plateA_, &plateB_, &plateC_, &wx_, &wy_, &wc_, &links_}) g->reserve(total);
        held_.reserve(total);
        for (auto* v : {&rowBegin_, &rowEnd_, &lapBegin_, &lapEnd_}) v->reserve(maxSide);
        colX_.reserve(maxSide);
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
        lapU_.assign(p.bendingStiffness > 0 || p.stretchModulus > 0 ? total : 0, T(0));
        psi_ = 0.0;
        stressRoot_ = 0.0;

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
        buildPlate();
        if (vonKarman_) airy_.build(n_, rowBegin_, rowEnd_, h_, p.stressCoarsening);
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
        if (p.sampleRate != params_.sampleRate || cells_ > cellsFor(unscaled) || p.freeEdge != params_.freeEdge ||
            p.holdRadius != params_.holdRadius)
            return false;
        if (p.freeEdge && (p.stretchModulus > 0) != (params_.stretchModulus > 0)) return false; // the stress solve is built per grid
        if (p.freeEdge && p.stretchModulus > 0 && (p.radius != params_.radius || p.stressCoarsening != params_.stressCoarsening ||
                                                     p.stressLimit != params_.stressLimit))
            return false;
        params_ = p;
        h_ = 2.0 * p.radius / cells_;
        setCoefficients();
        if ((p.bendingStiffness > 0 || p.stretchModulus > 0) && lapU_.size() != n_ * n_) lapU_.assign(n_ * n_, T(0));
        syncStretch(); // beta follows the radius
        return true;
    }

    // Take over another membrane's vibration: this grid's displacement at the
    // last two steps, sampled from `src` at the same place on the head (in
    // units of the radius), bilinearly. Both may have any grid; the shape of
    // the motion carries over and its pitch follows this membrane's size and
    // tension. Patches on this membrane (Drum.h) are no longer valid after a
    // configure(), so anything attached must be attached again. Allocates
    // nothing after reserve().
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
        stillCentre(u_);
        stillCentre(u1_);
        syncStretch();
    }

    // Set the head to a shape at rest: u(x, y) in metres at every point inside,
    // with x, y in units of the radius, and no velocity. For tests and for
    // starting from a prepared state. Allocates nothing.
    template <typename Shape>
    void setShape(Shape shape) {
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double toRadius = h_ / params_.radius;
        for (std::size_t j = 0; j < n_; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const double x = (static_cast<double>(i) - centre) * toRadius;
                const double y = (static_cast<double>(j) - centre) * toRadius;
                u_[i + n_ * j] = u1_[i + n_ * j] = static_cast<T>(shape(x, y));
            }
        stillCentre(u_);
        stillCentre(u1_);
        syncStretch();
    }

    // Overall decay time in seconds: the time to fall by 60 dB (0 = no
    // frequency-independent loss). Safe to change while the head rings; it
    // changes no grid, only coefficients. Amplitudes fall as exp(-sigma0 t),
    // so 60 dB (a factor of 1000) takes ln(1000) / sigma0.
    void setT60(double t60) {
        params_.t60 = t60;
        const double sigma0 = t60 > 0 ? 3.0 * std::log(10.0) / t60 : 0.0;
        invDenom_ = static_cast<T>(1.0 / (1.0 + sigma0 * k_));
        prevCoeff_ = static_cast<T>(1.0 - sigma0 * k_);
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
                if (held(idx)) continue;
                const double px = (static_cast<double>(i) - centre) * h_;
                const double py = (static_cast<double>(j) - centre) * h_;
                const double r = std::hypot(px - sx, py - sy);
                if (r >= halfWidth) continue;
                const double v = velocity * 0.5 * (1.0 + std::cos(pi * r / halfWidth));
                // u[n] - u[n-1] = k v  (an initial velocity)
                u1_[idx] -= static_cast<T>(k_ * v);
            }
        }
        syncStretch(); // u[n-1] changed under psi
    }

    // Where another object touches the membrane: grid points and weights
    // summing to 1. The buffers are the owner's, reserved by it (a patch can
    // never have more points than the grid), so placing one allocates nothing.
    // Valid for this grid (and after retune(), which keeps it), not after
    // configure().
    // A whole-head patch (makeWholePatch) has no list: every point inside,
    // each with weight 1 / interiorPoints().
    struct Patch {
        std::vector<std::size_t> idx;
        std::vector<double> w;
        double sumW2 = 0; // sum of w^2
        bool whole = false;

        void reserve(std::size_t points) {
            idx.reserve(points);
            w.reserve(points);
        }
        void clear() {
            idx.clear();
            w.clear();
            sumW2 = 0;
            whole = false;
        }
        bool empty() const { return idx.empty() && !whole; }
    };

    // The whole head, equally weighted: its average is the volume the head
    // sweeps divided by interiorArea(), and a force on it is a pressure times
    // that area. For air (Drum.h). average(When::Next) on it needs
    // setVolumeTracking(true). Allocates nothing.
    // A plate held at its centre has none: the air can't move points that
    // are held, so it is left out (an empty patch).
    void makeWholePatch(Patch& s) const {
        s.clear();
        if (interior_ == 0 || !held_.empty()) return;
        s.whole = true;
        s.sumW2 = 1.0 / static_cast<double>(interior_);
    }

    // Area the grid's interior points stand for, m^2: interiorPoints() h^2.
    double interiorArea() const { return static_cast<double>(interior_) * h_ * h_; }

    // Keep the sum of u[n+1] up to date through each step (one more pass over
    // the grid), so the whole-head average is cheap to read between
    // beginStep() and endStep(). Kept through configure() and retune().
    void setVolumeTracking(bool on) { trackVolume_ = on; }

    // A raised-cosine patch `width` metres across, centred at x, y in units of
    // the radius. Narrower than the grid, it is the nearest point. On a drum
    // with no points inside, it is empty.
    void makePatch(double x, double y, double width, Patch& s) const {
        s.clear();
        if (interior_ == 0) return;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double sx = x * params_.radius, sy = y * params_.radius;
        const double halfWidth = 0.5 * width;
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
                if (held(i + n_ * j)) continue; // nothing can move a held point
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
            if (nearest == 1e300) { // the box around the patch holds no interior point: search the lot
                for (std::size_t j = 0; j < n_; ++j)
                    for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                        if (held(i + n_ * j)) continue;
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
    }

    // Which time step a patch reads: u[n] and u[n-1] as endStep() left them,
    // or u[n+1] between beginStep() and endStep().
    enum class When { Now, Before, Next };

    // Weighted average displacement over a patch, <J, u>.
    double average(const Patch& s, When when) const {
        const std::vector<T>& g = when == When::Now ? u_ : when == When::Before ? u1_ : u2_;
        if (s.whole) {
            if (interior_ == 0) return 0.0;
            double sum = when == When::Next ? nextSum_ : interiorSum(g);
            if (when == When::Next && stretchOn_) sum += sav_.coeff * gamma_ * lapSum_;
            return sum / static_cast<double>(interior_);
        }
        double a = 0.0;
        for (std::size_t l = 0; l < s.idx.size(); ++l) a += s.w[l] * static_cast<double>(g[s.idx[l]]);
        // u[n+1] still to receive the stretch force, applied in endStep().
        if (when == When::Next && stretchOn_) a += sav_.coeff * gamma_ * lapAverage(s) + pendingEven_; // weights sum to 1
        return a;
    }

    // Weighted slope of the head over a patch, du/dx and du/dy (central
    // differences), for objects the slope pushes sideways. Not for whole patches.
    void slope(const Patch& s, When when, double& dx, double& dy) const {
        const std::vector<T>& g = when == When::Now ? u_ : when == When::Before ? u1_ : u2_;
        const std::size_t n = n_;
        double sx = 0.0, sy = 0.0;
        for (std::size_t l = 0; l < s.idx.size(); ++l) {
            const std::size_t c = s.idx[l];
            sx += s.w[l] * (static_cast<double>(g[c + 1]) - static_cast<double>(g[c - 1]));
            sy += s.w[l] * (static_cast<double>(g[c + n]) - static_cast<double>(g[c - n]));
        }
        dx = sx / (2.0 * h_);
        dy = sy / (2.0 * h_);
    }

    // sum w^2 of a patch as a force on it sees it: with Stretch, the rest of
    // the head gives a little (a push also raises the tension that resists
    // it), so less than sumW2. The patch's compliance is
    // forceToDisplacement() * patchW2().
    double patchW2(const Patch& s) const { return crossW2(s, s); }

    // sum wa wb of two patches, as a force on b moves the average over a:
    // a's average moves by forceToDisplacement() * crossW2(a, b) per newton
    // on b. With Stretch, less: the push also raises the tension. For
    // connections that must be solved together.
    double crossW2(const Patch& a, const Patch& b) const {
        double ab;
        if (&a == &b) ab = a.sumW2;
        else if (a.whole || b.whole) ab = interior_ ? 1.0 / static_cast<double>(interior_) : 0.0; // weights sum to 1
        else {
            ab = 0.0;
            for (std::size_t i = 0; i < a.idx.size(); ++i)
                for (std::size_t j = 0; j < b.idx.size(); ++j)
                    if (a.idx[i] == b.idx[j]) ab += a.w[i] * b.w[j];
        }
        if (!stretchOn_) return ab;
        return ab - 0.25 * sav_.c * h_ * h_ * gamma_ * gamma_ * lapAverage(a) * lapAverage(b) / sav_.d;
    }

    // How far u[n+1] moves, per unit weight, for a force of 1 N on a patch:
    // k^2 / (rho h^2), through the same 1 / (1 + sigma0 k) as every term.
    double forceToDisplacement() const {
        return k_ * k_ * static_cast<double>(invDenom_) / (params_.density * h_ * h_);
    }

    // Between beginStep() and endStep(): add a force (N, positive pushes the
    // head the same way as strike()) spread over a patch to u[n+1].
    // `forceToU` is forceToDisplacement(), passed in so a solver can reuse it.
    void push(const Patch& s, double force, double forceToU) {
        if (s.whole && stretchOn_) { // added in finishStretch(), in the pass it makes anyway
            if (interior_ == 0) return;
            pendingEven_ += forceToU * force / static_cast<double>(interior_);
        } else if (s.whole) {
            if (interior_ == 0) return;
            const T d = static_cast<T>(forceToU * force / static_cast<double>(interior_));
            T* __restrict out = u2_.data();
            for (std::size_t j = 1; j + 1 < n_; ++j)
                for (std::size_t i = j * n_ + rowBegin_[j], end = j * n_ + rowEnd_[j]; i < end; ++i) out[i] += d;
        } else {
            for (std::size_t l = 0; l < s.idx.size(); ++l)
                u2_[s.idx[l]] += static_cast<T>(forceToU * s.w[l] * force);
        }
        nextSum_ += forceToU * force; // weights sum to 1
        if (stretchOn_) { // the push changes <g, u[n+1]>, so the stretch force too
            const double dg = h_ * h_ * gamma_ * forceToU * force * lapAverage(s);
            const double dc = -0.25 * sav_.c * dg / sav_.d;
            sav_.coeff += dc;
            sav_.gNext += dg + dc * sav_.gg;
        }
    }

    // Single grid points, for objects that touch the head at many places at
    // once (snare wires): each is a patch of one point with weight 1, without
    // the Patch. `idx` is an interior point (pointNear()).

    // The interior point nearest x, y (units of the radius), or npos when the
    // drum has no point inside. Allocates nothing.
    static constexpr std::size_t npos = static_cast<std::size_t>(-1);
    std::size_t pointNear(double x, double y) const {
        if (interior_ == 0) return npos;
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double gx = centre + x * params_.radius / h_, gy = centre + y * params_.radius / h_;
        const auto clampTo = [&](double g) {
            return static_cast<long>(std::clamp(std::round(g), 1.0, static_cast<double>(n_ - 2)));
        };
        const long j = clampTo(gy), n = static_cast<long>(n_);
        // The nearest row with points inside, then the nearest point in it.
        for (long d = 0; d < n; ++d) {
            for (long r : {j - d, j + d}) {
                if (r < 1 || r + 1 >= n) continue;
                const auto row = static_cast<std::size_t>(r);
                if (rowBegin_[row] >= rowEnd_[row]) continue;
                const std::size_t i = std::clamp(static_cast<std::size_t>(clampTo(gx)), rowBegin_[row], rowEnd_[row] - 1);
                if (held(i + n_ * row)) return freePointNear(gx, gy);
                return i + n_ * row;
            }
        }
        return npos;
    }
    // u[n] or u[n-1] at a point, as average() on its patch.
    double at(std::size_t idx, When when) const {
        const std::vector<T>& g = when == When::Now ? u_ : when == When::Before ? u1_ : u2_;
        double a = static_cast<double>(g[idx]);
        if (when == When::Next && stretchOn_) a += sav_.coeff * gamma_ * static_cast<double>(lapU_[idx]) + pendingEven_;
        return a;
    }
    // lapAverage() of a point's patch: what the stretch couples it by (0 without stretch).
    double lapAt(std::size_t idx) const { return stretchOn_ ? static_cast<double>(lapU_[idx]) : 0.0; }
    // The stretch's coupling between patches: crossW2(a, b) = (sum wa wb) -
    // stretchCoupling() lapAverage(a) lapAverage(b), 0 without stretch.
    double stretchCoupling() const {
        return stretchOn_ ? 0.25 * sav_.c * h_ * h_ * gamma_ * gamma_ / sav_.d : 0.0;
    }
    // lapAverage() of a patch, 0 without stretch.
    double stretchReach(const Patch& s) const { return stretchOn_ ? lapAverage(s) : 0.0; }
    // push() on a point.
    void pushAt(std::size_t idx, double force, double forceToU) {
        u2_[idx] += static_cast<T>(forceToU * force);
        nextSum_ += forceToU * force;
        if (stretchOn_) {
            const double dg = h_ * h_ * gamma_ * forceToU * force * static_cast<double>(lapU_[idx]);
            const double dc = -0.25 * sav_.c * dg / sav_.d;
            sav_.coeff += dc;
            sav_.gNext += dg + dc * sav_.gg;
        }
    }

    // The head's pull on its rim, for what the rim holds up (the shell). Each
    // link from a point inside to a clamped point outside carries the slope
    // u / h across a width h, so a force of tension() * u along u. Calls
    // f(idx, x, y, links) for every point inside with links to the rim: its
    // index, where it is (units of the radius) and how many links. Allocates
    // nothing.
    template <typename F>
    void forEachRimPoint(F&& f) const {
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        auto inside = [&](std::size_t i, std::size_t j) { return i >= rowBegin_[j] && i < rowEnd_[j]; };
        for (std::size_t j = 1; j + 1 < n_; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const int links = !inside(i - 1, j) + !inside(i + 1, j) + !inside(i, j - 1) + !inside(i, j + 1);
                if (links == 0) continue;
                const double x = (static_cast<double>(i) - centre) * h_ / params_.radius;
                const double y = (static_cast<double>(j) - centre) * h_ / params_.radius;
                f(i + n_ * j, x, y, links);
            }
    }
    // N/m: density * waveSpeed^2, the head's tension at rest.
    double tension() const { return params_.density * params_.waveSpeed * params_.waveSpeed; }
    // u[n] as endStep() left it, for reading points from forEachRimPoint().
    const T* displacement() const { return u_.data(); }

    double timeStep() const { return k_; }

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

    // The head's displacement (m) on a side x side picture of the disc, row
    // 0 at the top (y = +1), interpolated between grid points; 0 outside the
    // rim. For drawing it. Allocates nothing.
    void sampleDisplacement(int side, float* out) const {
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double maxIdx = static_cast<double>(n_ - 2);
        const double scale = params_.radius / h_;
        for (int j = 0; j < side; ++j) {
            const double y = 1.0 - (j + 0.5) * 2.0 / side;
            for (int i = 0; i < side; ++i) {
                const double x = -1.0 + (i + 0.5) * 2.0 / side;
                float& o = out[i + side * j];
                if (x * x + y * y >= 1.0 || n_ < 2) {
                    o = 0.0f;
                    continue;
                }
                const double gx = std::clamp(centre + x * scale, 0.0, maxIdx);
                const double gy = std::clamp(centre + y * scale, 0.0, maxIdx);
                const std::size_t gi = static_cast<std::size_t>(gx), gj = static_cast<std::size_t>(gy);
                const double fx = gx - static_cast<double>(gi), fy = gy - static_cast<double>(gj);
                const std::size_t c = gi + n_ * gj;
                const double a = u_[c] * (1.0 - fx) + u_[c + 1] * fx;
                const double b = u_[c + n_] * (1.0 - fx) + u_[c + n_ + 1] * fx;
                o = static_cast<float>(a * (1.0 - fy) + b * fy);
            }
        }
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

    // Advance one sample with nothing attached. Returns the membrane velocity
    // at the pickup, in m/s.
    T step() {
        beginStep();
        return endStep();
    }

    // First half of a step: u[n+1] without external forces, into the next
    // buffer. Forces go in with push() before endStep().
    void beginStep() {
        if (free_) {
            const bool damped = s1_ != T(0), cords = params_.suspension > 0;
            if (cords) {
                if (damped) plateUpdate<true, true>(); else plateUpdate<false, true>();
                holdByCords();
            } else {
                if (damped) plateUpdate<true, false>(); else plateUpdate<false, false>();
            }
            if (!held_.empty()) holdCentre();
            if (vonKarman_) {
                stressForce();
                prepareStretch();
            }
            return;
        }
        // Without high-frequency damping the L(u[n-1]) term is multiplied by
        // zero, so a loop that skips it gives the same samples with about 40%
        // fewer instructions.
        const bool damped = s1_ != T(0), stiff = mu2_ != T(0);
        if (stiff) {
            computeLaplacian();
            if (damped) updateGrid<true, true, false>(); else updateGrid<false, true, false>();
        } else if (stretchOn_) { // keep L(u[n]) for the stretch force
            if (damped) updateGrid<true, false, true>(); else updateGrid<false, false, true>();
        } else {
            if (damped) updateGrid<true, false, false>(); else updateGrid<false, false, false>();
        }
        if (stretchOn_) prepareStretch();
    }

    // Second half: u[n+1] becomes the current step. Returns the membrane
    // velocity at the pickup, in m/s.
    T endStep() {
        if (stretchOn_) finishStretch();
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
        if (free_) {
            bending = plateBending(u_, u1_);
        } else if (params_.bendingStiffness > 0) {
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
        double cords = 0.0; // the cords' springs: w^2 / 2 <q[n], q[n-1]> for each whole-plate motion
        if (free_ && params_.suspension > 0) {
            double a[3], b[3];
            rigidParts(u_, a);
            rigidParts(u1_, b);
            cords = 0.5 * cordSpring_ / (k_ * k_) * (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]);
        }
        return area * (0.5 * kinetic + 0.5 * c2 * potential / (h_ * h_) + 0.5 * kappa2 * bending / (h_ * h_ * h_ * h_) + cords) +
               0.5 * psi_ * psi_; // stretch: psi^2 / 2 = V(S)
    }

    // Bulge: S, the integral of |grad u|^2 over the head, for u[n]. Stretch
    // adds beta S to c^2, levelling off at stretchLimit c0^2.
    double bulge() const { return bulgeOf(u_); }

    // The stretch part of energy(), psi^2 / 2 = V(S), at n - 1/2. It tracks
    // V(S) but is carried by the scheme, not recomputed from u.
    double stretchEnergy() const { return 0.5 * psi_ * psi_; }
    // The stretch variable psi (n - 1/2), and the plate's stretch energy V
    // (with its cap) recomputed from its shape at n, for tests: psi should
    // stay near sqrt(2 V). Not for the audio thread (a full stress solve).
    double stretchVariable() const { return psi_; }
    double stressEnergyNow() {
        return vonKarman_ ? cappedStress(airy_.stress(u_.data(), wx_.data(), wy_.data(), wc_.data(), params_.stretchModulus, static_cast<T*>(nullptr)))
                          : 0.0;
    }

    void reset() {
        std::fill(u_.begin(), u_.end(), T(0));
        std::fill(u1_.begin(), u1_.end(), T(0));
        std::fill(u2_.begin(), u2_.end(), T(0));
        psi_ = 0.0;
        stressRoot_ = 0.0;
        pendingEven_ = 0.0;
    }

    std::size_t gridSize() const { return n_; }
    int cells() const { return cells_; }
    std::size_t interiorPoints() const { return interior_; }
    // How many points are held still (a plate on a stand), and the most any
    // of them has moved now (0 if the hold works). For tests.
    std::size_t heldPoints() const {
        return static_cast<std::size_t>(std::count(held_.begin(), held_.end(), static_cast<unsigned char>(1)));
    }
    double heldMotion() const {
        double most = 0.0;
        for (std::size_t c = 0; c < held_.size(); ++c)
            if (held_[c]) most = std::max({most, std::fabs(static_cast<double>(u_[c])), std::fabs(static_cast<double>(u1_[c]))});
        return most;
    }
    double gridSpacing() const { return h_; }
    double courant() const { return params_.waveSpeed * k_ / h_; }
    const MembraneParams& params() const { return params_; }

private:
    static void validate(const MembraneParams& p) {
        if (!(p.radius > 0) || !(p.waveSpeed >= 0) || !(p.sampleRate > 0) || !(p.gridScale >= 1.0) ||
            !(p.hfDamping >= 0) || !(p.density > 0) || !(p.bendingStiffness >= 0) || !(p.stretchModulus >= 0) ||
            !(p.stretchLimit > 0) || !(p.stressLimit > 0))
            throw std::invalid_argument("invalid membrane parameters");
        if (p.freeEdge ? !(p.waveSpeed == 0 && p.stretchModulus >= 0 && (p.stressCoarsening == 1 || p.stressCoarsening == 2) && p.bendingStiffness > 0 && p.poisson >= 0 &&
                           p.poisson < 0.5 && p.suspension >= 0 && p.suspensionDamping >= 0 && p.holdRadius >= 0 &&
                           p.holdRadius < p.radius && !(p.holdRadius > 0 && p.suspension > 0))
                       : !(p.waveSpeed > 0 && p.holdRadius == 0))
            throw std::invalid_argument("invalid membrane parameters");
    }

    // Whether a point is held still (a plate on a stand).
    bool held(std::size_t c) const { return !held_.empty() && held_[c] != 0; }

    // The points within holdRadius of the centre, and at least the one
    // nearest it, and the box around them.
    void buildHold() {
        const std::size_t n = n_;
        held_.assign(n * n, 0);
        const double centre = 0.5 * static_cast<double>(n - 1), r2 = params_.holdRadius * params_.holdRadius;
        holdLo_ = n;
        holdHi_ = 0;
        double nearest = 1e300;
        std::size_t nearestIdx = 0;
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const double x = (static_cast<double>(i) - centre) * h_, y = (static_cast<double>(j) - centre) * h_;
                const double d2 = x * x + y * y;
                if (d2 < nearest) { nearest = d2; nearestIdx = i + n * j; }
                if (d2 <= r2) held_[i + n * j] = 1;
            }
        held_[nearestIdx] = 1;
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i)
                if (held_[i + n * j]) {
                    holdLo_ = std::min({holdLo_, i, j});
                    holdHi_ = std::max({holdHi_, i + 1, j + 1});
                }
    }

    // Keep the held points still: u[n+1] there is 0, and the sum of u[n+1]
    // without what the update wrote there.
    void holdCentre() {
        T* __restrict out = u2_.data();
        double removed = 0.0;
        for (std::size_t j = holdLo_; j < holdHi_; ++j)
            for (std::size_t i = holdLo_; i < holdHi_; ++i) {
                const std::size_t c = i + n_ * j;
                if (!held_[c]) continue;
                removed += static_cast<double>(out[c]);
                out[c] = T(0);
            }
        nextSum_ -= removed;
    }
    void stillCentre(std::vector<T>& g) {
        if (held_.empty()) return;
        for (std::size_t j = holdLo_; j < holdHi_; ++j)
            for (std::size_t i = holdLo_; i < holdHi_; ++i)
                if (held_[i + n_ * j]) g[i + n_ * j] = T(0);
    }

    // The point nearest grid position gx, gy that is not held: pointNear()'s
    // answer when its first guess is held.
    std::size_t freePointNear(double gx, double gy) const {
        double nearest = 1e300;
        std::size_t best = npos;
        for (std::size_t j = 1; j + 1 < n_; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                if (held(i + n_ * j)) continue;
                const double d = std::hypot(static_cast<double>(i) - gx, static_cast<double>(j) - gy);
                if (d < nearest) { nearest = d; best = i + n_ * j; }
            }
        return best;
    }

    // A plate's masks: which second differences count (wx_, wy_ at points,
    // wc_ at cells by their lower-left corner), and each point's neighbours
    // on the plate (for its high-frequency damping, which must not reach
    // past the free edge). Its whole-plate motions for the cords.
    void buildPlate() {
        const std::size_t n = n_, total = n * n;
        held_.clear();
        if (!params_.freeEdge) {
            for (auto* g : {&plateA_, &plateB_, &plateC_, &wx_, &wy_, &wc_, &links_}) g->clear();
            colX_.clear();
            return;
        }
        if (params_.holdRadius > 0) buildHold();
        for (auto* g : {&plateA_, &plateB_, &plateC_, &wx_, &wy_, &wc_, &links_}) g->assign(total, T(0));
        colX_.resize(n);
        for (std::size_t i = 0; i < n; ++i) colX_[i] = static_cast<T>(static_cast<double>(i) - 0.5 * static_cast<double>(n - 1));
        auto on = [&](std::size_t i, std::size_t j) { return i >= rowBegin_[j] && i < rowEnd_[j]; };
        const double centre = 0.5 * static_cast<double>(n - 1);
        double xx = 0.0;
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                wx_[c] = on(i - 1, j) && on(i + 1, j) ? T(1) : T(0);
                wy_[c] = on(i, j - 1) && on(i, j + 1) ? T(1) : T(0);
                wc_[c] = on(i + 1, j) && on(i, j + 1) && on(i + 1, j + 1) ? T(1) : T(0);
                links_[c] = static_cast<T>(on(i - 1, j) + on(i + 1, j) + on(i, j - 1) + on(i, j + 1));
                const double x = static_cast<double>(i) - centre;
                xx += x * x;
            }
        // Unit vectors of the whole-plate motions (in grid units, symmetric:
        // the three are orthogonal). sum y^2 = sum x^2.
        rigidScale_[0] = interior_ > 0 ? 1.0 / std::sqrt(static_cast<double>(interior_)) : 0.0;
        rigidScale_[1] = xx > 0 ? 1.0 / std::sqrt(xx) : 0.0;
    }

    // Every coefficient that depends on h, c, sigma0, sigma1 and kappa.
    void setCoefficients() {
        const double lambda = params_.waveSpeed * k_ / h_;
        lambda2_ = static_cast<T>(lambda * lambda);
        setT60(params_.t60);
        s1_ = static_cast<T>(2.0 * params_.hfDamping * k_ / (h_ * h_));
        const double kappa = params_.bendingStiffness;
        mu2_ = static_cast<T>(kappa * kappa * k_ * k_ / (h_ * h_ * h_ * h_));
        constexpr double pi = 3.141592653589793;
        beta_ = params_.stretchModulus / (4.0 * pi * params_.radius * params_.radius);
        limit_ = params_.stretchLimit * params_.waveSpeed * params_.waveSpeed;
        gamma_ = -std::sqrt(2.0 * beta_) / (h_ * h_); // g = gamma L(u), at rest; prepareStretch() updates it
        vonKarman_ = params_.freeEdge && params_.stretchModulus > 0.0;
        if (vonKarman_) {
            // V = A c^4 / (2 s) for a stress carrying waves at c over the area A; capped,
            // the stretch's wave speed levels off at (s cap / A)^(1/4) = cMax.
            const double cMax = params_.stressLimit * 2.0 * std::sqrt(kappa / k_);
            stressCap_ = pi * params_.radius * params_.radius * cMax * cMax * cMax * cMax / params_.stretchModulus;
        }
        stretchOn_ = vonKarman_ || (!params_.freeEdge && beta_ > 0.0);
        free_ = params_.freeEdge;
        nu_ = static_cast<T>(params_.poisson);
        const double w = 2.0 * pi * params_.suspension;
        cordSpring_ = w * w * k_ * k_;
        cordDamp_ = 2.0 * params_.suspensionDamping * w * k_ / 2.0; // sigma k, sigma = zeta w
    }

    // Sum of a grid over the points inside: each row in T, in any order (so it
    // vectorises), rows added in double.
    double interiorSum(const std::vector<T>& g) const {
        const T* __restrict p = g.data();
        double sum = 0.0;
        for (std::size_t j = 1; j + 1 < n_; ++j) {
            T row = 0;
            {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
                for (std::size_t i = j * n_ + rowBegin_[j], end = j * n_ + rowEnd_[j]; i < end; ++i) row += p[i];
            }
            sum += static_cast<double>(row);
        }
        return sum;
    }

    // S for one grid: the sum over every edge of the squared difference.
    double bulgeOf(const std::vector<T>& g) const {
        const std::size_t n = n_;
        double sum = 0.0;
        for (std::size_t j = 0; j + 1 < n; ++j)
            for (std::size_t i = 0; i + 1 < n; ++i) {
                const std::size_t c = i + n * j;
                const double dx = static_cast<double>(g[c + 1]) - static_cast<double>(g[c]);
                const double dy = static_cast<double>(g[c + n]) - static_cast<double>(g[c]);
                sum += dx * dx + dy * dy;
            }
        return sum;
    }

    // ln cosh x for x >= 0, accurate near 0 (where it is x^2 / 2).
    static double logCosh(double x) {
        if (x < 1e-2) {
            const double x2 = x * x;
            return x2 * (0.5 - x2 * (1.0 / 12.0 - x2 * (1.0 / 45.0 - x2 * 17.0 / 2520.0)));
        }
        return x + std::log1p(std::exp(-2.0 * x)) - 0.6931471805599453;
    }

    // psi = sqrt(2 V(S)), sqrt(beta / 2) S for small S.
    double psiOf(double bulge) const {
        return limit_ / std::sqrt(beta_) * std::sqrt(logCosh(beta_ * bulge / limit_));
    }

    // gamma for g = d psi / du = gamma L(u) at bulge S: -2 V'(S) / (psi h^2),
    // which is -sqrt(beta) tanh(x) / (sqrt(ln cosh x) h^2), x = beta S / L.
    double gammaAt(double bulge) const {
        const double x = beta_ * std::max(bulge, 0.0) / limit_;
        const double ratio = x < 1e-3 ? std::sqrt(2.0) * (1.0 - 0.25 * x * x) : std::tanh(x) / std::sqrt(logCosh(x));
        return -std::sqrt(beta_) * ratio / (h_ * h_);
    }

    // psi from the state, for when u changes other than by stepping (a new
    // shape, a new grid, a new beta): at n - 1/2, from S at n - 1 and n.
    void syncStretch() {
        if (vonKarman_) {
            const double s = params_.stretchModulus;
            const double a = airy_.stress(u_.data(), wx_.data(), wy_.data(), wc_.data(), s, static_cast<T*>(nullptr));
            const double b = airy_.stress(u1_.data(), wx_.data(), wy_.data(), wc_.data(), s, static_cast<T*>(nullptr));
            stressRoot_ = std::sqrt(2.0 * cappedStress(b));
            psi_ = 0.5 * (std::sqrt(2.0 * cappedStress(a)) + stressRoot_);
            return;
        }
        psi_ = stretchOn_ ? 0.5 * (psiOf(bulgeOf(u_)) + psiOf(bulgeOf(u1_))) : 0.0;
    }

    // The plate's in-plane stress at u[n]: dV/du into lapU_ (zero where the
    // plate is held) and gamma, so g = gamma lapU_ = d sqrt(2 f(V)) / du for the capped V.
    void stressForce() {
        const double v = airy_.stress(u_.data(), wx_.data(), wy_.data(), wc_.data(), params_.stretchModulus, lapU_.data());
        if (!held_.empty())
            for (std::size_t j = holdLo_; j < holdHi_; ++j)
                for (std::size_t i = holdLo_; i < holdHi_; ++i)
                    if (held_[i + n_ * j]) lapU_[i + n_ * j] = T(0);
        // psi = sqrt(2 f(V)), f = cap ln cosh x, x = sqrt(2 V / cap): f' = tanh(x) / x.
        const double f = cappedStress(v);
        // psi keeps sqrt(2 V) only to the scheme's accuracy, and after a hard hit the plate's top
        // modes slowly pump it up while V falls. Past a 1% band, take the excess away: it can only
        // lower the energy, and a gentle hit never reaches the band, so it stays exact there.
        const double root = std::sqrt(2.0 * f), most = kStressBand * 0.5 * (stressRoot_ + root);
        stressRoot_ = root;
        if (std::fabs(psi_) > most) psi_ = std::copysign(most, psi_);
        if (!(f > 0.0)) { stressGamma_ = 0.0; return; }
        const double x = std::sqrt(2.0 * v / stressCap_);
        const double slope = x < 1e-3 ? 1.0 - x * x / 3.0 : std::tanh(x) / x;
        stressGamma_ = slope / std::sqrt(2.0 * f);
    }

    // The stretch energy with its cap: V for small V, growing as sqrt(2 cap V) once V passes the cap.
    double cappedStress(double v) const {
        return v > 0.0 ? stressCap_ * logCosh(std::sqrt(2.0 * v / stressCap_)) : 0.0;
    }

    // sum w L(u[n]) over a patch: <J, g> / gamma.
    double lapAverage(const Patch& s) const {
        if (s.whole) return interior_ ? lapSum_ / static_cast<double>(interior_) : 0.0;
        double a = 0.0;
        for (std::size_t l = 0; l < s.idx.size(); ++l) a += s.w[l] * static_cast<double>(lapU_[s.idx[l]]);
        return a;
    }

    // After the linear update: the scalars of the rank-one stretch step. The
    // force itself, coeff * g, is added in finishStretch() so pushes between
    // can fold into the same one pass.
    //   u[n+1] = u_free + pushes + coeff g,  coeff = -c (psi + <g, u[n+1] - u[n-1]> / 4)
    // with c = k^2 / (1 + sigma0 k), solved exactly for coeff.
    void prepareStretch() {
        const std::size_t n = n_;
        double qq = 0.0, qu = 0.0, qu1 = 0.0, qu0 = 0.0, lsum = 0.0;
        const T* __restrict lq = lapU_.data();
        const T* __restrict un = u2_.data();
        const T* __restrict u1 = u1_.data();
        const T* __restrict u0 = u_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            // Each row in T, in any order, so it vectorises; rows add up in double.
            T rqq = 0, rqu = 0, rqu1 = 0, rqu0 = 0, rq = 0;
            {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
                for (std::size_t i = row + rowBegin_[j], end = row + rowEnd_[j]; i < end; ++i) {
                    const T q = lq[i];
                    rqq += q * q;
                    rqu += q * un[i];
                    rqu1 += q * u1[i];
                    rqu0 += q * u0[i];
                    rq += q;
                }
            }
            qq += static_cast<double>(rqq);
            qu += static_cast<double>(rqu);
            qu1 += static_cast<double>(rqu1);
            qu0 += static_cast<double>(rqu0);
            lsum += static_cast<double>(rq);
        }
        lapSum_ = lsum;
        // S at n is -<u, L(u)> (u is zero outside the drum: summation by parts).
        gamma_ = vonKarman_ ? stressGamma_ : gammaAt(-qu0);
        const double area = h_ * h_;
        sav_.c = k_ * k_ * static_cast<double>(invDenom_);
        sav_.gg = area * gamma_ * gamma_ * qq;
        sav_.gu1 = area * gamma_ * qu1;
        sav_.d = 1.0 + 0.25 * sav_.c * sav_.gg;
        const double gu = area * gamma_ * qu;
        sav_.coeff = (-sav_.c * (psi_ - 0.25 * sav_.gu1) - 0.25 * sav_.c * gu) / sav_.d;
        sav_.gNext = gu + sav_.coeff * sav_.gg;
    }

    // Add the stretch force and advance psi to n + 1/2.
    void finishStretch() {
        const std::size_t n = n_;
        const T a = static_cast<T>(sav_.coeff * gamma_), even = static_cast<T>(pendingEven_);
        T* __restrict out = u2_.data();
        const T* __restrict q = lapU_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            const std::size_t end = rowEnd_[j];
            for (std::size_t i = rowBegin_[j]; i < end; ++i) out[row + i] += a * q[row + i] + even;
        }
        pendingEven_ = 0.0;
        psi_ += 0.5 * (sav_.gNext - sav_.gu1);
    }

    // The plate's bending sum for two grids (Kirchhoff's, see the top), as
    // the energy needs it: sum of a a' + b b' + nu (a b' + a' b) + 2 (1 - nu) c c'.
    double plateBending(const std::vector<T>& g, const std::vector<T>& g1) const {
        const std::size_t n = n_;
        const double nu = params_.poisson;
        double sum = 0.0;
        auto d = [&](const std::vector<T>& v, std::size_t c, std::size_t step) {
            return static_cast<double>(v[c - step]) - 2.0 * static_cast<double>(v[c]) + static_cast<double>(v[c + step]);
        };
        auto twist = [&](const std::vector<T>& v, std::size_t c) {
            return static_cast<double>(v[c + n + 1]) - static_cast<double>(v[c + 1]) - static_cast<double>(v[c + n]) +
                   static_cast<double>(v[c]);
        };
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                const double a = wx_[c] ? d(g, c, 1) : 0.0, a1 = wx_[c] ? d(g1, c, 1) : 0.0;
                const double b = wy_[c] ? d(g, c, n) : 0.0, b1 = wy_[c] ? d(g1, c, n) : 0.0;
                sum += a * a1 + b * b1 + nu * (a * b1 + a1 * b);
                if (wc_[c]) sum += 2.0 * (1.0 - nu) * twist(g, c) * twist(g1, c);
            }
        return sum;
    }

    // One step of the plate, writing u[n+1] into u2_: the gradient of its
    // bending sum, in two passes (the masked differences, then their
    // transposes), loss as for the head (high-frequency damping only between
    // points on the plate).
    // Rigid: also the whole-plate parts of u[n], u[n-1] and the new u[n+1]
    // (rigid_[time][motion]), for the cords. The volume sum comes for free.
    template <bool HfDamping, bool Rigid>
    void plateUpdate() {
        const std::size_t n = n_;
        const T nu = nu_, twist = T(2) - T(2) * nu_;
        const T* __restrict u = u_.data();
        const T* __restrict u1 = u1_.data();
        const T* __restrict wx = wx_.data();
        const T* __restrict wy = wy_.data();
        const T* __restrict wc = wc_.data();
        const T* __restrict colX = colX_.data();
        T* __restrict A = plateA_.data();
        T* __restrict B = plateB_.data();
        T* __restrict C = plateC_.data();
        double sums[3][3] = {}; // [u[n], u[n-1], u[n+1]][1, x, y]
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            T r0 = 0, rx0 = 0, r1 = 0, rx1 = 0;
            {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
                for (std::size_t i = rowBegin_[j], end = rowEnd_[j]; i < end; ++i) {
                    const std::size_t c = row + i;
                    const T a = wx[c] * (u[c - 1] - T(2) * u[c] + u[c + 1]);
                    const T b = wy[c] * (u[c - n] - T(2) * u[c] + u[c + n]);
                    A[c] = a + nu * wx[c] * b;
                    B[c] = b + nu * wy[c] * a;
                    C[c] = wc[c] * (u[c + n + 1] - u[c + 1] - u[c + n] + u[c]);
                    if constexpr (Rigid) {
                        r0 += u[c];
                        rx0 += colX[i] * u[c];
                        r1 += u1[c];
                        rx1 += colX[i] * u1[c];
                    }
                }
            }
            if constexpr (Rigid) {
                const double y = static_cast<double>(colX_[j]);
                sums[0][0] += r0;
                sums[0][1] += rx0;
                sums[0][2] += y * r0;
                sums[1][0] += r1;
                sums[1][1] += rx1;
                sums[1][2] += y * r1;
            }
        }
        const T pc = prevCoeff_, inv = invDenom_, mu2 = mu2_, s1 = s1_;
        const T* __restrict links = links_.data();
        T* __restrict out = u2_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            T rowSum = 0, rowX = 0;
            {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
                for (std::size_t i = rowBegin_[j], end = rowEnd_[j]; i < end; ++i) {
                    const std::size_t c = row + i;
                    const T g = A[c - 1] - T(2) * A[c] + A[c + 1] + B[c - n] - T(2) * B[c] + B[c + n] +
                                twist * (C[c] - C[c - 1] - C[c - n] + C[c - n - 1]);
                    T next = T(2) * u[c] - pc * u1[c] - mu2 * g;
                    if constexpr (HfDamping) {
                        const T lap = u[c - 1] + u[c + 1] + u[c - n] + u[c + n] - links[c] * u[c];
                        const T lap1 = u1[c - 1] + u1[c + 1] + u1[c - n] + u1[c + n] - links[c] * u1[c];
                        next += s1 * (lap - lap1);
                    }
                    next *= inv;
                    out[c] = next;
                    rowSum += next;
                    if constexpr (Rigid) rowX += colX[i] * next;
                }
            }
            sums[2][0] += rowSum;
            if constexpr (Rigid) {
                sums[2][1] += rowX;
                sums[2][2] += static_cast<double>(colX_[j]) * rowSum;
            }
        }
        nextSum_ = sums[2][0];
        if constexpr (Rigid)
            for (int t = 0; t < 3; ++t) {
                rigid_[t][0] = sums[t][0] * rigidScale_[0];
                rigid_[t][1] = sums[t][1] * rigidScale_[1];
                rigid_[t][2] = sums[t][2] * rigidScale_[1];
            }
    }

    // A grid's whole-plate motions: its parts along the unit vectors of
    // rising (1), tilting about y (x) and about x (y).
    void rigidParts(const std::vector<T>& g, double* q) const {
        const std::size_t n = n_;
        const double centre = 0.5 * static_cast<double>(n - 1);
        double s = 0.0, sx = 0.0, sy = 0.0;
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const double y = static_cast<double>(j) - centre;
            double row = 0.0, rowX = 0.0;
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const double v = static_cast<double>(g[i + n * j]);
                row += v;
                rowX += (static_cast<double>(i) - centre) * v;
            }
            s += row;
            sx += rowX;
            sy += y * row;
        }
        q[0] = s * rigidScale_[0];
        q[1] = sx * rigidScale_[1];
        q[2] = sy * rigidScale_[1];
    }

    // The cords: on each whole-plate motion q, a spring and a damper,
    //   q[n+1] = free - c (w^2 k^2 q[n] + sigma k (q[n+1] - q[n-1])),
    // c = 1 / (1 + sigma0 k) as for every force; solved for q[n+1] and
    // added along that motion. The plate's ringing has no part in these.
    void holdByCords() {
        const double* now = rigid_[0];
        const double* before = rigid_[1];
        const double* next = rigid_[2];
        const double c = static_cast<double>(invDenom_), s = cordDamp_;
        double shift[3];
        for (int r = 0; r < 3; ++r) {
            const double solved = (next[r] - c * cordSpring_ * now[r] + c * s * before[r]) / (1.0 + c * s);
            shift[r] = solved - next[r];
        }
        const std::size_t n = n_;
        const T s0 = static_cast<T>(shift[0] * rigidScale_[0]), sx = static_cast<T>(shift[1] * rigidScale_[1]),
                sy = static_cast<T>(shift[2] * rigidScale_[1]);
        const T* __restrict colX = colX_.data();
        T* __restrict out = u2_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const T row = s0 + sy * colX[j];
            T* __restrict r = out + j * n;
            for (std::size_t i = rowBegin_[j], end = rowEnd_[j]; i < end; ++i) r[i] += row + sx * colX[i];
        }
        nextSum_ += shift[0] * rigidScale_[0] * static_cast<double>(interior_); // tilts sum to nothing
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

    // StoreLap: also keep L(u[n]) in lapU_ (for Stretch, when not Stiff).
    // Sum: also add up u[n+1] inside into nextSum_ (volume tracking), each
    // row in any order so the loop still vectorises.
    template <bool HfDamping, bool Stiff, bool StoreLap>
    void updateGrid() {
        if (trackVolume_) updateGrid<HfDamping, Stiff, StoreLap, true>();
        else updateGrid<HfDamping, Stiff, StoreLap, false>();
    }

    template <bool HfDamping, bool Stiff, bool StoreLap, bool Sum>
    void updateGrid() {
        const std::size_t n = n_;
        const T l2 = lambda2_, s1 = s1_, pc = prevCoeff_, inv = invDenom_, mu2 = mu2_;
        const T* __restrict lu = lapU_.data();
        T* __restrict lapOut = StoreLap ? lapU_.data() : nullptr;
        const T* __restrict u = u_.data();
        const T* __restrict u1 = u1_.data();
        T* __restrict out = u2_.data();

        auto point = [&](std::size_t c) {
                T lap, next;
                if constexpr (Stiff) {
                    lap = lu[c];
                    const T bilap = lu[c - 1] + lu[c + 1] + lu[c - n] + lu[c + n] - T(4) * lu[c];
                    next = T(2) * u[c] - pc * u1[c] + l2 * lap - mu2 * bilap;
                } else {
                    lap = u[c - 1] + u[c + 1] + u[c - n] + u[c + n] - T(4) * u[c];
                    next = T(2) * u[c] - pc * u1[c] + l2 * lap;
                    if constexpr (StoreLap) lapOut[c] = lap;
                }
                if constexpr (HfDamping) {
                    const T lap1 = u1[c - 1] + u1[c + 1] + u1[c - n] + u1[c + n] - T(4) * u1[c];
                    next += s1 * (lap - lap1);
                }
                return next * inv;
        };
        double total = 0.0;
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            const std::size_t begin = row + rowBegin_[j], end = row + rowEnd_[j];
            if constexpr (Sum) {
                T rowSum = 0;
                {
#if defined(__clang__)
#pragma clang fp reassociate(on)
#endif
                    for (std::size_t c = begin; c < end; ++c) {
                        const T v = point(c);
                        out[c] = v;
                        rowSum += v;
                    }
                }
                total += static_cast<double>(rowSum);
            } else {
                for (std::size_t c = begin; c < end; ++c) out[c] = point(c);
            }
        }
        if constexpr (Sum) nextSum_ = total;
    }

    T pickupVelocity() const { return velocityAt(pickup_); }

    MembraneParams params_;
    double k_ = 0, h_ = 0;
    int cells_ = 0;
    std::size_t n_ = 0, interior_ = 0;
    T lambda2_{}, invDenom_{}, prevCoeff_{}, s1_{}, mu2_{};
    // Stretch: beta, L (the most c^2 can rise), g = gamma L(u), psi at n - 1/2 (n + 1/2 after endStep),
    // and the scalars of the step in progress.
    double beta_ = 0, limit_ = 1, gamma_ = 0, psi_ = 0;
    bool stretchOn_ = false;
    bool vonKarman_ = false; // a plate's in-plane stress, through the same scalar auxiliary variable as stretch
    double stressCap_ = 1;   // the energy where the stress stops stiffening (see stressLimit)
    static constexpr double kStressBand = 1.01; // psi may run this far above sqrt(2 V)
    double stressRoot_ = 0;  // sqrt(2 V) at u[n-1], for psi's band
    double stressGamma_ = 0; // f'(V) / sqrt(2 f(V)) at u[n]: g = gamma dV/du
    AiryStress<T> airy_;
    // A free plate: Poisson's ratio, its masks and scratch (see buildPlate()),
    // and the cords on its whole-plate motions.
    bool free_ = false;
    T nu_{};
    std::vector<T> plateA_, plateB_, plateC_, wx_, wy_, wc_, links_;
    std::vector<T> colX_; // each column's (and row's) offset from the centre, in grid steps
    double rigidScale_[2] = {0, 0};
    double rigid_[3][3] = {}; // this step's whole-plate parts of u[n], u[n-1], u[n+1]
    std::vector<unsigned char> held_; // 1 where a held plate's point stays still; empty when nothing is held
    std::size_t holdLo_ = 0, holdHi_ = 0; // the held points' box, rows and columns [lo, hi)
    double cordSpring_ = 0, cordDamp_ = 0;
    // Volume tracking: sum of u[n+1] inside, kept through pushes; sum of L(u[n]).
    bool trackVolume_ = false;
    double nextSum_ = 0, lapSum_ = 0;
    double pendingEven_ = 0; // an even push on the whole head, still to add (with Stretch)
    struct StretchStep {
        double c = 0, d = 1, gg = 0, gu1 = 0, coeff = 0, gNext = 0;
    } sav_;
    std::vector<T> u_, u1_, u2_;
    std::vector<std::size_t> rowBegin_, rowEnd_;
    std::vector<T> lapU_;                         // L(u[n]), only with stiffness or stretch
    std::vector<std::size_t> lapBegin_, lapEnd_;  // where L(u) can be non-zero
    Pickup pickup_;
};

} // namespace membrane
