#pragma once

// A struck circular membrane simulated with an explicit finite-difference
// time-domain (FDTD) scheme for the 2D wave equation with loss.
//
// The scheme follows Bilbao, "Numerical Sound Synthesis" (2009), ch. 11:
//
//   d2u/dt2 = c^2 Lap(u) - 2 sigma0 du/dt + 2 sigma1 d/dt Lap(u)
//
// discretised as
//
//   (1 + sigma0 k) u[n+1] = 2 u[n] - (1 - sigma0 k) u[n-1]
//                           + lambda^2 L(u[n])
//                           + (2 sigma1 k / h^2) (L(u[n]) - L(u[n-1]))
//
// where L is the 5-point Laplacian (without the 1/h^2), k = 1/sampleRate,
// h is the grid spacing and lambda = c k / h. The grid spacing is chosen as the
// smallest value that keeps the scheme stable, so the grid is as fine as the
// sample rate allows.
//
// The boundary is a clamped circle (u = 0 outside the radius), drawn as a
// staircase on the square grid.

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

    void configure(const MembraneParams& p) {
        if (p.radius <= 0 || p.waveSpeed <= 0 || p.sampleRate <= 0 || p.gridScale < 1.0 || p.hfDamping < 0)
            throw std::invalid_argument("invalid membrane parameters");

        params_ = p;
        k_ = 1.0 / p.sampleRate;
        const double c = p.waveSpeed;
        const double sigma0 = p.t60 > 0 ? 6.0 * std::log(10.0) / p.t60 : 0.0;
        const double sigma1 = p.hfDamping;

        // Stability (von Neumann) for this scheme in 2D:
        //   h >= sqrt(2 (c^2 k^2 + 4 sigma1 k))
        const double hMin = std::sqrt(2.0 * (c * c * k_ * k_ + 4.0 * sigma1 * k_)) * p.gridScale;

        // Whole number of cells across the diameter, rounded down so h >= hMin.
        const double diameter = 2.0 * p.radius;
        const int cells = std::max(4, static_cast<int>(std::floor(diameter / hMin)));
        h_ = diameter / cells;
        n_ = static_cast<std::size_t>(cells) + 3; // one clamped cell of margin on each side

        const double lambda = c * k_ / h_;
        lambda2_ = static_cast<T>(lambda * lambda);
        const double denom = 1.0 + sigma0 * k_;
        invDenom_ = static_cast<T>(1.0 / denom);
        prevCoeff_ = static_cast<T>(1.0 - sigma0 * k_);
        s1_ = static_cast<T>(2.0 * sigma1 * k_ / (h_ * h_));

        const std::size_t total = n_ * n_;
        u_.assign(total, T(0));
        u1_.assign(total, T(0));
        u2_.assign(total, T(0));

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
        setPickup(0.3, 0.2);
    }

    // Excite the membrane with a raised-cosine velocity bump.
    // x, y are in units of the radius (-1..1, 0 = centre); width is in metres.
    void strike(double x, double y, double width = 0.02, double velocity = 1.0) {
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

    // Pickup position in units of the radius (-1..1).
    void setPickup(double x, double y) {
        const double centre = 0.5 * static_cast<double>(n_ - 1);
        const double gx = centre + x * params_.radius / h_;
        const double gy = centre + y * params_.radius / h_;
        const double maxIdx = static_cast<double>(n_ - 2);
        const double cx = std::clamp(gx, 0.0, maxIdx);
        const double cy = std::clamp(gy, 0.0, maxIdx);
        pi_ = static_cast<std::size_t>(cx);
        pj_ = static_cast<std::size_t>(cy);
        fx_ = static_cast<T>(cx - static_cast<double>(pi_));
        fy_ = static_cast<T>(cy - static_cast<double>(pj_));
    }

    // Advance one sample. Returns the membrane velocity at the pickup, in m/s.
    T step() {
        // Without high-frequency damping the L(u[n-1]) term is multiplied by
        // zero, so a loop that skips it gives the same samples with about 40%
        // fewer instructions.
        if (s1_ == T(0))
            updateGrid<false>();
        else
            updateGrid<true>();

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
        const double area = h_ * h_;
        return area * (0.5 * kinetic + 0.5 * c2 * potential / (h_ * h_));
    }

    void reset() {
        std::fill(u_.begin(), u_.end(), T(0));
        std::fill(u1_.begin(), u1_.end(), T(0));
        std::fill(u2_.begin(), u2_.end(), T(0));
    }

    std::size_t gridSize() const { return n_; }
    std::size_t interiorPoints() const { return interior_; }
    double gridSpacing() const { return h_; }
    double courant() const { return params_.waveSpeed * k_ / h_; }
    const MembraneParams& params() const { return params_; }

private:
    // One time step over every point inside the drum, writing u[n+1] into u2_.
    template <bool HfDamping>
    void updateGrid() {
        const std::size_t n = n_;
        const T l2 = lambda2_, s1 = s1_, pc = prevCoeff_, inv = invDenom_;
        const T* __restrict u = u_.data();
        const T* __restrict u1 = u1_.data();
        T* __restrict out = u2_.data();

        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            const std::size_t end = rowEnd_[j];
            for (std::size_t i = rowBegin_[j]; i < end; ++i) {
                const std::size_t c = row + i;
                const T lap = u[c - 1] + u[c + 1] + u[c - n] + u[c + n] - T(4) * u[c];
                T next = T(2) * u[c] - pc * u1[c] + l2 * lap;
                if constexpr (HfDamping) {
                    const T lap1 = u1[c - 1] + u1[c + 1] + u1[c - n] + u1[c + n] - T(4) * u1[c];
                    next += s1 * (lap - lap1);
                }
                out[c] = next * inv;
            }
        }
    }

    T pickupVelocity() const {
        const std::size_t n = n_;
        const std::size_t c = pi_ + n * pj_;
        auto vel = [&](std::size_t idx) { return u_[idx] - u1_[idx]; };
        const T a = vel(c) * (T(1) - fx_) + vel(c + 1) * fx_;
        const T b = vel(c + n) * (T(1) - fx_) + vel(c + n + 1) * fx_;
        return (a * (T(1) - fy_) + b * fy_) * static_cast<T>(params_.sampleRate);
    }

    MembraneParams params_;
    double k_ = 0, h_ = 0;
    std::size_t n_ = 0, interior_ = 0;
    T lambda2_{}, invDenom_{}, prevCoeff_{}, s1_{};
    std::vector<T> u_, u1_, u2_;
    std::vector<std::size_t> rowBegin_, rowEnd_;
    std::size_t pi_ = 0, pj_ = 0;
    T fx_{}, fy_{};
};

} // namespace membrane
