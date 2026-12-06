#pragma once

// The in-plane stress of a bent plate (von Karman), for the tam-tam's swell.
//
// A plate that bends far enough also stretches: its middle surface gets
// longer, which stores energy and pulls back on the bending. Continuum form,
// per unit mass (Phi = F / (rho H), F Airy's stress function):
//
//   u_tt = -kappa^2 (bending) + l(u, Phi)
//   lap lap Phi = -(s / 2) l(u, u),   s = E / rho_material
//   l(f, g) = f_xx g_yy + f_yy g_xx - 2 f_xy g_xy
//
// with Phi = 0 and dPhi/dn = 0 at a free edge (no in-plane force there).
// The stretch energy is V = |lap Phi|^2 / (2 s) = (s / 8) <l(u,u), (lap lap)^-1 l(u,u)>.
//
// Here V is discretised and its exact gradient taken, so a scheme that uses
// that gradient (CircularMembrane's scalar auxiliary variable, as for
// Stretch) conserves energy exactly, whatever grid the stress is solved on:
//
//   - the second differences of u are the plate's masked ones (as in its
//     bending energy): Dxx and Dyy at points with both neighbours on the
//     plate, the twist C at cells with all four corners on it;
//   - l(u, u) at a point is (2 Dxx u Dyy u - 1/2 sum of C^2 over the four
//     cells round it) / h^4, which is the trilinear form
//       T(phi, u, v) = sum_points phi (Dxx u Dyy v + Dyy u Dxx v) - 2 sum_cells avg(phi) C(u) C(v)
//     at phi, u, u;
//   - Phi is solved on a grid `coarsening` times coarser (the stress field is
//     smooth), clamped (Phi = 0 off the plate, so lap Phi is taken over the
//     plate and the ring of nodes round it), by a banded Cholesky factor
//     built once per grid; l is brought to it by the restriction that is the
//     area-weighted adjoint of bilinear interpolation, and Phi back by that
//     interpolation;
//   - the gradient of V at u is then -(1 / h^4) (Dxx^T(Phi Dyy u) + Dyy^T(Phi Dxx u) - 2 Dxy^T(avg(Phi) C)),
//     per unit area.
//
// build() allocates; stress() allocates nothing.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace membrane {

class AiryStress {
public:
    // The fine grid: n x n, plate points in rows [rowBegin[j], rowEnd[j]),
    // spacing h. `coarsening` >= 1.
    void build(std::size_t n, const std::vector<std::size_t>& rowBegin, const std::vector<std::size_t>& rowEnd, double h,
               int coarsening) {
        if (coarsening < 1) throw std::invalid_argument("coarsening must be at least 1");
        n_ = n;
        h_ = h;
        m_ = static_cast<std::size_t>(coarsening);
        H_ = h * static_cast<double>(m_);
        rowBegin_ = rowBegin;
        rowEnd_ = rowEnd;
        auto onPlate = [&](long i, long j) {
            return j >= 0 && j < static_cast<long>(n) && i >= static_cast<long>(rowBegin[j]) && i < static_cast<long>(rowEnd[j]);
        };
        // Coarse nodes: every m-th fine point, lined up on the centre.
        const long centre = static_cast<long>(n - 1) / 2;
        origin_ = static_cast<std::size_t>(centre % static_cast<long>(m_));
        nc_ = (n - origin_ + m_ - 1) / m_;
        unknown_.assign(nc_ * nc_, -1);
        std::size_t count = 0;
        for (std::size_t J = 0; J < nc_; ++J)
            for (std::size_t I = 0; I < nc_; ++I)
                if (onPlate(static_cast<long>(fine(I)), static_cast<long>(fine(J)))) unknown_[I + nc_ * J] = static_cast<long>(count++);
        count_ = count;
        // The band: unknowns are numbered row by row, and lap lap couples
        // nodes up to two rows apart.
        std::size_t band = 0;
        for (std::size_t J = 0; J < nc_; ++J)
            for (std::size_t I = 0; I < nc_; ++I) {
                const long a = unknown_[I + nc_ * J];
                if (a < 0) continue;
                for (long dJ = 0; dJ <= 2; ++dJ)
                    for (long dI = -2; dI <= 2; ++dI) {
                        const long b = unknownAt(static_cast<long>(I) + dI, static_cast<long>(J) + dJ);
                        if (b > a) band = std::max(band, static_cast<std::size_t>(b - a));
                    }
            }
        band_ = band;
        // B = L^T L, L the 5-point Laplacian / H^2 at every node on the plate
        // or next to it (Phi = 0 off the plate). Stored as the lower band:
        // B(a, a - k) at factor_[a * (band + 1) + k].
        factor_.assign(count_ * (band_ + 1), 0.0);
        const double inv = 1.0 / (H_ * H_);
        for (long J = -1; J <= static_cast<long>(nc_); ++J)
            for (long I = -1; I <= static_cast<long>(nc_); ++I) {
                // Row of L at node (I, J): its unknowns and weights.
                long idx[5];
                double w[5];
                int k = 0;
                const long offs[5][2] = {{0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1}};
                for (int s = 0; s < 5; ++s) {
                    const long b = unknownAt(I + offs[s][0], J + offs[s][1]);
                    if (b < 0) continue;
                    idx[k] = b;
                    w[k] = (s == 0 ? -4.0 : 1.0) * inv;
                    ++k;
                }
                for (int p = 0; p < k; ++p)
                    for (int q = 0; q < k; ++q)
                        if (idx[q] <= idx[p]) factor_[static_cast<std::size_t>(idx[p]) * (band_ + 1) + static_cast<std::size_t>(idx[p] - idx[q])] += w[p] * w[q];
            }
        // Banded Cholesky, in place: B = G G^T.
        for (std::size_t a = 0; a < count_; ++a) {
            const std::size_t lo = a > band_ ? a - band_ : 0;
            for (std::size_t b = lo; b <= a; ++b) {
                double sum = at(a, b);
                const std::size_t from = std::max(lo, b > band_ ? b - band_ : 0);
                for (std::size_t c = from; c < b; ++c) sum -= at(a, c) * at(b, c);
                if (b == a) {
                    if (!(sum > 0)) throw std::runtime_error("stress solve: matrix not positive definite");
                    at(a, a) = std::sqrt(sum);
                } else {
                    at(a, b) = sum / at(b, b);
                }
            }
        }
        lFine_.assign(n * n, 0.0);
        phiFine_.assign(n * n, 0.0);
        cells_.assign(n * n, 0.0);
        rhs_.assign(count_, 0.0);
        phi_.assign(count_, 0.0);
    }

    std::size_t unknowns() const { return count_; }
    std::size_t band() const { return band_; }

    // V(u) for the masked second differences of u (see the top), and, if
    // `gradient` is not null, dV/du per unit area at every plate point into
    // it (zero elsewhere). s = E / rho_material. Allocates nothing.
    template <typename T>
    double stress(const T* u, const T* wx, const T* wy, const T* wc, double s, T* gradient) {
        const std::size_t n = n_;
        const double h4 = h_ * h_ * h_ * h_;
        // The twist at each cell, by its lower-left corner.
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                cells_[c] = static_cast<double>(wc[c]) * (static_cast<double>(u[c + n + 1]) - static_cast<double>(u[c + 1]) -
                                                          static_cast<double>(u[c + n]) + static_cast<double>(u[c]));
            }
        // l(u, u) at the plate's points.
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                const double a = dxx(u, wx, c), b = dyy(u, wy, c);
                const double t = cells_[c] * cells_[c] + cells_[c - 1] * cells_[c - 1] + cells_[c - n] * cells_[c - n] +
                                 cells_[c - n - 1] * cells_[c - n - 1];
                lFine_[c] = (2.0 * a * b - 0.5 * t) / h4;
            }
        // Restrict to the coarse grid: rhs = -(s / 2) R l.
        const long m = static_cast<long>(m_);
        const double norm = 1.0 / static_cast<double>(m * m * m * m);
        for (std::size_t J = 0; J < nc_; ++J)
            for (std::size_t I = 0; I < nc_; ++I) {
                const long a = unknown_[I + nc_ * J];
                if (a < 0) continue;
                const long fi = static_cast<long>(fine(I)), fj = static_cast<long>(fine(J));
                double sum = 0.0;
                for (long dj = -(m - 1); dj <= m - 1; ++dj) {
                    const long j = fj + dj;
                    if (j < 1 || j + 1 >= static_cast<long>(n)) continue;
                    for (long di = -(m - 1); di <= m - 1; ++di) {
                        const long i = fi + di;
                        if (i < static_cast<long>(rowBegin_[j]) || i >= static_cast<long>(rowEnd_[j])) continue;
                        sum += static_cast<double>((m - std::labs(di)) * (m - std::labs(dj))) * lFine_[i + n * j];
                    }
                }
                rhs_[a] = -0.5 * s * sum * norm;
            }
        // Solve B phi = rhs: G y = rhs, then G^T phi = y.
        for (std::size_t a = 0; a < count_; ++a) {
            double sum = rhs_[a];
            const std::size_t lo = a > band_ ? a - band_ : 0;
            const double* row = &factor_[a * (band_ + 1)];
            for (std::size_t c = lo; c < a; ++c) sum -= row[a - c] * phi_[c];
            phi_[a] = sum / row[0];
        }
        for (std::size_t a = count_; a-- > 0;) {
            double sum = phi_[a];
            const std::size_t hi = std::min(count_, a + band_ + 1);
            for (std::size_t c = a + 1; c < hi; ++c) sum -= factor_[c * (band_ + 1) + (c - a)] * phi_[c];
            phi_[a] = sum / factor_[a * (band_ + 1)];
        }
        // V = -(1/4) <Phi, l>, area-weighted on the coarse grid.
        double v = 0.0;
        for (std::size_t a = 0; a < count_; ++a) v += phi_[a] * rhs_[a];
        v = -0.25 * (H_ * H_) * v / (-0.5 * s);
        if (!gradient) return v;
        // Phi back on the fine grid, bilinearly.
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) phiFine_[i + n * j] = interpolate(i, j);
        // The gradient: -(1 / h^4) (Dxx^T(Phi Dyy u) + Dyy^T(Phi Dxx u) - 2 Dxy^T(avg(Phi) C)).
        // Products first, at points (lFine_ reused: Phi Dyy u; rhs of x in phiX) and cells.
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                const double p = phiFine_[c];
                lFine_[c] = p * dyy(u, wy, c); // goes through Dxx^T
                const double cell = cells_[c];
                if (cell != 0.0) {
                    const double avg = 0.25 * (p + phiFine_[c + 1] + phiFine_[c + n] + phiFine_[c + n + 1]);
                    cells_[c] = avg * cell;
                }
            }
        for (std::size_t j = 1; j + 1 < n; ++j)
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const std::size_t c = i + n * j;
                // Dxx^T(f)_c = wx f at c-1, c, c+1 with weights 1, -2, 1.
                const double xx = static_cast<double>(wx[c - 1]) * lFine_[c - 1] - 2.0 * static_cast<double>(wx[c]) * lFine_[c] +
                                  static_cast<double>(wx[c + 1]) * lFine_[c + 1];
                // Dyy^T(Phi Dxx u): the product taken on the fly.
                auto py = [&](std::size_t k) { return static_cast<double>(wy[k]) * phiFine_[k] * dxx(u, wx, k); };
                const double yy = py(c - n) - 2.0 * py(c) + py(c + n);
                const double xy = cells_[c] - cells_[c - 1] - cells_[c - n] + cells_[c - n - 1];
                gradient[c] = static_cast<T>(-(xx + yy - 2.0 * xy) / h4);
            }
        return v;
    }

private:
    std::size_t fine(std::size_t I) const { return origin_ + m_ * I; }
    long unknownAt(long I, long J) const {
        if (I < 0 || J < 0 || I >= static_cast<long>(nc_) || J >= static_cast<long>(nc_)) return -1;
        return unknown_[static_cast<std::size_t>(I) + nc_ * static_cast<std::size_t>(J)];
    }
    double& at(std::size_t a, std::size_t b) { return factor_[a * (band_ + 1) + (a - b)]; }
    template <typename T>
    static double dxx(const T* u, const T* wx, std::size_t c) {
        return static_cast<double>(wx[c]) * (static_cast<double>(u[c - 1]) - 2.0 * static_cast<double>(u[c]) + static_cast<double>(u[c + 1]));
    }
    template <typename T>
    double dyy(const T* u, const T* wy, std::size_t c) const {
        return static_cast<double>(wy[c]) *
               (static_cast<double>(u[c - n_]) - 2.0 * static_cast<double>(u[c]) + static_cast<double>(u[c + n_]));
    }
    // Phi at fine point (i, j), bilinearly from the coarse nodes round it.
    double interpolate(std::size_t i, std::size_t j) const {
        const long m = static_cast<long>(m_);
        const long ri = static_cast<long>(i) - static_cast<long>(origin_), rj = static_cast<long>(j) - static_cast<long>(origin_);
        const long I0 = ri >= 0 ? ri / m : (ri - m + 1) / m, J0 = rj >= 0 ? rj / m : (rj - m + 1) / m;
        const double fx = static_cast<double>(ri - I0 * m) / static_cast<double>(m), fy = static_cast<double>(rj - J0 * m) / static_cast<double>(m);
        auto val = [&](long I, long J) {
            const long a = unknownAt(I, J);
            return a < 0 ? 0.0 : phi_[static_cast<std::size_t>(a)];
        };
        return (1.0 - fy) * ((1.0 - fx) * val(I0, J0) + fx * val(I0 + 1, J0)) + fy * ((1.0 - fx) * val(I0, J0 + 1) + fx * val(I0 + 1, J0 + 1));
    }

    std::size_t n_ = 0, m_ = 1, nc_ = 0, origin_ = 0, count_ = 0, band_ = 0;
    double h_ = 0, H_ = 0;
    std::vector<std::size_t> rowBegin_, rowEnd_;
    std::vector<long> unknown_;  // coarse node -> unknown, -1 off the plate
    std::vector<double> factor_; // the lower band of B's Cholesky factor
    std::vector<double> lFine_, phiFine_, cells_, rhs_, phi_;
};

} // namespace membrane
