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
//     bending energy): a = Dxx u and b = Dyy u at points with both
//     neighbours on the plate, the twist C at cells with all four corners on
//     it (by the cell's lower-left corner);
//   - l(u, u) at a point is (2 a b - 1/2 sum of C^2 over the four cells
//     round it) / h^4, the trilinear form
//       T(phi, u, v) = sum_points phi (Dxx u Dyy v + Dyy u Dxx v) - 2 sum_cells avg(phi) C(u) C(v)
//     at phi, u, u;
//   - Phi is solved on the plate's grid or one twice as coarse (the stress
//     field is smooth; four times coarser was audibly worse), clamped (Phi = 0
//     off the plate, so lap Phi is taken over the plate and the ring of nodes
//     round it), by a banded Cholesky factor built once per grid. l is brought
//     to it by the restriction that is the area-weighted adjoint of bilinear
//     interpolation, and Phi back by that interpolation;
//   - the gradient of V at u, per unit area, is then
//       -(1 / h^4) (Dxx^T(Phi b) + Dyy^T(Phi a) - 2 Dxy^T(avg(Phi) C)).
//
// The grid passes run in T, as the plate does. The factor is built in double
// (lap lap is badly conditioned) and kept in float for the solve: G G^T is
// then a matrix within float rounding of B, solved exactly enough, and V and
// its gradient come from the same solve, so they stay consistent. stress() allocates nothing, and build() nothing
// either for a grid within what reserve() was given.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace membrane {

template <typename T>
class AiryStress {
public:
    // Allocate for fine grids up to maxSide points on a side at this
    // coarsening, so that build() for them allocates nothing (safe on a
    // real-time thread).
    void reserve(std::size_t maxSide, int coarsening) {
        const std::size_t m = coarsening == 1 ? 1 : 2;
        const std::size_t nc = (maxSide + m - 1) / m + 5;
        // Unknowns at most nc^2; the band at most 2 nc + 4: two rows apart
        // is the rest of one row, all of the next, and a little of the third.
        const std::size_t count = nc * nc, band = 2 * nc + 4, total = maxSide * maxSide;
        for (auto* v : {&rowBegin_, &rowEnd_}) v->reserve(maxSide);
        for (auto* v : {&cBegin_, &cEnd_, &cFirst_}) v->reserve(nc);
        const std::size_t padded = (band + 7) / 8 * 8, blocks = count / kRows + 1;
        full_.reserve(count * (band + 1));
        lower_.reserve(count * band);
        invDiag_.reserve(count);
        rhs_.reserve(count);
        g_.reserve((blocks * kRows) * (padded + kPad));
        blockInv_.reserve(blocks * kRows * kRows);
        y_.reserve(kPad + padded + blocks * kRows);
        rhsF_.reserve(blocks * kRows);
        phiGrid_.reserve(nc * nc);
        for (auto* g : {&a_, &b_, &c_, &l_, &phiFine_, &p_, &q_, &e_}) g->reserve(total);
    }

    // The fine grid: n x n, plate points in rows [rowBegin[j], rowEnd[j]),
    // spacing h; the masks of the plate's second differences. `coarsening`
    // is 1 or 2.
    void build(std::size_t n, const std::vector<std::size_t>& rowBegin, const std::vector<std::size_t>& rowEnd, double h,
               int coarsening) {
        if (coarsening != 1 && coarsening != 2) throw std::invalid_argument("stress grid: coarsening must be 1 or 2");
        n_ = n;
        h_ = h;
        m_ = static_cast<std::size_t>(coarsening);
        H_ = h * static_cast<double>(m_);
        rowBegin_ = rowBegin;
        rowEnd_ = rowEnd;
        // Coarse nodes: every m-th fine point, lined up on the centre, with a
        // margin of two nodes all round (zero: off the plate) so stencils
        // need no tests. Node (I, J) is fine point (origin + m (I - 2), ...).
        const long centre = static_cast<long>(n - 1) / 2;
        origin_ = static_cast<std::size_t>(centre % static_cast<long>(m_));
        const std::size_t inner = (n - origin_ + m_ - 1) / m_;
        nc_ = inner + 4;
        cBegin_.assign(nc_, 0);
        cEnd_.assign(nc_, 0);
        cFirst_.assign(nc_, 0);
        count_ = 0;
        for (std::size_t J = 2; J + 2 < nc_; ++J) {
            const std::size_t j = fine(J);
            if (j >= n || rowBegin[j] >= rowEnd[j]) continue;
            // Coarse columns whose fine point is on the plate (a contiguous run).
            std::size_t b = nc_, e = 0;
            for (std::size_t I = 2; I + 2 < nc_; ++I) {
                const std::size_t i = fine(I);
                if (i >= rowBegin[j] && i < rowEnd[j]) { b = std::min(b, I); e = I + 1; }
            }
            if (b >= e) continue;
            cBegin_[J] = b;
            cEnd_[J] = e;
            cFirst_[J] = count_;
            count_ += e - b;
        }
        auto unknownAt = [&](std::size_t I, std::size_t J) -> long {
            if (I >= cBegin_[J] && I < cEnd_[J]) return static_cast<long>(cFirst_[J] + I - cBegin_[J]);
            return -1;
        };
        // The band: lap lap couples nodes up to two rows apart.
        std::size_t band = 1;
        for (std::size_t J = 2; J + 2 < nc_; ++J)
            for (std::size_t I = cBegin_[J]; I < cEnd_[J]; ++I) {
                const long a = unknownAt(I, J);
                for (std::size_t dJ = 1; dJ <= 2; ++dJ)
                    for (long dI = -2; dI <= 2; ++dI) {
                        const long b = unknownAt(static_cast<std::size_t>(static_cast<long>(I) + dI), J + dJ);
                        if (b > a) band = std::max(band, static_cast<std::size_t>(b - a));
                    }
            }
        band_ = band;
        // B = L^T L, L the 5-point Laplacian / H^2 at every node on the plate
        // or next to it (Phi = 0 off the plate), accumulated as a dense band:
        // B(a, c) for a - band <= c <= a at full_[a * (band + 1) + (c - a + band)].
        std::vector<double>& full = full_;
        full.assign(count_ * (band_ + 1), 0.0);
        const double inv = 1.0 / (H_ * H_);
        for (std::size_t J = 1; J + 1 < nc_; ++J)
            for (std::size_t I = 1; I + 1 < nc_; ++I) {
                long idx[5];
                double w[5];
                int k = 0;
                const long offs[5][2] = {{0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1}};
                for (int s = 0; s < 5; ++s) {
                    const long b = unknownAt(static_cast<std::size_t>(static_cast<long>(I) + offs[s][0]),
                                             static_cast<std::size_t>(static_cast<long>(J) + offs[s][1]));
                    if (b < 0) continue;
                    idx[k] = b;
                    w[k] = (s == 0 ? -4.0 : 1.0) * inv;
                    ++k;
                }
                for (int p = 0; p < k; ++p)
                    for (int q = 0; q < k; ++q)
                        if (idx[q] <= idx[p])
                            full[static_cast<std::size_t>(idx[p]) * (band_ + 1) + static_cast<std::size_t>(idx[q] - idx[p] + static_cast<long>(band_))] +=
                                w[p] * w[q];
            }
        // Banded Cholesky, B = G G^T. Row a of G below the diagonal is kept
        // contiguous, padded in front with zeros to the full band, so both
        // substitutions are fixed-length vector loops: G(a, a - band + k) at
        // lower_[a * band + k]; the diagonal's inverse in invDiag_.
        lower_.assign(count_ * band_, 0.0);
        invDiag_.assign(count_, 0.0);
        auto G = [&](std::size_t a, std::size_t c) -> double& { return full[a * (band_ + 1) + (c + band_ - a)]; };
        for (std::size_t a = 0; a < count_; ++a) {
            const std::size_t lo = a > band_ ? a - band_ : 0;
            for (std::size_t c = lo; c <= a; ++c) {
                double sum = G(a, c);
                const std::size_t from = std::max(lo, c > band_ ? c - band_ : 0);
                for (std::size_t d = from; d < c; ++d) sum -= G(a, d) * G(c, d);
                if (c == a) {
                    if (!(sum > 0)) throw std::runtime_error("stress solve: matrix not positive definite");
                    G(a, a) = std::sqrt(sum);
                } else {
                    G(a, c) = sum / G(c, c);
                }
            }
            invDiag_[a] = 1.0 / G(a, a);
            for (std::size_t c = lo; c < a; ++c) lower_[a * band_ + (c + band_ - a)] = G(a, c);
        }
        const std::size_t total = n * n;
        for (auto* g : {&a_, &b_, &c_, &l_, &phiFine_, &p_, &q_, &e_}) g->assign(total, T(0));
        // The factor for the solve, in float: row a holds G(a, a - bp + k) at
        // g_[a * stride + kPad + k], bp the band rounded up to 8, with kPad
        // zeros in front of each row (the back pass reads up to kRows - 1 of
        // them). Rows past the last are zero.
        bp_ = (band_ + 7) / 8 * 8;
        stride_ = bp_ + kPad;
        const std::size_t blocks = (count_ + kRows - 1) / kRows;
        g_.assign(blocks * kRows * stride_, 0.0f);
        for (std::size_t a = 0; a < count_; ++a)
            for (std::size_t k = 0; k < band_; ++k) g_[a * stride_ + kPad + (bp_ - band_) + k] = static_cast<float>(lower_[a * band_ + k]);
        // Each diagonal kRows x kRows block of G inverted (lower triangular;
        // rows past the last are the identity, so their y and phi stay 0).
        blockInv_.assign(blocks * kRows * kRows, 0.0f);
        for (std::size_t bk = 0; bk < blocks; ++bk) {
            double L[kRows][kRows] = {}, X[kRows][kRows] = {};
            for (std::size_t i = 0; i < kRows; ++i) {
                const std::size_t a = bk * kRows + i;
                for (std::size_t q = 0; q < i; ++q)
                    if (a < count_ && i - q <= band_) L[i][q] = lower_[a * band_ + (band_ - (i - q))];
                L[i][i] = a < count_ ? 1.0 / invDiag_[a] : 1.0;
            }
            for (std::size_t col = 0; col < kRows; ++col)
                for (std::size_t i = col; i < kRows; ++i) {
                    double sum = i == col ? 1.0 : 0.0;
                    for (std::size_t q = col; q < i; ++q) sum -= L[i][q] * X[q][col];
                    X[i][col] = sum / L[i][i];
                }
            for (std::size_t i = 0; i < kRows; ++i)
                for (std::size_t q = 0; q <= i; ++q) blockInv_[(bk * kRows + i) * kRows + q] = static_cast<float>(X[i][q]);
        }
        y_.assign(kPad + bp_ + blocks * kRows, 0.0f);
        rhsF_.assign(blocks * kRows, 0.0f);
        rhs_.assign(count_, 0.0);
        phiGrid_.assign(nc_ * nc_, T(0));
    }

    std::size_t unknowns() const { return count_; }
    std::size_t band() const { return band_; }

    // V(u) (see the top), and, if `gradient` is not null, dV/du per unit area
    // at every plate point into it. s = E / rho_material. Allocates nothing.
    double stress(const T* u, const T* wx, const T* wy, const T* wc, double s, T* gradient) {
        const std::size_t n = n_;
        const T invH4 = static_cast<T>(1.0 / (h_ * h_ * h_ * h_));
        T* __restrict A = a_.data();
        T* __restrict B = b_.data();
        T* __restrict C = c_.data();
        T* __restrict L = l_.data();
        // a, b at points, C at cells.
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            for (std::size_t c = row + rowBegin_[j], end = row + rowEnd_[j]; c < end; ++c) {
                A[c] = wx[c] * (u[c - 1] - T(2) * u[c] + u[c + 1]);
                B[c] = wy[c] * (u[c - n] - T(2) * u[c] + u[c + n]);
                C[c] = wc[c] * (u[c + n + 1] - u[c + 1] - u[c + n] + u[c]);
            }
        }
        // l(u, u) at the points.
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            for (std::size_t c = row + rowBegin_[j], end = row + rowEnd_[j]; c < end; ++c) {
                const T t = C[c] * C[c] + C[c - 1] * C[c - 1] + C[c - n] * C[c - n] + C[c - n - 1] * C[c - n - 1];
                L[c] = (T(2) * A[c] * B[c] - T(0.5) * t) * invH4;
            }
        }
        // Restrict: rhs = -(s / 2) R l.
        const double scale = -0.5 * s;
        if (m_ == 1) {
            for (std::size_t J = 2; J + 2 < nc_; ++J) {
                const std::size_t row = fine(J) * n;
                for (std::size_t I = cBegin_[J]; I < cEnd_[J]; ++I)
                    rhs_[cFirst_[J] + I - cBegin_[J]] = scale * static_cast<double>(L[row + fine(I)]);
            }
        } else { // tent weights (1 2 1) x (1 2 1) / 16
            for (std::size_t J = 2; J + 2 < nc_; ++J) {
                const std::size_t j = fine(J);
                for (std::size_t I = cBegin_[J]; I < cEnd_[J]; ++I) {
                    const std::size_t c = j * n + fine(I);
                    auto h3 = [&](std::size_t k) { return L[k - 1] + T(2) * L[k] + L[k + 1]; };
                    const T sum = h3(c - n) + T(2) * h3(c) + h3(c + n);
                    rhs_[cFirst_[J] + I - cBegin_[J]] = scale * static_cast<double>(sum) * (1.0 / 16.0);
                }
            }
        }
        for (std::size_t a = 0; a < count_; ++a) rhsF_[a] = static_cast<float>(rhs_[a]);
        solve();
        const float* __restrict x = y_.data() + kPad + bp_; // phi
        // V = -(1/4) <Phi, R l>, area-weighted on the coarse grid.
        double v = 0.0;
        for (std::size_t a = 0; a < count_; ++a) v += static_cast<double>(x[a]) * rhs_[a];
        v *= -0.25 * (H_ * H_) / scale;
        if (!gradient) return v;
        // Phi on the coarse grid (zero off the plate), then on the fine one.
        T* __restrict P = phiGrid_.data();
        for (std::size_t J = 2; J + 2 < nc_; ++J)
            for (std::size_t I = cBegin_[J]; I < cEnd_[J]; ++I) P[I + nc_ * J] = static_cast<T>(x[cFirst_[J] + I - cBegin_[J]]);
        T* __restrict F = phiFine_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            if (m_ == 1) {
                const std::size_t J = coarse(j);
                for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) F[row + i] = P[coarse(i) + nc_ * J];
                continue;
            }
            // Twice as coarse: fine (i, j) is between coarse nodes when i or j is off them.
            const bool onRow = ((j - origin_) & 1) == 0;
            const std::size_t J0 = coarse(j - (onRow ? 0 : 1));
            const T* __restrict r0 = P + nc_ * J0;
            const T* __restrict r1 = P + nc_ * (J0 + 1);
            for (std::size_t i = rowBegin_[j]; i < rowEnd_[j]; ++i) {
                const bool onCol = ((i - origin_) & 1) == 0;
                const std::size_t I0 = coarse(i - (onCol ? 0 : 1));
                const T top = onCol ? r0[I0] : T(0.5) * (r0[I0] + r0[I0 + 1]);
                if (onRow) {
                    F[row + i] = top;
                } else {
                    const T bottom = onCol ? r1[I0] : T(0.5) * (r1[I0] + r1[I0 + 1]);
                    F[row + i] = T(0.5) * (top + bottom);
                }
            }
        }
        // Products: P' = Phi b (through Dxx^T; a and b carry their masks, so
        // P' and Q' are zero where Dxx^T and Dyy^T must not reach), Q' = Phi a,
        // E = avg(Phi) C at cells.
        T* __restrict Pp = p_.data();
        T* __restrict Qp = q_.data();
        T* __restrict E = e_.data();
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            for (std::size_t c = row + rowBegin_[j], end = row + rowEnd_[j]; c < end; ++c) {
                Pp[c] = wx[c] * F[c] * B[c];
                Qp[c] = wy[c] * F[c] * A[c];
                E[c] = T(0.25) * (F[c] + F[c + 1] + F[c + n] + F[c + n + 1]) * C[c];
            }
        }
        // gradient = -(Dxx^T P' + Dyy^T Q' - 2 Dxy^T E) / h^4.
        const T g = -invH4;
        for (std::size_t j = 1; j + 1 < n; ++j) {
            const std::size_t row = j * n;
            for (std::size_t c = row + rowBegin_[j], end = row + rowEnd_[j]; c < end; ++c) {
                const T xx = Pp[c - 1] - T(2) * Pp[c] + Pp[c + 1];
                const T yy = Qp[c - n] - T(2) * Qp[c] + Qp[c + n];
                const T xy = E[c] - E[c - 1] - E[c - n] + E[c - n - 1];
                gradient[c] = g * (xx + yy - T(2) * xy);
            }
        }
        return v;
    }

private:
    // B phi = rhs, B = G G^T, in float, kRows rows at a time, into y_.
    // Forward, G y = rhs: the block's rows' dot products over the band (the
    // block's own entries of y zeroed first, so they add nothing) run side by
    // side, then the inverted diagonal block. Back, G^T phi = y, by G's rows:
    // a block's phi from its inverted block, then its rows taken off the y
    // before it in one pass, the entries the next block needs first.
    void solve() {
        const std::size_t bp = bp_, S = stride_, blocks = (count_ + kRows - 1) / kRows;
        float* __restrict y = y_.data() + kPad + bp; // y[-bp - kPad .. -1] stay zero
        const float* __restrict G = g_.data();
        for (std::size_t b = 0; b < blocks; ++b) {
            const std::size_t a0 = b * kRows;
            for (std::size_t i = 0; i < kRows; ++i) y[a0 + i] = 0.0f;
            float acc[kRows][8] = {};
            const float* r[kRows];
            const float* xs[kRows];
            for (std::size_t i = 0; i < kRows; ++i) {
                r[i] = G + (a0 + i) * S + kPad;
                xs[i] = y + a0 + i - bp;
            }
            for (std::size_t k = 0; k < bp; k += 8)
                for (std::size_t i = 0; i < kRows; ++i)
                    for (std::size_t j = 0; j < 8; ++j) acc[i][j] += r[i][k + j] * xs[i][k + j];
            float v[kRows];
            for (std::size_t i = 0; i < kRows; ++i) {
                float dot = 0.0f;
                for (std::size_t j = 0; j < 8; ++j) dot += acc[i][j];
                v[i] = rhsF_[a0 + i] - dot;
            }
            const float* inv = blockInv_.data() + b * kRows * kRows;
            for (std::size_t i = 0; i < kRows; ++i) {
                float sum = 0.0f;
                for (std::size_t q = 0; q <= i; ++q) sum += inv[i * kRows + q] * v[q];
                y[a0 + i] = sum;
            }
        }
        for (std::size_t b = blocks; b-- > 0;) {
            const std::size_t a0 = b * kRows;
            const float* inv = blockInv_.data() + b * kRows * kRows;
            float p[kRows];
            for (std::size_t i = 0; i < kRows; ++i) {
                float sum = 0.0f;
                for (std::size_t q = i; q < kRows; ++q) sum += inv[q * kRows + i] * y[a0 + q]; // the transpose
                p[i] = sum;
            }
            for (std::size_t i = 0; i < kRows; ++i) y[a0 + i] = p[i];
            // y[a0 - bp + m] -= sum_i G(a0 + i, a0 - bp + m) p[i]: row i's entry is at m - i.
            static_assert(kRows == 4, "the back pass is written for blocks of 4");
            const float* row = G + a0 * S + kPad;
            const float* __restrict r0 = row;
            const float* __restrict r1 = row + S - 1;
            const float* __restrict r2 = row + 2 * S - 2;
            const float* __restrict r3 = row + 3 * S - 3;
            float* __restrict ys = y + a0 - bp;
            const float p0 = p[0], p1 = p[1], p2 = p[2], p3 = p[3];
            for (std::size_t m = bp - kRows; m < bp; ++m) ys[m] -= (r0[m] * p0 + r1[m] * p1) + (r2[m] * p2 + r3[m] * p3);
            for (std::size_t m = 0; m < bp - kRows; ++m) ys[m] -= (r0[m] * p0 + r1[m] * p1) + (r2[m] * p2 + r3[m] * p3);
        }
        for (std::size_t k = 0; k < kPad + bp; ++k) y_[k] = 0.0f; // the back pass wrote into the padding
    }

    std::size_t fine(std::size_t I) const { return origin_ + m_ * (I - 2); }
    std::size_t coarse(std::size_t i) const { return (i - origin_) / m_ + 2; }

    std::size_t n_ = 0, m_ = 1, nc_ = 0, origin_ = 0, count_ = 0, band_ = 0;
    double h_ = 0, H_ = 0;
    std::vector<std::size_t> rowBegin_, rowEnd_;
    std::vector<std::size_t> cBegin_, cEnd_, cFirst_; // coarse rows: plate nodes [begin, end), first unknown
    std::vector<double> full_;                         // B, then G, while building
    static constexpr std::size_t kRows = 4, kPad = 8;  // the solve's blocks, and the zeros before each row
    std::size_t bp_ = 0, stride_ = 0;                  // the band rounded up to 8; a row of g_
    std::vector<double> lower_, invDiag_;              // G below the diagonal (padded rows), 1 / diagonal, while building
    std::vector<double> rhs_;
    std::vector<float> g_, blockInv_, y_, rhsF_;       // the solve (see build())
    std::vector<T> a_, b_, c_, l_, phiFine_, p_, q_, e_; // fine-grid fields
    std::vector<T> phiGrid_;                           // Phi on the coarse grid, zero off the plate
};

} // namespace membrane
