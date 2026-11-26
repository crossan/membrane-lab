"""Phase 0 sketch: a struck circular membrane with NumPy.

The same FDTD scheme as dsp/include/membrane/CircularMembrane.h, written for
clarity rather than speed, so you can change things and listen quickly.

    python3 python/membrane_sketch.py --out sketch.wav --seconds 1.5
    python3 python/membrane_sketch.py --plot     # also shows the spectrum (needs matplotlib)
"""

import argparse
import math
import wave

import numpy as np

J01 = 2.404825557695773


def simulate(radius=0.15, speed=100.0, t60=1.5, hf=0.001, rate=48000, seconds=1.5,
             strike=(0.4, 0.0), pickup=(0.3, 0.2), width=0.02):
    k = 1.0 / rate
    sigma0 = 6.0 * math.log(10.0) / t60 if t60 > 0 else 0.0
    sigma1 = hf

    # Smallest stable grid spacing, then a whole number of cells across the diameter.
    h_min = math.sqrt(2.0 * (speed**2 * k**2 + 4.0 * sigma1 * k))
    cells = max(4, int(2 * radius / h_min))
    h = 2 * radius / cells
    n = cells + 3
    lam2 = (speed * k / h) ** 2
    s1 = 2.0 * sigma1 * k / h**2

    coords = (np.arange(n) - (n - 1) / 2) * h
    x, y = np.meshgrid(coords, coords, indexing="xy")
    mask = (x**2 + y**2 < radius**2).astype(np.float64)

    u = np.zeros((n, n))
    u1 = np.zeros((n, n))

    # Raised-cosine initial velocity at the strike point.
    sx, sy = strike[0] * radius, strike[1] * radius
    r = np.hypot(x - sx, y - sy)
    bump = np.where(r < width / 2, 0.5 * (1 + np.cos(math.pi * r / (width / 2))), 0.0)
    u1 -= k * bump * mask

    def lap(a):
        out = np.zeros_like(a)
        out[1:-1, 1:-1] = (a[1:-1, :-2] + a[1:-1, 2:] + a[:-2, 1:-1] + a[2:, 1:-1]
                           - 4 * a[1:-1, 1:-1])
        return out

    pi = int(round((n - 1) / 2 + pickup[0] * radius / h))
    pj = int(round((n - 1) / 2 + pickup[1] * radius / h))

    frames = int(seconds * rate)
    out = np.zeros(frames)
    for t in range(frames):
        lu = lap(u)
        nxt = (2 * u - (1 - sigma0 * k) * u1 + lam2 * lu + s1 * (lu - lap(u1))) / (1 + sigma0 * k)
        nxt *= mask
        u1, u = u, nxt
        out[t] = (u[pj, pi] - u1[pj, pi]) * rate  # velocity at the pickup

    info = dict(grid=n, interior=int(mask.sum()), h_mm=h * 1000,
                courant=speed * k / h, f01=J01 * speed / (2 * math.pi * radius))
    return out, info


def write_wav(path, samples, rate):
    peak = np.max(np.abs(samples)) or 1.0
    data = np.int16(samples / peak * 0.89 * 32767)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(data.tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="sketch.wav")
    ap.add_argument("--radius", type=float, default=0.15)
    ap.add_argument("--speed", type=float, default=100.0)
    ap.add_argument("--t60", type=float, default=1.5)
    ap.add_argument("--hf", type=float, default=0.001)
    ap.add_argument("--seconds", type=float, default=1.5)
    ap.add_argument("--rate", type=int, default=48000)
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()

    audio, info = simulate(a.radius, a.speed, a.t60, a.hf, a.rate, a.seconds)
    print(f"grid {info['grid']}x{info['grid']}, {info['interior']} points, "
          f"h = {info['h_mm']:.2f} mm, Courant {info['courant']:.4f}, ideal f01 {info['f01']:.1f} Hz")
    write_wav(a.out, audio, a.rate)
    print(f"wrote {a.out}")

    if a.plot:
        import matplotlib.pyplot as plt
        spec = np.abs(np.fft.rfft(audio * np.hanning(len(audio))))
        freqs = np.fft.rfftfreq(len(audio), 1 / a.rate)
        plt.semilogy(freqs, spec + 1e-12)
        plt.axvline(info["f01"], linestyle="--", label="ideal f01")
        plt.xlim(0, 4000)
        plt.xlabel("Hz")
        plt.legend()
        plt.show()


if __name__ == "__main__":
    main()
