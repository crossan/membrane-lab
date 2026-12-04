# membrane-lab

A slow-burner project to build a physical-modelling membrane instrument (drums,
plates, 2D vibrating surfaces) as a CLAP plugin for Bitwig on Apple Silicon.

The project plan lives in the Claude Doc "Membrane Physical Modelling Plugin:
Project Plan". This repository covers **Phase 0** (Python sketch) and **Phase 1**
(offline C++ render) of that plan.

## Layout

| Path | What it is |
| --- | --- |
| `python/membrane_sketch.py` | Phase 0: the FDTD membrane in NumPy, for quick experiments |
| `dsp/include/membrane/` | Phase 1: header-only C++ DSP core (`CircularMembrane.h`), shared by every target |
| `render/` | `membrane-render`, a command-line tool that strikes the membrane and writes a WAV |
| `tests/` | Energy, stability and pitch tests for the DSP core |
| `plugin/` | Placeholder for Phase 2, the real-time CLAP plugin |

## Mac setup (Apple Silicon)

```sh
xcode-select --install          # or install Xcode from the App Store (needed later for Metal)
brew install cmake ninja
python3 -m pip install numpy matplotlib
```

## Build, test and render

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure

./build/membrane-render --out drum.wav                       # 30 cm head, 3 s
./build/membrane-render --out tom.wav --radius 0.12 --speed 140 --t60 0.8 --hf 0.003
./build/membrane-render --out big.wav --radius 0.3 --speed 70 --t60 4 --strike 0.7 0.1
./build/membrane-render --out soft.wav --mallet 0.5                # felt mallet at 0.5 m/s
./build/membrane-render --out hard.wav --mallet 5                  # same mallet at 5 m/s: brighter
./build/membrane-render --help
```

The renderer prints the grid size, the ideal fundamental, and how fast it ran
(times real time, and nanoseconds per point inside the drum per sample). That last number
is the one to watch as the code gets optimised: it tells you how big a drum fits
in one core's budget.

Python sketch:

```sh
python3 python/membrane_sketch.py --out sketch.wav --plot
```

## The model

`CircularMembrane<T>` is an explicit finite-difference scheme for the 2D wave
equation with two loss terms (Bilbao, *Numerical Sound Synthesis*, ch. 11):

- `waveSpeed` (m/s) sets pitch and tension; the grid is the finest the sample rate allows.
- `t60` sets the overall decay; `hfDamping` makes high partials die faster.
- The boundary is a clamped circle drawn as a staircase on a square grid, so
  the fundamental reads about 1% flat at the default size.
- `strike()` adds a raised-cosine velocity bump; the output is the membrane
  velocity at the pickup point.
- `hitMallet()` hits it with a felt mallet instead: a mass on a nonlinear
  (Hertz) spring, `F = K·compression^α`, spread over a small contact patch.
  The felt stiffens as it compresses, so harder hits are shorter and brighter.
  The contact force uses Bilbao's energy-conserving form (one scalar Newton
  solve per sample, no cost per grid point), so a stiff felt cannot make the
  scheme unstable. A force needs the head's mass, so `MembraneParams` has a
  `density` (default 0.26 kg/m², about a 0.19 mm Mylar head).

The tests check that the lossless scheme conserves its discrete energy to
rounding error, that loss only ever removes energy, that float stays stable
at the stability limit, and that the fundamental lands within 2% of theory.
With the mallet, they check that membrane + mallet + felt energy is conserved
(lossless) or only falls (lossy), that on a near-rigid head a linear felt gives
the textbook contact time π√(M/K) to within one sample, that a 5 m/s hit is
brighter than a 0.5 m/s one, and that a very hard hit in float stays bounded.

## Phase 1 to-do

Timings marked † were taken before the renderer counted only points inside the
drum: they divide by the whole square grid, so they read about 1.3× lower
than the current figure for the same speed. Ratios between them still hold.

- [x] Drop the mask grid: update only each row's run of interior points (4 grid streams per step down to 3, and the ~21% of points outside the circle are skipped). Bit-identical output, 0.28 → 0.20–0.21 ns† per point per sample on 103² and 406² grids, about 25% less time.
  - Tried first and rejected: caching the previous step's Laplacian. It cuts loads per point from 11 to 7, but the saved `u1` neighbour loads were L1 hits anyway, and the cache adds a grid read and a grid write (4 streams to 6). It came out ~18% *slower* on a 402² grid. Count streams, not loads.
- [x] Measure ns per point per sample on the M5 Ultra, with and without `-DMEMBRANE_FAST_MATH=ON`. About 0.19–0.21 ns† without it, flat from 53² to 675² grids. Fast math is 6% faster on the default 103² head and 2–3% on 406² and 675² (medians of 7 runs, `--hf 0.002`). Its output differs from the normal build by −84 to −90 dB of peak, and the tests still pass when built with it. Keep it **off** by default: the gain is small, and Phase 2 will want reproducible output and working NaN/inf checks, which `-ffast-math` lets the compiler remove.
- [x] Check the `step()` loop vectorises. It does: 4-wide NEON, 10 loads + 13 FP ops per 4 points, about 0.25–0.27 ns per point inside the drum. At that rate the vector units look close to full, so the next gains have to come from fewer instructions per point, not from less memory traffic.
  - `__restrict` does nothing on macOS: `<sys/cdefs.h>`, pulled in by any standard header, defines it as nothing in C++. So clang adds an overlap check at the start of every row (about 40 instructions).
  - Making restrict actually work (`__restrict__` on function parameters) removed those checks but came out 4–12% *slower*. Knowing the grids can't overlap, clang reuses the previous step's loaded vectors and builds the shifted neighbours with `ext` shuffles. Those shuffles compete for the vector units the loop is already short of, and they chain each step of the loop to the one before. With `-mllvm -enable-load-pre=false` it is 2% faster than now, which is the most this route can give. Getting that from source would mean writing the loop with explicit SIMD types. Not worth it for 2%.
- [x] Separate loop for `hfDamping = 0`: it skips the `L(u[n-1])` term, which is multiplied by zero there. Bit-identical output. Undamped drums are 34–37% faster (0.16–0.17 ns per point inside the drum, 103² to 675²); damped ones are unchanged (0.25–0.27 ns).
- [x] Nonlinear (Hertzian) mallet, `hitMallet()` and `--mallet V`. Defaults: 10 g, K = 1e8 N/m^2.5, α = 2.5, 1.5 cm patch. On the default 30 cm head, 0.5 → 5 m/s moves the spectral centroid of the first 100 ms from about 340 to 740 Hz. Stiffer felt (K ≳ 1e9) is far stiffer than the head under the patch, so the head sets the contact and hit speed barely changes the tone. A 20 g mallet weighs as much as the whole 30 cm head (18 g) and sounds dull. The mallet is dropped once it bounces clear, so it cannot hit twice. No measurable cost per sample.
- [ ] Tune `t60` and `hfDamping` against a real tom recording
- [ ] Add a stiffness term for thicker heads

Then Phase 2: wrap the same DSP core in a CLAP plugin (see `plugin/`).
