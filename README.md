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
./build/membrane-render --help
```

The renderer prints the grid size, the ideal fundamental, and how fast it ran
(times real time, and nanoseconds per grid point per sample). That last number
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

The tests check that the lossless scheme conserves its discrete energy to
rounding error, that loss only ever removes energy, that float stays stable
at the stability limit, and that the fundamental lands within 2% of theory.

## Phase 1 to-do

- [x] Drop the mask grid: update only each row's run of interior points (4 grid streams per step down to 3, and the ~21% of points outside the circle are skipped). Bit-identical output, 0.28 → 0.20–0.21 ns per point per sample on 103² and 406² grids.
  - Tried first and rejected: caching the previous step's Laplacian. It cuts loads per point from 11 to 7, but the saved `u1` neighbour loads were L1 hits anyway, and the cache adds a grid read and a grid write (4 streams to 6). It came out ~18% *slower* on a 402² grid. Count streams, not loads.
- [x] Measure ns per point per sample on the M5 Ultra, with and without `-DMEMBRANE_FAST_MATH=ON`. About 0.19–0.21 ns without it, flat from 53² to 675² grids. Fast math is 6% faster on the default 103² head and 2–3% on 406² and 675² (medians of 7 runs, `--hf 0.002`). Its output differs from the normal build by −84 to −90 dB of peak, and the tests still pass when built with it. Keep it **off** by default: the gain is small, and Phase 2 will want reproducible output and working NaN/inf checks, which `-ffast-math` lets the compiler remove.
- [ ] Try a nonlinear (Hertzian) mallet instead of the velocity bump
- [ ] Tune `t60` and `hfDamping` against a real tom recording
- [ ] Add a stiffness term for thicker heads

Then Phase 2: wrap the same DSP core in a CLAP plugin (see `plugin/`).
