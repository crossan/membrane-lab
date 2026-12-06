# membrane-lab

A slow-burner project to build a physical-modelling membrane instrument (drums,
plates, 2D vibrating surfaces) as a CLAP plugin for Bitwig on Apple Silicon.

The project plan lives in the Claude Doc "Membrane Physical Modelling Plugin:
Project Plan". This repository covers **Phase 0** (Python sketch), **Phase 1**
(offline C++ render) and the start of **Phase 2** (the real-time CLAP plugin).

## Layout

| Path | What it is |
| --- | --- |
| `python/membrane_sketch.py` | Phase 0: the FDTD membrane in NumPy, for quick experiments |
| `dsp/include/membrane/` | Header-only C++ DSP core, shared by every target: the membrane (`CircularMembrane.h`) and the objects and connections attached to it (`Drum.h`) |
| `render/` | `membrane-render`, a command-line tool that strikes the membrane and writes a WAV |
| `tests/` | Energy, stability and pitch tests for the DSP core |
| `plugin/` | Phase 2: `Membrane.clap`, the real-time plugin (see [plugin/README.md](plugin/README.md)) |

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
cmake --build build --target install-clap     # the plugin, into ~/Library/Audio/Plug-Ins/CLAP

./build/membrane-render --out drum.wav                       # 30 cm head, 3 s
./build/membrane-render --out tom.wav --radius 0.12 --speed 140 --t60 0.8 --hf 0.003
./build/membrane-render --out big.wav --radius 0.3 --speed 70 --t60 4 --strike 0.7 0.1
./build/membrane-render --out soft.wav --mallet 0.5                # felt mallet at 0.5 m/s
./build/membrane-render --out hard.wav --mallet 5                  # same mallet at 5 m/s: brighter
./build/membrane-render --out plate.wav --stiffness 2 --hf 0      # very stiff head: stretched, bell-like partials
./build/membrane-render --out boing.wav --speed 60 --stretch 100 --mallet 10 --mallet-mass 0.03 --strike 0 0
                                                                   # very stretchy head: starts sharp, glides down
./build/membrane-render --out kick.wav --radius 0.2 --speed 60 --shell 0.35 --port 0.05 --mallet 6 --mallet-mass 0.04 --strike 0 0 --t60 0.6
                                                                   # sealed shell with a port
./build/membrane-render --out slap.wav --actuator 0.3 0.2 --act-preload 0.00002 --act-drive 5 --act-sine 80
                                                                   # a lightly pressed voice coil, slapping the head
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
equation with two loss terms and optional bending stiffness (Bilbao,
*Numerical Sound Synthesis*, ch. 11–12):

- `waveSpeed` (m/s) sets pitch and tension; the grid is the finest the sample rate allows.
- `t60` sets the overall decay; `hfDamping` makes high partials die faster.
- The boundary is a clamped circle drawn as a staircase on a square grid, so
  the fundamental reads about 1% flat at the default size.
- `strike()` adds a raised-cosine velocity bump; the output is the membrane
  velocity at the pickup point.
- `bendingStiffness` (κ, m²/s) adds `−κ²∇⁴u` for thick heads: higher partials
  rise more than lower ones, so the overtones stretch and the tone gets less
  harmonic. `bendingStiffnessOf(E, thickness, ν, density)` gives κ for a
  material; a 0.19 mm Mylar head is about 0.11, a 2 × 0.25 mm two-ply about
  0.28, and these raise the two lowest modes by under 2.5%. The edge is clamped
  for bending too (the head cannot pivot about the rim). Stiffness coarsens
  the grid the sample rate allows, so the staircase edge reads a little flatter.
- `stretchModulus` (m²/s²) adds tension modulation: a head that bulges grows
  in area, and its tension with it, so hard hits start sharp and glide down
  as they decay. Averaged over the head this adds `βS` to c², with S the
  integral of |∇u|² and `β = stretchModulus / (4·area)`;
  `kMylarStretchModulus` (about 5.2e6, from `stretchModulusOf(E, ν, ρ)`) is a
  real Mylar head. The rise levels off at `stretchLimit · c²` (default 1, so
  the pitch can rise up to √2 times): `c² = c0² + L·tanh(βS/L)`. It uses a
  scalar auxiliary variable (SAV, Bilbao and Ducceschi), so it is one more
  scalar, solved exactly each step, and two more passes over the grid, and it
  conserves energy. The grid is built for the highest wave speed,
  `c0·√(1 + stretchLimit)`, which is what keeps it accurate as well as stable.
- `Drum::hitMallet()` (`Drum.h`) hits it with a felt mallet instead: a mass
  on a nonlinear (Hertz) spring, `F = K·compression^α`, spread over a small contact patch.
  The felt stiffens as it compresses, so harder hits are shorter and brighter.
  The contact force uses Bilbao's energy-conserving form (one scalar Newton
  solve per sample, no cost per grid point), so a stiff felt cannot make the
  scheme unstable. A force needs the head's mass, so `MembraneParams` has a
  `density` (default 0.26 kg/m², about a 0.19 mm Mylar head).
- `Drum::setCavity()` (`Drum.h`) seals air under the head: a spring on the
  volume the head sweeps, `p = ρc²/V₀ · V`, pressing evenly on the whole
  head. Only motion that changes the volume feels it, mostly the (0,1)
  mode, which rises as in a kettledrum. An optional port is a plug of air
  that the pressure pushes in and out of a hole in the shell (a Helmholtz
  resonator, with a loss set by its Q); `cavity().portVelocity()` is its
  sound. Energy-conserving, like the mallet.
- `Drum::setMarble()` puts a ball on the head: gravity holds it there, the
  head throws it when it moves faster than gravity can follow (a rattle),
  and the slope under it rolls it downhill.
- `Drum::setActuator()` mounts a voice coil over the head: a moving mass on
  a damped spring, preloaded into the head (or held off it with a gap), and
  touching it through a rubber tip (a Hertz contact). `Drum::drive()` sets
  the coil's force each sample. Pressed on firmly, it drives the head; pressed
  lightly and driven hard, it leaves the head and slaps back.
- Objects and connections (`Drum.h`): the mallet is a `PointMass` joined to a
  patch of the membrane by a `HertzContact`. `Drum` is the scene. Each sample
  the membrane writes its next step without external forces
  (`beginStep()`), the contacts' forces are solved together and pushed into
  both sides, and the membrane advances (`endStep()`). Every connection either conserves
  energy or only removes it, so the energy tests cover whole scenes. The
  membrane itself knows nothing of mallets; it offers patches (`makePatch`,
  `average`, `push`).

The tests check that the lossless scheme conserves its discrete energy to
rounding error, that loss only ever removes energy, that float stays stable
at the stability limit, and that the fundamental lands within 2% of theory.
With the mallet, they check that membrane + mallet + felt energy is conserved
(lossless) or only falls (lossy), that on a near-rigid head a linear felt gives
the textbook contact time π√(M/K) to within one sample, that a 5 m/s hit is
brighter than a 0.5 m/s one, and that a very hard hit in float stays bounded.
With stiffness, they check energy (with and without the mallet), float
stability, and the two lowest axisymmetric modes against clamped stiff-membrane
theory (Bessel J and I solutions) at 192 kHz, including the stretch between them.
With tension modulation (stretch), they check energy (struck and with the
mallet, plain and stiff), that loss only removes it, that the scheme's stretch
energy stays equal to the head's real bulge (even on a slack head hit 240
times past the limit), the pitch rise of a large (0,1) mode against the
Duffing oscillator, and float stability under a very hard hit. With the air
cavity, they check energy (sealed and ported, plain and stiff with stretch),
that loss only removes it, the (0,1) rise against exact theory, the port
against Helmholtz behind a near-rigid head, and float stability. With the
marble, they check energy (held still, with and without a cavity), that a
rolling marble's drum only loses energy, that at rest the contact carries
its weight, that a hard hit makes it rattle and a soft one does not, that it
rolls downhill, and a long float run with hits. With the actuator, they check
energy (alone, and with a mallet, a marble and a cavity: three contacts and
the air solved together), that its suspension's loss only removes energy, that
pressed on firmly it stays on and plays the drive frequency, that pressed
lightly and driven hard it leaves about once a cycle, that held off with a gap
it touches only when driven, and float stability under a hard square wave.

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
- Dropped: tuning `t60` and `hfDamping` against a real tom recording. The aim is an instrument to explore, not a copy of a particular drum.
- [x] Bending stiffness for thicker heads, `bendingStiffness` and `--stiffness K`. Clamped for bending at the rim; stability is `h² ≥ a + √(a² + 16κ²k²)` with `a = c²k² + 4σ₁k`, checked tight (blows up just below it). With κ = 1 at 192 kHz, the (0,1) and (0,2) modes are 3.0% and 3.4% below clamped theory, and the error shrinks with a finer grid. The (0,2)/(0,1) stretch is within 0.4% of theory. Cost per point roughly doubles (a second Laplacian pass), but stiffness also coarsens the grid. On a 0.6 m head: κ = 0.11 takes 1.2× as long as κ = 0, and κ = 0.28 takes 0.6× as long. Non-stiff drums are bit-identical and no slower.

## Phase 2 to-do

- [x] `Membrane.clap`: one drum per instance, mallet hit on note-on, 13 parameters, saved state, zero latency, nothing allocated on the audio thread, sleeps when silent. Tested with a minimal CLAP host in `tests/`.
- [x] Run clap-validator on it: 34 passed, 9 skipped, 1 failed (inf at 1234.57 Hz, from a grid finer than the stability limit). Fixed in the core; the rerun gives 35 passed, 0 failed, 9 skipped
- [x] Load it in Bitwig and check the DSP meter: a 30 cm head with Grid Budget 60k takes 4.46 ms of the 10.67 ms block deadline (512 samples at 48 kHz), 42%. At the default Tension that head needs only about 32k points, so this matches the CPU table.
- [x] Sweep Size and Tension while the drum rings. Same cells across: the head is retuned in place (`retune`). New grid: a second, reserved membrane is built and takes over the vibration (`resampleFrom`, bilinear in units of the radius). The ring bends by the ideal ratio (15 → 20 cm gives 0.751, 100 → 150 m/s gives 1.495). Kept on the audio thread: a rebuild costs 15–20 µs (2–7 time steps) and allocates nothing, and doing it at the exact sample keeps it deterministic. Mallet settings no longer restart the head
- Moved to Phase 3: note pitch → tension, for one voice. Per-voice modulation is dropped: one head per instance, like a real drum.

## Phase 3: a drum as objects and connections

The mallet already works the way everything else in this phase will. The
membrane takes its step without the mallet. One contact force is then solved
so that the energy of head, mallet and felt balances exactly, and applied to
both sides. Phase 3 makes that general:

- **Objects** have their own motion: the membrane, lumped masses (mallet,
  marble, actuator cone), strings, an air cavity, and modal bodies (banks of
  resonators).
- **Connections** pass force between two objects: one-sided contacts (Hertz
  springs, which can collide and come apart), linear springs (which can be
  preloaded), friction (a bow), and uniform pressure (a cavity).
- **The rule:** every connection either conserves energy or only removes it.
  No combination of objects can then blow up, and the energy tests extend to
  whole scenes: lossless means conserved, lossy means never rising.

The membrane stays the expensive part; each contact costs little per sample.
The plugin offers fixed slots rather than free patching: an exciter (mallet,
bow or actuator), objects on the head, and a body. Free patching can wait for
a GUI.

- [x] Stereo: two pickups, Pickup Spread apart and centred on Pickup Angle (parameter 14). Spread 0 is exact mono. Pickups mirrored about the strike line hear the same thing (within 6e-5), because the hit is symmetric about it. The default angle is now 90° with a 60° spread: left and right within 0.8 dB, correlation 0.42, peak −6.8 dBFS. Reading the second pickup costs one bilinear read per sample.
- [x] Refactor the mallet into objects and connections (`Drum.h`: `PointMass`, `HertzContact`, `Mallet`, `Drum`); the membrane keeps only its own physics plus patches and a split step. Float output is byte-identical: the render tool and a 3 s scripted engine run with hits, sweeps, grid swaps, pending grid changes and a choke, at 48 and 96 kHz. Double builds differ in the last bits (≤ 1e-11 of peak) only because clang fuses multiply-adds differently once the code moved between functions. With `-ffp-contract=off` or at `-O0` they are bit-identical too, so the arithmetic as written is unchanged.
- [x] Stretch (tension modulation): tension rises with how far the head is bulged, so hard hits start sharp and glide down. SAV form: one exact scalar solve per sample, energy conserved to 1e-13, and the stretch energy tracks the real bulge within 0.01%. The pitch rise of a large (0,1) mode is within 1.2% of the Duffing prediction. A slack head hit hard would raise c² 200-fold, so the rise levels off (tanh) at `stretchLimit · c²`, and the grid is built for that wave speed. The scheme stays stable without that headroom, but past it the stretch drains away into the grid's highest modes. Plugin: Stretch (parameter 15), cubic, 0 = none, 21.5% ≈ a real Mylar head (on a slack head hit hard, 1.5% sharp at the start), 100% = 100× that (up to √2 sharp, gliding down over about 0.4 s). Cost: about twice a plain point, but the headroom halves the points, so CPU is about unchanged. Off, the output is byte-identical to before.
- [x] Note pitch → tension, single voice: Key Tracking (0–100%, default 0 so Drum Machine pads are unchanged), Root Key, Glide and Bend Range (parameters 16–19), plus MIDI pitch bend and CLAP tuning expressions (MPE). A note on a ringing head retunes the ring: at once, or sliding over Glide. An octave up measures 1.993×, a 200 ms glide to a fifth arrives within 1%, and bends and tuning are within 1%. During a glide the grid holds the highest pitch on the way and the head is retuned every 32 samples, so it costs no more CPU. A change at the same sample as a hit, before it sounds, now gets the hit made on the new grid (MPE tuning arrives just after its note). With no keys sent, output is byte-identical to before, except where a setting changed the grid at the same sample as a hit (a 3 s scripted run with sweeps, swaps and chokes is identical once settings come before the notes).
- [x] Air cavity: the air under the head is a spring on the volume the head sweeps (`AirCavity` in `Drum.h`, a whole-head patch), with an optional port (a Helmholtz plug of air). Energy-conserving linear form, one exact scalar per sample, energy conserved to 5e-14 with a mallet, stiffness, stretch and a port. The mallet's patch overlaps the cavity's, so the two are solved together: the cavity is linear, so the mallet sees it as a shift in its free compression and compliance, and both stay exact. The (0,1) rise matches exact kettledrum theory (modes J0(kr) − J0(kR)) to 0.4%; a port behind a near-rigid head rings within 0.01% of Helmholtz. A real head is not rigid, so in the drum the "boom" mode sits below Helmholtz (76 Hz against 95 for a 15 cm head, 30 cm shell, 4 cm port). Plugin: Shell Depth (0 = open), Port Size, Port Mic (parameters 20–22). Cost: the volume sum is folded into the update loop (almost free); the even push on the whole head shares the stretch pass, or is one more pass (about 0.3 of a plain point, counted in the Grid Budget). Off, the output is byte-identical to before.
- [x] Marble on the head (`Marble` in `Drum.h`): a mass pulled into the head by gravity, touching it through a Hertz sphere contact (α = 1.5), so the head throws it and it lands again (a rattle). The slope under it pushes it sideways (rolling, with rolling resistance), and it bounces off the rim rather than falling off. Its patch is rebuilt each sample as it moves; its weight eases in over 50 ms so placing it makes no thump. Contacts are now **solved together** (`Drum::solveContacts`): through shared patches and the air, each compression depends on every force, so the per-contact Hertz solves are iterated against each other until they agree. With the marble held still, energy is conserved to 1e-13, with a cavity too (solving one contact after another gave 6e-9). At rest the contact carries its weight to 0.02%; a 5 m/s hit throws a 5 g marble off 33 times in half a second, a tiny tap never. Rolling is not exactly energy-conserving (the patch moves between steps), but energy never rose in testing. Plugin: Marble Mass (0 = none), Position, Angle (parameters 23–25). No measurable CPU. Without a marble, output is byte-identical to before. Then Tilt: tilting the drum by θ leaves g·cos θ into the head and pulls the marble downhill along it with g·sin θ (5/7 of that for a rolling ball, measured within 0.02%), so it rolls to the low side of the rim and rattles there. Plugin: Tilt and Tilt Direction (parameters 26–27); only the marble feels it.
- [x] Voice-coil actuator (`Actuator` in `Drum.h`): a 10 g moving mass on a damped spring (resonance and Q), driven by a force each sample (`Drum::drive`), touching the head through a rubber tip (Hertz, α = 1.5). Preload sets where the spring rests: into the head (pressed on) or short of it (a gap); it follows its setting through two smoothing stages over 50 ms, so placing it or turning it makes no thump (a full 0.5 → 5 mm sweep is 35 dB below a default hit). It is a third contact in the joint solve. Energy is conserved to 3e-13 with a mallet, a marble and a cavity all on the head. Pressed on with 2 mm, a 200 Hz drive plays the head at 200.0 Hz without leaving it; with 0.02 mm and a 5 N drive at 80 Hz it leaves and slaps back 40 times in 40 cycles; held off by 1 mm it never touches until driven. Finding this showed a flaw in every Hertz contact: on a contact pressed on steadily, the force came from a difference of two nearly equal potentials and lost most of its digits, so energy could rise by about 3e-8 of the stored energy per step. It is now computed without the cancellation (`expm1`/`log1p`), which also cut the marble's drift from 6.5e-13 to 1.5e-13. That changes marble renders, whose chaotic rattle magnifies a first difference of about 1e-5 of peak; mallet renders and the scripted engine run are byte-identical. Plugin: a stereo sidechain input (not main), and Actuator Drive (newtons at a full-scale signal; 0 = no actuator), Position, Angle, Preload (−5 to 5 mm) and Resonance (parameters 28–32). Sound on the sidechain wakes the drum; it sleeps once the sidechain and the head are quiet. About 5% CPU on a small grid, the same with any grid size.
- [x] Bow (`Bow` and `Friction` in `Drum.h`): a rosined bow drawn through the head along its motion, as in a friction drum (cuíca, lion's roar), with true stick-slip: friction μ(w) = μd + (μs − μd)/(1 + |w|/v0) (0.8, 0.3, 0.2 m/s), sticking while the head's pull stays under μs × force, hysteresis choosing between sticking and the slipping root, solved by Newton with bisection. It is a fourth contact in the joint solve. It acts on a rod fixed to the head under the bow (5 g by default): friction straight on the bare head chattered against the grid's finest modes, at a rate set by the sample rate; with the rod the tone and the fraction of time stuck agree at 48 and 96 kHz (2 N: 212/205 Hz, 19/19% stuck). Each step the energy changes by exactly the bow's work (8e-15, 1.5e-13 with mallet, marble, actuator and air on the head), so a held bow can grip or slide but never add energy. More force lowers the pitch, as on a string. Plugin: Exciter (Mallet, Bow, Mallet + Bow), Bow Force, Speed, Position, Angle and Rod Mass, and note-off (the bow sounds while a key is held). Velocity sets the force until pressure arrives (MPE, aftertouch), MPE Y the speed, MPE X the tension as before; Size Tracking adds note → head size. No measurable CPU. Metal plates and a tam-tam will need the bow again, at the edge.
- [x] Safety limiter at the output: instant attack, 50 ms release, ceiling −0.26 dBFS, no latency. Ordinary playing never reaches it; extreme settings could otherwise reach +60 dBFS and more. A non-finite sample chokes the drum and is replaced by silence.
- [x] Audio Unit (AUv2) for Logic, through clap-wrapper: the same plugin code linked into both the CLAP and the component, with the sidechain as an input bus. Passes `auval -strict` (the release copy too, installed from the zip); plays in Logic, side chain included. Packaged for testers with the CLAP.
- [x] Snare wires, core (`Snares` in `Drum.h`): strands of wire along parallel chords, each a string fixed at the rim (tension, mass per metre, loss), touching the head at points about 1 cm apart, each on its own grid point. The strainer's press is modelled about the bent shape it holds, so at rest the head is flat with the wires on it: Ψ(e) = Φ(e + e0) − Φ(e0) − F0·e with Φ = K/2 [x]₊², quadratic while touching and a steady pull once apart, solved in closed form in the energy-conserving secant form. In the joint solve the touches feel each other only through the air and the stretch (each a single shared sum), so Newton on those sums solves them all in a pass or two, with the mallet, marble, actuator and bow taking turns. Energy drift 8e-14 alone, 1e-13 with air, port, stretch, marble, actuator and a mallet hitting the wires. A hit throws the wires off and they slap back: the attack turns to broadband noise for about 0.1 s (longer pressed lightly), and the buzz lasts about as long at 96 kHz as at 48. 8 strands (270 touches on a 14" head) add about 30–60% CPU. Renderer: `--snares` and `--snare-*`.
- [x] Snares in the plugin: Snare Press (0 = off), Strands, Width, Wire Tension, Wire Decay, Position and Angle; a Snares card, and on the head the band of wires (brighter while they buzz, from the share of touch points off the head in each picture) with S to move it across and ↻ to turn it. Size Tracking and new grids carry the wires along (a strand with a new number of segments keeps its shape).
- [x] Bowing with the mouse: holding the bow's marker plays the bow with no note, at Bow Force, drawn as fast as the marker moves (Bow Speed at one radius a second, smoothed over 60 ms; still, it stops; let go, it lifts). The window passes it to the audio thread through two atomics and asks the host to process, in case the drum was asleep.
- [x] Logic showed the window but the head never moved: clap-wrapper's Audio Unit view calls the CLAP GUI's set_parent() but never show(), so no pictures were made and the window's timer never ran. The window now counts as shown once attached. `tools/au-view-snapshot.mm` plays a note through the installed Audio Unit while its view is open, to check.
- [x] Decay told twice the true time: the head's loss used σ0 = 6 ln 10 / T60, a 60 dB fall in T60/2. The core now uses 3 ln 10 / T60 (a test measures −60.00 dB of energy after T60); the plugin keeps Decay's stored value and shows half of it, so saved projects, presets and automation render bit for bit as in 0.4.0. Renderer `--t60` is now the true time.
- [ ] Strings as objects; a marble on a string touching the head (buzz, like a sitar's buzzing bridge)
- [x] Modal shell, core (`ModalShell` in `Shell.h`): the head's pull on its rim (tension × u at each interior point next to the clamped edge, per link) gathered into 64 angle slots (linear sharing, the sinc² softening undone), projected on cos nθ and sin nθ for n = 2..16, driving two families of modes of a short free cylinder: inextensional (ring-like, f ∝ t/R² · n(n²−1)/√(n²+1)) and Love's (stiffer by √(1 + 24(1−ν)R²/(n²L²))). Exact damped oscillators (loss factor per material: maple, birch, acrylic, brass, steel), listened to as radial velocity at two angles. One-way: the shell is tens of times heavier than the head, so it doesn't load it (the head's output is bit-identical with and without). Rings at its predicted modes at 48 and 96 kHz; about 11% CPU on the default head, after moving from per-point projections (45%) to slots, angle-sorted runs and one pass for all shapes. Renderer: `--body`, `--body-thickness`, `--body-mix`.
- [x] Shell in the plugin: Shell Mic (0 = no shell, no CPU), Shell Material, Shell Thickness (parameters 46–48); its height is Shell Depth's, or a 5 cm hoop when open; it listens at the pickups' angles. Shell Mic 100% puts a 14 cm maple shell about 10 dB under the default head (light shells louder, metal quieter). The window grows to 1370 × 830, the head's drawing from 130 to 155 pt radius, with a Shell card that shows the three lowest modes for the head's size now.
- [x] Window regrouped: Pitch on the left above a shorter Playing card; on the right On the head (snares, then the marble), Body and shell (Depth, Port, Material, Thickness, the shell's modes in the card's note), Pickups, a compact Level. The centre below the Head card is left free for other kinds of membrane.
- [x] A second (resonant) head, coupled through the cavity: `AirCavity` takes up to two heads (each one's u counts into the air), so the volume is what both push in and the pressure pushes both. `Drum::setBottom`; the snares can lie on either head (`setSnaresBelow`): on the bottom one, the joint solve keeps them exact with no shared patches or stretch, only the air between them and the top head's contacts. Two identical heads split the (0,1) exactly as theory says: the opposite-ways mode stays at the open pitch (to 3e-14), the together mode rises as a single head would under twice the air stiffness (0.7%). Energy conserved to 1e-13 with snares below, a port, stretch, marble and actuator. Plugin: Bottom Head, Bottom Tune, Bottom Decay, Bottom Mic, Snares On (parameters 49–53); both heads share one grid (the coarser of their stability limits) and swap together on grid changes. The window's Bottom head card (in the centre's free space) draws it, and the snares' handles when the wires lie on it.
- [x] Grid Budget counts everything: the budget pays first for the work that doesn't scale with the grid (24 plain points per snare node, measured at 6.3 ns against 0.27 ns a point; 940 for the shell), then shares the rest between the heads by their cost per point, leaving them at least a quarter. Snare nodes, not touch points, so the count doesn't depend on the grid being chosen.
- [x] Linear metal plate (`MembraneParams::freeEdge`): no tension, Kirchhoff bending with Poisson's ratio and a free edge, from the plate's energy written with masked second differences (δxx and δyy at points with both neighbours on the plate, the twist δxy at cells with all four corners on it), so the update is that energy's exact gradient and energy is conserved (drift 2e-13 lossless, with mallet, cords, air and snares). The same stability limit as the membrane's stiffness term. Hung on cords: a spring and a damper on the three rigid motions (rise and two tilts, 2 Hz, ζ 0.3), their sums folded into the update's passes. The four lowest modes within 2% of Leissa's free-plate values for ν = 0.33 on 43 cells; a coarse grid rings flat (4% at 23 cells, 8% at 15). About 1.7–2.1 ns a point against 0.28 for a plain membrane point. Plugin: Head Type, Plate Material (bronze, brass, steel, aluminium), Plate Thickness, Plate Decay (parameters 54–57); Size, HF Damping and notes as for the membrane, notes moving the stiffness. HF Damping on a plate is scaled by its stiffness, so its loss goes as frequency alone (a 1 kHz mode 17 s at 1). The output is scaled by mass per area against 1.5 mm bronze (6 mm to 0.5 mm would otherwise span 27 dB). No air, shell or bottom head with a plate. The window: a Membrane / Plate switch in the Head card, the plate's knobs in place of the membrane's, its lowest mode in the legend, the picture without the swing.
- [x] Plate on a stand (`MembraneParams::holdRadius`): the points within the clamp stay at zero, patches and touch points go round them (so the contact solves stay exact), and the air leaves a held plate alone. Energy equals the bow's work each step to 2e-14 with mallet, snares and marble. Hung, a bow at the edge drags the plate away on its cords (25 cm in 2 s in the core test) and hardly rings; held, it moves 2.5 mm and rings 3.2× more (17 dB more through the plugin at 30 N). The clamp is 13% of the radius, so the modes keep their ratios: the lowest at λ² ≈ 3.6 on a fine grid, 2.8–4.0 on the plugin's (the legend uses 3.3). Plugin: Plate Mount (parameter 58); Bow Position now reaches 100%; on a plate the bow presses 3× Bow Force, so the default 10 N plays it (−24.5 dB at the edge on a stand, against −21.6 for the default bowed drum). The bow's 1 cm patch is narrower than a plate's grid, so it takes the nearest point: on 26 cells, 92–100% are the same edge point.
- [x] Nonlinear plate (tam-tam swell, `AiryStress.h`): the von Kármán plate, its Airy stress solved each sample on a grid 2× coarser (4× was audibly worse) by a banded Cholesky factor, through the same scalar auxiliary variable as Stretch, so energy is exact. On hard hits ψ drifted from √(2V) (the grid's top modes pump it up after the hit): the stretch energy is capped by Λ ln cosh(√(2V/Λ)), its wave speed held to 0.3 of the plate grid's 2√(κ/k) with that much grid headroom, and ψ is trimmed to 1% above √(2V), which only removes energy. Gentle hits conserve energy to 4e-12; the plugin's hits track to about 1%. Plugin: Plate Swell (parameter 59), cubic to 100× the metal's own; with it a point costs 25 plain points against a plate's 7, so the budget gives it a coarser grid (55 cells for 30 cm, 1 mm at budget 60, against 64). The solve keeps the factor in float, one triangle padded to 8, four rows at a time with inverted 4×4 diagonal blocks, and the back pass by G's rows (16.6 → 7.4 µs at 61 cells; the whole plate 30 → 21 µs a sample). Next: the grid passes (7.8 µs at 61 cells, out of L1 there).
- [ ] Small, thick plates: the stability limit leaves them few points (5 across for 12 cm of 4 mm aluminium) and flat. Running the plate at twice the sample rate would give 1.4× the points across at 4× the cost.
- [x] GUI: a native AppKit view (`plugin/src/EditorMac.mm`, Core Graphics, no libraries), the same in the CLAP and, through clap-wrapper's Cocoa view, the Audio Unit. Exciters on the left, the membrane in the centre, output on the right; Grid Budget in a Settings menu. The head is drawn from a 64×64 picture of its displacement that the audio thread makes about 60 times a second while the window is open (into a triple buffer, allocating nothing), with the mallet, bow, actuator, marble (where it has rolled) and pickups on it, all draggable. Edits go through a lock-free queue to the audio thread, which applies them and sends the host gesture begin, values and end, so automation records. `tools/gui-snapshot.mm` hosts the window off screen, saves a picture and checks a knob drag reaches the host (a ctest); `tools/au-view-snapshot.mm` opens the installed Audio Unit's view as Logic does. Building it showed that a CMake configure with nothing to relink left the component without its AudioComponents plist (macOS then ignores it); the build now restores it every time, and the release script checks it.
