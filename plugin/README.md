# plugin: Membrane.clap

The real-time CLAP plugin: one `CircularMembrane<float>` per instance, hit by
the felt mallet. Like a real drum, every note hits the same head, and a hit
while it rings adds to the ringing. For several drums, put several instances
in Bitwig's Drum Machine, which can run them on separate threads.

## Build, test, install

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release   # fetches the CLAP SDK 1.2.10 and clap-helpers
cmake --build build
ctest --test-dir build --output-on-failure
cmake --build build --target install-clap                # -> ~/Library/Audio/Plug-Ins/CLAP/Membrane.clap
cmake --build build --target install-au                  # -> ~/Library/Audio/Plug-Ins/Components/Membrane.component
auval -strict -v aumu Mbrn Mlab                          # Apple's Audio Unit validation, once installed
```

**Audio Unit.** `Membrane.component` (AUv2, for Logic) is the same plugin:
the plugin code is compiled once (`membrane-plugin`) and linked into both the
CLAP and the Audio Unit, which clap-wrapper (v0.18.0, fetched at configure
time with Apple's AudioUnitSDK) presents to the host. It is a music device
(`aumu`, subtype `Mbrn`, manufacturer `Mlab`) with the sidechain as an input
bus. It passes `auval -strict`. `-DMEMBRANE_BUILD_AU=OFF` skips it.

Then rescan plugins in Bitwig. The bundle is ad-hoc signed, which is enough
on your own Mac. `-DMEMBRANE_BUILD_PLUGIN=OFF` skips the plugin and its
downloads.

### Packaging for a tester

```sh
scripts/make-release.sh
```

builds in `build-release/` for macOS 13 or later (the everyday build runs only
on the macOS it was built on), runs the tests and clap-validator, and writes
`dist/Membrane-<version>-macOS13-arm64.zip` and nothing else. The zip holds the
CLAP, the Audio Unit, `Manual.html` (`docs/manual/`) and `Install and testing.html`
(`docs/release/INSTALL.md`), turned into HTML by `scripts/md2html.py` with the
version filled in. It refuses a bundle that needs a newer macOS, isn't
arm64-only or carries another version, then signs each ad hoc afresh. Without a
Developer ID, the tester removes the quarantine flag once, as the install
guide explains. The version comes from `project()` in `CMakeLists.txt`: raise
it for each package, so reports name the build.

## Parameters

| Parameter | Range | Default | Applies |
| --- | --- | --- | --- |
| Size | 5–30 cm radius | 15 cm | at once |
| Tension | 50–300 m/s wave speed | 100 m/s | at once |
| Decay | 0.025–5 s, the time to fall by 60 dB (stored as twice that: see below) | 0.75 s | at once |
| HF Damping | 0–10 ×10⁻³ m²/s | 1 | at once |
| Stiffness | 0–2 m²/s (κ) | 0 | at once |
| Stretch | 0–100% (21.5% ≈ Mylar, 100% = 100× Mylar) | 0% | at once |
| Strike Position | 0–95% of the radius | 40% | next hit |
| Pickup Position | 0–95% of the radius | 30% | at once |
| Pickup Angle | 0–180° from the strike line | 90° | at once |
| Pickup Spread | 0–180° between left and right | 60° | at once |
| Mallet Hardness | K = 10⁶–10¹⁰ N/m^2.5 | 10⁸ | next hit |
| Mallet Mass | 2–50 g | 10 g | next hit |
| Hit Speed | 0.5–10 m/s at full velocity | 4 m/s | next hit |
| Output Gain | −36 to +24 dB | 0 dB | at once |
| Grid Budget | 2k–60k points | 20k | at once |
| Key Tracking | 0–100% of a semitone per key | 0% | at once |
| Root Key | MIDI note 0–127 | 60 (C3) | at once |
| Glide | 0–2000 ms | 0 | next note |
| Bend Range | 0–24 semitones | 2 | at once |
| Shell Depth | 0 (open) – 100 cm | open | at once |
| Port Size | 0 (sealed) – 10 cm radius | sealed | at once |
| Port Mic | 0–100% | 0% | at once |
| Marble Mass | 0 (none) – 50 g | none | at once |
| Marble Position | 0–92% of the radius | 50% | at once (moves it there) |
| Marble Angle | 0–360° from the strike line | 180° | at once (moves it there) |
| Tilt | 0–45° from flat | 0° | at once |
| Tilt Direction | 0–360° from the strike line (downhill) | 0° | at once |
| Actuator Drive | 0 (none) – 50 N at a full-scale sidechain | none | at once |
| Actuator Position | 0–92% of the radius | 60% | at once (moves it there) |
| Actuator Angle | 0–360° from the strike line | 90° | at once (moves it there) |
| Actuator Preload | −5 (a gap) to 5 mm (pressed on) | 0.5 mm | at once, smoothly |
| Actuator Resonance | 20–1000 Hz | 100 Hz | at once |
| Exciter | Mallet, Bow, Mallet + Bow | Mallet | at once (puts the bow on or takes it off) |
| Bow Force | 0.1–50 N at full velocity or pressure (three times that on a plate) | 10 N | at once, eased |
| Bow Speed | 0.01–2 m/s (MPE Y at its middle) | 0.2 m/s | at once, eased |
| Bow Position | 0–100% of the radius (100% the edge) | 0% | at once (moves it there) |
| Bow Angle | 0–360° from the strike line | 0° | at once (moves it there) |
| Bow Rod Mass | 0 (bare head) – 50 g | 5 g | at once |
| Bow Hand | off (0), or 0–2 m/s: the window's hand on the bow marker, pressing with Bow Force and drawing at this speed (a still hand is 0.001) | off | at once; the window writes it in the drag's gesture, so hosts record it |
| Bow Smoothing | off (0), or up to 100 ms: a one-pole glide of the bow's place (Bow Position, Bow Angle), its speed following with the same time | off | at once |
| Size Tracking | 0–100% of a semitone per key | 0% | at once |
| Snare Press | 0 (off) – 20 N, all the wires together | 0 | at once (puts them on or takes them off) |
| Snare Strands | 4–24 | 8 | at once |
| Snare Width | 2–15 cm | 7 cm | at once |
| Wire Tension | 5–100 N, each wire | 30 N | at once |
| Wire Decay | 0.05–2 s | 0.3 s | at once |
| Snare Position | −80% to 80% of the radius, across the wires | 0% | at once (moves them) |
| Snare Angle | 0–180° from the strike line | 90° | at once (turns them) |
| Shell Mic | 0 (off) – 100%, the shell in the mix | 0 | at once (puts it on or takes it off) |
| Shell Material | Maple, Birch, Acrylic, Brass, Steel | Maple | at once, keeps ringing |
| Shell Thickness | 1–15 mm | 6 mm | at once, keeps ringing |
| Bottom Head | Off, On (needs Shell Depth) | Off | at once (a new grid: waits for a mallet still on the head) |
| Bottom Tune | −24 to +24 semitones from the top head | +2 | at once |
| Bottom Decay | 0.025–10 s, to fall by 60 dB | 1.5 s | at once |
| Bottom Mic | 0–100%, the bottom head in the mix | 0% | at once |
| Snares On | Top, Bottom (when there is a bottom head) | Bottom | at once (moves them) |
| Head Type | Membrane, Plate (a free metal plate on cords: no air, shell or bottom head) | Membrane | at once (a new grid: waits for a mallet still on the head) |
| Plate Material | Bronze, Brass, Steel, Aluminium | Bronze | at once (a new grid) |
| Plate Thickness | 0.5–6 mm | 1.5 mm | at once (a new grid) |
| Plate Decay | 0.5–60 s, to fall by 60 dB | 12 s | at once |
| Plate Mount | Hung (on cords), Stand (clamped over 13% of the radius at its centre) | Hung | at once (a new grid) |
| Plate Swell | 0–100%: the plate's in-plane stress (von Kármán), `stretchModulus` = 100 x³ × E/ρ of the metal (the metal's own at 21.5%) | 0% (off) | at once (retunes; switching it on or off builds a new grid) |

Decay is stored as twice its time to fall by 60 dB, and shown as the true
time: up to 0.4.0 the head's loss was set as if Decay were twice what it
said, so the head fell by 60 dB in half the time shown. Keeping the stored
value keeps saved projects, presets and automation sounding exactly as
before (checked bit for bit against 0.4.0); only the number shown changed.

"At once" applies even while the head rings, so Size and Tension bend the
pitch of a ringing drum, as pressing on a real head does. When the grid can
stay (the same number of cells across), the head is retuned in place. When it
cannot, a second membrane, reserved at activation, is built and takes over the
vibration, sampled at the same places on the head. While the mallet is still
on the head (up to about 8 ms after a hit), a grid change waits for it to
leave; a new note applies it at once, so a setting and a note at the same
sample always give that note the new head. The same settings always give the
same grid, whatever came before.

Building a grid takes about 15–20 µs on the M5 Ultra (the cost of 2–7 time
steps) and allocates nothing, so it is done on the audio thread at the exact
sample, rather than on another thread with a hand-off whose timing would
depend on the host.

"Next hit" parameters are the mallet's: they are read at each note and leave a
ringing head alone. Velocity scales the mallet speed. A full-velocity hit with
the defaults peaks near −7 dBFS.

**Stereo** comes from two pickups at the same distance from the centre, Pickup
Spread apart and centred on Pickup Angle. Spread 0 is exact mono. The mallet
hits on the strike line, so the head moves symmetrically about it, and pickups
mirrored about that line hear the same thing: centring the pair on it (angle
0° or 180°) gives mono at any spread. The default, 90° with a 60° spread, puts
the pair across the drum from the strike line: left and right within 1 dB,
correlation about 0.4.

**Pitch** comes from the tension, as when tuning a real drum. A note sets the
wave speed to Tension × 2^(Key Tracking × (key − Root Key) / 12), so Root
Key sounds at Tension and, at 100%, each key is a semitone. Key Tracking
defaults to 0, so pads in a Drum Machine all play the same drum, as before.
There is one head, so a note while it rings retunes the ringing too: with
Glide 0 the ring jumps to the new pitch as the mallet lands; with Glide, it
slides there (linearly in semitones). A note on a silent head never glides.
MIDI pitch bend (± Bend Range) and CLAP note tuning (MPE pitch) add to the
note, and apply to the ringing head at once; a new note's tuning starts at
zero. The wave speed is kept within two octaves of the Tension range (12.5 to
1200 m/s); beyond that the grid could not follow. During a glide the grid
is built for the highest pitch on the way and the head is retuned every 32
samples; at the end it settles on the usual grid for that note.

**Size Tracking** does the same with the head's size: the radius is Size ×
2^(−Size Tracking × (key − Root Key) / 12), so at 100% each key is a
semitone, made by a smaller drum rather than a tighter one, and the two add.
The radius stays within 2.5–60 cm. Size does not glide: a new key is a new
head size at once, and MPE pitch still moves the tension.

A setting that changes the grid at the same sample as a note, before the
hit has sounded, is applied first and the hit made on the new grid (this is
how MPE tuning arrives). Later in the hit it waits for the mallet to leave.

**Body.** Shell Depth seals air under the head, in a shell of that depth
(the volume follows Size). The air is a spring on the volume the head sweeps,
so it raises the modes that change the volume, mostly the fundamental: a 15 cm
head goes from 254 Hz open to 297 Hz with a 40 cm shell and 388 Hz with a 10 cm
one, as in a kettledrum. Port Size cuts a hole in the shell (1 cm wall):
the air in it bounces on the cavity's spring, a Helmholtz resonator, which
gives the drum a low "boom" below the head's own pitch (76 Hz for a 15 cm
head, 30 cm shell, 4 cm port). Port Mic mixes the port's own sound into
both channels (its volume velocity over the head's area, so on the same scale
as the head); at 100% it adds about 8 dB at the boom. The cavity costs about
0.3 of a point per point without Stretch (nothing extra with it), which the
Grid Budget counts.

**Marble.** A ball resting on the head. Gravity holds it down; when the head
moves faster than gravity can follow, it throws the marble, which lands again:
a rattle, like a snare or a sitar's buzz but irregular. A full-velocity hit
with the defaults throws a 5 g marble off about 50 times in the first second.
The slope of the head under it pushes it sideways, so it rolls downhill
(slowly: the head's own slopes are small) and bounces off the rim. Moving
Position or Angle picks it up and puts it there; otherwise it stays where it
has rolled, between notes too. A heavier marble presses harder and rattles
less often. On a flat drum it hardly wanders, because a vibrating head's
slopes are tiny. **Tilt** tilts the drum, downhill towards Tilt Direction:
the marble rolls that way (at 20°, most of the way to the rim in a second),
comes to rest against the rim, and rattles there, where the head moves
least. Changing the tilt leaves the marble where it is.

**Actuator.** A voice coil on a spring, mounted over the head and driven by
the sidechain input (left and right summed). Actuator Drive is the coil's
force at a full-scale signal; 0 removes it. Preload is how far the spring
would push the tip past the head's surface. Pressed on firmly, the actuator
drives the head with whatever plays into the sidechain, and the head's
resonances colour it. Pressed on lightly and driven hard, it is thrown off
the head and slaps back, once a cycle or chaotically. With a gap (negative
Preload), only loud peaks reach the head. Resonance is the coil's own
resonance on its spring: below it the coil follows the signal's force; above
it, its mass holds it back. With 10 N of drive, a half-scale 150 Hz sine
plays the default head at about −20 dBFS. Sound on the sidechain wakes the
drum, so no note is needed. In Bitwig, pick the sidechain source in the
device's sidechain selector.

**Bow.** Exciter chooses what a note does: strike with the mallet, bow for
as long as the key is held, or both (a hit as the bow presses on). The bow
is drawn through the head along its motion, as in a friction drum, and grips
it by rosin-like stick-slip friction (static 0.8, dynamic 0.3, Stribeck
velocity 0.2 m/s). It rubs a rod fixed to the head under it (the cuíca's
stick), which keeps the stick-slip the same at any sample rate; 0 g bows the
bare head. The rod stays on the head while Exciter includes the bow, so it
also loads mallet hits. The bow is monophonic, like the head: the newest
held note plays it, and letting it go hands the bow back to the note before.
Velocity sets the force (velocity × Bow Force) until the note sends
pressure (CLAP pressure expression, MIDI channel or polyphonic aftertouch,
MPE), which then sets it on its own, down to lifting the bow. MPE Y (CLAP
brightness expression, CC 74) scales the speed: 2 × Y × Bow Speed, so
Bow Speed at its middle. Force and speed ease to new values with a 5 ms time
constant, so pressing on, lifting and 7-bit MIDI steps don't click; letting
go lifts the bow in about 30 ms and the head rings on. Like a real bow, each
speed needs enough force to grip: at the default 0.2 m/s, 2 N plays the
default head at about −32 dBFS rms and 8 N at −12. Bowing costs no
measurable CPU.

**Safety limiter.** Always on, after Output Gain: both channels share one
gain, which drops at once to keep the peak at 0.97 (−0.26 dBFS) and recovers
with a 50 ms time constant. With no lookahead it adds no latency; a limited
hit is squashed, not smoothed, which is fine for a safety net. A default
full-velocity hit (−7 dBFS) never reaches it; the tests check that, and that
a 50 g mallet at 10 m/s on a 5 cm head at +24 dB stays under the ceiling.
Settings at the extremes can otherwise reach +60 dBFS and beyond (a light,
fast head with few grid points takes up the mallet's whole momentum). A
non-finite sample, which should never happen, is replaced with silence and
the drum is choked.

**Stretch** makes the tension rise as the head bulges, so a hard hit starts
sharp and glides down as it decays, and a soft hit hardly bends. The knob is
cubic: 21.5% is a real Mylar head, where only a slack head hit hard bends
audibly (about 1.5%, for the first 100 ms), and 100% is 100 times that, where a
hard hit leaps up to √2 times the pitch (the limit, about a tritone) and
glides down over about 0.4 s. Turning it on builds a grid with room for that
higher wave speed: half the points, so the top of the spectrum is about half
of Nyquist while it is on (12 kHz at 48 kHz), unless Grid Budget already caps
the grid.

**Grid Budget** caps the CPU, not just the grid. It counts points at 48 kHz.
At higher sample rates it allows proportionally fewer. Stiffness and Stretch
each add about one plain point's cost per point, so with one of them it
allows half as many points, and with both a third. A shell without Stretch
adds 0.3. A plate costs 7 (5.5 without HF damping), and Plate Swell adds 18
for its stress (measured 15–21 on plates of 20–80 cells; the banded solve
grows with the grid). Past the cap the grid gets
coarser, which loses some high-frequency detail. Measured on the M5 Ultra,
one performance core:

| Drum | 48 kHz | 96 kHz |
| --- | --- | --- |
| Default (15 cm, 100 m/s) | 10% | 26% (capped) |
| Largest (30 cm, 50 m/s), budget 20k | 25% | 26% |
| Largest, stiffness 0.3, budget 20k | 23% | 19% |
| Largest, budget 60k | 76% | 81% |
| Default, Stretch on | 9% | 22% |
| Largest, Stretch on, budget 20k | 26% | 22% |
| Largest, Stretch on, budget 60k | 82% | 81% |

## How it works

- `src/DrumEngine.h`: the drum, with no CLAP in it: parameter table, mapping to
  membrane and mallet, grid budget, sleep. Tested by `tests/test_engine.cpp`.
- `src/MembranePlugin.*`: the CLAP layer, built on clap-helpers. It has one
  note input (CLAP and MIDI notes, MIDI pitch bend, CLAP tuning expressions), one stereo output from two pickups on the head,
  one stereo sidechain input (not main) that drives the actuator,
  zero latency, and saved state as (id, value) pairs so parameters can be
  added later. Events are applied at their exact sample. Note choke silences
  the head.
- `src/EditorMac.mm` and `src/EditorBridge.h`: the window (CLAP GUI
  extension, Cocoa, embedded; the Audio Unit gets it through clap-wrapper).
  The window reads the plugin's shown values on a 30 Hz timer. Its edits go
  through a lock-free queue to the audio thread (or a parameter flush, which
  it requests), which applies them and sends the host
  `CLAP_EVENT_PARAM_GESTURE_BEGIN`, values and `..._END`. While it is open,
  the audio thread writes a 64×64 picture of the head's displacement, the
  output peaks and the limiter's gain into a triple buffer about 60 times a
  second; nothing is allocated. Objective-C class names carry the version.
  `membrane-gui-snapshot` (tools/) hosts the window off screen, saves a
  picture and checks a knob drag reaches the host as one gesture (a ctest);
  `membrane-au-view-snapshot` opens the installed Audio Unit's view.
- Real time: the core reserves every buffer for the largest grid at
  activation, for both membranes, so nothing on the audio thread allocates,
  even while Size and Tension are swept (tested). Denormals are
  flushed to zero during `process()`. Once the head falls below −120 dBFS for
  a quarter of a second (and the sidechain is silent), the plugin stops
  computing and returns `CLAP_PROCESS_SLEEP` until the next note or sound on
  the sidechain.
- `tests/test_plugin.cpp` is a small CLAP host that loads the built bundle and
  checks the lifecycle, ports, parameters, sample-accurate notes, sleep and
  state.

## clap-validator

clap-validator 0.4.1: 36 passed, 0 failed, 8 skipped (the input port lets one more test run). The skipped tests are
for extensions the plugin does not have, such as 64-bit audio, configurable
audio ports and preset discovery.

The first run failed `process-varying-sample-rates`: at 1234.57 Hz a 30 cm
head output inf. The core forced at least 4 cells across the drum, finer than
the stability limit at such low rates. It now never goes finer, and tests in
`tests/` cover 500 Hz to 768 kHz. Rerun:

```sh
clap-validator validate ~/Library/Audio/Plug-Ins/CLAP/Membrane.clap
```

## Not yet

- The rest of the Phase 3 plan in the top-level README.
- A GUI.
