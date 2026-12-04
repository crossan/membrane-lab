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
```

Then rescan plugins in Bitwig. The bundle is ad-hoc signed, which is enough
on your own Mac. `-DMEMBRANE_BUILD_PLUGIN=OFF` skips the plugin and its
downloads.

## Parameters

| Parameter | Range | Default | Applies |
| --- | --- | --- | --- |
| Size | 5–30 cm radius | 15 cm | next hit |
| Tension | 50–300 m/s wave speed | 100 m/s | next hit |
| Decay | 0.05–10 s (T60) | 1.5 s | at once |
| HF Damping | 0–10 ×10⁻³ m²/s | 1 | next hit |
| Stiffness | 0–2 m²/s (κ) | 0 | next hit |
| Strike Position | 0–95% of the radius | 40% | next hit |
| Pickup Position | 0–95% of the radius | 30% | at once |
| Pickup Angle | 0–180° from the strike line | 35° | at once |
| Mallet Hardness | K = 10⁶–10¹⁰ N/m^2.5 | 10⁸ | next hit |
| Mallet Mass | 2–50 g | 10 g | next hit |
| Hit Speed | 0.5–10 m/s at full velocity | 4 m/s | next hit |
| Output Gain | −36 to +24 dB | 0 dB | at once |
| Grid Budget | 2k–60k points | 20k | next hit |

"Next hit" parameters change the grid, so they rebuild the head at the next
note, which starts from rest. Changing them without a full restart, so they can
be swept while the drum rings, is a later job. Velocity scales the mallet speed.
A full-velocity hit with the defaults peaks near −6 dBFS.

**Grid Budget** caps the CPU, not just the grid. It counts points at 48 kHz.
At higher sample rates it allows proportionally fewer, and with stiffness
half as many, because the stiffness pass doubles the cost per point. Past the
cap the grid gets coarser, which loses some high-frequency detail. Measured on
the M5 Ultra, one performance core:

| Drum | 48 kHz | 96 kHz |
| --- | --- | --- |
| Default (15 cm, 100 m/s) | 10% | 26% (capped) |
| Largest (30 cm, 50 m/s), budget 20k | 25% | 26% |
| Largest, stiffness 0.3, budget 20k | 23% | 19% |
| Largest, budget 60k | 76% | 81% |

## How it works

- `src/DrumEngine.h`: the drum, with no CLAP in it: parameter table, mapping to
  membrane and mallet, grid budget, sleep. Tested by `tests/test_engine.cpp`.
- `src/MembranePlugin.*`: the CLAP layer, built on clap-helpers. It has one
  note input (CLAP and MIDI notes), one stereo output carrying the mono drum,
  zero latency, and saved state as (id, value) pairs so parameters can be
  added later. Events are applied at their exact sample. Note choke silences
  the head.
- Real time: the core reserves every buffer for the largest grid at
  activation, so nothing on the audio thread allocates (tested). Denormals are
  flushed to zero during `process()`. Once the head falls below −120 dBFS for
  a quarter of a second, the plugin stops computing and returns
  `CLAP_PROCESS_SLEEP` until the next note.
- `tests/test_plugin.cpp` is a small CLAP host that loads the built bundle and
  checks the lifecycle, ports, parameters, sample-accurate notes, sleep and
  state.

## clap-validator

clap-validator 0.4.1: 35 passed, 0 failed, 9 skipped. The skipped tests are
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

- Loading it in Bitwig.
- Per-voice modulation, note-pitch tracking, a GUI.
