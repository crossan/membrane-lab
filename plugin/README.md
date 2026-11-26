# plugin (Phase 2)

The real-time CLAP plugin will live here. Plan:

- Pull in the [CLAP SDK](https://github.com/free-audio/clap) and clap-helpers with CMake FetchContent.
- One `CircularMembrane<float>` per voice; MIDI note-on calls `strike()`.
- Parameters: size, tension (wave speed), decay, high-frequency damping, strike and pickup position.
- Zero added latency; check with clap-validator before loading it in Bitwig.
- Install to `~/Library/Audio/Plug-Ins/CLAP/`.
