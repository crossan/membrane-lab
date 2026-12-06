# Membrane: user manual

Version {{VERSION}}

## What Membrane is

Membrane is a drum that is simulated rather than sampled. It works out,
thousands of times a second, how a stretched circular head moves when
something hits it, and you hear that motion. Nothing is recorded: change the
size, the tension or where it is hit, and the sound follows as a real drum's
would, including while it is still ringing. The head can also be a round
metal plate hung on cords, like a gong.

Membrane is an instrument for Apple Silicon Macs, as an Audio Unit (for
Logic) and as a CLAP plugin (for Bitwig and other CLAP hosts). The two are
the same instrument, with the same window.

## The window

The window is laid out the way sound moves through the drum:

- **Left, the exciters** (amber): what drives the head. Choose Mallet, Bow
  or Mallet + Bow at the top, then the Mallet, Bow and Actuator controls,
  and Pitch: how notes tune the head. Whatever isn't playing is dimmed. The
  Playing panel says how your notes play the drum with the current
  settings.
- **Centre, the membrane:** the head seen from above, with everything on it
  where it sits: the mallet's strike point (M) and the line it strikes
  along, the bow (B), the actuator (A), the marble and the two pickups
  (L and R). **Drag them to move them.** With the bow on, dragging B also
  **plays** it, as fast as you move it. The snares, when on, are drawn as
  lines across the head that light up as they buzz: drag S to move them
  across, ↻ to turn them. While the drum sounds, the head
  shows its own motion: light where it bulges up, dark where it dips. A
  marble on a tilted drum shows where it has rolled. Beside it are the head's
  size, tension and pitch now, which notes and tracking change. Below it
  are the Head controls, with the **Membrane / Plate** switch, then the bottom head: its own picture, switched
  on or off, and the snares' handles when the wires lie on it.
- **Right, what the head touches and what listens to it:** On the head
  (the snares, then the marble), Body and shell (the air, the port and the
  shell, with the notes the shell rings at for the head's size now), the
  pickups with the port and shell mics (teal), then Output Gain, meters,
  and a light that shows when the safety limiter acts.

Every value is shown in its unit (centimetres, metres per second, grams,
milliseconds). **Knobs:** drag up or down (hold Shift for fine changes),
or scroll; double-click for the default. **Settings**, at the top right,
holds Grid Budget, the CPU setting.

Your host can also show the controls as a list of parameters, grouped by
module: in Logic, choose **Controls** in the plug-in window's View menu.

## One drum per instance

Each instance of Membrane is **one drum with one head**. Every note hits that
same head, and a note while it is still ringing adds to the ringing rather
than starting a separate voice, as on a real drum.

For a kit, put several instances in a drum rack: one per pad in Bitwig's
Drum Machine, or several tracks in a Logic track stack.

## Quick start

1. Put Membrane on an instrument track.
2. Play a note. With the default settings you hear a 30 cm drum (15 cm
   radius) struck by a felt mallet. Velocity sets how hard it is hit.
3. Turn **Size** and **Tension** while it rings and hear the pitch bend, as
   when you press on a real drum head.
4. Try **Strike Position**: near the centre sounds deep and round, near the
   edge thin and ringing.

By default every key plays the same drum, which is what a drum pad wants.
To play it melodically, turn **Key Tracking** up to 100%.

## How the sound is made

- **The head** is the vibrating membrane. Size, Tension, Decay, HF Damping,
  Stiffness and Stretch describe it. Or it is a metal plate, described by
  Size, its metal and thickness, Plate Decay, HF Damping, how it is held
  and how much it swells.
- **The mallet** hits it. Its hardness, mass and speed shape the attack.
- **Or a bow** rubs it, for as long as you hold the key, like a friction
  drum. Exciter chooses the mallet, the bow, or both.
- **Two pickups** listen to the head at two points, one for each channel.
  That is where the stereo comes from.
- **Things on and around the head** change how it moves: air sealed in a
  shell under it, a marble resting on it, and an actuator (a voice coil) you
  can drive with audio.

## Parameters

Parameters marked **next hit** are read when a note arrives and leave a
ringing drum alone. All others apply at once, even to a ringing drum.

### Head

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Size | 5–30 cm (radius) | 15 cm | Bigger is lower and fuller. |
| Tension | 50–300 m/s | 100 m/s | How tight the head is, as the speed waves cross it. Higher is higher in pitch. |
| Decay | 0.025–5 s | 0.75 s | How long it rings: the time to fall by 60 dB. |
| HF Damping | 0–10 | 1 | How much faster high overtones die than low ones. Higher sounds duller and softer. |
| Stiffness | 0–2 m²/s | 0 | Bending stiffness. Higher stretches the overtones apart: more metallic and bell-like. |
| Stretch | 0–100% | 0% | Hard hits raise the tension, so they start sharp and glide down. About 22% is a real Mylar head; 100% is exaggerated. See the Stretch appendix. |
| Head Type | Membrane, Plate | Membrane | A stretched drum head, or a round metal plate hung free (see Plate, below). Switch it with Membrane / Plate in the Head panel. |

### Plate

With **Head Type** set to Plate, the head is a round metal plate hung on
cords, like a gong or a bell plate. Nothing stretches it: the metal's own
stiffness makes it ring, and its edge is free. The Head panel shows the
plate's controls in place of Tension, Decay, Stiffness and Stretch:

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Size | 5–30 cm (radius) | 15 cm | Bigger is lower, by the square: twice the size is two octaves down. |
| Plate Material | Bronze, Brass, Steel, Aluminium | Bronze | The metal. Steel and aluminium ring higher than bronze and brass of the same thickness. |
| Plate Thickness | 0.5–6 mm | 1.5 mm | Thicker is higher in pitch: twice as thick, an octave up. |
| Plate Decay | 0.5–60 s | 12 s | How long it rings: the time to fall by 60 dB. |
| HF Damping | 0–10 | 1 | How much faster high overtones die than low ones. On a plate it is gentler than on a membrane, and the same for every plate: at 1 it takes a few seconds off the brightest ringing. |
| Plate Mount | Hung, Stand | Hung | How the plate is held. **Hung:** on cords, like a gong; it can swing as a whole. **Stand:** clamped at its centre, like a cymbal or a bell plate on a stand; the clamp is drawn at the centre of the picture. Choose Stand to bow it. |
| Plate Swell | 0–100% | off | The tam-tam's swell. The metal stretches as the plate bends, which carries a hit's energy from the low rings up into the high ones, so the sound grows brighter after the hit. Off: none. About 22%: as much as the real metal. 100%: a hundred times that. It costs much more CPU; see below. |

The plate's pitch is not one note but many, unevenly spaced. Hung, the
lowest is a saddle shape, two opposite edges rising while the other two
fall. On a stand the clamp adds lower rings, with the edge flapping around
the held centre. Beside
the picture, the window shows the plate's size, metal and thickness and
about where its lowest ring is. Notes move the plate's pitch as they move a
membrane's (Key Tracking, bends, MPE), by making it stiffer or softer.

A plate has no air under it, no shell and no bottom head: those panels are
dimmed, and their settings are kept for when you switch back. The mallet,
bow, actuator, marble and snares all work on a plate. To bow a plate, put it
on a stand: hung, the bow mostly pushes the whole plate along rather than
making it ring. See the Plate appendix.

### Mallet

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Strike Position | 0–95% of the radius | 40% | Where it hits, from the centre (0%) towards the rim. **Next hit.** |
| Mallet Hardness | 10⁶–10¹⁰ | 10⁸ | The felt's stiffness. Harder is brighter and clickier. **Next hit.** |
| Mallet Mass | 2–50 g | 10 g | Heavier mallets stay on the head longer: rounder, more body. **Next hit.** |
| Hit Speed | 0.5–10 m/s | 4 m/s | How fast a full-velocity hit arrives. Velocity scales it. **Next hit.** |

A harder or faster hit is not just louder: it is brighter, as on a real
drum.

### Pickup

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Pickup Position | 0–95% of the radius | 30% | How far from the centre the pickups listen. Near the centre, the low modes dominate; further out, more overtones. |
| Pickup Angle | 0–180° | 90° | Where round the drum the pair is centred, measured from the line the mallet strikes along. |
| Pickup Spread | 0–180° | 60° | The angle between the left and right pickups. 0 is mono. |

Pickups placed symmetrically either side of the strike line hear the same
thing, so an Angle of 0° or 180° gives mono at any spread.

### Pitch

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Key Tracking | 0–100% | 0% | How far each key moves the pitch. 100% is a semitone per key. 0% ignores the key. |
| Root Key | 0–127 | 60 (C3) | The key that sounds at the pitch Tension sets. |
| Glide | 0–2000 ms | 0 | How long a ringing head takes to slide to a new note's pitch. **Next note.** |
| Bend Range | 0–24 semitones | 2 | How far a full MIDI pitch bend moves it. |

| Size Tracking | 0–100% | 0% | Like Key Tracking, but each key plays a different size of drum: higher keys, smaller heads. It adds to Key Tracking. |

A note retunes the whole head, so with Key Tracking on, each new note bends
the tail of the last one too. MPE per-note pitch works as well. See the
Pitch appendix.

### Body

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Shell Depth | open, or up to 100 cm | open | Seals air in a shell under the head. Shallower shells raise the fundamental more, as in a kettledrum. |
| Port Size | sealed, or up to 10 cm (radius) | sealed | A hole in the shell. The air in it gives a low "boom", as in a ported kick drum. |
| Port Mic | 0–100% | 0% | Mixes in the sound coming out of the port. |

See the Body appendix.

### Shell

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Shell Mic | off, or up to 100% | off | Puts the shell in the mix: the head's pull on the rim makes the shell ring, and this is how loud it is. Raise it above 0 to have a shell at all. |
| Shell Material | Maple, Birch, Acrylic, Brass, Steel | Maple | Wood gives a short, warm body; acrylic a duller, shorter one; brass and steel ring on, like a bell. |
| Shell Thickness | 1–15 mm | 6 mm | The wall. Thicker shells ring higher. |

The shell is as deep as Shell Depth; with the drum open it is a 5 cm hoop.
Its rings follow the head's size: bigger drums, lower rings. The Body and
shell panel shows the lowest ones. Light shells (a hoop, acrylic, a big drum) move more
and come out louder than heavy or metal ones. The shell listens where the
pickups are: left and right at their angles. See the Shell appendix.

### Bottom head

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Bottom Head | Off, On | Off | A second head closing the shell's other end, as on a tom or a snare drum. It needs Shell Depth: the air inside joins the two heads. |
| Bottom Tune | −24 to +24 semitones | +2 | How it is tuned against the top head. Notes and tracking move both together. |
| Bottom Decay | 0.025–10 s | 1.5 s | How long it rings on its own, to fall by 60 dB. |
| Bottom Mic | 0–100% | 0% | Mixes in the bottom head itself, heard at the pickups' places. |

The bottom head has the top head's size, damping, stiffness and stretch.
You don't need to hear it directly to hear it: through the air it pushes
back on the top head, so the drum rings longer and its pitch moves. Tuned
close to the top head, the two beat against each other. See the Bottom head
appendix.

### Marble

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Marble Mass | none, or up to 50 g | none | Puts a ball on the head. It bounces and rattles when the drum is hit. |
| Marble Position | 0–92% of the radius | 50% | Where it sits, from the centre. |
| Marble Angle | 0–360° | 180° | Where round the drum it sits. |
| Tilt | 0–45° | 0° | Tilts the drum so the marble rolls downhill. Only the marble feels it. |
| Tilt Direction | 0–360° | 0° | Which way is downhill. |

See the Marble appendix.

### Actuator

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Actuator Drive | none, or up to 50 N | none | Mounts a voice coil on the head and sets how hard a full-scale sidechain signal pushes it. |
| Actuator Position | 0–92% of the radius | 60% | Where it sits, from the centre. |
| Actuator Angle | 0–360° | 90° | Where round the drum it sits. |
| Actuator Preload | −5 to 5 mm | 0.5 mm | Positive presses it on to the head; negative leaves a gap. |
| Actuator Resonance | 20–1000 Hz | 100 Hz | The coil's own resonance on its spring. |

The actuator plays whatever arrives at Membrane's **sidechain input**: no
note needed. In Logic, choose the source in the **Side Chain** menu at the
top of the plug-in window. In Bitwig, use the sidechain selector in the
device's header. See the Actuator appendix.

### Exciter and Bow

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Exciter | Mallet, Bow, Mallet + Bow | Mallet | What a note does: strike, bow while the key is held, or strike and then bow. |
| Bow Force | 0.1–50 N | 10 N | How hard the bow presses at full velocity or full pressure. On a plate it presses three times as hard. |
| Bow Speed | 0.01–2 m/s | 0.2 m/s | How fast it is drawn. MPE Y (slide) moves it from 0 to twice this. |
| Bow Position | 0–100% of the radius | 0% | Where it passes through the head, from the centre. 100% is the edge: a drum's rim hardly moves there, a plate's edge moves most. |
| Bow Angle | 0–360° | 0° | Where round the drum. |
| Bow Rod Mass | bare head, or up to 50 g | 5 g | A small rod fixed to the head where the bow rubs it. Heavier is lower and grittier. |
| Bow Hand | off, or 0–2 m/s | off | Your hand on the bow (see below). Off: only notes bow. Above that, the bow presses with Bow Force and draws at this speed, with no note needed. Moving the bow marker sets it; you can also automate it. |
| Bow Smoothing | off, or up to 100 ms | off | How long the bow takes to glide to a new Bow Position or Bow Angle. Off: it jumps at once, and a jump while bowing adds a click. Raise it to smooth out the steps of mouse drags or coarse automation. |

With the bow, the drum sounds for as long as you hold the key, and rings on
when you let go. Velocity sets how hard it presses. On an MPE controller, or
a keyboard with aftertouch, **pressure** takes over once you press: press
harder for more, ease off to lift the bow. **Slide** (MPE Y) sets the bow's
speed and **pitch** (MPE X) still tunes the head. See the Bow appendix.

You can also bow **with the mouse**: with Exciter on Bow or Mallet + Bow,
hold the bow's marker (B) on the head and move it. The bow presses with Bow
Force and draws as fast as you move: Bow Speed is the speed when you move it
one radius a second. Hold still and it stops; let go and it lifts. No note
is needed.

Your hand's bowing is sent to the host as **Bow Hand**, alongside Bow
Position and Bow Angle, so the host can record a mouse performance as
automation and play it back. In Logic, set the track's automation mode to
Touch or Latch before you play. If playback stops in the middle of a
recorded stroke, the bow may keep sounding: drag the bow marker and let go
to lift it.

The mouse reports its place a few dozen times a second, so moving the bow
by hand can add a faint clicky edge to the sound. Raise **Bow Smoothing**
(around 20–30 ms) to glide the bow between those steps; leave it off if
you like the edge.

### Snares

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Snare Press | off, or up to 20 N | off | How hard the wires are pressed onto the head, all together. Raise it above 0 to put snares on. Light: a loose, long sizzle. Firm: a short, crisp one. |
| Snare Strands | 4–24 | 8 | How many wires. |
| Snare Width | 2–15 cm | 7 cm | How wide the band of wires is. |
| Wire Tension | 5–100 N | 30 N | How tightly each wire is stretched. |
| Wire Decay | 0.05–2 s | 0.3 s | How long the wires ring on their own once thrown off. |
| Snare Position | −80% to 80% of the radius | 0% | Where the band sits, from the centre, across the wires. |
| Snare Angle | 0–180° | 90° | Which way the wires run, from the strike line. |
| Snares On | Top, Bottom | Bottom | Which head the wires lie on, when there is a bottom head. On the bottom head, as on a real snare drum, the air carries the hit to them. |

Snare wires are coiled wires stretched across a drum's head and pressed
against it. A hit throws them off and they slap back, many times: the buzz.
They also damp the head, so a drum with snares rings shorter. They follow
the head as notes and Size Tracking change its size. See the Snares
appendix.

### Output and Quality

| Parameter | Range | Default | What it does |
| --- | --- | --- | --- |
| Output Gain | −36 to +24 dB | 0 dB | Level. A full-velocity default hit peaks near −7 dBFS. |
| Grid Budget | 2k–60k points | 20k | A CPU limit, in the window's Settings menu. See below. |

A **safety limiter** sits at the output, always on. It keeps the peak just
under 0 dBFS, whatever the settings. Normal playing never reaches it: a
full-velocity default hit peaks near −7 dBFS. It is there for the extremes,
such as a heavy, fast mallet on a tiny head with the gain turned up. If you
hear a hit squashed flat, lower Output Gain or Hit Speed rather than relying
on it.

## CPU and Grid Budget

The simulation divides the head into a grid of points and computes each one
every sample, so CPU depends on how many points there are. Big, slack drums
need the most. **Grid Budget** caps the number of points, so it caps the CPU
use too:

- At the default of 20k, the largest, slackest drum uses about a quarter of
  one performance core on an M5 Ultra. The default drum uses about a tenth.
  Older Macs will need more.
- When a drum would need more points than the budget allows, it uses a
  coarser grid instead. That costs some of the highest overtones but keeps
  playing.
- Stiffness and Stretch each roughly double the cost of each point. The
  budget takes that into account and uses fewer points.
- A bottom head doubles the points, so with it each head gets about half
  as many.
- A plate costs about seven times as much per point, but needs far fewer
  points: the default plate takes about half the CPU of the default drum.
  Big, thin plates are the costliest, and the budget makes them coarser.
- Plate Swell makes each of the plate's points cost nearly four times as
  much, so the budget gives a swelling plate a much coarser grid,
  with less of the high shimmer. Raise Grid Budget for big swelling plates.
- Everything else counts too. Snares cost about as much as 24 points for
  each place a wire touches the head: 8 strands are about 5,000 points'
  worth, 24 strands about 15,000. The shell is about 1,000. The budget pays
  for these first and gives the heads what is left (never less than a
  quarter), so turning snares or a bottom head on can make the grid
  coarser.
- Lower the budget if you run many instances; raise it for the most
  detailed sound from big drums.

Membrane stops computing once a drum has been silent for a quarter of a
second, so idle instances cost almost nothing.

## Good to know

- **Settings apply while it rings.** Turning Size, Tension and most other
  controls changes a ringing drum immediately. Some changes make the
  simulation rebuild its grid; this happens at the exact sample and is
  inaudible in normal use.
- **The same settings always sound the same**, whatever you did before.
- **Choke** (a note choke from the host) silences the drum at once.
- **Very low or very high notes have limits.** Key Tracking can move the
  tension only so far: within two octaves of the Tension range. Size
  Tracking keeps the head between 2.5 and 60 cm. Very high pitches on a
  small drum get thin, and hard hits on a very small head get very loud.
  The safety limiter keeps them under 0 dBFS, but squashes them: lower Hit
  Speed or Output Gain for the top of the keyboard.
- **The bow is one bow.** Like the head, it plays one note at a time: the
  newest key you hold. Let that go and the bow goes back to the key still
  held before it.
- **Pitches are a fraction of a percent off equal temperament**, because the
  round head has to be drawn on a square grid.
- **Small, thick plates ring a little flat.** A plate's grid can be only so
  fine at a given sample rate, and a small, thick plate gets few points:
  about 4% flat at 25 points across, 8% at 15, more below that. The window
  shows how many points across the plate has.

## Things to try

- **Kettledrum:** Size 30 cm, Tension 150 m/s, Decay 2 s, Shell Depth 40 cm,
  Strike Position 70%. The shell lifts the fundamental into a clearer pitch.
- **Ported kick:** Size 20 cm, Tension 60 m/s, Decay 0.3 s, Shell Depth
  35 cm, Port Size 5 cm, Port Mic 50%, Strike Position 0%, Mallet Mass 40 g,
  Hit Speed 6 m/s.
- **Boing:** Tension 60 m/s, Stretch 100%, Strike Position 0%, Mallet Mass
  30 g, Hit Speed 10 m/s. Hard hits leap up in pitch and glide down.
- **Gong-like:** Stiffness 1–2 m²/s, HF Damping 0, Decay 4 s.
- **Rattle:** Marble Mass 5 g, then hit hard. Tilt it 20° and it rolls to
  the rim and rattles there.
- **Drum as a speaker:** Actuator Drive 10 N, Preload 2 mm, then send a bass
  line or a voice into the sidechain.
- **Buzz:** Actuator Preload 0.1 mm, Drive 20 N, a low sine or bass into the
  sidechain: the coil slaps the head.
- **Physical gate:** Actuator Preload −2 mm, Drive 20 N, drums into the
  sidechain. Only the loud hits reach the head.
- **Bowed drum:** Exciter Bow, then hold a note. Raise Bow Force for a
  louder, rougher tone; very light force at high speed hardly grips at all.
- **Friction drum (cuíca-like):** Exciter Bow, Size 10 cm, Tension 120 m/s,
  Bow Force 15 N, Bow Speed 0.4 m/s, Bow Rod Mass 10 g, Bend Range 12.
  Hold a note and bend it up, as a player presses the head.
- **Roar:** Exciter Bow, Size 30 cm, Tension 70 m/s, Shell Depth 40 cm,
  Bow Rod Mass 30 g, Bow Force 30 N, Bow Speed 0.6 m/s, Decay 1.5 s.
- **Bowed gong:** Exciter Bow, Stiffness 1.5 m²/s, HF Damping 0, Decay 4 s,
  Bow Position 50%. Let go and it rings on.
- **A row of drums:** Exciter Bow, Size Tracking 100%, Key Tracking 0%:
  each key bows a different size of drum.
- **Bow by hand:** Exciter Bow, then hold B on the head and draw circles:
  faster circles, louder and higher; slow ones creak.
- **Snare drum:** Size 18 cm, Tension 110 m/s, Decay 0.5 s, Shell Depth
  14 cm, Hardness 1e+09, Snare Press 4 N, Bottom Head On, Bottom Tune +5,
  Bottom Mic 30%. The wires lie on the bottom head, as on a real one.
- **Two-headed tom:** Size 18 cm, Tension 90 m/s, Shell Depth 16 cm,
  Bottom Head On. Try Bottom Tune 0 for a beating ring, then move it a
  few semitones either way.
- **Loose sizzle:** the snare drum with Snare Press 0.5 N and 16 strands.
  **Choked:** Snare Press 20 N.
- **Rattling tom:** Size 25 cm, Tension 80 m/s, Snare Press 1 N, Snare
  Width 3 cm, Snare Position 60%: a few wires near the edge.
- **Wooden tom:** Size 18 cm, Tension 90 m/s, Shell Depth 16 cm, Shell Mic
  60%, Shell Material Maple.
- **Brass snare:** the snare drum above with Shell Mic 40%, Shell Material
  Brass, Shell Thickness 1.5 mm: a metallic ring under the buzz.
- **Bell drum:** Shell Mic 100%, Shell Material Steel, Shell Thickness 3 mm,
  Shell Depth 30 cm, Decay 0.3 s: the head is short, the shell rings on.
- **Hung plate:** Head Plate, then play. The default is a 30 cm bronze plate,
  1.5 mm thick, ringing for 12 s.
- **Gong-like plate:** Head Plate, Size 25 cm, Plate Decay 20 s, Strike
  Position 0%, Mallet Mass 40 g, Hardness 1e+06: a soft, heavy beater in
  the middle of a big plate. Its lowest ring is about 21 Hz.
- **Thunder sheet:** Head Plate, Size 30 cm, Plate Material Steel, Plate
  Thickness 0.5 mm, Plate Decay 10 s, Strike Position 80%.
- **Bell plate:** Head Plate, Size 10 cm, Plate Material Steel, Plate
  Thickness 3 mm, Plate Decay 8 s, Strike Position 50%.
- **Bowed plate:** Head Plate, Plate Mount Stand, Exciter Bow, Bow
  Position 100%: bowed at the edge, as players bow a cymbal. Hold the
  note.
- **Tam-tam:** Head Plate, Size 30 cm, Plate Thickness 1 mm, Plate Decay
  20 s, Plate Swell 67%, Grid Budget 60k, then play softly: the high end
  grows for a second or two after the hit. Hit harder and it is there at
  once.
- **Rattling plate:** Head Plate, Marble Mass 5 g, then hit it.
- **Tuned plates:** Head Plate, Key Tracking 100%: each key makes the plate
  stiffer or softer.

## Appendices

These explain the more unusual parts in more depth:

- [Stretch](appendix-stretch.md)
- [Pitch, glide and bend](appendix-pitch.md)
- [The body (shell, port and port mic)](appendix-body.md)
- [The marble and tilt](appendix-marble.md)
- [The actuator](appendix-actuator.md)
- [The bow](appendix-bow.md)
- [The snares](appendix-snares.md)
- [The shell](appendix-shell.md)
- [The bottom head](appendix-bottom-head.md)
- [The plate](appendix-plate.md)
