# Appendix: The actuator

## A speaker pressed against the drum

A loudspeaker's voice coil is a small, light coil on a springy suspension.
Feed it audio and it pushes back and forth. Press one against a drum head and
the head plays whatever you feed it, coloured by the drum's own resonances.
Ease it back a little and it no longer stays on the head: it gets thrown off
and slaps back, buzzing and rattling. Pull it back further and only the loudest
moments of the sound reach the head at all.

Membrane's actuator is that coil. Whatever plays into the plugin's
**sidechain input** drives it. Left and right are added together, so it
gets one signal.

| Control | What it does |
| --- | --- |
| Actuator Drive | How hard the coil pushes for a full-scale signal, in newtons, up to 50 N. "none" removes the actuator. |
| Actuator Position | How far from the centre it sits, up to 92% of the radius. |
| Actuator Angle | Where round the drum it sits, measured from the line the mallet strikes along. |
| Actuator Preload | How far its spring would push the tip past the head's surface, in mm. Positive presses it on; negative holds it off with a gap. |
| Actuator Resonance | The coil's own resonance on its spring. |

No note is needed. Sound on the sidechain wakes the drum on its own. You can
still play notes as well, and the mallet and the actuator then share the head.

In Logic, choose the source in the **Side Chain** menu at the top of the
plug-in window. In Bitwig, use the sidechain selector in the device's header.

## Three ways to play it

**Pressed on** (Preload of a millimetre or more). The tip stays on the head
and pushes it in step with the signal. The head works like a speaker cone with
strong, ringing resonances of its own: frequencies near the drum's modes come
through loud and sustained; others come through weaker. Feed it a bass line,
a voice or noise and you hear it "through" the drum.

**Slapping** (Preload a fraction of a millimetre, Drive up). When the coil
pulls back harder than the preload presses it on, the tip leaves the head.
On the way back it hits the head, a small strike each cycle. A steady low
tone becomes a buzzing, gritty rattle. Pushed further, the hits stop keeping
time and turn irregular, like a loose snare.

**Held off** (negative Preload). Now there is a gap. Quiet sound moves the
coil but never closes the gap, so the head stays silent. Loud peaks reach
across and strike the head. It acts like a gate made of physics: drum hits,
transients and loud notes from the sidechain get through as strikes.

## How much drive is enough?

Below its resonance, the coil moves about as far as its spring lets the
force push it. At the default 100 Hz resonance, each newton moves it about
a quarter of a millimetre. That gives a rough guide:

- **To leave the head**, the drive must beat the preload. With the default
  0.5 mm preload, that takes about 2 N. With Drive at 10 N, the coil starts
  to slap once the sidechain gets above about a fifth of full scale (about
  −14 dBFS).
- **To cross a gap**, the coil has to travel the gap. A 2 mm gap takes about
  8 N, so with Drive at 10 N only signals near full scale reach the head.

These are rough figures. The head gives way as it is pushed, and the coil's
own resonance boosts frequencies near it.

## Resonance

Resonance is the coil on its suspension, like the low resonance of a
loudspeaker:

- **Below it**, the coil follows the signal's force closely.
- **Near it**, the coil swings further than the force alone would push it.
- **Above it**, the coil's mass holds it back, and the higher the frequency,
  the less it moves. Highs reach the head more weakly.

A higher Resonance also means a stiffer spring. The same preload then presses
harder, and the coil travels less for each newton. So raising Resonance makes
it harder to make the actuator slap or to cross a gap. A low Resonance gives
a soft, floppy coil that leaves the head easily.

## Gentle changes

When the actuator is placed on the head, or the drum wakes up, the preload
eases in over about 50 ms. Turning Preload eases it to the new value the same
way. Even turning it all the way up at once makes only a soft push, 35 dB
below a default hit. Moving Position or Angle lifts the actuator and puts it
down in the new place.

Turning Preload while it plays can still change the sound abruptly, because
it can move the coil from slapping to pressed on, or the other way. That is
the instrument, not a click.

## Cost

The actuator costs little CPU: it touches only a few grid points, whatever
the size of the drum.

## For the curious

- The coil is a 10 g mass on a spring with damping (Q = 1). The coil's force
  is applied to it each sample.
- The tip touches the head through a Hertz contact, like the marble's, and
  is about 1.5 cm across. Like the mallet's felt, it pushes only while pressed
  in, so it can leave and return.
- The mallet, the marble, the actuator and the air in the shell are solved
  together each sample. Without damping and drive, the total energy of
  everything is conserved to about one part in 10¹² (the tests check this
  with all of them on the head at once), so no setting can make the drum blow
  up.
- Building it showed up a rounding problem shared by all the contacts. When
  something presses steadily on the head, the contact's force came from the
  difference of two nearly equal numbers and lost most of its precision. It
  is now computed in a way that keeps it. The effect was tiny, but it could
  let energy creep upwards.
- The tests check that pressed on, a 200 Hz drive plays the head at exactly
  200 Hz and the coil never leaves. Pressed lightly and driven hard at 80 Hz,
  it leaves and slaps back once a cycle. With a gap and no drive, it never
  touches the head.
