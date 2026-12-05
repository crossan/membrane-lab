# Appendix: The body (shell, port and port mic)

## Open drum, sealed drum

With Shell Depth at "open", the head is stretched over nothing: air moves
freely on both sides, as on a frame drum or a tom with its bottom off.

Turn Shell Depth up and the head now closes a shell full of air. When the
head moves in, it squeezes that air. The pressure rises and pushes the head
back out. The trapped air behaves like a spring behind the head, working with
the head's own tension.

## Why only some notes move

The air spring responds only to how much the head changes the volume of the
shell. Some ways of vibrating do that; others don't:

- **The fundamental** bulges the whole head in and out together. It
  squeezes the air hard, so the air spring stiffens it and its pitch rises.
- **Modes that split the head into halves or quarters** push one part in
  while another part comes out. The volume hardly changes, so the air
  doesn't notice them and their pitch stays put.

So a shell shifts the fundamental against the overtones. That changes the
character of the drum, not just its pitch. Kettledrums use exactly this
effect to make their tone more musical.

## Shallow shells are stiffer

A small amount of air is a stiffer spring than a large amount: squeezing a
small volume by the same amount raises its pressure further. So a
**shallower shell raises the pitch more**:

| 15 cm head | Fundamental |
| --- | --- |
| Open | 254 Hz |
| 40 cm shell | 297 Hz |
| 10 cm shell | 388 Hz |

A very deep shell gets close to an open drum again. The volume follows the
Size control (head area × depth), so a larger head with the same depth has
more air.

## The port

Port Size cuts a round hole in the shell wall (the wall is taken as about
1 cm thick). The air in the hole is a small plug that can slide in and out.
It sits on the springy air of the shell, so it bounces: this is a Helmholtz
resonator, the same thing that makes a bottle hum when you blow across it.
It gives the drum a low **boom**, as in a ported kick drum.

- **A bigger hole** gives a higher boom. More air can move, and it moves
  more easily.
- **A deeper shell** (more air behind the plug) gives a lower boom.
- **The port loses some energy** as sound escapes, so the boom dies away
  rather than ringing forever.
- **A port nudges the fundamental up a little**, not down as you might
  expect from a hole letting pressure out. At the head's pitch the air plug
  is too heavy to follow, and it moves against the pressure rather than with
  it. The head and the boom also push each other's pitches apart: the boom
  sits lower, the head's fundamental slightly higher. With a 15 cm head and a
  30 cm shell, the fundamental is 309 Hz sealed, 314 Hz with a 4 cm port and
  320 Hz with an 8 cm port.

### Why the boom is lower than the textbook says

The textbook Helmholtz formula assumes the box has rigid walls. Here one
whole wall is the drum head, and it gives way under the pressure. A wall that
gives makes the air spring softer, and a softer spring bounces more slowly.
So the boom sits below the textbook value: for a 15 cm head, 30 cm shell and
4 cm port, 76 Hz rather than 95 Hz. The head and the port are really one
system, and turning the drum's Tension changes the boom a little as well.

## Port Mic

In a real kick drum, the sound coming out of the port is quite different from
the sound of the head: rounder and lower. Port Mic mixes that sound into
both channels, like a microphone at the port.

Its level is physical: the speed of the air in the port, scaled by the port's
size against the head's. That puts it on the same footing as the head's own
sound. At 100% it adds about 8 dB at the boom frequency on the example drum
above. A larger port gives a louder port mic, as it would on a real drum.

## Cost

The shell adds very little CPU. Without Stretch it costs about a third of a
grid point per point; with Stretch it costs nothing extra, because it shares
work Stretch already does. Grid Budget takes it into account, so turning
Shell Depth on may make the grid slightly coarser on a large drum rather than
use more CPU.

## For the curious

- The air's stiffness is ρc²/V: air density times the square of the speed
  of sound, divided by the shell's volume. Pressure is that stiffness times
  the volume the head (and port) have pushed in.
- The air is treated as one pressure throughout the shell. That holds while
  the shell is small compared with the wavelength of the sound, which is true
  for the low modes the air mostly affects. Sound bouncing around inside the
  shell (its own echoes and resonances) is not modelled.
- Like the mallet, the air is solved so that the total energy of head, air
  and port is conserved exactly when there is no damping, so no setting can
  make the drum blow up.
- The tests check the fundamental's rise against the exact theory for a
  head on an air spring (within 0.4%), and the port against the Helmholtz
  formula with a nearly rigid head (within 0.01%).
