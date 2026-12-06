# Appendix: The bow

## A bow through the head

Some drums are played by rubbing, not striking. The Brazilian cuíca has a
thin stick fixed to the middle of its head, inside the drum; the player
rubs it with a damp cloth and the head squeaks and moans. The lion's roar
and its relatives pull a rosined cord through a hole in the head and roar or
creak. The head is never hit. It is dragged along and let go, over and
over.

Membrane's bow works like these. Imagine a rosined bow drawn straight
through the head, along the way the head moves, without a hole. The bow
grips the head and drags it along until the head pulls back harder than the
grip can hold. Then it slips back, until the bow catches it again. That
grab-and-release, hundreds of times a second, is the sound. It is the same
stick and slip that makes a violin string sing.

Rosin grips harder at rest than when sliding. That's what makes stick and
slip happen at all: once the head starts to slip, the grip weakens and it
slips further. Membrane's bow has rosin's grip, strongest when stuck and
weaker the faster it slides.

## The rod

The bow rubs a small rod fixed to the head under it, like the cuíca's
stick. The rod moves with the head; the bow grips the rod.

The rod gives the bow something solid to grip. Without it, friction acts
on a single point of the simulated head, which chatters in a way that
depends on the simulation's own grid and sample rate. With the rod, the
tone is the same at 48 and 96 kHz. It also changes the sound, as a real
cuíca's stick does: the rod's weight lowers the head's pitch near it, and a
heavier rod gives a lower, grittier tone. Bow Rod Mass at "bare head"
removes it, for comparison.

The rod is fixed to the head whenever Exciter includes the bow. So with
Mallet + Bow, the mallet strikes a head with the rod on it too.

## Playing it

| Control | What it does |
| --- | --- |
| Exciter | Mallet strikes, as before. Bow bows for as long as the key is held. Mallet + Bow strikes and then bows. |
| Bow Force | How hard the bow presses at full velocity (or full pressure), in newtons. |
| Bow Speed | How fast the bow is drawn, in metres per second. |
| Bow Position | Where it passes through the head, from the centre (0%) to the rim (100%). |
| Bow Angle | Where round the drum, from the line the mallet strikes along. |
| Bow Rod Mass | The rod's weight, or "bare head" for none. |

**Hold a key** and the drum sounds; **let go** and the bow lifts within about
30 ms and the head rings on, then dies away as it would after a hit.

**Velocity** sets how hard the bow presses: velocity × Bow Force.

**Pressure** takes over once you press into the key, on an MPE controller
or a keyboard with aftertouch. From then on, pressure alone sets the force:
press harder for more, and ease right off to lift the bow while still
holding the key. On a keyboard with aftertouch, this means that once you
have pressed in, letting the pressure go fades the bow out.

**Slide** (MPE Y, sometimes called timbre or CC 74) sets the speed. In the
middle it gives Bow Speed, at the top twice that, and at the bottom the bow
stops moving.

**Pitch** (MPE X, pitch bend) tunes the head as usual, so you can bend a
bowed note as a cuíca player does by pressing on the head.

The bow plays one note at a time, the newest key you hold. Play a new key
while holding another and the bow moves to it at its velocity. Let it go
and the bow returns to the key still held.

## Force and speed

Bowing needs enough force for the speed, as on a violin:

- **Too little force** for the speed, and the bow can't grip. It just slides
  along the head, which brakes the head a little and makes almost no sound.
- **Enough force**, and it grips and lets go once each cycle: a steady tone.
- **More force**, and the bow holds on longer each cycle. The tone gets
  louder and rougher, and the pitch drops, as heavy bowing flattens a string.
  On a small test drum, the pitch went from 222 Hz at 0.5 N to 155 Hz at 8 N.

At the default Bow Speed (0.2 m/s), the default drum needs a few newtons:
2 N plays it at about −32 dBFS, 8 N at about −12 dBFS. Faster bowing needs
more force before it grips, and then it plays louder.

Pressing on, lifting and changes of pressure or slide all ease in over a few
milliseconds, so the bow never clicks.

## Cost

The bow costs no measurable CPU: it touches only a few grid points,
whatever the size of the drum.

## For the curious

- The friction falls from 0.8 times the bow's force when stuck to 0.3 when
  sliding fast. It is halfway down at a sliding speed of 0.2 m/s.
- While the head's pull is less than the strongest grip, the point under the
  bow moves exactly with the bow: true sticking, not just strong friction.
  When both sticking and slipping are possible, it keeps doing what it was
  doing. That hysteresis is what makes the grab and release clean.
- The bow, the mallet, the marble, the actuator and the air in the shell are
  all solved together each sample. Each sample, the drum's energy changes by
  exactly the work the bow does, to about one part in 10¹³ (the tests check
  this with everything on the head at once). A bow held still can only grip
  or slide, so it can only take energy out. No setting can make the drum
  blow up.
- A metal plate (Head Type Plate) is bowed best at its edge, on a stand
  (Plate Mount Stand). Hung on its cords, the bow mostly pushes the whole
  plate away rather than making it ring. A plate is much heavier than a
  head, so on a plate the bow presses three times as hard as Bow Force
  says.
