# Appendix: The marble and tilt

## A ball on the drum

Put a marble on a drum and hit the drum: the marble jumps, lands, jumps
again, and adds a buzzing, irregular rattle to the note. Membrane simulates
exactly that. The marble is a small heavy ball resting on the head, with
gravity holding it down.

| Control | What it does |
| --- | --- |
| Marble Mass | How heavy the ball is, up to 50 g. "none" takes it off the drum. A glass marble is about 5 g. |
| Marble Position | How far from the centre it sits, up to 92% of the radius. |
| Marble Angle | Where round the drum it sits, measured from the line the mallet strikes along. The default, 180°, puts it across the drum from the strike. |
| Tilt | How far the drum is tilted from flat, up to 45°. |
| Tilt Direction | Which way is downhill, measured from the strike line. |

Moving Marble Position or Marble Angle picks the marble up and puts it down
in the new place. Otherwise it stays wherever it has rolled, between notes
too.

## Why it rattles

Gravity can only pull the marble down so fast. A drum head vibrating at a
few hundred times a second moves up and down far faster than that, so even
a gentle hit is enough to throw the marble off. It flies for a moment, lands,
and is thrown again. Each landing is a tiny extra hit on the head. Because
the landings don't keep time with the drum's own vibration, they add an
uneven buzz, a little like a snare or a sitar's buzzing bridge, but looser.

What changes the rattle:

- **Harder hits** throw it more often and higher. A full-velocity hit with
  the default settings throws a 5 g marble off the head about 50 times in
  the first second. A very soft hit may leave it sitting still.
- **A heavier marble** presses harder and lands harder, but is thrown less
  easily.
- **Where it sits** matters. Near the centre the head moves most, so the
  rattle is strongest. Near the rim the head hardly moves, so it rattles
  less.
- **As the note dies away** the head slows down until it can no longer throw
  the marble, and the rattle stops before the note does.

## Why it (hardly) rolls

The marble rolls downhill. On a flat drum, though, the only slopes are the
head's own vibrations, which are tiny and change direction hundreds of times
a second, so the marble barely wanders. That is true of a real drum too.

**Tilt** changes that. Tilting the drum makes part of gravity pull the
marble along the head, towards Tilt Direction. It rolls downhill, gathering
speed as a real rolling ball does, bounces off the rim, and comes to rest
against the low side. There it carries on rattling whenever the drum is hit.
At 20° it rolls most of the way to the rim in about a second. Changing the
tilt leaves the marble where it is and lets it roll from there.

Tilt affects only the marble. The drum's own sound is the same at any angle.

## The rim

The marble can't fall off. The drum's rim (the hoop) stands above the head,
so the marble bounces back off it, keeping about half its speed. To keep its
contact patch on the head, it stays inside 92% of the radius.

## Placing it gently

When the marble is put on the drum, its weight is eased in over about 50 ms,
so putting it down doesn't make a thump. The same happens after the drum has
fallen silent and is woken by a new note.

## Cost

The marble costs no measurable CPU: it touches only a few grid points.

## For the curious

- The marble presses on the head through a Hertz contact, the standard
  model for a ball pressed against a surface: the harder it presses, the
  stiffer the contact gets. When the head moves away faster than gravity
  can follow, the contact simply lets go.
- At rest, the contact carries exactly the marble's weight (the tests check
  this to 0.02%).
- A rolling ball accelerates down a slope at 5/7 of what a sliding one
  would, because some of the energy goes into spinning it. The tilt test
  matches this to 0.02%.
- When the mallet and the marble touch the head at the same time, possibly
  with the air of a shell coupling them too, their forces are solved
  together each sample. That keeps the total energy exact while the marble
  isn't rolling. While it rolls, its contact moves between samples, which
  isn't exactly energy-conserving. A little rolling resistance keeps that on
  the safe side.
