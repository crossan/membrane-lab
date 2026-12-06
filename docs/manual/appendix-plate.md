# Appendix: The plate

## What a plate is

A drum head rings because it is stretched: the tension pulls it back
flat. A metal plate has no tension. It rings because metal resists
bending, the way a ruler springs back when you flex it. That changes how it
sounds:

- **Its rings are not evenly spaced.** A drum's overtones are bunched; a
  plate's spread further and further apart the higher they go, and there
  are many of them. That is why gongs, bell plates and thunder sheets
  sound metallic rather than drum-like.
- **Its edge is free.** A drum head is held at its rim; a plate hangs on
  cords and its edge moves most of all. Its lowest ring is a saddle: two
  opposite edges rise while the other two fall. The next one has the
  middle and the edge moving against each other.
- **It rings for a long time.** Metal loses very little energy, so a plate
  can ring for tens of seconds.

## Hung or on a stand

**Plate Mount** chooses how the plate is held:

- **Hung:** on cords, like a gong. The cords let it swing slowly as a whole
  (about twice a second) without holding its edge. The picture leaves that
  swing out and shows only the ringing.
- **Stand:** clamped at its centre, like a cymbal or a bell plate on a
  stand. A small disc in the middle (an eighth of the radius) is held
  still; the picture draws it. The clamp adds rings the hung plate doesn't
  have, with the edge flapping up and down around the held centre, so a
  plate on a stand rings lower: its lowest ring is about two thirds of the
  hung plate's.

The stand is also what makes the plate bowable. A bow grips the plate and
pulls it along; hung, the whole plate simply moves with it, a few
centimetres each second, and hardly rings. Clamped, it can't follow, so the
bow has to set it ringing: about 17 dB more at the edge.

## Pitch: size, metal and thickness

A plate's pitch depends on its size, its metal and its thickness:

- **Size:** twice the size is two octaves lower. A plate's pitch falls with
  the square of its size, faster than a drum's.
- **Thickness:** twice as thick is an octave higher. Thicker metal is
  stiffer for its weight.
- **Metal:** steel and aluminium ring about half an octave higher than
  bronze and brass of the same thickness. Bronze and brass are the
  traditional gong and cymbal metals.

The window shows about where the lowest ring is for the plate as it is now.
Notes change the plate's stiffness, so Key Tracking, bends and MPE pitch
move all its rings together, as they move a drum's.

## How long it rings

**Plate Decay** is how long the plate takes to fall by 60 dB. **HF
Damping** makes its higher rings die sooner than its low ones. On a plate
it works more gently than on a membrane, and in the same way on every
plate, whatever its size or thickness: the loss grows with each ring's
pitch, so the high shimmer fades first and the low hum lasts.

## No shell, no air

A plate has no shell, no air underneath and no bottom head. With Head set
to Plate, those panels are dimmed; their settings are kept and come back
when you switch to Membrane.

Everything else still plays it. The mallet hits it: a soft, heavy beater
stays on the metal longer, so it sets off fewer of the high rings. The bow, at the edge of
a plate on a stand, makes it sing as long as you hold the note, as players
bow a cymbal. A plate is much heavier than a drum head, so on a plate the bow
presses three times as hard as Bow Force says: the default 10 N is enough
to make it sing. Bow Position 100% is the edge. The bow touches the grid point
nearest it, so on a coarse plate grid the last few percent all land on the
same edge point. The actuator drives it with audio, the marble rattles on it and
the snares buzz against it.

## The grid and the CPU

The plate is computed on a grid of points like the membrane, but each point
costs about seven times as much, because bending is more work to compute
than stretching. A plate needs fewer points, though: the stiffer it is, the
coarser its grid has to be at a given sample rate. The default plate takes
about half the CPU of the default drum.

That limit means a small, thick plate gets only a few points across, and
then it rings a little flat and with fewer overtones: about 4% flat with 25
points across, 8% with 15, more below that. The window shows the number of
points across. Big, thin plates get many points and cost the most; Grid
Budget keeps them within the CPU you set.

## Swell

A real tam-tam does more than ring: after a hit its sound swells and
brightens for a second or two, as the energy spreads from the low rings to
the high ones. That comes from the metal stretching as it bends. A bent
plate's middle gets a little longer, like a sheet pulled over a bump, and
that pull couples the rings together, so energy flows between them, mostly
upwards.

**Plate Swell** sets how strongly the metal stretches. Off, the plate's
rings stay as they were struck. At about 22% it stretches as much as the
real metal does; above that it is exaggerated, up to a hundred times at
100%. The harder the hit, the more it swells: a gentle tap hardly stretches
the plate, a hard one brings the high end up at once. With strong swell
even a soft hit blooms slowly. On the heaviest, hardest hits at the very
top of the range, the swell is held back a little: the plate stays calmer
than the setting asks, rather than becoming unstable.

The stretch is computed as a second field over the whole plate every
sample, which costs about two and a half times as much as the plate itself. Grid
Budget accounts for it, so a swelling plate gets a coarser grid and loses
some of its highest shimmer. For a big swelling plate, raise Grid Budget.
