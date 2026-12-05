# Appendix: Stretch

## What it does

A drum head is a thin sheet pulled tight over a rim. When you hit it, it
bulges, and a bulging sheet has more area than a flat one. Stretching it that
little bit more raises its tension, and higher tension means higher pitch. As
the hit dies away the head flattens, the extra tension goes, and the pitch
settles. So a hard hit starts sharp and glides down. A soft hit hardly bulges,
so it hardly bends.

The Stretch control sets how strongly the tension responds to the bulge:

| Stretch | What it is like |
| --- | --- |
| 0% | No stretch. Every hit has the same pitch, however hard. |
| about 22% | A real Mylar drum head. Only a slack head hit hard bends audibly: about 1.5% sharp, for the first tenth of a second. At normal tension you will not hear it. |
| 100% | 100 times Mylar. A hard hit leaps up to about a tritone sharp and glides down over about 0.4 s. A soft hit still bends only a little. |

The knob is curved so that the realistic range gets a good part of its travel.

## Why the pitch rise has a ceiling

Left alone, the effect can grow without bound. Hit a small, slack head hard
enough and the bulge would multiply its tension a hundredfold, sending the
pitch up by octaves. So the extra tension levels off smoothly: it follows the
real stretch for small bulges, then flattens out at twice the resting tension.
At most, then, the pitch rises by √2 (about a tritone). Push past the ceiling
and the drum sits there briefly before gliding down, which is the "leap" you
hear at high settings.

## Why turning it on changes the grid

The drum is simulated on a grid of points. How fine that grid can be depends
on how fast waves travel across the head: faster waves need bigger spacing,
or the simulation cannot keep up with them within one sample.

Stretch makes waves travel faster during a hard hit. If the grid were built
only for the resting tension, the simulation would still never blow up (the
method guarantees that), but the stretch would silently drain away into the
grid's finest ripples within a few samples, and the glide would vanish. So
with Stretch on, the grid is built for the fastest the waves can go, at the
ceiling. That is why the ceiling exists at all, and why turning Stretch on
from 0% rebuilds the grid.

This has two side effects:

- **Brightness.** On a drum whose grid is not already limited by Grid Budget
  (the default drum, for example), the grid has half as many points with
  Stretch on. The highest frequency the drum can make is then about half of
  Nyquist: around 12 kHz at 48 kHz. Felt mallets put little energy up there,
  so you may not notice.
- **CPU.** Each point costs about twice as much with Stretch on, but there are
  about half as many, so the CPU load stays about the same. Grid Budget
  counts Stretch as one extra point's cost, as it does for Stiffness.

## How it is computed (for the curious)

Averaged over the head, the bulge adds to the square of the wave speed:

  c² = c₀² + L·tanh(βS / L)

- S is the bulge: the sum of the squared slope over the whole head.
- β comes from the material: its stiffness divided by its density, and by the
  head's area. It is about 5.2 × 10⁶ m²/s² for Mylar, before dividing by
  the area.
- L is the ceiling: the stretch limit times c₀².

For small bulges this is just c₀² + βS, the textbook model of tension
modulation.

Because the tension is one number for the whole head, the method needs only
one extra number per time step (a "scalar auxiliary variable"). That number
is solved exactly each sample. The total energy, stretch included, is
conserved exactly when there is no damping, and with damping it only ever
falls. This is why no setting can make the drum blow up.

The tests check:

- Energy is conserved to about one part in 10¹³.
- The scheme's stretch energy matches the head's actual shape within 0.01%,
  even on a slack head hit far past the ceiling.
- A large swing of the lowest mode rises in pitch by 1.89%, against 1.92%
  predicted by theory (the Duffing oscillator).
