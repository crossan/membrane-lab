# Appendix: Pitch, glide and bend

## One drum, tuned by its tension

A real drum has one head. To change its note you tighten or loosen it, and
if you do that while it rings, the ringing bends with it. Membrane works the
same way. There is one head per instance, and a note does two things at the
same moment:

1. it sets the head's tension to that note's pitch, and
2. it hits the head with the mallet.

So a note played while the drum still rings changes the pitch of the ringing
as well as starting a new hit. That is what a single drum would do, and it
is what makes legato playing interesting: each note bends the tail of the one
before it.

For several independent drums, use several instances (for example, in
Bitwig's Drum Machine).

## The controls

| Control | What it does |
| --- | --- |
| Key Tracking | How far each key moves the pitch. 100% is a semitone per key, so the keyboard plays in tune. 50% is a quarter tone per key. 0% (the default) ignores the key: every note plays the same drum, which is what a Drum Machine pad wants. |
| Root Key | The key that sounds at the pitch the Tension control sets. Default 60 (C3 in Bitwig). Keys above it raise the tension, keys below lower it. |
| Glide | How long a ringing head takes to slide to a new note's pitch, up to 2 seconds. At 0, the ring jumps to the new pitch as the mallet lands. |
| Bend Range | How far a full MIDI pitch bend moves the pitch, up to 24 semitones. |
| Size Tracking | Like Key Tracking, but by changing the head's size: higher keys play smaller drums. It adds to Key Tracking. |

Per-note tuning from an MPE controller (or any CLAP host that sends tuning
expressions) moves the pitch too. Pitch bend and tuning add to the note's
pitch. They apply to the ringing head straight away, without glide, so a
bend can drag a decaying drum up or down. Each new note's own tuning starts
again from zero.

## Tighter or smaller?

A smaller drum and a tighter drum can sound the same note, but they are not
the same drum. Key Tracking keeps the size and tightens the head. Size
Tracking keeps the tension and shrinks the head, like a row of bongos or
tom-toms. A smaller head is lighter, so the mallet, the marble, the bow's
rod and the air in the shell all weigh on it more, and they colour high
notes more strongly. Use either, or both: at 50% each, each key is still a
semitone.

Size Tracking keeps the head between 2.5 and 60 cm across the radius. It
doesn't glide: a new key gives a new size at once. MPE pitch and pitch bend
still move the tension, so you can bend a note from any size of drum.

## How glide behaves

- The slide is even in musical terms: the same number of semitones each
  millisecond, so a slide sounds steady rather than fast-then-slow.
- Glide only happens on a head that is still ringing. On a silent head
  there is nothing to slide, so the new note simply starts at its pitch.
- Glide takes effect from the next note: changing it does not alter a slide
  already under way.
- A new hit lands during the slide. The mallet strikes a head that is still
  moving towards its new pitch, much like hitting a drum while someone turns
  its tuning key.
- Key Tracking and Root Key take effect at once and never glide, because they
  are settings, not notes.

## Limits

The pitch comes from how fast waves cross the head. Very low notes mean very
slow waves, which need a very fine grid. Very high notes mean waves so fast
that the grid has only a few points across the drum. To keep the drum
playable, the wave speed stays within two octaves of the Tension control's
range: 12.5 to 1200 m/s.

- **Low notes** on a large head need more points than the Grid Budget allows.
  The drum then uses a coarser grid, which dulls the highest overtones but
  still plays.
- **High notes** on a small head can leave the grid with only a handful of
  points. The tone gets thin, and at the extreme the drum is silent.

Pitches also come out a fraction of a percent off exact equal temperament.
The round rim has to be drawn on a square grid, and its staircase shape
changes slightly as the grid changes. An octave measures 1.993 rather than 2.

## Behind the scenes

The drum is simulated on a grid of points, and the right grid depends on the
pitch: higher tension needs a coarser grid. Changing tension within a grid
is almost free, but changing the grid itself means moving the vibration onto
a new set of points.

During a glide, Membrane builds the grid once, for the highest pitch the
slide will reach. It then retunes in place every 32 samples (about 0.7 ms at
48 kHz): steps far too small to hear. When the slide ends, the drum settles
on the grid it would always use for that note. The same settings therefore
always give the same sound, whatever happened before. A glide costs no more
CPU than a held note.

When a note arrives together with something that changes the grid, such as
an MPE tuning message right after the note, the change is applied first and
the hit is made on the new grid. If the change comes later, while the mallet
is still pressing into the head (up to about 8 ms), it waits until the
mallet leaves, so a hit is never cut short.
