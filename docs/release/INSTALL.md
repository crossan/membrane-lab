# Membrane: installing and testing

Version {{VERSION}}

Thanks for testing Membrane! This is an early test build. Please tell me
about anything that sounds wrong, crashes, or is confusing.

## New in this version

- **A plate on a stand.** The plate has a new **Mount** knob: **Hung** (on
  cords, like a gong, as before) or **Stand** (clamped at its centre, like
  a cymbal). The clamp is drawn in the middle of the picture. A plate on a
  stand rings lower and differently from a hung one.
- **Bowing a plate works much better on a stand.** Hung, the bow mostly
  pushed the whole plate along instead of making it ring, which is why it
  was hard to get much sound. On a stand, bowed at the edge with Bow Force
  around 30 N, it sings. Try the "Bowed plate" in the manual's Things to
  try.
- **Bow Position now reaches the edge (100%)**, where a plate moves most.

Version 0.7.0 brought the metal plate; 0.6.0 the bottom head, snares
underneath it and a Grid Budget that counts everything; 0.5.0 the ringing
shell and the bigger window; 0.4.0 the snares, bowing with the mouse and the
moving head in Logic; 0.3.0 the window; 0.2.0 the bow, Size Tracking and the
safety limiter. The manual covers them all.

If you installed an earlier version, follow "Updating" below.

## What you need

- A Mac with Apple Silicon (M1 or later). Intel Macs are not supported.
- macOS 13 Ventura or later.
- Logic Pro, which uses the Audio Unit version (`Membrane.component`), or a
  host that loads CLAP plugins (`Membrane.clap`). Membrane is developed in
  Bitwig Studio and has been tried in Logic, side chain included. You're
  its first real Logic user, so your reports from Logic are especially
  welcome.

## Installing

1. Unzip the download. You get a folder with `Membrane.component` (the Audio
   Unit, for Logic), `Membrane.clap` (for CLAP hosts such as Bitwig), this
   guide and the manual. Install the one your host uses, or both.
2. In Finder, choose **Go > Go to Folder…** (Shift-Command-G) and enter:

   ```
   ~/Library/Audio/Plug-Ins/
   ```

3. Drag each file into its folder there:
   - `Membrane.component` into `Components`;
   - `Membrane.clap` into `CLAP`. If there is no `CLAP` folder, create one.
4. **Let macOS load it.** This test build isn't notarised by Apple, so macOS
   would refuse to load it. To allow it, open **Terminal** (in
   Applications > Utilities) and paste this line, then press Return:

   ```
   xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/Components/Membrane.component ~/Library/Audio/Plug-Ins/CLAP/Membrane.clap
   ```

   It prints nothing when it works (or a "No such file" line for a version
   you didn't install, which is fine). This removes the "downloaded from the
   internet" mark from Membrane only.
5. Start your host, or rescan plugins if it is already running.
   - **Logic:** Logic checks new Audio Units when it starts. Membrane then
     appears in a software instrument track's Instrument slot under
     **AU Instruments > membrane-lab > Membrane**.
   - **Bitwig:** Membrane appears in the browser as an instrument from
     "membrane-lab".

If your host says Membrane failed to load, check step 4 first, then that it
is directly in the right folder, not in a subfolder. In Logic, open
**Logic Pro > Settings > Plug-in Manager**, find Membrane, and click
**Reset & Rescan Selection**.

## Updating

To install a newer build, quit your host, replace the files, and repeat
step 4. Logic checks the new version when it next starts.

## Uninstalling

Delete `Membrane.component` from `~/Library/Audio/Plug-Ins/Components/` and
`Membrane.clap` from `~/Library/Audio/Plug-Ins/CLAP/`.

## Getting started

Open `Manual.html` in your browser. "Quick start" gets you a sound in a
minute, and "Things to try" has some starting points. "The window"
explains Membrane's window: you can drag things around on the drum head.

To try the actuator, set **Actuator Drive** above "none", then send audio to
Membrane's sidechain input. In Logic, choose the source in the **Side Chain**
menu at the top of Membrane's plug-in window. In Bitwig, it's the sidechain
selector in the device's header.

To try the bow, set **Exciter** to **Bow** and hold a note: the drum sounds
for as long as you hold it. On an MPE controller, pressure sets how hard the
bow presses and sliding your finger up and down sets its speed. Or drag the
bow's marker (B) around the head.

To try the snares, raise **Snare Press** to about 4 N and play.

## What would help most

- **Anything that breaks:** crashes, silence when there should be sound,
  sudden loud bursts, clicks, or a drum that never stops.
- **CPU:** how many instances you could run before trouble, and on which
  Mac. Lowering **Grid Budget** (in the window's **Settings** menu) reduces
  CPU; tell me if you needed to.
- **Sound:** settings that sound great, and settings that sound wrong or
  unlike a drum when they shouldn't.
- **Controls:** anything whose name, range or behaviour was confusing, and
  what you missed.

When something goes wrong, please send:

- your Mac model and macOS version;
- your host and its version;
- what you did, and the settings, ideally as a saved preset or a small
  project.
