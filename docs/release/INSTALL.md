# Membrane: installing and testing

Version {{VERSION}}

Thanks for testing Membrane! This is an early test build. Please tell me
about anything that sounds wrong, crashes, or is confusing.

## What you need

- A Mac with Apple Silicon (M1 or later). Intel Macs are not supported.
- macOS 13 Ventura or later.
- A host that loads CLAP plugins. Membrane is developed in Bitwig Studio;
  other CLAP hosts (such as REAPER) should work but have not been tried.

## Installing

1. Unzip the download. You get a folder with `Membrane.clap`, this guide and
   the manual.
2. In Finder, choose **Go > Go to Folder…** (Shift-Command-G) and enter:

   ```
   ~/Library/Audio/Plug-Ins/
   ```

   If there is no folder called `CLAP` in it, create one.
3. Drag `Membrane.clap` into that `CLAP` folder.
4. **Let macOS load it.** This test build isn't notarised by Apple, so macOS
   would refuse to load it. To allow it, open **Terminal** (in
   Applications > Utilities) and paste this line, then press Return:

   ```
   xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/CLAP/Membrane.clap
   ```

   It prints nothing when it works. This removes the "downloaded from the
   internet" mark from Membrane only.
5. Start your host, or rescan plugins if it is already running. In Bitwig,
   Membrane then appears in the browser as an instrument from
   "membrane-lab".

If your host says Membrane failed to load, check step 4 first, then that it
is in the `CLAP` folder itself, not in a subfolder.

## Updating

To install a newer build, quit your host, replace `Membrane.clap` in the
`CLAP` folder, and repeat step 4.

## Uninstalling

Delete `Membrane.clap` from `~/Library/Audio/Plug-Ins/CLAP/`.

## Getting started

Open `Manual.html` in your browser. "Quick start" gets you a sound in a
minute, and "Things to try" has some starting points. There is no editor
window yet: your host shows Membrane's controls as a list of parameters.

To try the actuator, set **Actuator Drive** above "none", then send audio to
Membrane's sidechain input. In Bitwig, that's the sidechain selector in the
device's header.

## What would help most

- **Anything that breaks:** crashes, silence when there should be sound,
  sudden loud bursts, clicks, or a drum that never stops.
- **CPU:** how many instances you could run before trouble, and on which
  Mac. Lowering **Grid Budget** reduces CPU; tell me if you needed to.
- **Sound:** settings that sound great, and settings that sound wrong or
  unlike a drum when they shouldn't.
- **Controls:** anything whose name, range or behaviour was confusing, and
  what you missed.

When something goes wrong, please send:

- your Mac model and macOS version;
- your host and its version;
- what you did, and the settings, ideally as a saved preset or a small
  project.
