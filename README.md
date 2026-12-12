# RicocheT3K

A low-latency mono pitch shifter for MOD devices, with STEP/FLOAT tuning and momentary glide footswitches. It covers octaves, fifths and drop tunings, and also whammy bends, dive bombs and risers with a shapeable glide curve.

<p align="center"><img src="images/face.png" alt="RicocheT3K pedal face" width="320"></p>

- **Range:** −24 to +24 semitones
- **Two modes:** always-on shifting (ACTIVE), or glide only while a footswitch is held (GLIDE)
- **Glide curve:** shape the bend from slow-start to fast-start, with a live curve display on the pedal
- **Tone crossover:** keeps pick attack and string sheen natural by leaving the top end unshifted
- **Light on CPU:** native LV2 (time-domain TD-PSOLA shifter), and the curve display is drawn in the browser, not on the unit
- **Six factory presets** and a PDF manual built in

Version **2.28**. Builds for the MOD Dwarf, Duo and Duo X.

## Files

| Path | What it is |
| --- | --- |
| [`ricochet3k.mk`](ricochet3k.mk) | The complete plugin as one build recipe for MOD's online builder: DSP code, TTL files, pedal face, presets and manual |
| [`docs/RicocheT3K-manual.pdf`](docs/RicocheT3K-manual.pdf) | The manual (also opens from "See documentation" in the plugin info) |
| [`index.html`](index.html) | Interactive guide to the Curve knob: drag Curve, Rise, Fall and Pitch, compare with a linear glide, and hear a test tone. [Open it live](https://guky667.github.io/RicocheT3K/) |
| [`images/`](images) | Pedal face and photos of the suggested Dwarf mapping |

## Install

1. Download [`ricochet3k.mk`](ricochet3k.mk).
2. Open MOD's online builder at [builder.mod.audio](https://builder.mod.audio), upload the file and build it for your unit.
3. Install the build on your device, then add **RicocheT3K** (brand: guky667) to a pedalboard.

After updating to a newer version, remove the plugin from your pedalboard and add it again, so the new face and presets load.

## Controls

| Group | Control | Range | What it does |
| --- | --- | --- | --- |
| **Shift** | Pitch | −24 to +24 st | Shift amount. In GLIDE mode, Up glides to +Pitch and Down glides to −Pitch |
| | Tone | 1–20 kHz | Crossover: below it is shifted, above it stays at the original pitch. Turn it fully up to shift everything |
| | Mix | 0–100% | Dry/shifted balance. About 50% gives a harmony |
| | Buffer | 20–60 ms | Shifter window. Shorter is tighter, longer is smoother on low notes |
| **Glide** | Rise | 0–1000 ms | Glide time while a footswitch is held |
| | Curve | −100 to +100% | Glide shape: negative starts slow, positive starts fast |
| | Fall | 0–1000 ms | Glide time back after release |
| **Switches** | Step / Float | toggle | STEP rounds to whole semitones (glides hop). FLOAT allows 0.1 st steps and smooth slides |
| | Glide / Active | toggle | ACTIVE is always shifted. GLIDE shifts only while Up or Down is held |
| | Up / Down | footswitches | Momentary glide up or down (needs GLIDE) |

The manual explains each control in detail, along with the glide curve shapes and tips for the Dwarf.

## Suggested Dwarf mapping

Two footswitch pages let you move between shifting and gliding while standing:

| Page | Knobs | Footswitches |
| --- | --- | --- |
| 1, Shift | Pitch, Tone, Mix (Buffer on the second knob page) | STEP, GLIDE |
| 2, Glide | Rise, Curve, Fall | Glide Up, Glide Down |

The left footswitch flips between the pages.

<p>
<img src="images/dwarf-page1-shift.jpg" alt="Dwarf page 1: Shift" width="32%">
<img src="images/dwarf-page1-buffer.jpg" alt="Dwarf page 1: Buffer" width="32%">
<img src="images/dwarf-page2-glide.jpg" alt="Dwarf page 2: Glide" width="32%">
</p>

## Factory presets

Octave Up · Octave Down · Fifth Up · Whammy Octave · Dive Bomb · Step Climb

Presets don't change Mix or the glide footswitches. The glide presets need Up and Down assigned to footswitches.

## Interactive glide curve guide

Try it in your browser: **https://guky667.github.io/RicocheT3K/**

Drag Curve, Rise, Fall and Pitch to see how a glide travels between pitches, compare it with a linear glide, and play a test tone that follows the same shape. The page is [`index.html`](index.html), served by GitHub Pages.

## Changelog

**2.28**
- Credits: the pitch-shifter engine is a port of the TONE3000 plugin's pitch shifter (MIT), and the glide is inspired by the DigiTech Ricochet. The TONE3000 copyright notice is now in the recipe, LICENSE and manual.
- Manual: new "Origins" paragraph. No changes to the sound, face or presets.

**2.27**
- Performance update: the splice search uses about half the CPU on average, and the heaviest blocks are 2 to 3.5x lighter, which helps most at 64-frame buffer sizes.
- The sound is unchanged: the splice points are identical to 2.26.
- Manual: version 2.27, plus a "CPU and latency" note.

**2.26**
- Glide controls (Rise, Curve, Fall) and the Up/Down footswitches dim when the Glide toggle is set to Active. The 2.25 dimming never showed in mod-ui.
- The Up/Down LEDs light only in Glide mode.

**2.24**
- The plugin settings (mapping) panel uses the page colours for its groups: Shift is red, Glide is yellow, Switches are grey.
- Face: STEP/FLOAT labels are red. GLIDE/ACTIVE shows red for Active and yellow for Glide. The Up/Down footswitches and their LEDs are yellow.

**2.23**
- In STEP mode the face shows Pitch as a whole number.
- Control groups are colour-coded to match the Dwarf pages: Shift is red, Glide is yellow, Switches are grey.
- Manual: consistent naming for the toggles, and colour-coded groups.

**2.22**
- Rocker switch art now matches the active setting.

**2.21**
- Taller face so labels never touch the separators. Footswitches are now labelled Up and Down.
- Manual: added a suggested Dwarf mapping section.

**2.20**
- New layout in three groups: Shift (Pitch, Tone, Mix, Buffer), Glide (Rise, Curve, Fall) and Switches (STEP, GLIDE, Up, Down). The same order is used on the face and in the Dwarf's settings.
- STEP/FLOAT and GLIDE/ACTIVE are now rocker switches.

**2.19**
- Plugin ID changed to `urn:guky667:ricochet3k`. MOD treats it as a new plugin, so re-add it to pedalboards. Presets saved on earlier versions don't carry over.
- Credits updated.

**2.18**
- Six factory presets and a built-in PDF manual.

**2.16–2.17**
- Glide curve window on the pedal face.

The sound is unchanged since 2.15. Version 2.27 made the engine faster without changing its output.

## Credits

Made by **guky667**, with **Gemini** and **Claude**.

- **Pitch-shifter engine:** a direct port of the pitch shifter in the [TONE3000 plugin](https://github.com/tone-3000/tone3000-plugin) (MIT, © 2026 TONE3000), optimised by Claude.
- **Glide:** inspired by the DigiTech Ricochet. Ricochet + TONE3000 = **RicocheT3K**.

RicocheT3K is an independent project, not affiliated with or endorsed by TONE3000 or DigiTech. TONE3000, DigiTech and Ricochet are trademarks of their respective owners.

Built with the [MOD plugin playbook](https://github.com/Kiwooky/MOD-plugin-playbook) (MIT) and MOD's [plugin cookbook](https://github.com/mod-audio/mod-plugin-cookbook) (MIT, © 2026 MOD Audio Limited). The recipe fetches [DPF](https://github.com/DISTRHO/DPF) (ISC) at build time.

## License

MIT. See [`LICENSE`](LICENSE).
