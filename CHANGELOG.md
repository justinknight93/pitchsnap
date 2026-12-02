# Changelog

All notable changes to Pitch Snap.

## 1.2.0

### Added

- **Input (SHIFT + knob 3).** Choose which channel Pitch Snap listens to and plays:
  - **Merge** (default), **Left** or **Right** pick where the pitch is read from. Both channels are still retuned. Use Left or Right when the two sides of a stereo sample carry different parts.
  - **L Mono** and **R Mono** keep only that channel. It's tuned and sent to both outputs, and the other channel is dropped. Handy for a stereo sample with the vocal on one side.
  - Switching modes crossfades over about 20 ms, so it doesn't click.

### Fixed

- **No tuning on recordings with low-frequency noise.** Mains hum, wind and handling rumble (common on phone and field recordings) could swamp the pitch detector so nothing got tuned. The detector now filters out everything below 100 Hz. This only affects what the plugin listens to, not what you hear.
- **No tuning on some stereo samples.** Pitch was read from the left and right channels added together. On stereo samples whose channels are out of phase (common with wide stereo effects), the two cancel out, the plugin heard nothing, and no tuning happened. Merge now spots this and listens to the louder channel instead.

## 1.1.0

This release is about sound quality. If you heard pops or little glitches in 1.0.0, this update fixes them.

### Fixed

- **Popping and clicking.** Pitch Snap rebuilds your audio to retune it. In 1.0.0 that rebuild was slightly imperfect: every so often it dropped or repeated one cycle of the waveform, which you heard as a pop. The rebuild has been rewritten. When a note doesn't need correcting, it now passes through untouched, apart from the plugin's fixed delay. That includes when Threshold is at 100 % or a note is already in tune.
- **Warbling when using Threshold.** The tune-or-don't-tune decision used to be made on the instantaneous pitch. Natural vibrato crossed the threshold several times a second and switched the correction on and off, causing a fast warble. The decision is now made on each note's average pitch, so in-tune notes keep their natural vibrato. When a note does cross the threshold, the correction fades in or out over about 50 ms instead of jumping.
- **Notes occasionally retuned to the wrong pitch.** On voices with a strong 2nd or 3rd harmonic (common with "ah" and "oh" vowels), the pitch detector could mistake the harmonic for the note and retune by the wrong amount. It now checks for this. A sudden jump of more than 4 semitones also has to last about 13 ms before the plugin believes it.
- **Clicks when pulling notes down.** A bug made the plugin's internal delay creep up while correcting flat-going notes until it reset with a click. Fixed.
- **Slightly off results on high notes.** Notes above roughly 440 Hz are now measured more precisely, so they land within a cent of the target instead of up to 7 cents off.

### Improved

- **About 5× less CPU use.** The pitch detector now does a small, even amount of work every sample instead of a burst every few milliseconds. Every audio block is the same weight, which matters most on smaller MPCs like the MPC Sample.
- **Steady volume across all Formant settings.** Moving the Formant knob no longer changes the level.

### For developers

- New build option `PITCHSNAP_NO_FORMANT` turns off formant shifting, for troubleshooting. It's off by default and doesn't affect normal builds:

  ```
  python tools/build.py plugins/<your folder> --define PITCHSNAP_NO_FORMANT=1
  ```

## 1.0.0

First release.

- Real-time auto-tune for vocals and other single-note sources.
- **Key:** all 12 keys.
- **Scale:** 18 scales. They are Chromatic, Major, Minor, Harmonic Minor, Melodic Minor, Major and Minor Pentatonic, Blues, Dorian, Phrygian, Lydian, Mixolydian, Locrian, Phrygian Dominant, Double Harmonic, Hirajoshi, Whole Tone and Diminished.
- **Formant:** shift the character of the voice up or down by up to 12 semitones without changing the pitch.
- **Threshold:** sets how far out of tune a note must be before it's corrected. 0 % tunes everything, 100 % tunes nothing.
- **Speed:** from instant snap (the classic robotic effect) to a slow, natural glide.
- MPC Sample knob layout:

  | Knob | Normal | SHIFT held |
  |---|---|---|
  | 1 | Scale | Thresh |
  | 2 | Key | Speed |
  | 3 | Formant | unassigned |

- Also runs on the other MPC standalones (MPC OS 3.10.1 or later), with a touchscreen page.
