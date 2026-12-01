# Pitch Snap

A real-time auto-tune insert effect for Akai MPC standalones and the MPC Sample (as Knob FX), by Justin Knight.

It detects the pitch of a monophonic source (vocals, a lead synth, a bass line), works out the nearest note in the chosen key and scale, and retunes the audio to that note. Formants (the "vowel" character of a voice) are preserved and can be shifted on their own knob.

## MPC Sample Knob FX mapping

| Knob | Normal | SHIFT held |
|---|---|---|
| 1 | **Scale** | **Thresh** (Threshold) |
| 2 | **Key** | **Speed** |
| 3 | **Formant** | (unassigned) |

## Parameters

| # | Name | Range | Default | What it does |
|---|---|---|---|---|
| 0 | Scale | 18 scales | Chromatic | Which notes are allowed (list below). |
| 1 | Key | C, C#, D, Eb, E, F, F#, G, Ab, A, Bb, B | C | Root note of the scale. |
| 2 | Formant | −12 to +12 st | 0.0 | Shifts formants without changing pitch. − = deeper, bigger voice; + = smaller, brighter voice. |
| 3 | Threshold | 0–100 % | 0 % | How far out of tune a note must be before it's corrected. 0 % tunes everything and 100 % tunes nothing. 50 % only corrects notes more than halfway from an in-key note to the midpoint with the next in-key note (in Chromatic that's 25 cents, in Major between two whole-tone neighbours 50 cents). Notes inside the threshold pass through untouched. The decision uses the note's centre pitch (a ~120 ms average), so vibrato doesn't switch the correction on and off; when a note does cross the threshold the correction fades in or out over ~50 ms. 5 % hysteresis stops flicker at the edge. |
| 4 | Speed | 0–100 % | 85 % | Retune speed. 100 % = instant snap (the hard "robot" effect). Lower values glide into notes and let vibrato through (0 % ≈ 400 ms). |

### Scales

Chromatic, Major, Minor (natural), Harm Min (harmonic minor), Mel Min (melodic minor), Maj Pent, Min Pent, Blues, Dorian, Phrygian, Lydian, Mixolyd (Mixolydian), Locrian, Phryg Dom (Phrygian dominant), Dbl Harm (double harmonic), Hirajoshi, Whole Tn (whole tone), Dim (diminished, whole–half).

All 12 keys work with every scale.

### Built-in programs

Default, Hard Tune, Natural (Speed 45 %, Threshold 30 %), C Minor, Deep, Bright. Program 0 ("Default") is the one the MPC Sample loads.

## How it works

- **Pitch detection:** YIN on a lowpassed mono sum, decimated to about 11 kHz, updated every sample and read every ~4.4 ms. Range is 80 Hz–1 kHz (E2 to about B5). A harmonic check catches YIN locking onto the 2nd or 3rd harmonic, a jump of more than 4 semitones must persist for ~13 ms before it's accepted, and notes above ~440 Hz are refined at the full sample rate.
- **Note choice:** nearest note in the key and scale, with 0.2 semitones of hysteresis so it doesn't flip between two notes when you sing right between them. The Threshold then decides whether that note is far enough off to correct.
- **Silence floor:** input below −60 dB is never retuned, so noise and reverb tails pass through.
- **Retuning:** TD-PSOLA. Grains are cut at the waveform peaks and run from the previous grain's centre to the next one's, so neighbouring windows always sum to 1. Output grains follow the input marks one-for-one at a fixed whole-sample delay and only repeat (pitch up) or skip (pitch down) a period when the pitch is actually being changed. With no correction the output is the input, sample for sample, just delayed. Formants are preserved because each grain keeps its spectral envelope; Formant resamples each grain. A level-matcher keeps the wet level equal to the dry level.
- **Latency:** 1107 samples (about 25 ms at 44.1 kHz), reported to the host.
- **CPU:** about 0.15 % of a desktop core on average, spread evenly across audio blocks. The pitch detector updates a little every sample instead of in one burst every 4 ms, so no single block is much heavier than the rest.

## Limits

- **Monophonic sources only.** Chords, full mixes or drums confuse the pitch detector. Put it on the vocal track, not the master.
- Input stereo is kept, but pitch is detected from the mono sum.
- Output is always 100 % processed (no dry/wet control).
- Notes below 80 Hz aren't detected and pass through unchanged.

## Licence

MIT. All DSP is original code written for this plugin. YIN is from de Cheveigné & Kawahara (2002), and TD-PSOLA is the standard published technique.
