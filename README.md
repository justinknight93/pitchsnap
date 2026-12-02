# Pitch Snap

A real-time auto-tune insert effect for Akai MPC standalones and the MPC Sample (as Knob FX), by Justin Knight.

It detects the pitch of a monophonic source (vocals, a lead synth, a bass line), works out the nearest note in the chosen key and scale, and retunes the audio to that note. Formants (the "vowel" character of a voice) are preserved and can be shifted on their own knob.

## MPC Sample Knob FX mapping

| Knob | Normal      | SHIFT held             |
| ---- | ----------- | ---------------------- |
| 1    | **Scale**   | **Thresh** (Threshold) |
| 2    | **Key**     | **Speed**              |
| 3    | **Formant** | **Input**              |

## Parameters

| #   | Name      | Range                                   | Default   | What it does                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| --- | --------- | --------------------------------------- | --------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | Scale     | 18 scales                               | Chromatic | Which notes are allowed (list below).                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| 2   | Key       | C, C#, D, Eb, E, F, F#, G, Ab, A, Bb, B | C         | Root note of the scale.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| 3   | Formant   | −12 to +12 st                           | 0.0       | Shifts formants without changing pitch. − = deeper, bigger voice; + = smaller, brighter voice.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| 4   | Threshold | 0–100 %                                 | 0 %       | How far out of tune a note must be before it's corrected. 0 % tunes everything and 100 % tunes nothing. 50 % only corrects notes more than halfway from an in-key note to the midpoint with the next in-key note (in Chromatic that's 25 cents, in Major between two whole-tone neighbours 50 cents). Notes inside the threshold pass through untouched. The decision uses the note's centre pitch (a ~120 ms average), so vibrato doesn't switch the correction on and off; when a note does cross the threshold the correction fades in or out over ~50 ms. 5 % hysteresis stops flicker at the edge. |
| 5   | Speed     | 0–100 %                                 | 85 %      | Retune speed. 100 % = instant snap (the hard "robot" effect). Lower values glide into notes and let vibrato through (0 % ≈ 400 ms).                                                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| 6   | Input     | Merge, Left, Right, L Mono, R Mono      | Merge     | **Merge**, **Left** and **Right** choose which channel the pitch detector listens to, and both channels are still retuned. Merge listens to L+R and automatically switches to the louder channel when the two cancel (out-of-phase or very wide stereo samples). **L Mono** and **R Mono** keep only that channel: it is tuned and sent to both outputs, and the other channel is dropped. Changing mode crossfades over ~20 ms.                                                                                                                                                                        |

### Scales

Chromatic, Major, Minor (natural), Harm Min (harmonic minor), Mel Min (melodic minor), Maj Pent, Min Pent, Blues, Dorian, Phrygian, Lydian, Mixolyd (Mixolydian), Locrian, Phryg Dom (Phrygian dominant), Dbl Harm (double harmonic), Hirajoshi, Whole Tn (whole tone), Dim (diminished, whole–half).

All 12 keys work with every scale.

### Built-in programs

Default, Hard Tune, Natural (Speed 45 %, Threshold 30 %), C Minor, Deep, Bright. Program 0 ("Default") is the one the MPC Sample loads.

## How it works

- **Pitch detection:** YIN on the detector signal (chosen by Input), highpassed at 100 Hz to remove hum, wind and handling rumble and then lowpassed, decimated to about 11 kHz, updated every sample and read every ~4.4 ms. Range is 80 Hz–1 kHz (E2 to about B5). A harmonic check catches YIN locking onto the 2nd or 3rd harmonic, a jump of more than 4 semitones must persist for ~13 ms before it's accepted, and notes above ~440 Hz are refined at the full sample rate.
- **Note choice:** nearest note in the key and scale, with 0.2 semitones of hysteresis so it doesn't flip between two notes when you sing right between them. The Threshold then decides whether that note is far enough off to correct.
- **Silence floor:** input below −60 dB is never retuned, so noise and reverb tails pass through.
- **Retuning:** TD-PSOLA. Grains are cut at the waveform peaks and run from the previous grain's centre to the next one's, so neighbouring windows always sum to 1. Output grains follow the input marks one-for-one at a fixed whole-sample delay and only repeat (pitch up) or skip (pitch down) a period when the pitch is actually being changed. With no correction the output is the input, sample for sample, just delayed. Formants are preserved because each grain keeps its spectral envelope; Formant resamples each grain. A level-matcher keeps the wet level equal to the dry level.
- **Latency:** 1107 samples (about 25 ms at 44.1 kHz), reported to the host.
- **CPU:** about 0.15 % of a desktop core on average, spread evenly across audio blocks. The pitch detector updates a little every sample instead of in one burst every 4 ms, so no single block is much heavier than the rest.

## Limits

- **Monophonic sources only.** Chords, full mixes or drums confuse the pitch detector. Put it on the vocal track, not the master.
- Input stereo is kept. Pitch is detected from one signal (see Input), so if the left and right channels hold different melodies, only the one being listened to is tuned correctly.
- Output is always 100 % processed (no dry/wet control).
- Notes below 80 Hz aren't detected and pass through unchanged.

## Licence

MIT. All DSP is original code written for this plugin. YIN is from de Cheveigné & Kawahara (2002), and TD-PSOLA is the standard published technique.
