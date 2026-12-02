// Pitch Snap - an auto-tune insert effect for the MPC by Justin Knight
//
// SPDX-License-Identifier: MIT
//
// Signal flow
// -----------
//
//   in L/R ──┬───────────────────────────────────────────────► dry (delayed by the
//            │                                                  same latency as wet)
//            ├─► detector input ─► 100 Hz HP ─► 2× lowpass ─► decimate to ~11 kHz ─► YIN
//            │                                                     │ (every ~4 ms)
//            │                       silence floor (-60 dB) ◄──────┤
//            │                                                     ▼
//            │                         nearest note in Key + Scale (with hysteresis)
//            │                                                     │
//            │            skip if closer to the note than Threshold │
//            │                       correction smoothed by Speed ◄┘
//            │                                                     │ pitch ratio
//            └─► stereo input ring ─► TD-PSOLA grain resynthesis ◄─┘
//                                     (grains resampled by Formant)
//                                              │
//                                              ▼
//                          wet ─► level match ─► Mix ─► out L/R
//
// Pitch shifting is pitch-synchronous overlap-add (TD-PSOLA): two-period Hann
// grains are cut from the input one detected period apart, and laid down at the
// *target* period. Because each grain keeps its own spectral envelope, the
// voice's formants are preserved automatically. The Formant control resamples
// each grain (shorter grain = formants up, longer = formants down) without
// changing the grain spacing, so formant and pitch move independently.
//
// Latency is fixed at 2 × the longest detectable period plus a few samples
// (about 25 ms at 44.1 kHz) and is reported to the host.
//
// Parameters (index order is permanent; the MPC Sample knob map refers to it)
//   0 Mix        0..100 %       dry/wet. Host nudges param 0 on load; harmless.
//   1 Scale      choice          which notes are allowed
//   2 Key        C..B            root of the scale
//   3 Formant    -12..+12 st     formant shift, independent of pitch
//   4 Threshold  0..100 %        how far out of tune a note must be before it is
//                                corrected, as a fraction of the way from the in-key
//                                note to the midpoint between it and the next in-key
//                                note. 0 % tunes everything, 100 % tunes nothing.
//   5 Speed      0..100 %        retune speed; 100 % = instant (robot) snap
//   6 Input      Merge/Left/Right/L Mono/R Mono
//                                Merge, Left, Right: which channel the pitch detector
//                                listens to (both channels are still retuned). Merge
//                                uses L+R, but falls back to the louder channel when
//                                the two cancel (out-of-phase / very wide stereo).
//                                L Mono, R Mono: use only that channel, for detection
//                                AND output (both outputs carry it; the other is dropped).

#include "mpc_plugin.h"
#include "dsp/biquad.h"
#include "dsp/smoother.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <algorithm>
#include <vector>

namespace {

enum ParamIndex
{
    kMix = 0,
    kScale,
    kKey,
    kFormant,
    kThreshold,
    kSpeed,
    kInput,
    kNumParams
};

constexpr float kPi = 3.14159265358979f;

// ---------------------------------------------------------------------------
// Scales: 12-bit masks, bit n set = n semitones above the key is allowed.
// Append new scales at the END only (the choice index is saved in projects).
// ---------------------------------------------------------------------------
constexpr uint16_t mask(std::initializer_list<int> notes)
{
    uint16_t m = 0;
    for (int n : notes) m = (uint16_t)(m | (1u << n));
    return m;
}

struct ScaleDef { const char* name; uint16_t bits; };

const ScaleDef kScales[] = {
    { "Chromatic", 0x0FFF },
    { "Major",     mask({0, 2, 4, 5, 7, 9, 11}) },
    { "Minor",     mask({0, 2, 3, 5, 7, 8, 10}) },
    { "Harm Min",  mask({0, 2, 3, 5, 7, 8, 11}) },
    { "Mel Min",   mask({0, 2, 3, 5, 7, 9, 11}) },
    { "Maj Pent",  mask({0, 2, 4, 7, 9}) },
    { "Min Pent",  mask({0, 3, 5, 7, 10}) },
    { "Blues",     mask({0, 3, 5, 6, 7, 10}) },
    { "Dorian",    mask({0, 2, 3, 5, 7, 9, 10}) },
    { "Phrygian",  mask({0, 1, 3, 5, 7, 8, 10}) },
    { "Lydian",    mask({0, 2, 4, 6, 7, 9, 11}) },
    { "Mixolyd",   mask({0, 2, 4, 5, 7, 9, 10}) },
    { "Locrian",   mask({0, 1, 3, 5, 6, 8, 10}) },
    { "Phryg Dom", mask({0, 1, 4, 5, 7, 8, 10}) },
    { "Dbl Harm",  mask({0, 1, 4, 5, 7, 8, 11}) },
    { "Hirajoshi", mask({0, 2, 3, 7, 8}) },
    { "Whole Tn",  mask({0, 2, 4, 6, 8, 10}) },
    { "Dim",       mask({0, 2, 3, 5, 6, 8, 9, 11}) },
};
constexpr int kNumScales = (int)(sizeof(kScales) / sizeof(kScales[0]));

const char* const kKeys[12] = { "C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B" };

// ---------------------------------------------------------------------------
// Detector / resynthesis constants
// ---------------------------------------------------------------------------
constexpr float kMinHz       = 80.0f;     // lowest detectable pitch (E2)
constexpr float kMaxHz       = 1000.0f;   // highest detectable pitch (~B5)
constexpr float kDetRate     = 11025.0f;  // approx. pitch-detector sample rate
constexpr int   kYinWindow   = 176;       // detector window (decimated samples, ~16 ms)
constexpr int   kDetBufSize  = 512;       // detector ring, power of two
constexpr int   kHop         = 48;        // analysis hop (decimated samples, ~4.4 ms)
constexpr float kYinThresh   = 0.15f;     // YIN aperiodicity threshold (voicing)
constexpr float kNoteHyst    = 0.2f;      // semitones of hysteresis before changing note
constexpr int   kHangHops    = 4;         // keep correcting this many hops after voicing drops
constexpr int   kHannSize    = 512;       // half-Hann lookup resolution
constexpr float kSilenceDb   = -60.0f;    // below this input level nothing is retuned
constexpr float kThreshHyst  = 0.05f;     // Threshold hysteresis (fraction)

std::vector<std::string> scaleNames()
{
    std::vector<std::string> v;
    for (const ScaleDef& s : kScales) v.emplace_back(s.name);
    return v;
}
std::vector<std::string> keyNames()
{
    std::vector<std::string> v;
    for (const char* k : kKeys) v.emplace_back(k);
    return v;
}

} // namespace

class PitchSnap : public mpc::Plugin
{
public:
    PitchSnap() : mpc::Plugin(makeInfo())
    {
        // id strings and order are permanent once released.
        addParam(mpc::floatParam ("mix",       "Mix",       0.0f,   100.0f, 100.0f, "%",  0));
        addParam(mpc::choiceParam("scale",     "Scale",     scaleNames(), 0));
        addParam(mpc::choiceParam("key",       "Key",       keyNames(),   0));
        addParam(mpc::floatParam ("formant",   "Formant",  -12.0f,  12.0f,   0.0f, "st", 1));
        addParam(mpc::floatParam ("threshold", "Threshold",  0.0f, 100.0f,   0.0f, "%",  0));
        addParam(mpc::floatParam ("speed",     "Speed",     0.0f,   100.0f,  85.0f, "%",  0));
        addParam(mpc::choiceParam("input",     "Input",     {"Merge", "Left", "Right", "L Mono", "R Mono"}, 0));

        // Program 0 is selected by the MPC on load: it must equal the defaults.
        //                      Mix   Scale Key Formant Thresh Speed Input
        addProgram("Default",  {100.f, 0.f, 0.f,  0.0f,   0.f,  85.f, 0.f});
        addProgram("Hard Tune",{100.f, 0.f, 0.f,  0.0f,   0.f, 100.f, 0.f});
        addProgram("Natural",  {100.f, 0.f, 0.f,  0.0f,  30.f,  45.f, 0.f});
        addProgram("C Minor",  {100.f, 2.f, 0.f,  0.0f,   0.f,  95.f, 0.f});
        addProgram("Deep",     {100.f, 0.f, 0.f, -5.0f,   0.f,  85.f, 0.f});
        addProgram("Bright",   {100.f, 0.f, 0.f,  4.0f,   0.f,  85.f, 0.f});

        // Half-Hann lookup: w(x) = 0.5 (1 + cos(pi x)), x in [0, 1].
        for (int i = 0; i <= kHannSize; ++i)
            hann_[i] = 0.5f * (1.0f + std::cos(kPi * (float)i / (float)kHannSize));
        hann_[kHannSize + 1] = 0.0f;

        setLatency(latencyFor(44100.0));
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sr_ = sampleRate > 1000.0 ? sampleRate : 44100.0;

        decim_   = mpc::clamp((int)std::lround(sr_ / kDetRate), 1, 16);
        fsDet_   = (float)(sr_ / decim_);
        tauMin_  = mpc::clamp((int)std::floor(fsDet_ / kMaxHz), 2, 64);
        tauMax_  = mpc::clamp((int)std::ceil(fsDet_ / kMinHz), tauMin_ + 4, kDetBufSize - kYinWindow - 2);
        hopSec_  = (float)kHop / fsDet_;
        centerCoef_ = 1.0f - std::exp(-hopSec_ / 0.120f);   // 120 ms note-centre average
        fadeCoef_   = 1.0f - std::exp(-hopSec_ / 0.050f);   // 50 ms threshold fade

        tMin_    = (float)sr_ / kMaxHz;
        tMax_    = (float)sr_ / kMinHz;
        latency_ = latencyFor(sr_);

        size_t need = (size_t)latency_ + (size_t)(4.0f * tMax_) + 64;
        size_t n = 1;
        while (n < need) n <<= 1;
        size_ = n;
        mask_ = (int64_t)n - 1;
        inL_.assign(n, 0.0f);  inR_.assign(n, 0.0f);
        accL_.assign(n, 0.0f); accR_.assign(n, 0.0f);
        lpBuf_.assign(n, 0.0f);
        wsum_.assign(n, 0.0f);

        const mpc::dsp::BiquadCoeffs lp = mpc::dsp::BiquadCoeffs::lowpass(sr_, 1200.0f, 0.7071f);
        lp1_.setCoeffs(lp);
        lp2_.setCoeffs(lp);
        // Detector highpass (4th order, 100 Hz): removes mains hum, wind and
        // handling rumble, which otherwise dominate the pitch detector on phone
        // and field recordings. The lowest notes are still found from their
        // harmonics.
        const mpc::dsp::BiquadCoeffs hp = mpc::dsp::BiquadCoeffs::highpass(sr_, 100.0f, 0.7071f);
        hp1_.setCoeffs(hp);
        hp2_.setCoeffs(hp);

        mix_.setTime(20.0f, sr_);
        powCoefDet_ = 1.0f - std::exp(-1.0f / (0.05f * (float)sr_));
        monoCoef_   = 1.0f - std::exp(-1.0f / (0.02f * (float)sr_));
        powCoef_  = 1.0f - std::exp(-1.0f / (0.05f * (float)sr_));   // 50 ms power followers
        gainCoef_ = 1.0f - std::exp(-1.0f / (0.06f * (float)sr_));   // 60 ms makeup glide

        if (latency_ != info().latencySamples) setLatency(latency_);
        reset();
    }

    void reset() override
    {
        std::fill(inL_.begin(), inL_.end(), 0.0f);
        std::fill(inR_.begin(), inR_.end(), 0.0f);
        std::fill(accL_.begin(), accL_.end(), 0.0f);
        std::fill(accR_.begin(), accR_.end(), 0.0f);
        std::fill(lpBuf_.begin(), lpBuf_.end(), 0.0f);
        std::fill(wsum_.begin(), wsum_.end(), 0.0f);
        voiced_ = false;
        std::memset(detBuf_, 0, sizeof(detBuf_));
        for (double& d : dsum_) d = 0.0;
        lp1_.reset(); lp2_.reset(); hp1_.reset(); hp2_.reset();

        t_ = 0;
        detPos_ = 0; decCount_ = 0; hopCount_ = 0;
        sumSq_ = 0.0f; levelCount_ = 0;
        pL_ = pR_ = pMid_ = 0.0f; mergeFallback_ = false; useRight_ = false;
        gateOpen_ = false; hang_ = 0; tuning_ = false; haveLast_ = false; pendCount_ = 0; tuneAmt_ = 0.0f; pCenter_ = 0.0f;
        period_ = (float)sr_ / 150.0f;
        nPrev_ = 0.0;
        nCur_  = (double)period_;
        mCur_  = nCur_ - std::round((double)latency_ + 0.6 * (double)period_);
        corr_ = 0.0f; ratio_ = 1.0f;
        curNote_ = -1;
        dryPow_ = wetPow_ = 0.0f; makeup_ = 1.0f;
        hist_[0] = hist_[1] = hist_[2] = 0.0f; histN_ = 0;

        readParams();
        formantRatio_ = formantTarget_;
        mix_.snap(mixTarget_);
        monoL_ = monoLTarget_; monoR_ = monoRTarget_;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        if (size_ == 0) return;
        readParams();

        const int nf = ctx.numFrames;
        const bool haveIn = ctx.inputs != nullptr && ctx.numInputs > 0;
        float* outL = ctx.numOutputs > 0 ? ctx.outputs[0] : nullptr;
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        mix_.setTarget(mixTarget_);

        for (int i = 0; i < nf; ++i)
        {
            // Read inputs first (in-place buffers).
            float xl = 0.0f, xr = 0.0f;
            if (haveIn)
            {
                xl = ctx.inputs[0] ? ctx.inputs[0][i] : 0.0f;
                xr = (ctx.numInputs > 1 && ctx.inputs[1]) ? ctx.inputs[1][i] : xl;
            }
            // L Mono / R Mono: replace the other channel with the chosen one
            // (crossfaded over ~20 ms when the mode changes, so it doesn't click).
            monoL_ += monoCoef_ * (monoLTarget_ - monoL_);
            monoR_ += monoCoef_ * (monoRTarget_ - monoR_);
            if (monoL_ > 1.0e-6f || monoR_ > 1.0e-6f)
            {
                const float l = xl, r = xr;
                xl = l + monoR_ * (r - l);   // R Mono: left becomes right
                xr = r + monoL_ * (l - r);   // L Mono: right becomes left
            }
            const int64_t w = t_ & mask_;
            inL_[(size_t)w] = xl;
            inR_[(size_t)w] = xr;

            // ---- detector path ------------------------------------------
            // Detector input: Left, Right, or Merge. Merge is the mid (L+R)/2,
            // unless the channels largely cancel there (out-of-phase or very wide
            // stereo), in which case it listens to the louder channel instead.
            const float mid = 0.5f * (xl + xr);
            pL_   += powCoefDet_ * (xl * xl - pL_);
            pR_   += powCoefDet_ * (xr * xr - pR_);
            pMid_ += powCoefDet_ * (mid * mid - pMid_);
            float mono;
            if (inputMode_ == 1 || inputMode_ == 3)      mono = xl;
            else if (inputMode_ == 2 || inputMode_ == 4) mono = xr;
            else if (mergeFallback_)  mono = useRight_ ? xr : xl;
            else                      mono = mid;
            sumSq_ += mono * mono;
            ++levelCount_;
            const float y = lp2_.process(lp1_.process(hp2_.process(hp1_.process(mono))));
            lpBuf_[(size_t)w] = y;
            if (++decCount_ >= decim_)
            {
                decCount_ = 0;
                pushDetector(y);
                if (++hopCount_ >= kHop) { hopCount_ = 0; analyze(); }
            }

            // ---- PSOLA: lay down every grain whose start is now due -------
            // Grain k spans from the previous grain's centre to the next one's
            // (classic asymmetric PSOLA windows), so neighbouring windows always
            // sum to 1: no gaps or dips, whatever the period does.
            for (int guard = 0; guard < 8 && (double)t_ >= nPrev_; ++guard)
            {
                anchorCurrent();
                double nNext, mNext;
                chooseNextMark(period_, nNext, mNext);
                placeGrain(nPrev_, nCur_, nNext, mCur_, formantRatio_);
                nPrev_ = nCur_;
                nCur_ = nNext;
                mCur_ = mNext;
            }

            // ---- emit ---------------------------------------------------
            // Normalise by the summed window weight so the overlap-add has unity
            // gain however the grains are spaced (floor avoids boosting gaps).
            const float ws = wsum_[(size_t)w];
            const float norm = 1.0f / (ws > 0.25f ? ws : 0.25f);
            float wetL = accL_[(size_t)w] * norm, wetR = accR_[(size_t)w] * norm;
            accL_[(size_t)w] = 0.0f; accR_[(size_t)w] = 0.0f; wsum_[(size_t)w] = 0.0f;
            const int64_t d = (t_ - latency_) & mask_;
            const float dryL = inL_[(size_t)d], dryR = inR_[(size_t)d];
            wetL = (std::isfinite(wetL) ? wetL : 0.0f);
            wetR = (std::isfinite(wetR) ? wetR : 0.0f);

            // Level match: formant-shifted grains partly cancel when they overlap,
            // so slowly match the wet power to the (latency-aligned) dry power.
            const float dm = 0.5f * (dryL + dryR), wm = 0.5f * (wetL + wetR);
            dryPow_ += powCoef_ * (dm * dm - dryPow_);
            wetPow_ += powCoef_ * (wm * wm - wetPow_);
            if (dryPow_ > 1.0e-7f && wetPow_ > 1.0e-9f)
            {
                const float want = mpc::clamp(std::sqrt(dryPow_ / wetPow_), 0.5f, 3.0f);
                makeup_ += gainCoef_ * (want - makeup_);
            }
            wetL *= makeup_;
            wetR *= makeup_;

            const float m = mix_.process();
            if (outL) outL[i] = dryL + (wetL - dryL) * m;
            if (outR) outR[i] = dryR + (wetR - dryR) * m;
            ++t_;
        }
    }

    bool formatValue(int index, float v, std::string& out) override
    {
        char buf[32];
        if (index == kFormant)
        {
            if (std::fabs(v) < 0.05f) out = "0.0";
            else { std::snprintf(buf, sizeof(buf), "%+.1f", (double)v); out = buf; }
            return true;
        }
        return false;
    }

private:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Pitch Snap";
        info.vendor       = "Justin Knight";   // must match plugin.json "manufacturer"
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);   // must match plugin.json "uid"
        info.version      = 1200;           // 1.2.0.0 (keep in step with plugin.json "version")
        info.isInstrument = false;
        info.numInputs    = 2;
        info.numOutputs   = 2;
        info.tailSamples  = 1;
        return info;
    }

    static constexpr char kUid[5] = "JnMY";

    static int latencyFor(double sr)
    {
        // Grains need up to one period of output half-length plus one period of
        // input look-ahead (see placeGrain); 2 × the longest period covers both.
        return (int)std::ceil(2.0 * sr / (double)kMinHz) + 4;
    }

    // Parameters are read once per block.
    void readParams()
    {
        mixTarget_ = get(kMix) * 0.01f;
        scale_     = mpc::clamp(getInt(kScale), 0, kNumScales - 1);
        key_       = mpc::clamp(getInt(kKey), 0, 11);
        inputMode_ = mpc::clamp(getInt(kInput), 0, 4);
        monoLTarget_ = inputMode_ == 3 ? 1.0f : 0.0f;
        monoRTarget_ = inputMode_ == 4 ? 1.0f : 0.0f;
#if defined(PITCHSNAP_NO_FORMANT) && PITCHSNAP_NO_FORMANT
        // Debug build: formant shifting disabled (grains are never resampled).
        formantTarget_ = 1.0f;
#else
        formantTarget_ = std::pow(2.0f, get(kFormant) / 12.0f);
#endif
        tuneThresh_    = mpc::clamp(get(kThreshold) * 0.01f, 0.0f, 1.0f);
        const float s  = mpc::clamp(get(kSpeed) * 0.01f, 0.0f, 1.0f);
        // 100 % -> instant; 0 % -> ~400 ms glide. Squared for finer control near the top.
        const float tauMs = 400.0f * (1.0f - s) * (1.0f - s);
        speedCoef_ = tauMs < 0.5f ? 1.0f : 1.0f - std::exp(-hopSec_ * 1000.0f / tauMs);
    }

    // ---- pitch analysis: YIN on the decimated detector buffer --------------
    // YIN difference function, kept up to date one decimated sample at a time:
    //   dsum_[tau] = sum over the last kYinWindow samples i of (x[i] - x[i-tau])^2
    // Adding the newest term and removing the one that left the window costs
    // 2 * tauMax operations per detector sample, spread evenly over every block.
    // (Computing it from scratch once per hop cost ~25k operations in a single
    // sample, which made some blocks several times heavier than others.)
    // The ring is mirrored (each sample written twice) so reads need no masking.
    void pushDetector(float y)
    {
        detBuf_[detPos_] = y;
        detBuf_[detPos_ + kDetBufSize] = y;
        const float* nw = &detBuf_[detPos_ + kDetBufSize];          // newest sample
        const float* od = nw - kYinWindow;                           // sample leaving the window
        const float xn = nw[0], xo = od[0];
        for (int tau = 1; tau <= tauMax_; ++tau)
        {
            const float a = xn - nw[-tau];
            const float b = xo - od[-tau];
            dsum_[tau] += (double)(a * a - b * b);
        }
        detPos_ = (detPos_ + 1) & (kDetBufSize - 1);
    }

    void analyze()
    {
        // Cumulative mean normalised difference.
        double running = 0.0;
        cmnd_[0] = 1.0f;
        for (int tau = 1; tau <= tauMax_; ++tau)
        {
            const double d = dsum_[tau] > 0.0 ? dsum_[tau] : 0.0;
            running += d;
            cmnd_[tau] = running > 1.0e-12 ? (float)(d * (double)tau / running) : 1.0f;
        }

        // First dip below the threshold, then walk down to its local minimum.
        int best = -1;
        for (int tau = tauMin_; tau < tauMax_; ++tau)
        {
            if (cmnd_[tau] < kYinThresh)
            {
                while (tau + 1 < tauMax_ && cmnd_[tau + 1] < cmnd_[tau]) ++tau;
                best = tau;
                break;
            }
        }

        // Harmonic check. When a formant boosts the 2nd or 3rd harmonic, YIN's
        // first dip can be at 1/2 or 1/3 of the true period. The true period then
        // shows a much deeper dip at 2x or 3x; if so, take it. (For a correct
        // period the dips at its multiples are about as deep, so it stays.)
        if (best > 0)
        {
            int pick = best;
            float pv = cmnd_[best];
            for (int k = 2; k <= 3; ++k)
            {
                if (k * best + 2 >= tauMax_) break;
                const int c = localMin(k * best);
                if (cmnd_[c] < 0.5f * cmnd_[best] && cmnd_[best] - cmnd_[c] > 0.05f && cmnd_[c] < pv) { pick = c; pv = cmnd_[c]; }
            }
            best = pick;
        }

        // Merge mode: detect cancellation in the mid signal (with hysteresis) and
        // pick the louder channel to listen to while it lasts.
        {
            const float loud = std::fmax(pL_, pR_);
            if (mergeFallback_) { if (pMid_ > 0.35f * loud) mergeFallback_ = false; }
            else                { if (loud > 1.0e-9f && pMid_ < 0.2f * loud) mergeFallback_ = true; }
            if (useRight_) { if (pL_ > 1.5f * pR_) useRight_ = false; }
            else           { if (pR_ > 1.5f * pL_) useRight_ = true; }
        }

        // Level gate (with 3 dB hysteresis) from the full-rate detector signal.
        const float meanSq = levelCount_ > 0 ? sumSq_ / (float)levelCount_ : 0.0f;
        sumSq_ = 0.0f; levelCount_ = 0;
        const float levelDb = 10.0f * std::log10(meanSq + 1.0e-12f);
        // Fixed silence floor (with 3 dB hysteresis) so noise and reverb tails
        // are never retuned.
        if (gateOpen_) { if (levelDb < kSilenceDb - 3.0f) gateOpen_ = false; }
        else           { if (levelDb > kSilenceDb)        gateOpen_ = true;  }

        bool voicedNow = false;
        if (best > 0 && gateOpen_)
        {
            // Parabolic interpolation around the minimum.
            float tauF = (float)best;
            const float y0 = cmnd_[best - 1], y1 = cmnd_[best], y2 = cmnd_[best + 1];
            const float den = y0 - 2.0f * y1 + y2;
            if (std::fabs(den) > 1.0e-9f) tauF += mpc::clamp(0.5f * (y0 - y2) / den, -0.5f, 0.5f);
            const float period = refinePeriod(mpc::clamp(tauF * (float)decim_, tMin_, tMax_));
            const float midi = 69.0f + 12.0f * std::log2((float)sr_ / period / 440.0f);

            // Harmonic errors (YIN briefly locking onto 2x, 3x or 1/2 the true
            // period, common in note attacks and reverb) would retune the note by
            // octaves for a few milliseconds. A jump of more than 4 semitones is
            // only accepted once 3 consecutive hops (~13 ms) agree on it; until
            // then the previous period is kept.
            voicedNow = true;
            bool accept = true;
            if (haveLast_ && std::fabs(midi - lastMidi_) > 4.0f)
            {
                if (pendCount_ > 0 && std::fabs(midi - pendMidi_) < 1.0f) ++pendCount_;
                else { pendMidi_ = midi; pendCount_ = 1; }
                accept = pendCount_ >= 3;
            }
            if (accept)
            {
                period_ = period;
                lastMidi_ = midi;
                haveLast_ = true;
                pendCount_ = 0;
                pushHist(midi);
            }
        }

        if (voicedNow) hang_ = kHangHops;
        else if (hang_ > 0) --hang_;
        const bool voiced = voicedNow || hang_ > 0;
        if (!voiced) { haveLast_ = false; pendCount_ = 0; }
        voiced_ = voiced;

        float target = 0.0f;
        float coef = 1.0f - std::exp(-hopSec_ * 1000.0f / 25.0f);   // release toward no correction
        if (voiced)
        {
            const float p = 69.0f + 12.0f * std::log2((float)sr_ / period_ / 440.0f);
            const float noteRef = histN_ >= 3 ? median3() : p;
            float halfGap = 0.5f;
            const int prevNote = curNote_;
            const int note = chooseNote(noteRef, halfGap);
            const bool onset = prevNote < 0;

            // Threshold decision is made on the note's CENTRE pitch (a ~120 ms
            // average), not the instantaneous pitch. Deciding on the raw pitch
            // made vibrato cross the threshold twice per cycle, switching the
            // correction on and off (an audible 10 Hz warble). The centre is
            // restarted whenever the target note changes.
            if (onset || note != prevNote) pCenter_ = noteRef;
            else pCenter_ += centerCoef_ * (noteRef - pCenter_);
            const float offness = mpc::clamp(std::fabs(pCenter_ - (float)note) / halfGap, 0.0f, 1.0f);

            // Hysteresis so a centre sitting right on the threshold doesn't flicker.
            if (tuning_) tuning_ = offness > tuneThresh_ - kThreshHyst;
            else         tuning_ = offness > tuneThresh_;
            if (tuneThresh_ >= 1.0f) tuning_ = false;   // 100 % tunes nothing

            // Engage/release the correction with a short fade instead of a step.
            // At a note onset it starts in its final state (no fade-in on attack).
            const float want = tuning_ ? 1.0f : 0.0f;
            if (onset) tuneAmt_ = want;
            else       tuneAmt_ += fadeCoef_ * (want - tuneAmt_);

            target = tuneAmt_ * ((float)note - p);
            coef = speedCoef_;
        }
        else
        {
            curNote_ = -1;
            histN_ = 0;
            tuning_ = false;
            tuneAmt_ = 0.0f;
        }
        corr_ += coef * (target - corr_);
        ratio_ = std::pow(2.0f, corr_ / 12.0f);

        formantRatio_ += 0.3f * (formantTarget_ - formantRatio_);
    }

    // Returns the target note and, in `halfGap`, half the distance (semitones)
    // between the in-key notes either side of p: the "100 % out of tune" distance.
    int localMin(int tau) const
    {
        int b = tau;
        for (int k = std::max(1, tau - 2); k <= std::min(tauMax_ - 1, tau + 2); ++k)
            if (cmnd_[k] < cmnd_[b]) b = k;
        return std::max(1, std::min(b, tauMax_ - 1));
    }

    // Refine the decimated YIN period at the full sample rate: evaluate the
    // difference function of the lowpassed full-rate signal at the lags around
    // the coarse estimate and interpolate the minimum. The decimated detector is
    // only accurate to a fraction of a sample at 44.1 kHz: several cents near 1 kHz.
    float refinePeriod(float coarse)
    {
        // Only needed for short periods (above ~440 Hz); for lower notes the
        // decimated estimate is already accurate to well under a cent and the
        // full-rate search is more easily fooled by reverb.
        if (coarse > 100.0f * (float)(sr_ / 44100.0)) return coarse;
        const int c = (int)std::lround(coarse);
        const int r = decim_ + 1;
        const int W = mpc::clamp((int)(2.0f * coarse), 128, 512);
        const int64_t end = t_;                          // newest sample written
        float dv[2 * 17 + 1];
        const int lo = std::max(2, c - r), hi = std::min((int)tMax_ + r, c + r);
        if (hi - lo + 1 > (int)(sizeof(dv) / sizeof(dv[0])) || hi <= lo + 1) return coarse;
        for (int L = lo; L <= hi; ++L)
        {
            float sum = 0.0f;
            for (int k = 0; k < W; ++k)
            {
                const float a = lpBuf_[(size_t)((end - k) & mask_)];
                const float b = lpBuf_[(size_t)((end - k - L) & mask_)];
                const float d = a - b;
                sum += d * d;
            }
            dv[L - lo] = sum;
        }
        int bi = 0;
        for (int i = 1; i <= hi - lo; ++i) if (dv[i] < dv[bi]) bi = i;
        if (bi == 0 || bi == hi - lo) return coarse;     // minimum at the edge: keep coarse
        const float y0 = dv[bi - 1], y1 = dv[bi], y2 = dv[bi + 1];
        const float den = y0 - 2.0f * y1 + y2;
        float off = 0.0f;
        if (den > 1.0e-12f) off = mpc::clamp(0.5f * (y0 - y2) / den, -0.5f, 0.5f);
        return mpc::clamp((float)(lo + bi) + off, tMin_, tMax_);
    }

    int chooseNote(float p, float& halfGap)
    {
        const uint16_t bits = kScales[scale_].bits;
        const int base = (int)std::floor(p);
        int best = base;
        float bestDist = 1.0e9f;
        for (int n = base - 7; n <= base + 8; ++n)
        {
            if (!allowed(n, bits)) continue;
            const float dd = std::fabs(p - (float)n);
            if (dd < bestDist) { bestDist = dd; best = n; }
        }
        if (!(curNote_ >= 0 && allowed(curNote_, bits) &&
              std::fabs(p - (float)curNote_) <= bestDist + kNoteHyst))
            curNote_ = best;

        // Neighbouring in-key notes around p give the half-gap used to normalise.
        int lo = base, hi = base + 1;
        while (lo > base - 12 && !allowed(lo, bits)) --lo;
        while (hi < base + 13 && !allowed(hi, bits)) ++hi;
        halfGap = 0.5f * (float)(hi - lo);
        return curNote_;
    }

    bool allowed(int note, uint16_t bits) const
    {
        const int rel = ((note - key_) % 12 + 12) % 12;
        return (bits >> rel) & 1u;
    }

    void pushHist(float v)
    {
        hist_[2] = hist_[1]; hist_[1] = hist_[0]; hist_[0] = v;
        if (histN_ < 3) ++histN_;
    }
    float median3() const
    {
        const float a = hist_[0], b = hist_[1], c = hist_[2];
        return std::fmax(std::fmin(a, b), std::fmin(std::fmax(a, b), c));
    }

    // Pitch-mark refinement: move a predicted mark to the waveform peak of the
    // lowpassed signal within +-20 % of a period (never past tIn, so look-ahead
    // stays within one period). Keeps grains cut at the same point of each cycle.
    double snapToPeak(double pred, float tin, double tIn) const
    {
        const double span = 0.2 * (double)tin;
        int64_t a = (int64_t)std::ceil(pred - span);
        int64_t b = (int64_t)std::floor(std::fmin(pred + span, tIn));
        if (b <= a) return pred;
        int64_t best = a;
        float bv = lpBuf_[(size_t)(a & mask_)];
        for (int64_t k = a + 1; k <= b; ++k)
        {
            const float v = lpBuf_[(size_t)(k & mask_)];
            if (v > bv) { bv = v; best = k; }
        }
        // Parabolic interpolation for a sub-sample peak position.
        if (best > a && best < b)
        {
            const float ym = lpBuf_[(size_t)((best - 1) & mask_)];
            const float yp = lpBuf_[(size_t)((best + 1) & mask_)];
            const float den = ym - 2.0f * bv + yp;
            if (den < -1.0e-12f) return (double)best + (double)mpc::clamp(0.5f * (ym - yp) / den, -0.5f, 0.5f);
        }
        return (double)best;
    }

    // ---- grain scheduling ----------------------------------------------------
    // Each output grain at time n is cut from the input around mark m. The wet
    // delay is delta = n - m. After a grain, the next one uses either the same
    // mark again (repeat: pitch up), the next mark, or the one after (skip:
    // pitch down), and is placed at n + (input mark spacing) / ratio. When the
    // next mark keeps delta inside its band it is always taken, so at ratio 1
    // delta never changes: the output is the input with a constant delay (no
    // repeated or dropped periods, no artefacts on notes that aren't corrected).
    void anchorCurrent()
    {
        // (Re)anchor if the current mark is unusable (start-up, big jumps).
        const double D = (double)latency_;
        const double delta = nCur_ - mCur_;
        if (!(delta >= D) || delta > D + 3.0 * (double)tMax_)
            mCur_ = nCur_ - std::round(D + 0.6 * (double)period_);
        // delta is a whole number of samples, so at ratio 1 every read lands
        // exactly on an input sample (no interpolation smoothing).
    }

    void chooseNextMark(float tin, double& nNext, double& mNext)
    {
        const double D    = (double)latency_;
        const double T    = (double)tin;
        const double avail = (double)t_;                 // newest input sample written
        double c1 = mCur_ + T;
        if (voiced_) c1 = snapToPeak(c1, tin, avail);
        double c2 = c1 + T;
        if (voiced_) c2 = snapToPeak(c2, tin, avail);

        const double inv = 1.0 / (double)ratio_;
        const double nR = nCur_ + T * inv;               // repeat current mark
        const double n1 = nCur_ + (c1 - mCur_) * inv;    // next mark
        const double n2 = n1;                            // skip a mark: one output period, two input periods
        const double dR = nR - mCur_, d1 = n1 - c1, d2 = n2 - c2;

        // Delta must stay >= D (reads stay inside the look-ahead). The upper edge
        // uses the longest period, so a pitch change alone never forces a repeat
        // or skip.
        const double lo = D + 0.05 * T, hi = D + 1.2 * (double)tMax_, tgt = D + 0.6 * T;
        if (d1 >= lo && d1 <= hi) { nNext = n1; mNext = c1; return; }

        double bestErr = 1.0e30; int pick = 0;
        if (dR >= D && std::fabs(dR - tgt) < bestErr) { bestErr = std::fabs(dR - tgt); pick = 0; }
        if (d1 >= D && std::fabs(d1 - tgt) < bestErr) { bestErr = std::fabs(d1 - tgt); pick = 1; }
        if (d2 >= D && std::fabs(d2 - tgt) < bestErr) { bestErr = std::fabs(d2 - tgt); pick = 2; }
        if (pick == 1)      { nNext = n1; mNext = c1; }
        else if (pick == 2) { nNext = n2; mNext = c2; }
        else                { nNext = nR; mNext = mCur_; }
    }

    // ---- one PSOLA grain ----------------------------------------------------
    // Output grain centred at n, rising from the previous centre nPrev and
    // falling to the next centre nNext (Hann halves), read around input mark m at
    // rate f (formant ratio). The right half is shortened if it would read input
    // that hasn't arrived yet; the window-sum normalisation covers that case.
    void placeGrain(double nPrev, double n, double nNext, double m, float f)
    {
        const double newest = (double)t_ - 1.0;          // last input sample safe to interpolate
        double Ll = n - nPrev;
        double Lr = nNext - n;
        if (Lr * (double)f > newest - m) Lr = (newest - m) / (double)f;
        Ll = mpc::clamp(Ll, 1.0, 3.0 * (double)tMax_);
        if (Lr < 1.0) Lr = 1.0;

        int64_t p0 = (int64_t)std::ceil(n - Ll);
        if (p0 < t_) p0 = t_;                            // never write into emitted output
        const int64_t p1 = (int64_t)std::floor(n + Lr);
        if (p1 < p0) return;
        const float sL = (float)kHannSize / (float)Ll;
        const float sR = (float)kHannSize / (float)Lr;

        // All per-sample work in float/int32: the read position advances by f
        // each output sample, the window position by 1.
        const int    msk  = (int)mask_;
        const int    cnt  = (int)(p1 - p0) + 1;
        float        u    = (float)((double)p0 - n);
        const double r0   = m + (double)u * (double)f;
        const double rb   = std::floor(r0);
        float        fr   = (float)(r0 - rb);
        int          ri   = (int)((int64_t)rb & mask_);
        int          o    = (int)(p0 & mask_);
        const float* inL  = inL_.data();
        const float* inR  = inR_.data();
        float*       accL = accL_.data();
        float*       accR = accR_.data();
        float*       wsum = wsum_.data();

        for (int k = 0; k < cnt; ++k)
        {
            const float hx = u < 0.0f ? -u * sL : u * sR;
            if (hx < (float)kHannSize)
            {
                const int   hi = (int)hx;
                const float hf = hx - (float)hi;
                const float wv = hann_[hi] + hf * (hann_[hi + 1] - hann_[hi]);
                const int   r1 = (ri + 1) & msk;
                const float sl = inL[ri] + fr * (inL[r1] - inL[ri]);
                const float sr = inR[ri] + fr * (inR[r1] - inR[ri]);
                accL[o] += wv * sl;
                accR[o] += wv * sr;
                wsum[o] += wv;
            }
            u += 1.0f;
            o = (o + 1) & msk;
            fr += f;
            const int adv = (int)fr;
            fr -= (float)adv;
            ri = (ri + adv) & msk;
        }
    }

    // ---- state -------------------------------------------------------------
    double sr_ = 44100.0;
    int    decim_ = 4;
    float  fsDet_ = 11025.0f;
    int    tauMin_ = 11, tauMax_ = 138;
    float  hopSec_ = (float)kHop / 11025.0f;
    float  tMin_ = 44.1f, tMax_ = 551.25f;
    int    latency_ = 1383;

    std::vector<float> inL_, inR_, accL_, accR_, lpBuf_, wsum_;
    bool voiced_ = false;
    size_t  size_ = 0;
    int64_t mask_ = 0;
    int64_t t_ = 0;

    mpc::dsp::Biquad lp1_, lp2_, hp1_, hp2_;
    float detBuf_[2 * kDetBufSize] = {};   // mirrored ring
    double dsum_[kDetBufSize] = {};
    float cmnd_[kDetBufSize] = {};
    int   detPos_ = 0, decCount_ = 0, hopCount_ = 0;
    float sumSq_ = 0.0f;
    int   levelCount_ = 0;
    bool  gateOpen_ = false;
    int   hang_ = 0;
    float hist_[3] = {0, 0, 0};
    bool  haveLast_ = false;      // jump confirmation (see analyze)
    float lastMidi_ = 0.0f, pendMidi_ = 0.0f;
    int   pendCount_ = 0;
    int   histN_ = 0;
    int   curNote_ = -1;

    float  period_ = 294.0f;      // current input period (samples)
    double nPrev_ = 0.0;          // previous output grain centre
    double nCur_ = 0.0;           // next grain to render: output centre ...
    double mCur_ = 0.0;           // ... and its input mark
    float  corr_ = 0.0f;          // smoothed correction (semitones)
    float  ratio_ = 1.0f;         // pitch ratio from corr_
    float  formantRatio_ = 1.0f;

    float hann_[kHannSize + 2] = {};

    // per-block parameter snapshot
    float mixTarget_ = 1.0f;
    int   scale_ = 0, key_ = 0;
    float formantTarget_ = 1.0f;
    float tuneThresh_ = 0.0f;
    bool  tuning_ = false;
    int   inputMode_ = 0;         // 0 Merge, 1 Left, 2 Right, 3 L Mono, 4 R Mono
    float monoL_ = 0.0f, monoR_ = 0.0f, monoLTarget_ = 0.0f, monoRTarget_ = 0.0f;
    float monoCoef_ = 0.001f;
    float pL_ = 0.0f, pR_ = 0.0f, pMid_ = 0.0f;   // ~50 ms channel powers (Merge)
    float powCoefDet_ = 0.0005f;
    bool  mergeFallback_ = false, useRight_ = false;
    float tuneAmt_ = 0.0f;        // 0..1 fade of the correction (threshold engage/release)
    float pCenter_ = 0.0f;        // ~120 ms average pitch of the current note (MIDI)
    float centerCoef_ = 0.035f;   // per-hop coefficients, set in prepare()
    float fadeCoef_ = 0.08f;
    float speedCoef_ = 1.0f;
    mpc::dsp::Smoother mix_;
    float dryPow_ = 0.0f, wetPow_ = 0.0f, makeup_ = 1.0f;
    float powCoef_ = 0.0001f, gainCoef_ = 0.0001f;
};

MPC_PLUGIN_ENTRY(PitchSnap)
