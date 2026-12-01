// Pitch Snap - an auto-tune insert effect for the MPC by Justin Knight
//
// SPDX-License-Identifier: MIT
//
// Signal flow
// -----------
//
//   in L/R ──┬───────────────────────────────────────────────► dry (delayed by the
//            │                                                  same latency as wet)
//            ├─► mono sum ─► 2× lowpass ─► decimate to ~11 kHz ─► YIN pitch detector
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

        // Program 0 is selected by the MPC on load: it must equal the defaults.
        //                      Mix   Scale Key Formant Thresh Speed
        addProgram("Default",  {100.f, 0.f, 0.f,  0.0f,   0.f,  85.f});
        addProgram("Hard Tune",{100.f, 0.f, 0.f,  0.0f,   0.f, 100.f});
        addProgram("Natural",  {100.f, 0.f, 0.f,  0.0f,  30.f,  45.f});
        addProgram("C Minor",  {100.f, 2.f, 0.f,  0.0f,   0.f,  95.f});
        addProgram("Deep",     {100.f, 0.f, 0.f, -5.0f,   0.f,  85.f});
        addProgram("Bright",   {100.f, 0.f, 0.f,  4.0f,   0.f,  85.f});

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

        const mpc::dsp::BiquadCoeffs lp = mpc::dsp::BiquadCoeffs::lowpass(sr_, 1200.0f, 0.7071f);
        lp1_.setCoeffs(lp);
        lp2_.setCoeffs(lp);

        mix_.setTime(20.0f, sr_);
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
        voiced_ = false;
        std::memset(detBuf_, 0, sizeof(detBuf_));
        lp1_.reset(); lp2_.reset();

        t_ = 0;
        detPos_ = 0; decCount_ = 0; hopCount_ = 0;
        sumSq_ = 0.0f; levelCount_ = 0;
        gateOpen_ = false; hang_ = 0; tuning_ = false;
        period_ = (float)sr_ / 150.0f;
        nextOut_ = 0.0;
        inMark_ = -(double)latency_;
        corr_ = 0.0f; ratio_ = 1.0f;
        curNote_ = -1;
        dryPow_ = wetPow_ = 0.0f; makeup_ = 1.0f;
        hist_[0] = hist_[1] = hist_[2] = 0.0f; histN_ = 0;

        readParams();
        formantRatio_ = formantTarget_;
        mix_.snap(mixTarget_);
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
            const int64_t w = t_ & mask_;
            inL_[(size_t)w] = xl;
            inR_[(size_t)w] = xr;

            // ---- detector path ------------------------------------------
            const float mono = 0.5f * (xl + xr);
            sumSq_ += mono * mono;
            ++levelCount_;
            const float y = lp2_.process(lp1_.process(mono));
            lpBuf_[(size_t)w] = y;
            if (++decCount_ >= decim_)
            {
                decCount_ = 0;
                detBuf_[detPos_] = y;
                detPos_ = (detPos_ + 1) & (kDetBufSize - 1);
                if (++hopCount_ >= kHop) { hopCount_ = 0; analyze(); }
            }

            // ---- PSOLA: lay down every grain whose start is now due -------
            for (int guard = 0; guard < 8; ++guard)
            {
                const float tin  = period_;
                const float f    = formantRatio_;
                const float tout = tin / ratio_;
                // Formant up: shorter grains (L = tin/f). Formant down: grains keep
                // L = tin and read a shorter stretch of input, so reads never go more
                // than one period past the mark and the overlap stays two grains.
                const float L    = f > 1.0f ? tin / f : tin;
                if (nextOut_ - (double)L > (double)t_) break;
                // Overlap-add gain: Hann grains of half-length L spaced tout sum to
                // ~L/tout. Normalise when they overlap more; when they leave gaps
                // (formant up) make up level with a power-style sqrt correction.
                const float ov = L / tout;
                const float g  = ov >= 1.0f ? 1.0f / ov : 1.0f / std::sqrt(ov);
                placeGrain(nextOut_, tin, f, L, g);
                nextOut_ += (double)tout;
            }

            // ---- emit ---------------------------------------------------
            float wetL = accL_[(size_t)w], wetR = accR_[(size_t)w];
            accL_[(size_t)w] = 0.0f; accR_[(size_t)w] = 0.0f;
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
        info.version      = 1000;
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
        formantTarget_ = std::pow(2.0f, get(kFormant) / 12.0f);
        tuneThresh_    = mpc::clamp(get(kThreshold) * 0.01f, 0.0f, 1.0f);
        const float s  = mpc::clamp(get(kSpeed) * 0.01f, 0.0f, 1.0f);
        // 100 % -> instant; 0 % -> ~400 ms glide. Squared for finer control near the top.
        const float tauMs = 400.0f * (1.0f - s) * (1.0f - s);
        speedCoef_ = tauMs < 0.5f ? 1.0f : 1.0f - std::exp(-hopSec_ * 1000.0f / tauMs);
    }

    // ---- pitch analysis: YIN on the decimated detector buffer --------------
    void analyze()
    {
        const int W = kYinWindow;
        const int N = W + tauMax_ + 1;
        // Unroll the ring into a linear scratch buffer (oldest first).
        int start = (detPos_ - N) & (kDetBufSize - 1);
        for (int j = 0; j < N; ++j) scratch_[j] = detBuf_[(start + j) & (kDetBufSize - 1)];

        // Difference function and cumulative mean normalised difference.
        float running = 0.0f;
        cmnd_[0] = 1.0f;
        for (int tau = 1; tau <= tauMax_; ++tau)
        {
            float sum = 0.0f;
            const float* a = scratch_;
            const float* b = scratch_ + tau;
            for (int j = 0; j < W; ++j) { const float df = a[j] - b[j]; sum += df * df; }
            running += sum;
            cmnd_[tau] = running > 1.0e-12f ? sum * (float)tau / running : 1.0f;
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

        // Level gate (with 3 dB hysteresis) from the full-rate mono signal.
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
            const float period = mpc::clamp(tauF * (float)decim_, tMin_, tMax_);
            const float midi = 69.0f + 12.0f * std::log2((float)sr_ / period / 440.0f);

            // Reject single-hop octave jumps against a 3-point median.
            pushHist(midi);
            const float med = median3();
            if (histN_ < 3 || std::fabs(midi - med) < 5.0f)
            {
                period_ = period;
                voicedNow = true;
            }
        }

        if (voicedNow) hang_ = kHangHops;
        else if (hang_ > 0) --hang_;
        const bool voiced = voicedNow || hang_ > 0;
        voiced_ = voiced;

        float target = 0.0f;
        float coef = 1.0f - std::exp(-hopSec_ * 1000.0f / 25.0f);   // release toward no correction
        if (voiced)
        {
            const float p = 69.0f + 12.0f * std::log2((float)sr_ / period_ / 440.0f);
            const float noteRef = histN_ >= 3 ? median3() : p;
            float offness = 0.0f;
            const int note = chooseNote(noteRef, offness);
            // Threshold: leave notes that are already close enough alone.
            // Once a note is being corrected it stays corrected until it comes
            // back inside the threshold by a small margin (no flicker at the edge).
            if (tuning_) tuning_ = offness > tuneThresh_ - kThreshHyst;
            else         tuning_ = offness > tuneThresh_;
            if (tuneThresh_ >= 1.0f) tuning_ = false;   // 100 % tunes nothing
            target = tuning_ ? (float)note - p : 0.0f;
            coef = speedCoef_;
        }
        else
        {
            curNote_ = -1;
            histN_ = 0;
            tuning_ = false;
        }
        corr_ += coef * (target - corr_);
        ratio_ = std::pow(2.0f, corr_ / 12.0f);

        formantRatio_ += 0.3f * (formantTarget_ - formantRatio_);
    }

    // Returns the target note and, in `offness`, how far p is from it: 0 = on the
    // note, 1 = exactly midway to the neighbouring in-key note (works for any scale).
    int chooseNote(float p, float& offness)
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
        const float halfGap = 0.5f * (float)(hi - lo);
        offness = mpc::clamp(std::fabs(p - (float)curNote_) / halfGap, 0.0f, 1.0f);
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
        return (double)best;
    }

    // ---- one PSOLA grain ----------------------------------------------------
    // Output grain centred at n (output time), half-length L samples. It reads the
    // input around the analysis mark nearest-at-or-before (n - latency), at rate f
    // (formant ratio). Reads reach at most mark + L*f <= mark + period.
    void placeGrain(double n, float tin, float f, float L, float g)
    {
        const double tIn = n - (double)latency_;
        if (inMark_ > tIn || inMark_ < tIn - 3.0 * (double)tMax_) inMark_ = tIn;
        while (inMark_ + (double)tin <= tIn)
        {
            double next = inMark_ + (double)tin;
            if (voiced_) next = snapToPeak(next, tin, tIn);
            inMark_ = next;
        }
        const double m = inMark_;

        int64_t p0 = (int64_t)std::ceil(n - (double)L);
        const int64_t p1 = (int64_t)std::floor(n + (double)L);
        if (p0 < t_) p0 = t_;   // never write into already-emitted output
        const float invL = 1.0f / L;
        const float hScale = (float)kHannSize * invL;

        for (int64_t p = p0; p <= p1; ++p)
        {
            const float u = (float)((double)p - n);
            float hx = std::fabs(u) * hScale;
            if (hx >= (float)kHannSize) continue;
            const int hi = (int)hx;
            const float hf = hx - (float)hi;
            const float wv = g * (hann_[hi] + hf * (hann_[hi + 1] - hann_[hi]));

            const double r = m + (double)(u * f);
            const double rf = std::floor(r);
            const float fr = (float)(r - rf);
            const int64_t i0 = (int64_t)rf & mask_;
            const int64_t i1 = (i0 + 1) & mask_;
            const float sl = inL_[(size_t)i0] + fr * (inL_[(size_t)i1] - inL_[(size_t)i0]);
            const float sr = inR_[(size_t)i0] + fr * (inR_[(size_t)i1] - inR_[(size_t)i0]);
            const size_t o = (size_t)(p & mask_);
            accL_[o] += wv * sl;
            accR_[o] += wv * sr;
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

    std::vector<float> inL_, inR_, accL_, accR_, lpBuf_;
    bool voiced_ = false;
    size_t  size_ = 0;
    int64_t mask_ = 0;
    int64_t t_ = 0;

    mpc::dsp::Biquad lp1_, lp2_;
    float detBuf_[kDetBufSize] = {};
    float scratch_[kDetBufSize] = {};
    float cmnd_[kDetBufSize] = {};
    int   detPos_ = 0, decCount_ = 0, hopCount_ = 0;
    float sumSq_ = 0.0f;
    int   levelCount_ = 0;
    bool  gateOpen_ = false;
    int   hang_ = 0;
    float hist_[3] = {0, 0, 0};
    int   histN_ = 0;
    int   curNote_ = -1;

    float  period_ = 294.0f;      // current input period (samples)
    double nextOut_ = 0.0;        // next output grain centre
    double inMark_ = 0.0;         // current input analysis mark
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
    float speedCoef_ = 1.0f;
    mpc::dsp::Smoother mix_;
    float dryPow_ = 0.0f, wetPow_ = 0.0f, makeup_ = 1.0f;
    float powCoef_ = 0.0001f, gainCoef_ = 0.0001f;
};

MPC_PLUGIN_ENTRY(PitchSnap)
