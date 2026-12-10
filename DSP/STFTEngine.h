#pragma once
#include <juce_core/juce_core.h>
#include <juce_dsp/juce_dsp.h>
#include <array>
#include <vector>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <random>

// ============================================================================
//  STFTEngine — overlap-add STFT driving a serial chain of spectral stages.
//
//  FFT size and overlap are runtime-configurable. Everything is allocated ONCE
//  at kMaxFFTOrder in prepare(); configure() is allocation-free and may be
//  called from the audio thread via applyPendingConfig(). A configuration
//  change clears the spectral state and the latency-compensated dry line,
//  so expect ~fftSize samples of discontinuity — it's a structural change.
//
//  Latency is fftSize samples. The processor must call setLatencySamples()
//  whenever applyPendingConfig() returns true. (If a host misbehaves with
//  runtime latency changes, the alternative is to always report kMaxFFTSize
//  and delay BOTH paths by kMaxFFTSize - fftSize.)
//
//  Chain order (fixed, see 'order'):
//      Pitch Shift → Freq Shift → Robotise → Whisperise → Freeze
//
//  All per-frame smoothing is time-based, so changing hop size does not
//  change how fast parameters glide or how long freeze leaks.
// ============================================================================

static constexpr int kMaxSTFTChannels = 2;
static constexpr int kMinFFTOrder = 8;                     // 256
static constexpr int kMaxFFTOrder = 13;                    // 8192
static constexpr int kMaxFFTSize  = 1 << kMaxFFTOrder;
static constexpr int kMaxBins     = kMaxFFTSize / 2 + 1;
static constexpr int kNumFFTOrders = kMaxFFTOrder - kMinFFTOrder + 1;

inline float princarg (float x) noexcept          // wrap to (-pi, pi]
{
    constexpr float twoPi = juce::MathConstants<float>::twoPi;
    return x - twoPi * std::floor (x / twoPi + 0.5f);
}

// Time-based one-pole coefficient for a process that ticks once per 'interval' samples.
inline float smoothingCoeff (float intervalSamples, float fs, float timeSeconds) noexcept
{
    return 1.0f - std::exp (-intervalSamples / (fs * timeSeconds));
}

// Shared per-frame analysis handed to every stage.
struct STFTContext
{
    float fs {};
    int   fftSize {}, hopSize {}, numBins {};
    const float* instFreq    = nullptr;   // true freq per bin, rad/sample (current channel)
    const int*   peaks       = nullptr;   // shared across channels
    const int*   regionStart = nullptr;   // per peak, inclusive
    const int*   regionEnd   = nullptr;   // per peak, exclusive
    int          numPeaks    = 0;
    std::mt19937* rng        = nullptr;   // current channel's RNG
    juce::dsp::FFT* fft      = nullptr;   // transform of the CURRENT fftSize
    float*        fftScratch = nullptr;   // 2*fftSize floats, free for stage use inside process()
};

// ---------------------------------------------------------------------------
//  Cepstral spectral envelope (see notes on quefrency in the accompanying text)
//
//  env[b] = exp( IDFT( lifter(q) * DFT( log|X[b]| ) ) )[b]
//
//  Because log|X| is real and even (we mirror the half-spectrum), its DFT —
//  the real cepstrum — is also real and even. So BOTH transforms can be done
//  with a forward real FFT; the inverse is just forward/N for an even sequence.
//  qCut is the lifter cut-off in quefrency samples: everything slower than
//  qCut samples of "period" is kept (envelope), everything faster (harmonic
//  ripple with period fs/f0 samples) is discarded.
// ---------------------------------------------------------------------------
inline void cepstralEnvelope (const STFTContext& c, const float* mag, float* env, int qCut)
{
    const int N = c.fftSize, nb = c.numBins;
    float* buf = c.fftScratch;
    qCut = juce::jlimit (1, nb - 2, qCut);

    // 1. log-magnitude, mirrored to a full real even sequence
    for (int b = 0; b < nb; ++b)
        buf[b] = std::log (std::max (mag[b], 1.0e-6f));          // floor ≈ -120 dB
    for (int b = 1; b < nb - 1; ++b)
        buf[N - b] = buf[b];
    std::fill (buf + N, buf + 2 * N, 0.0f);
    c.fft->performRealOnlyForwardTransform (buf, true);          // -> interleaved complex, bins 0..N/2

    // 2. real cepstrum c[q] = Re(bin q) (Im ≈ 0 by symmetry). Apply lifter.
    //    Tapered (not brick-wall) to avoid Gibbs ripple in the envelope.
    //    In-place is safe: iteration q reads index 2q and writes index q.
    const int taperStart = (qCut * 3) / 4;
    for (int q = 0; q < nb; ++q)
    {
        const float cq = buf[2 * q];
        float w = 0.0f;
        if (q <= taperStart)      w = 1.0f;
        else if (q <= qCut)       w = 0.5f * (1.0f + std::cos (juce::MathConstants<float>::pi
                                          * (float)(q - taperStart) / (float)(qCut - taperStart + 1)));
        buf[q] = cq * w;
    }
    std::fill (buf + nb, buf + (N - qCut), 0.0f);                // stale complex data
    for (int q = 1; q <= qCut; ++q) buf[N - q] = buf[q];         // even symmetry
    std::fill (buf + N, buf + 2 * N, 0.0f);

    // 3. back to log-spectrum: for an even real sequence IDFT = DFT / N
    c.fft->performRealOnlyForwardTransform (buf, true);
    const float inv = 1.0f / (float) N;
    for (int b = 0; b < nb; ++b)
        env[b] = std::exp (buf[2 * b] * inv);
}

// ---------------------------------------------------------------------------
class SpectralStage
{
public:
    virtual ~SpectralStage() = default;
    virtual void prepare (int maxBins, int numChannels) = 0;                    // allocates, once
    virtual void configure (float fs, int fftSize, int hop, int numBins) = 0;   // allocation-free
    virtual void reset() {}
    virtual void beginFrame (const STFTContext&) {}
    virtual void process (const STFTContext&, int channel,
                          const float* inMag, const float* inPhase,
                          float* outMag, float* outPhase) = 0;   // in/out never alias

    void  setEnabled (bool b) noexcept  { enabledFlag = b; }
    void  setMix (float m) noexcept     { mixTarget = juce::jlimit (0.0f, 1.0f, m); }
    bool  enabled() const noexcept      { return enabledFlag; }
    void  setMixCoeff (float c) noexcept{ mixCoeff = c; }
    float tickMix() noexcept
    {
        mixState += mixCoeff * ((enabledFlag ? mixTarget : 0.0f) - mixState);
        return mixState;
    }
    bool wasEnabled = false;

private:
    bool  enabledFlag = false;
    float mixTarget = 1.0f, mixState = 0.0f, mixCoeff = 0.3f;
};

// ---------------------------------------------------------------------------
// Pitch shift with identity phase locking (Laroche/Dolson) and optional
// cepstral formant preservation.
//
// Formant preservation: E = cepstral envelope of the INPUT magnitude. When a
// bin b is moved to t, its magnitude is scaled by E[t]/E[b]. This is
// equivalent to whiten → shift → re-colour, but evaluated per bin so the
// noise floor in deep envelope valleys is never amplified first.
class PitchShiftStage : public SpectralStage
{
public:
    void setSemitones (float s) noexcept        { semiTarget = s; }
    void setFormantPreserve (bool b) noexcept   { formantOn = b; }
    // Envelope detail: lifter cut-off expressed as the highest f0 the envelope
    // must NOT follow. Lower = smoother envelope (less harmonic leakage, less
    // formant detail); higher = more detail but harmonics of low voices leak in.
    void setEnvelopeCutoffHz (float hz) noexcept{ envCutHz = juce::jlimit (100.0f, 4000.0f, hz); }

    void prepare (int maxBins, int numCh) override
    {
        channels = numCh;
        for (int c = 0; c < channels; ++c)
            synthAcc[(size_t) c].assign ((size_t) maxBins, 0.0f);
        env.assign ((size_t) maxBins, 1.0f);
    }
    void configure (float fs_, int, int hop_, int numBins_) override
    {
        fs = fs_; hop = hop_; numBins = numBins_;
        semiCoeff = smoothingCoeff ((float) hop, fs, 0.02f);                // ~20 ms glide
        qCut = juce::jlimit (2, numBins / 4, (int) std::lround (fs / envCutHz));
        reset();
    }
    void reset() override
    {
        for (int c = 0; c < channels; ++c)
            std::fill (synthAcc[(size_t) c].begin(), synthAcc[(size_t) c].end(), 0.0f);
        semiState = semiTarget;
    }
    void beginFrame (const STFTContext&) override
    {
        semiState += semiCoeff * (semiTarget - semiState);
        ratio = std::pow (2.0f, semiState / 12.0f);
        qCut  = juce::jlimit (2, numBins / 4, (int) std::lround (fs / envCutHz));
    }
    void process (const STFTContext& c, int ch, const float* inM, const float* inP,
                  float* outM, float* outP) override
    {
        auto* acc = synthAcc[(size_t) ch].data();
        if (std::abs (ratio - 1.0f) < 1.0e-4f)
        {
            for (int b = 0; b < numBins; ++b)
                { outM[b] = inM[b]; outP[b] = inP[b]; acc[b] = inP[b]; }
            return;
        }

        const float* E = nullptr;
        float eps = 0.0f;
        if (formantOn)
        {
            cepstralEnvelope (c, inM, env.data(), qCut);
            E = env.data();
            float mx = 0.0f;
            for (int b = 0; b < numBins; ++b) mx = std::max (mx, E[b]);
            eps = mx * 1.0e-3f + 1.0e-9f;                  // -60 dB relative floor on the ratio
        }

        std::fill (outM, outM + numBins, 0.0f);
        std::fill (outP, outP + numBins, 0.0f);
        for (int k = 0; k < c.numPeaks; ++k)
        {
            const int bp = c.peaks[k];
            const int tp = (int) std::lround ((float) bp * ratio);
            if (tp < 0 || tp >= numBins) continue;
            const int shift = tp - bp;
            acc[tp] = princarg (acc[tp] + c.instFreq[bp] * ratio * (float) hop);
            const float dphi = princarg (acc[tp] - inP[bp]);
            for (int b = c.regionStart[k]; b < c.regionEnd[k]; ++b)
            {
                const int t = b + shift;
                if (t < 0 || t >= numBins) continue;
                float g = 1.0f;
                if (E != nullptr)
                    g = juce::jlimit (0.05f, 20.0f, (E[t] + eps) / (E[b] + eps));   // ±26 dB guard
                outM[t] += inM[b] * g;
                outP[t]  = princarg (inP[b] + dphi);
            }
        }
    }
private:
    std::array<std::vector<float>, kMaxSTFTChannels> synthAcc;
    std::vector<float> env;
    int hop = 0, numBins = 0, channels = 0, qCut = 64;
    float fs = 44100.0f, semiTarget = 0, semiState = 0, ratio = 1, semiCoeff = 0.2f;
    float envCutHz = 500.0f;
    bool  formantOn = false;
};

// ---------------------------------------------------------------------------
class FreqShiftStage : public SpectralStage
{
public:
    void setShiftHz (float hz) noexcept { hzTarget = hz; }

    void prepare (int, int) override {}
    void configure (float fs_, int fftSize_, int hop_, int numBins_) override
    {
        fs = fs_; fftSize = fftSize_; hop = hop_; numBins = numBins_;
        hzCoeff = smoothingCoeff ((float) hop, fs, 0.02f);
        reset();
    }
    void reset() override { phaseAcc = 0.0f; hzState = hzTarget; }
    void beginFrame (const STFTContext&) override
    {
        hzState  += hzCoeff * (hzTarget - hzState);
        binShift  = (int) std::lround (hzState * (float) fftSize / fs);
        phaseAcc  = princarg (phaseAcc + juce::MathConstants<float>::twoPi
                                          * hzState * (float) hop / fs);
    }
    void process (const STFTContext&, int, const float* inM, const float* inP,
                  float* outM, float* outP) override
    {
        std::fill (outM, outM + numBins, 0.0f);
        std::fill (outP, outP + numBins, 0.0f);
        for (int b = 0; b < numBins; ++b)
        {
            const int t = b + binShift;
            if (t < 0 || t >= numBins) continue;
            outM[t] = inM[b];
            outP[t] = princarg (inP[b] + phaseAcc);
        }
    }
private:
    float fs = 44100, hzTarget = 0, hzState = 0, phaseAcc = 0, hzCoeff = 0.2f;
    int fftSize = 0, hop = 0, numBins = 0, binShift = 0;
};

// ---------------------------------------------------------------------------
class RobotiseStage : public SpectralStage
{
public:
    void prepare (int, int) override {}
    void configure (float, int, int, int numBins_) override { numBins = numBins_; }
    void process (const STFTContext&, int, const float* inM, const float*,
                  float* outM, float* outP) override
    {
        std::copy (inM, inM + numBins, outM);
        std::fill (outP, outP + numBins, 0.0f);
    }
private:
    int numBins = 0;
};

// ---------------------------------------------------------------------------
// Whisperise: random-phase resynthesis of a (optionally de-voiced) magnitude.
//
//   Smooth   [0..1]  blend |X| toward its cepstral envelope -> removes the
//                    harmonic comb (the "hoarse" part).
//   Scatter  [0..1]  per-frame energy-preserving redistribution of magnitude
//                    *within each analysis peak region* -> dissolves the
//                    surviving formant partials that keep the whisper voiced.
//   Randomness[0..1] phase random-walk step sigma (1 = scrambled every frame).
//   Width    [0..1]  scales a FIXED per-bin per-channel phase offset.
//   Tilt  [dB/oct]   spectral tilt, 0 dB @ 1 kHz.
//   Temporal [ms]    one-pole on the magnitudes across frames (kills the f0
//                    amplitude-buzz and smooths Scatter's grain).
//   High-Pass [Hz]   2nd-order magnitude HP.
class WhisperiseStage : public SpectralStage
{
public:
    void setHighPassHz   (float hz) noexcept { hpHz       = std::max (0.0f, hz); }
    void setSmooth       (float s)  noexcept { smooth     = juce::jlimit (0.0f, 1.0f, s); }
    void setScatter      (float s)  noexcept { scatter    = juce::jlimit (0.0f, 1.0f, s); }
    void setRandomness   (float r)  noexcept { randomness = juce::jlimit (0.0f, 1.0f, r); }
    void setWidth        (float w)  noexcept { width      = juce::jlimit (0.0f, 1.0f, w); }
    void setTiltDbPerOct (float t)  noexcept { tiltDb     = juce::jlimit (-12.0f, 12.0f, t); }
    void setTemporalMs   (float ms) noexcept { tSmoothMs  = std::max (0.0f, ms); }

    void prepare (int maxBins, int numCh) override
    {
        channels = numCh;
        phaseState.assign ((size_t) maxBins, 0.0f);
        tiltGain  .assign ((size_t) maxBins, 1.0f);
        env       .assign ((size_t) maxBins, 0.0f);
        scatterTmp.assign ((size_t) maxBins, 0.0f);
        for (int c = 0; c < channels; ++c)
        {
            perturb[(size_t) c].assign ((size_t) maxBins, 0.0f);
            smMag  [(size_t) c].assign ((size_t) maxBins, 0.0f);
        }
        rng.seed (0x5bd1e995u);
    }

    void configure (float fs_, int fftSize_, int hop_, int numBins_) override
    {
        fs = fs_; fftSize = fftSize_; hop = hop_; numBins = numBins_;
        binHz      = fs / (float) fftSize_;
        qCut       = juce::jlimit (2, numBins / 4, (int) std::lround (fs / 280.0f));
        tiltCached = -1.0e30f;
        reset();
    }

    void reset() override
    {
        for (int c = 0; c < channels; ++c)
        {
            std::fill (smMag[(size_t) c].begin(), smMag[(size_t) c].end(), 0.0f);
            smReady[c] = false;
        }
        for (int b = 0; b < numBins; ++b)
        {
            phaseState[(size_t) b] = uni (rng);
            perturb[0][(size_t) b] = 0.0f;
            for (int c = 1; c < channels; ++c)
                perturb[(size_t) c][(size_t) b] = uni (rng);
        }
    }

    void beginFrame (const STFTContext&) override
    {
        tCoeff = (tSmoothMs < 0.1f) ? 1.0f
               : smoothingCoeff ((float) hop, fs, tSmoothMs * 0.001f);

        if (tiltDb != tiltCached)
        {
            tiltCached = tiltDb;
            const float ref = 1000.0f;
            for (int b = 0; b < numBins; ++b)
            {
                const float f = std::max (binHz, (float) b * binHz);
                tiltGain[(size_t) b] = std::pow (10.0f, (tiltDb * std::log2 (f / ref)) / 20.0f);
            }
        }

        if (randomness >= 0.999f)
            for (int b = 0; b < numBins; ++b) phaseState[(size_t) b] = uni (rng);
        else
        {
            const float sigma = randomness * randomness * 4.0f;
            for (int b = 0; b < numBins; ++b)
                phaseState[(size_t) b] = princarg (phaseState[(size_t) b] + sigma * gauss (rng));
        }
    }

    void process (const STFTContext& c, int ch, const float* inM, const float*,
                  float* outM, float* outP) override
    {
        // 1) comb-flattening toward the cepstral envelope
        if (smooth > 1.0e-3f)
        {
            cepstralEnvelope (c, inM, env.data(), qCut);
            for (int b = 0; b < numBins; ++b)
            {
                const float lm = std::log (std::max (inM[b],          1.0e-9f));
                const float le = std::log (std::max (env[(size_t) b], 1.0e-9f));
                outM[b] = std::exp (lm + smooth * (le - lm));
            }
        }
        else
            std::copy (inM, inM + numBins, outM);

        // 2) tilt + magnitude high-pass
        const float fc2 = hpHz * hpHz;
        const bool  hp  = hpHz > 1.0f;
        for (int b = 0; b < numBins; ++b)
        {
            float m = outM[b] * tiltGain[(size_t) b];
            if (hp)
            {
                const float f = (float) b * binHz, f2 = f * f;
                m *= f2 / (f2 + fc2);
            }
            outM[b] = m;
        }

        // 3) scatter: smear energy inside each peak region (region total preserved)
        if (scatter > 1.0e-3f && c.numPeaks > 0)
        {
            auto* tmp = scatterTmp.data();
            for (int k = 0; k < c.numPeaks; ++k)
            {
                const int s = c.regionStart[k], e = c.regionEnd[k];
                double e0 = 0.0, e1 = 0.0;
                for (int b = s; b < e; ++b)
                {
                    const float g = std::exp (1.8f * gauss (rng));
                    tmp[b] = outM[b] * g;
                    e0 += (double) outM[b] * outM[b];
                    e1 += (double) tmp[b]  * tmp[b];
                }
                const float scl = (e1 > 1.0e-20) ? (float) std::sqrt (e0 / e1) : 1.0f;
                for (int b = s; b < e; ++b)
                    outM[b] += scatter * (tmp[b] * scl - outM[b]);
            }
        }

        // 4) temporal smoothing of the magnitude envelope
        auto* sm = smMag[(size_t) ch].data();
        if (! smReady[ch]) { std::copy (outM, outM + numBins, sm); smReady[ch] = true; }
        for (int b = 0; b < numBins; ++b)
        {
            sm[b] += tCoeff * (outM[b] - sm[b]);
            outM[b] = sm[b];
        }

        // 5) phase
        const auto* pert = perturb[(size_t) ch].data();
        for (int b = 0; b < numBins; ++b)
            outP[b] = princarg (phaseState[(size_t) b] + width * pert[b]);
    }

private:
    int   channels = 0, numBins = 0, fftSize = 0, hop = 0, qCut = 64;
    float fs = 44100.0f, binHz = 1.0f, hpHz = 0.0f;
    float smooth = 0.0f, scatter = 0.0f, randomness = 1.0f, width = 1.0f, tiltDb = 0.0f, tSmoothMs = 0.0f;
    float tCoeff = 1.0f, tiltCached = -1.0e30f;
    bool  smReady[kMaxSTFTChannels] {};
    std::vector<float> phaseState, tiltGain, env, scatterTmp;
    std::array<std::vector<float>, kMaxSTFTChannels> perturb, smMag;
    std::mt19937 rng;
    std::uniform_real_distribution<float> uni {
        -juce::MathConstants<float>::pi, juce::MathConstants<float>::pi };
    std::normal_distribution<float> gauss { 0.0f, 1.0f };
};


// ---------------------------------------------------------------------------
// Freeze. Phase Mode decides the artefact character:
//   Locked : leader/follower - rigid partials, but inter-peak bins flutter at
//            the hop rate (worse on small windows / low overlap).
//   Free   : every bin advances by its own captured instantaneous frequency ->
//            overlap-adds cleanly at ANY FFT/overlap. Clean sustained freeze.
//   Noisy  : leaders locked, valley bins re-randomised every frame -> the
//            "hovering UFO" bed (pair with a small window + 50% overlap).
// Blend == 1.0 is a perfectly static capture; below 1.0 the live spectrum
// bleeds back in (0.9 ~= a 110 ms follower, NOT a hold).
class FreezeStage : public SpectralStage
{
public:
    enum PhaseMode { Locked = 0, Free = 1, Noisy = 2 };

    void setBlend         (float b)  noexcept { blendTarget = juce::jlimit (0.0f, 1.0f, b); }
    void setJitter        (float j)  noexcept { jitter      = juce::jlimit (0.0f, 1.0f, j); }
    void setPhaseMode     (int m)    noexcept { phaseMode   = juce::jlimit (0, 2, m); }
    void setDecay         (float d)  noexcept { decayTarget = juce::jlimit (0.0f, 1.0f, d); }
    void setBlur          (float a)  noexcept { blurA       = juce::jlimit (0.0f, 0.5f, a); }
    void setPitchSemis    (float s)  noexcept { pitchTarget = juce::jlimit (-24.0f, 24.0f, s); }
    void setBand          (float hz, bool low) noexcept { xoverHz = std::max (0.0f, hz); freezeLow = low; }
    void setRetriggerMs   (float ms) noexcept { retrigMs    = std::max (0.0f, ms); }
    void setInputFollow   (float a)  noexcept { followAmt   = juce::jlimit (0.0f, 1.0f, a); }
    void setCaptureFrames (int f)    noexcept { captureFrames = juce::jlimit (1, 8, f); }
    void setSmear (float s) noexcept { coh = juce::jlimit (0.0f, 1.0f, s); }

    void prepare (int maxBins, int numCh) override
    {
        channels = numCh;
        blurTmp.assign ((size_t) maxBins, 0.0f);
        for (int c = 0; c < channels; ++c)
        {
            fMag  [(size_t) c].assign ((size_t) maxBins, 0.0f);
            fPhase[(size_t) c].assign ((size_t) maxBins, 0.0f);
            fDelta[(size_t) c].assign ((size_t) maxBins, 0.0f);
            fOffs [(size_t) c].assign ((size_t) maxBins, 0.0f);
            leader[(size_t) c].assign ((size_t) maxBins, 0);
            gPhase[(size_t) c].assign ((size_t) maxBins, 0.0f);
            scanM [(size_t) c].assign ((size_t) maxBins, 0.0f);
            scanP [(size_t) c].assign ((size_t) maxBins, 0.0f);
            scanD [(size_t) c].assign ((size_t) maxBins, 0.0f);
        }
    }

    void configure (float fs_, int fftSize_, int hop_, int numBins_) override
    {
        fs = fs_; fftSize = fftSize_; hop = hop_; numBins = numBins_;
        binHz       = fs / (float) fftSize_;
        hopRatio    = (float) hop / (512.0f * fs / 44100.0f);
        blendCoeff  = smoothingCoeff ((float) hop, fs, 0.05f);
        decayCoeff  = smoothingCoeff ((float) hop, fs, 0.05f);
        pitchCoeff  = smoothingCoeff ((float) hop, fs, 0.08f);
        followCoeff = smoothingCoeff ((float) hop, fs, 0.03f);
        reset();
    }

    void reset() override
    {
        for (int c = 0; c < kMaxSTFTChannels; ++c)
        {
            captured[c] = false;
            scanBestE[c] = 0.0f; scanCount[c] = 0; scanFrames[c] = 0;
            framesSince[c] = 0;  refEnergy[c] = 1.0f; followEnv[c] = 0.0f;
            peakE[c] = 0.0f;     hotFrames[c] = 0;
            std::fill (scanM [(size_t) c].begin(), scanM [(size_t) c].end(), 0.0f);
            std::fill (gPhase[(size_t) c].begin(), gPhase[(size_t) c].end(), 0.0f);
        }
        blendState = blendTarget; decayState = decayTarget; pitchState = pitchTarget;
    }

    void beginFrame (const STFTContext&) override
    {
        blendState += blendCoeff * (blendTarget - blendState);
        if (blendState >= 0.999f)
            blendEff = 1.0f;                                           // true static hold
        else
        {
            const float tHold  = 0.03f * std::pow (2000.0f, blendState);   // 30 ms .. 60 s
            const float refHop = 512.0f * fs / 44100.0f;
            blendEff = std::pow (std::exp (-refHop / (fs * tHold)), hopRatio);
        }

        decayState += decayCoeff * (decayTarget - decayState);
        decayEff    = std::pow (juce::jlimit (0.0f, 1.0f, decayState), hopRatio);
        pitchState += pitchCoeff * (pitchTarget - pitchState);
        pitchRatio  = std::pow (2.0f, pitchState / 12.0f);
        retrigFrames = (retrigMs > 1.0f)
                     ? juce::jmax (1, (int) std::lround (retrigMs * 0.001f * fs / (float) hop)) : 0;
    }

    void process (const STFTContext& c, int ch, const float* inM, const float* inP,
                  float* outM, float* outP) override
    {
        auto* M = fMag  [(size_t) ch].data();  auto* P = fPhase[(size_t) ch].data();
        auto* D = fDelta[(size_t) ch].data();  auto* O = fOffs [(size_t) ch].data();
        auto* L = leader[(size_t) ch].data();  auto* G = gPhase[(size_t) ch].data();

        float eLive = 0.0f;
        for (int b = 0; b < numBins; ++b) eLive += inM[b] * inM[b];
        eLive /= (float) numBins;                                       // mean power -> size independent

        peakE[ch] = std::max (peakE[ch] * 0.9995f, eLive);              // loudest-seen, slow decay
        const float armThresh = std::max (kHardFloor, 0.25f * peakE[ch]);   // within ~12 dB of loudest

        // ---------------------------------------------------------- scan
        if (! captured[ch])
        {
            const bool meaningful = eLive > armThresh;
            if (meaningful)
            {
                for (int b = 0; b < numBins; ++b) scanM[(size_t) ch][(size_t) b] += inM[b];
                if (eLive > scanBestE[ch])
                {
                    scanBestE[ch] = eLive;
                    std::copy (inP, inP + numBins, scanP[(size_t) ch].begin());
                    for (int b = 0; b < numBins; ++b)
                        scanD[(size_t) ch][(size_t) b] = c.instFreq[b] * (float) hop;
                }
                ++scanCount[ch];
            }
            ++scanFrames[ch];

            std::copy (inM, inM + numBins, outM);                        // live through while arming
            std::copy (inP, inP + numBins, outP);

            if (scanCount[ch] < captureFrames
                && (scanCount[ch] == 0 || scanFrames[ch] < captureFrames * 12))
                return;

            const float inv = 1.0f / (float) scanCount[ch];
            float refE = 0.0f;
            for (int b = 0; b < numBins; ++b) { M[b] = scanM[(size_t) ch][(size_t) b] * inv; refE += M[b] * M[b]; }
            refE /= (float) numBins;

            if (refE < std::max (kHardFloor, 0.15f * peakE[ch]))         // latched on a dip -> drop it
            {
                scanBestE[ch] = 0.0f; scanCount[ch] = 0; scanFrames[ch] = 0;
                std::fill (scanM[(size_t) ch].begin(), scanM[(size_t) ch].end(), 0.0f);
                return;
            }

            for (int b = 0; b < numBins; ++b)
            {
                P[b] = scanP[(size_t) ch][(size_t) b];
                D[b] = scanD[(size_t) ch][(size_t) b];
                G[b] = P[b];
            }
            for (int k = 0; k < c.numPeaks; ++k)
            {
                const int pk = c.peaks[k];
                for (int b = c.regionStart[k]; b < c.regionEnd[k]; ++b)
                    { L[b] = pk; O[b] = princarg (P[b] - P[pk]); }
            }
            refEnergy[ch]  = std::max (refE, 1.0e-12f);
            followEnv[ch]  = std::sqrt (refEnergy[ch]);
            captured[ch]   = true;
            framesSince[ch]= 0; hotFrames[ch] = 0;
            return;
        }

        // --------------- auto re-arm: player keeps feeding a much louder signal
        if (eLive > 6.0f * refEnergy[ch])
        {
            if (++hotFrames[ch] >= 6)
            {
                captured[ch] = false;
                scanBestE[ch] = 0.0f; scanCount[ch] = 0; scanFrames[ch] = 0; hotFrames[ch] = 0;
                std::fill (scanM[(size_t) ch].begin(), scanM[(size_t) ch].end(), 0.0f);
                std::copy (inM, inM + numBins, outM);
                std::copy (inP, inP + numBins, outP);
                return;
            }
        }
        else hotFrames[ch] = 0;

        // ------------------------------------------------------- evolve
        const float bl = blendEff;
        if (bl < 0.99999f)
        {
            const float k = 1.0f - bl;
            float refE = 0.0f;
            for (int b = 0; b < numBins; ++b)
            {
                M[b] = M[b] * bl + inM[b] * k;
                D[b] = D[b] * bl + c.instFreq[b] * (float) hop * k;
                refE += M[b] * M[b];
            }
            refEnergy[ch] = std::max (refE / (float) numBins, 1.0e-12f);  // keep re-arm test honest
        }

        if (decayEff < 0.999999f)
            for (int b = 0; b < numBins; ++b) M[b] *= decayEff;

        if (blurA > 1.0e-4f)
        {
            const float nrm = 1.0f / (1.0f + 2.0f * blurA);
            blurTmp[0] = (M[0] + 2.0f * blurA * M[1]) * nrm;
            for (int b = 1; b < numBins - 1; ++b)
                blurTmp[(size_t) b] = (M[b] + blurA * (M[b - 1] + M[b + 1])) * nrm;
            blurTmp[(size_t)(numBins - 1)] = (M[numBins - 1] + 2.0f * blurA * M[numBins - 2]) * nrm;
            std::copy (blurTmp.begin(), blurTmp.begin() + numBins, M);
        }

        auto jit = [&] { return jitter > 0.0f ? jitter * jitDist (*c.rng) : 0.0f; };
        if (phaseMode == Locked)
        {
            for (int b = 0; b < numBins; ++b) if (L[b] == b) P[b] = princarg (P[b] + D[b] + jit());
            for (int b = 0; b < numBins; ++b) if (L[b] != b) P[b] = princarg (P[L[b]] + O[b]);
        }
        else if (phaseMode == Free)
        {
            const float stepNom = juce::MathConstants<float>::twoPi * (float) hop / (float) fftSize;
            for (int b = 0; b < numBins; ++b)
            {
                const float dUse = D[b] + coh * (stepNom * (float) b - D[b]);   // <- Smear
                P[b] = princarg (P[b] + dUse + jit());
            }
        }
        else // Noisy
        {
            for (int b = 0; b < numBins; ++b)
                P[b] = (L[b] == b) ? princarg (P[b] + D[b] + jit()) : jitDist (*c.rng);
        }

        float followGain = 1.0f;
        if (followAmt > 1.0e-3f)
        {
            followEnv[ch] += followCoeff * (std::sqrt (eLive) - followEnv[ch]);
            const float r = followEnv[ch] / std::sqrt (refEnergy[ch]);
            followGain = (1.0f - followAmt) + followAmt * juce::jlimit (0.0f, 4.0f, r);
        }

        const int  xb      = (xoverHz > 1.0f)
                           ? juce::jlimit (1, numBins - 1, (int) std::lround (xoverHz / binHz)) : -1;
        const bool repitch = std::abs (pitchRatio - 1.0f) > 1.0e-3f;

        for (int t = 0; t < numBins; ++t)
        {
            const bool frozenHere = (xb < 0) || (freezeLow ? (t < xb) : (t >= xb));
            if (! frozenHere) { outM[t] = inM[t]; outP[t] = inP[t]; continue; }

            if (! repitch) { outM[t] = M[t] * followGain; outP[t] = P[t]; G[t] = P[t]; }
            else
            {
                const float sb = (float) t / pitchRatio;
                const int   i  = (int) std::floor (sb);
                if (i < 0 || i + 1 >= numBins) { outM[t] = 0.0f; outP[t] = 0.0f; continue; }
                const float fr = sb - (float) i;
                outM[t] = (M[i] + fr * (M[i + 1] - M[i])) * followGain;
                G[t]    = princarg (G[t] + D[i] * pitchRatio + jit());
                outP[t] = G[t];
            }
        }

        if (retrigFrames > 0 && ++framesSince[ch] >= retrigFrames)
        {
            captured[ch] = false;
            scanBestE[ch] = 0.0f; scanCount[ch] = 0; scanFrames[ch] = 0;
            std::fill (scanM[(size_t) ch].begin(), scanM[(size_t) ch].end(), 0.0f);
        }
    }

private:
    static constexpr float kHardFloor = 1.0e-7f;          // mean-power digital-silence guard
    float peakE     [kMaxSTFTChannels] {};                // slow-decaying "loudest seen" reference
    int   hotFrames [kMaxSTFTChannels] {};                // consecutive frames live >> frozen
    int   fftSize = 0;
    float coh = 0.15f;                                    // Free-mode coherence ("Smear")

    std::array<std::vector<float>, kMaxSTFTChannels> fMag, fPhase, fDelta, fOffs, gPhase;
    std::array<std::vector<float>, kMaxSTFTChannels> scanM, scanP, scanD;
    std::array<std::vector<int>,   kMaxSTFTChannels> leader;
    std::vector<float> blurTmp;

    bool  captured [kMaxSTFTChannels] {};
    float scanBestE[kMaxSTFTChannels] {};
    int   scanCount[kMaxSTFTChannels] {}, scanFrames[kMaxSTFTChannels] {}, framesSince[kMaxSTFTChannels] {};
    float refEnergy[kMaxSTFTChannels] {}, followEnv[kMaxSTFTChannels] {};

    int   hop = 0, numBins = 0, channels = 0, captureFrames = 3, retrigFrames = 0, phaseMode = Free;
    float fs = 44100.0f, binHz = 1.0f, hopRatio = 1.0f;
    float blendTarget = 1.0f, blendState = 1.0f, blendEff = 1.0f, blendCoeff = 0.2f;
    float decayTarget = 1.0f, decayState = 1.0f, decayEff = 1.0f, decayCoeff = 0.2f;
    float pitchTarget = 0.0f, pitchState = 0.0f, pitchRatio = 1.0f, pitchCoeff = 0.2f;
    float followCoeff = 0.2f, followAmt = 0.0f;
    float jitter = 0.0f, blurA = 0.0f, retrigMs = 0.0f, xoverHz = 0.0f;
    bool  freezeLow = true;
    std::uniform_real_distribution<float> jitDist {
        -juce::MathConstants<float>::pi, juce::MathConstants<float>::pi };
};

// ===========================================================================
class STFTEngine
{
public:
    static constexpr int kMaxChannels = kMaxSTFTChannels;

    // Allocates everything at maximum size. fftOrder/overlapExp are the initial config.
    void prepare (double sampleRate, int numChannels, int fftOrder = 11, int overlapExp = 2)
    {
        fs       = (float) sampleRate;
        channels = juce::jlimit (1, kMaxChannels, numChannels);

        for (int o = kMinFFTOrder; o <= kMaxFFTOrder; ++o)
            ffts[(size_t)(o - kMinFFTOrder)] = std::make_unique<juce::dsp::FFT> (o);

        window .assign ((size_t) kMaxFFTSize, 0.0f);
        invNorm.assign ((size_t) kMaxFFTSize / 2, 0.0f);          // hop <= fftSize/2
        fftBuf .assign ((size_t)(2 * kMaxFFTSize), 0.0f);
        meanMag.assign ((size_t) kMaxBins, 0.0f);
        scratchM.assign ((size_t) kMaxBins, 0.0f);
        scratchP.assign ((size_t) kMaxBins, 0.0f);
        peaks.assign ((size_t) kMaxBins, 0);
        regionStart.assign ((size_t) kMaxBins, 0);
        regionEnd.assign ((size_t) kMaxBins, 0);
        for (int c = 0; c < channels; ++c)
        {
            fifo    [(size_t) c].assign ((size_t) kMaxFFTSize, 0.0f);
            acc     [(size_t) c].assign ((size_t)(2 * kMaxFFTSize), 0.0f);
            dryDelay[(size_t) c].assign ((size_t) kMaxFFTSize, 0.0f);
            prevAnal[(size_t) c].assign ((size_t) kMaxBins, 0.0f);
            instFreq[(size_t) c].assign ((size_t) kMaxBins, 0.0f);
            chainM  [(size_t) c].assign ((size_t) kMaxBins, 0.0f);
            chainP  [(size_t) c].assign ((size_t) kMaxBins, 0.0f);
            rng[(size_t) c].seed (0x9e3779b9u * (uint32_t)(c + 1));
        }
        mixCoeffSample = smoothingCoeff (1.0f, fs, 0.01f);         // ~10 ms
        order = { &pitch, &shift, &robot, &whisper, &freeze };
        for (auto* s : order) s->prepare (kMaxBins, channels);

        wetSm = 0.0f; wetWasRunning = false;
        pendingOrder = curOrder = juce::jlimit (kMinFFTOrder, kMaxFFTOrder, fftOrder);
        pendingOvl   = curOvl   = juce::jlimit (1, 4, overlapExp);
        configure();
    }

    // Request a configuration; applied at the next applyPendingConfig().
    void setConfig (int fftOrder, int overlapExp) noexcept
    {
        pendingOrder = juce::jlimit (kMinFFTOrder, kMaxFFTOrder, fftOrder);
        pendingOvl   = juce::jlimit (1, 4, overlapExp);            // hop = fftSize >> ovl
    }
    // Call once per block BEFORE processBlock. Returns true if latency changed.
    bool applyPendingConfig()
    {
        if (pendingOrder == curOrder && pendingOvl == curOvl) return false;
        curOrder = pendingOrder; curOvl = pendingOvl;
        configure();
        return true;
    }

    int  getLatencySamples() const noexcept { return fftSize; }
    int  getFFTSize()        const noexcept { return fftSize; }
    int  getHopSize()        const noexcept { return hopSize; }
    void setEnabled (bool b) noexcept       { engineOn = b; }
    void setMix (float m) noexcept          { mixTarget = juce::jlimit (0.0f, 1.0f, m); }

    void setPitch   (bool on, float mix, float semis, bool formant)
        { pitch.setEnabled (on); pitch.setMix (mix); pitch.setSemitones (semis); pitch.setFormantPreserve (formant); }
    void setShift   (bool on, float mix, float hz)    { shift.setEnabled (on);   shift.setMix (mix);   shift.setShiftHz (hz); }
    void setRobot   (bool on, float mix)              { robot.setEnabled (on);   robot.setMix (mix); }
    void setWhisper (bool on, float mix, float hpHz,
                     float smooth, float scatter, float randomness, float width,
                     float tiltDb, float temporalMs)
    {
        whisper.setEnabled (on);      whisper.setMix (mix);
        whisper.setHighPassHz (hpHz); whisper.setSmooth (smooth);
        whisper.setScatter (scatter);
        whisper.setRandomness (randomness); whisper.setWidth (width);
        whisper.setTiltDbPerOct (tiltDb);   whisper.setTemporalMs (temporalMs);
    }

    void setFreeze  (bool on, float mix, float blend, float jitter, int phaseMode, float smear,
                     float decay, float blur, float pitchSemis,
                     float bandHz, bool bandLow, float retrigMs,
                     float inputFollow, int captureFrames)
    {
        freeze.setEnabled (on);  freeze.setMix (mix);
        freeze.setBlend (blend); freeze.setJitter (jitter);
        freeze.setPhaseMode (phaseMode); freeze.setSmear (smear);
        freeze.setDecay (decay); freeze.setBlur (blur); freeze.setPitchSemis (pitchSemis);
        freeze.setBand (bandHz, bandLow); freeze.setRetriggerMs (retrigMs);
        freeze.setInputFollow (inputFollow); freeze.setCaptureFrames (captureFrames);
    }

    void processBlock (float* const* chans, int numChIn, int n)
    {
        const int nc = juce::jmin (numChIn, channels);
        for (int i = 0; i < n; ++i)
        {
            wetSm += mixCoeffSample * ((engineOn ? mixTarget : 0.0f) - wetSm);
            const bool run = engineOn || wetSm > 1.0e-4f;
            if (! run && wetWasRunning) clearSpectralState();
            wetWasRunning = run;

            const float norm = invNorm[(size_t) normPhase];
            for (int c = 0; c < nc; ++c)
            {
                float in = chans[c][i];
                if (! std::isfinite (in)) in = 0.0f;
                float& d = dryDelay[(size_t) c][(size_t) dryPos];
                const float dry = d; d = in;
                float out = dry;
                if (run)
                {
                    fifo[(size_t) c][(size_t) fifoIdx] = in;
                    float& a = acc[(size_t) c][(size_t) accRead];
                    float wet = a * norm; a = 0.0f;
                    if (! std::isfinite (wet)) wet = 0.0f;
                    out = dry + wetSm * (wet - dry);
                }
                chans[c][i] = out;
            }
            if (++dryPos >= fftSize) dryPos = 0;
            if (run)
            {
                if (++accRead   >= accSize) accRead   = 0;
                if (++normPhase >= hopSize) normPhase = 0;
                if (++fifoIdx   >= fftSize)
                {
                    processFrame (nc);
                    for (int c = 0; c < nc; ++c)
                        std::memmove (fifo[(size_t) c].data(),
                                      fifo[(size_t) c].data() + hopSize,
                                      (size_t)(fftSize - hopSize) * sizeof (float));
                    fifoIdx = fftSize - hopSize;
                }
            }
        }
    }

private:
    void configure()                                   // allocation-free
    {
        fftSize = 1 << curOrder;
        hopSize = fftSize >> curOvl;
        numBins = fftSize / 2 + 1;
        accSize = fftSize * 2;
        fft     = ffts[(size_t)(curOrder - kMinFFTOrder)].get();

        for (int i = 0; i < fftSize; ++i)              // periodic Hann
            window[(size_t) i] = 0.5f * (1.0f - std::cos (
                juce::MathConstants<float>::twoPi * (float) i / (float) fftSize));

        for (int j = 0; j < hopSize; ++j)              // numeric OLA normalisation (w² at analysis+synthesis)
        {
            float s = 0.0f;
            for (int k = j; k < fftSize; k += hopSize)
                s += window[(size_t) k] * window[(size_t) k];
            invNorm[(size_t) j] = s > 1.0e-6f ? 1.0f / s : 0.0f;
        }

        const float frameCoeff = smoothingCoeff ((float) hopSize, fs, 0.05f);   // ~50 ms stage mix fades
        for (auto* s : order)
        {
            s->configure (fs, fftSize, hopSize, numBins);
            s->setMixCoeff (frameCoeff);
        }
        for (int c = 0; c < channels; ++c)
            std::fill (dryDelay[(size_t) c].begin(), dryDelay[(size_t) c].end(), 0.0f);
        dryPos = 0;
        clearSpectralState();
    }

    void clearSpectralState()
    {
        for (int c = 0; c < channels; ++c)
        {
            std::fill (fifo[(size_t) c].begin(),     fifo[(size_t) c].end(),     0.0f);
            std::fill (acc[(size_t) c].begin(),      acc[(size_t) c].end(),      0.0f);
            std::fill (prevAnal[(size_t) c].begin(), prevAnal[(size_t) c].end(), 0.0f);
        }
        fifoIdx = 0; accRead = 0; normPhase = 0;
        for (auto* s : order) { s->reset(); s->wasEnabled = false; }
    }

    void processFrame (int nc)
    {
        const float fpb = juce::MathConstants<float>::twoPi / (float) fftSize;

        for (int c = 0; c < nc; ++c)
        {
            auto* buf = fftBuf.data();
            for (int i = 0; i < fftSize; ++i)
                buf[i] = fifo[(size_t) c][(size_t) i] * window[(size_t) i];
            std::fill (buf + fftSize, buf + 2 * fftSize, 0.0f);
            fft->performRealOnlyForwardTransform (buf, true);

            auto* M  = chainM[(size_t) c].data();   auto* P  = chainP[(size_t) c].data();
            auto* F  = instFreq[(size_t) c].data(); auto* PA = prevAnal[(size_t) c].data();
            for (int b = 0; b < numBins; ++b)
            {
                const float re = buf[2 * b], im = buf[2 * b + 1];
                M[b] = std::sqrt (re * re + im * im);
                const float ph = std::atan2 (im, re);
                P[b] = ph;
                const float dv = princarg (ph - PA[b] - (float) b * fpb * (float) hopSize);
                F[b]  = (float) b * fpb + dv / (float) hopSize;
                PA[b] = ph;
            }
        }

        findPeaks (nc);

        STFTContext ctx;
        ctx.fs = fs; ctx.fftSize = fftSize; ctx.hopSize = hopSize; ctx.numBins = numBins;
        ctx.peaks = peaks.data(); ctx.numPeaks = numPeaks;
        ctx.regionStart = regionStart.data(); ctx.regionEnd = regionEnd.data();
        ctx.fft = fft; ctx.fftScratch = fftBuf.data();          // fftBuf is free between analysis and synthesis

        for (auto* st : order)
        {
            const bool en = st->enabled();
            if (en && ! st->wasEnabled) st->reset();
            st->wasEnabled = en;
            const float m = st->tickMix();
            if (m < 1.0e-3f) continue;
            st->beginFrame (ctx);
            for (int c = 0; c < nc; ++c)
            {
                std::memcpy (scratchM.data(), chainM[(size_t) c].data(), (size_t) numBins * sizeof (float));
                std::memcpy (scratchP.data(), chainP[(size_t) c].data(), (size_t) numBins * sizeof (float));
                ctx.instFreq = instFreq[(size_t) c].data();
                ctx.rng      = &rng[(size_t) c];
                st->process (ctx, c, scratchM.data(), scratchP.data(),
                             chainM[(size_t) c].data(), chainP[(size_t) c].data());
                if (m < 0.999f)
                    blendPolar (scratchM.data(), scratchP.data(),
                                chainM[(size_t) c].data(), chainP[(size_t) c].data(), m);
            }
        }

        for (int c = 0; c < nc; ++c)
        {
            auto* buf = fftBuf.data();
            auto* M = chainM[(size_t) c].data(); auto* P = chainP[(size_t) c].data();
            for (int b = 0; b < numBins; ++b)
            {
                buf[2 * b]     = M[b] * std::cos (P[b]);
                buf[2 * b + 1] = M[b] * std::sin (P[b]);
            }
            buf[1] = 0.0f;
            buf[2 * (numBins - 1) + 1] = 0.0f;
            for (int b = 1; b < numBins - 1; ++b)
            {
                buf[2 * (fftSize - b)]     =  buf[2 * b];
                buf[2 * (fftSize - b) + 1] = -buf[2 * b + 1];
            }
            fft->performRealOnlyInverseTransform (buf);
            for (int i = 0; i < fftSize; ++i)
            {
                int idx = accRead + i; if (idx >= accSize) idx -= accSize;
                acc[(size_t) c][(size_t) idx] += buf[i] * window[(size_t) i];
            }
        }
    }

    void findPeaks (int nc)
    {
        auto* m = meanMag.data();
        std::fill (m, m + numBins, 0.0f);
        for (int c = 0; c < nc; ++c)
            for (int b = 0; b < numBins; ++b)
                m[b] += chainM[(size_t) c][(size_t) b];

        numPeaks = 0;
        for (int b = 2; b < numBins - 2; ++b)
            if (m[b] > m[b-1] && m[b] > m[b-2] && m[b] >= m[b+1] && m[b] >= m[b+2])
                peaks[(size_t) numPeaks++] = b;
        if (numPeaks == 0)
        {
            int best = 0;
            for (int b = 1; b < numBins; ++b) if (m[b] > m[best]) best = b;
            peaks[0] = best; numPeaks = 1;
        }
        regionStart[0] = 0;
        for (int k = 1; k < numPeaks; ++k)
        {
            const int mid = (peaks[(size_t)(k - 1)] + peaks[(size_t) k] + 1) / 2;
            regionEnd[(size_t)(k - 1)] = mid;
            regionStart[(size_t) k]    = mid;
        }
        regionEnd[(size_t)(numPeaks - 1)] = numBins;
    }

    void blendPolar (const float* dM, const float* dP, float* wM, float* wP, float m)
    {
        const float g = 1.0f - m;
        for (int b = 0; b < numBins; ++b)
        {
            const float re = g * dM[b] * std::cos (dP[b]) + m * wM[b] * std::cos (wP[b]);
            const float im = g * dM[b] * std::sin (dP[b]) + m * wM[b] * std::sin (wP[b]);
            wM[b] = std::sqrt (re * re + im * im);
            wP[b] = std::atan2 (im, re);
        }
    }

    PitchShiftStage pitch;  FreqShiftStage shift;  RobotiseStage robot;
    WhisperiseStage whisper; FreezeStage freeze;
    std::array<SpectralStage*, 5> order {};

    float fs = 44100.0f, mixTarget = 1.0f, wetSm = 0.0f, mixCoeffSample = 0.01f;
    bool  engineOn = false, wetWasRunning = false;
    int   channels = 0, fftSize = 0, hopSize = 0, numBins = 0, accSize = 0;
    int   curOrder = 11, curOvl = 2, pendingOrder = 11, pendingOvl = 2;
    int   fifoIdx = 0, accRead = 0, normPhase = 0, dryPos = 0, numPeaks = 0;
    std::array<std::unique_ptr<juce::dsp::FFT>, kNumFFTOrders> ffts;
    juce::dsp::FFT* fft = nullptr;
    std::vector<float> window, invNorm, fftBuf, meanMag, scratchM, scratchP;
    std::vector<int>   peaks, regionStart, regionEnd;
    std::array<std::vector<float>, kMaxChannels> fifo, acc, dryDelay, prevAnal, instFreq, chainM, chainP;
    std::array<std::mt19937, kMaxChannels> rng;
};