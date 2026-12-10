#pragma once
#include <cmath>
#include <random>
// Parametric LFO. Bipolar, DC-free output in [-1, 1].
//  • Frequency smoothing (no zipper on rate changes)
//  • PolyBLEP band-limiting on discontinuous shapes (square/saw/ramp/exp)
//  • Waveforms: Sine, Triangle, Exponential, Square, Saw, ReverseSaw,
//               RandomStep (sample & hold), RandomSmooth (interpolated)
class LFO
{
public:
    enum class Waveform { Sine, Triangle, Exponential, Square, Saw, ReverseSaw,
                          RandomStep, RandomSmooth };
    void prepare (double sampleRate, uint32_t seed = 1)
    {
        fs = static_cast<float>(sampleRate);
        freqCoeff = 1.0f - std::exp (-1.0f / (fs * 0.02f));   // ~20 ms smoothing
        rng.seed (seed);
        phase = 0.0f; smoothedFreq = targetFreq;
        prevRand = nextRand(); currRand = nextRand();
        // Pre-compute DC offset for the exponential shape so it integrates to 0
        float mean = 1.0f / expK - 1.0f / (std::exp (expK) - 1.0f);
        expDC = 2.0f * mean - 1.0f;
    }
    void setWaveform  (Waveform w) { wave = w; }
    void setFrequency (float hz)   { targetFreq = hz; }
    void setPhase     (float p)    { phase = p - std::floor (p); }
    void reset()                   { phase = 0.0f; }
    float next()
    {
        smoothedFreq += freqCoeff * (targetFreq - smoothedFreq);
        float dt = smoothedFreq / fs;
        float v = render (phase, dt);
        phase += dt;
        if (phase >= 1.0f)
        {
            phase -= 1.0f;
            prevRand = currRand;
            currRand = nextRand();
        }
        return v;
    }
private:
    float nextRand() { return dist (rng); }
    // PolyBLEP correction for a downward unit step at the wrap point.
    static float polyBlep (float t, float dt)
    {
        if (t < dt)              { float x = t / dt;       return x + x - x*x - 1.0f; }
        if (t > 1.0f - dt)       { float x = (t-1.0f)/dt;  return x*x + x + x + 1.0f; }
        return 0.0f;
    }
    float render (float t, float dt)
    {
        constexpr float twoPi = 6.28318530718f;
        switch (wave)
        {
            case Waveform::Sine:       return std::sin (twoPi * t);
            case Waveform::Triangle:   return 4.0f * std::fabs (t - 0.5f) - 1.0f;
            case Waveform::Square:
            {
                float v = (t < 0.5f) ? 1.0f : -1.0f;
                v += polyBlep (t, dt);                               // rising edge @0
                v -= polyBlep (std::fmod (t + 0.5f, 1.0f), dt);      // falling edge @0.5
                return v;
            }
            case Waveform::Saw:        return (2.0f*t - 1.0f) - polyBlep (t, dt);
            case Waveform::ReverseSaw: return (1.0f - 2.0f*t) + polyBlep (t, dt);
            case Waveform::Exponential:
            {
                float raw = (std::exp (expK * t) - 1.0f) / (std::exp (expK) - 1.0f);
                float v   = 2.0f * raw - 1.0f - expDC;               // DC-removed
                v -= (2.0f - expDC) * polyBlep (t, dt);              // soften wrap jump
                return v;
            }
            case Waveform::RandomStep:   return currRand;
            case Waveform::RandomSmooth:
            {
                float s = t*t*t*(t*(t*6.0f - 15.0f) + 10.0f);        // smootherstep
                return prevRand + (currRand - prevRand) * s;
            }
        }
        return 0.0f;
    }
    float fs = 44100.0f, phase = 0.0f;
    float targetFreq = 1.0f, smoothedFreq = 1.0f, freqCoeff = 0.01f;
    float prevRand = 0.0f, currRand = 0.0f, expDC = 0.0f;
    static constexpr float expK = 3.0f;
    Waveform wave = Waveform::Sine;
    std::mt19937 rng;
    std::uniform_real_distribution<float> dist { -1.0f, 1.0f };
};