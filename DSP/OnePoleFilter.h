#pragma once
// ============================================================================
// Single-pole low-pass filter used for FDN damping and tone shaping.
//
//   y[n] = (1 − a) · x[n] + a · y[n−1]
//   a = 0  →  no filtering (pass-through)
//   a → 1  →  heavy low-pass (high frequencies decay faster)
// ============================================================================
class OnePoleFilter
{
public:
    void setCoefficient (float a)  { coeff = a; }
    void reset()                   { z = 0.0f; }
    float process (float x)
    {
        z = x + coeff * (z - x);   // equivalent to (1-a)*x + a*z
        return z;
    }
private:
    float coeff = 0.0f;
    float z     = 0.0f;
};