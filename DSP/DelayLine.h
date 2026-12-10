#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
// Circular delay line. Convention: read BEFORE write.
//   read(D)     — integer, D samples ago (D>=1)
//   readCubic(d)— 4-point Catmull-Rom, d>=1 (needs d-1 .. d+2 valid)
class DelayLine
{
public:
    void prepare (int maxDelaySamples)
    {
        bufferSize = maxDelaySamples + 4;          // +4 headroom for cubic taps
        buffer.assign (static_cast<size_t>(bufferSize), 0.0f);
        writePos = 0;
    }
    void clear() { std::fill (buffer.begin(), buffer.end(), 0.0f); }
    void write (float s)
    {
        buffer[static_cast<size_t>(writePos)] = s;
        if (++writePos >= bufferSize) writePos = 0;
    }
    float read (int d) const
    {
        int i = writePos - d;
        if (i < 0) i += bufferSize;
        return buffer[static_cast<size_t>(i)];
    }
    // 4-point Catmull-Rom cubic interpolation — far fewer HF artefacts than linear
    float readCubic (float delay) const
    {
        int   i = static_cast<int>(delay);
        float f = delay - static_cast<float>(i);
        float ym1 = read (i - 1);   // newer neighbour
        float y0  = read (i);
        float y1  = read (i + 1);
        float y2  = read (i + 2);   // older neighbour
        float a0 = -0.5f*ym1 + 1.5f*y0 - 1.5f*y1 + 0.5f*y2;
        float a1 =        ym1 - 2.5f*y0 + 2.0f*y1 - 0.5f*y2;
        float a2 = -0.5f*ym1            + 0.5f*y1;
        return ((a0*f + a1)*f + a2)*f + y0;
    }
    int getBufferSize() const { return bufferSize; }
private:
    std::vector<float> buffer;
    int writePos = 0, bufferSize = 0;
};
// Small one-pole parameter smoother — used to de-zipper modulated delay times.
class Smoother
{
public:
    void prepare (double fs, float timeMs = 5.0f)
    {
        coeff = 1.0f - std::exp (-1.0f / (static_cast<float>(fs) * timeMs * 0.001f));
    }
    void  reset (float v)       { z = v; }
    void  setTarget (float t)   { target = t; }
    float next()                { z += coeff * (target - z); return z; }
    float current() const       { return z; }
private:
    float coeff = 0.01f, target = 0.0f, z = 0.0f;
};