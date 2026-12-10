#pragma once
#include <cmath>
// ============================================================================
// Energy-preserving mixing matrices used by the reverberator.
//
//   Hadamard  – used in the diffuser  (maximises inter-channel mixing)
//   Householder – used in the FDN feedback path
//
// Both are orthogonal transforms: ||Ax||² == ||x||²  for all x.
// ============================================================================
namespace MixingMatrices
{
// In-place Fast Walsh–Hadamard Transform, normalised by 1/√N.
// N must be a power of two.
inline void hadamardTransform (float* data, int N)
{
    for (int len = 1; len < N; len <<= 1)
    {
        for (int i = 0; i < N; i += (len << 1))
        {
            for (int j = 0; j < len; ++j)
            {
                float a = data[i + j];
                float b = data[i + j + len];
                data[i + j]       = a + b;
                data[i + j + len] = a - b;
            }
        }
    }
    float scale = 1.0f / std::sqrt (static_cast<float>(N));
    for (int i = 0; i < N; ++i)
        data[i] *= scale;
}
// In-place Householder reflection   H = I − (2/N)·11ᵀ
// Hx = x − (2/N)·sum(x)·1
inline void householderMix (float* data, int N)
{
    float sum = 0.0f;
    for (int i = 0; i < N; ++i) sum += data[i];
    sum *= 2.0f / static_cast<float>(N);
    for (int i = 0; i < N; ++i) data[i] -= sum;
}
} // namespace MixingMatrices