#pragma once
#include "OnePoleFilter.h"
#include <cmath>
#include <algorithm>
// One engine, three voiced characters. Drive scales the input; Tone is a
// post low-pass; Mix blends dry/wet (parallel/"blend" distortion).
class Distortion
{
public:
    enum class Character { Overdrive, Distortion, Fuzz };
    void prepare(double fs){ toneL.reset(); toneR.reset(); }
    void clear(){ toneL.reset(); toneR.reset(); }
    void setCharacter(Character c){ ch=c; }
    void setDrive(float d){ drive=std::max(1.0f,d); }
    void setTone(float t){ toneL.setCoefficient(t); toneR.setCoefficient(t); }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n){
        for(int i=0;i<n;++i){
            float dL=L[i], dR=R[i];
            float wL=toneL.process(shape(dL*drive));
            float wR=toneR.process(shape(dR*drive));
            // makeup: soft normalise so higher drive doesn't just get louder
            float mk = 1.0f / std::sqrt(drive);
            L[i]=dL*(1-mix)+wL*mk*mix; R[i]=dR*(1-mix)+wR*mk*mix;
        }
    }
private:
    float shape(float x) const {
        switch(ch){
            case Character::Overdrive:  return std::tanh(x);                       // smooth, tube-like
            case Character::Distortion: return std::clamp(1.2f*std::tanh(1.5f*x),-1.0f,1.0f); // hard knee
            case Character::Fuzz:       return fuzz(x);                            // gated, asymmetric
        }
        return x;
    }
    static float fuzz(float x){
        float y = (x>=0.0f) ?  (1.0f-std::exp(-2.5f*x))
                            : -(1.0f-std::exp( 1.8f*x));   // asymmetric
        return std::clamp(y*1.1f + 0.05f, -1.0f, 1.0f);    // slight bias → buzz
    }
    Character ch=Character::Overdrive; float drive=15.0f, mix=1.0f;
    OnePoleFilter toneL,toneR;
};