#pragma once
#include "DelayLine.h"
#include "OnePoleFilter.h"
#include "LFO.h"
#include <algorithm>
#include <cmath>
// ======================= Stereo Delay / Echo ==============================
class StereoDelay
{
public:
    void prepare (double fs)
    {
        sr = static_cast<float>(fs);
        int maxD = static_cast<int>(2.5f * sr);
        dL.prepare (maxD); dR.prepare (maxD);
        fL.reset(); fR.reset();
    }
    void clear() { dL.clear(); dR.clear(); fL.reset(); fR.reset(); }
    void setTimeL(float ms){ tL=ms; } void setTimeR(float ms){ tR=ms; }
    void setFeedback(float f){ fb=f; } void setPingPong(bool p){ pp=p; }
    void setHighCut(float c){ fL.setCoefficient(c); fR.setCoefficient(c); }
    void setMix(float m){ mix=m; }
    void processStereo (float* L, float* R, int n)
    {
        int sL = std::max (1, static_cast<int>(tL*0.001f*sr));
        int sR = std::max (1, static_cast<int>(tR*0.001f*sr));
        for (int i=0;i<n;++i)
        {
            float dryL=L[i], dryR=R[i];
            float rL=dL.read(sL), rR=dR.read(sR);
            float gL=fL.process(rL*fb), gR=fR.process(rR*fb);   // LP-filtered feedback
            if (pp){ dL.write(dryL+gR); dR.write(dryR+gL); }
            else   { dL.write(dryL+gL); dR.write(dryR+gR); }
            L[i]=dryL*(1-mix)+rL*mix; R[i]=dryR*(1-mix)+rR*mix;
        }
    }
private:
    float sr=44100, tL=250, tR=250, fb=0.3f, mix=0.5f; bool pp=false;
    DelayLine dL,dR; OnePoleFilter fL,fR;
};
// ============================= Chorus =====================================
class Chorus
{
public:
    static constexpr int kMaxVoices = 4;
    void prepare (double fs)
    {
        sr=static_cast<float>(fs);
        int maxD=static_cast<int>(0.07f*sr);
        for(int v=0;v<kMaxVoices;++v){
            lL[v].prepare(maxD); lR[v].prepare(maxD);
            loL[v].prepare(fs, 100u+v); loR[v].prepare(fs, 200u+v);
            loR[v].setPhase(0.25f);
            sL[v].prepare(fs,8.0f); sR[v].prepare(fs,8.0f);
        }
    }
    void clear(){ for(int v=0;v<kMaxVoices;++v){lL[v].clear();lR[v].clear();loL[v].reset();loR[v].reset();} }
    void setRate(float hz){ for(int v=0;v<kMaxVoices;++v){float r=hz*(1+0.11f*v);loL[v].setFrequency(r);loR[v].setFrequency(r*1.013f);} }
    void setDepth(float ms){ depth=ms; } void setVoices(int v){ voices=std::clamp(v,1,kMaxVoices); }
    void setWaveform(LFO::Waveform w){ for(int v=0;v<kMaxVoices;++v){loL[v].setWaveform(w);loR[v].setWaveform(w);} }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n)
    {
        float base=depth*0.001f*sr, amp=base*0.5f;
        for(int i=0;i<n;++i){
            float dryL=L[i],dryR=R[i],wL=0,wR=0;
            for(int v=0;v<voices;++v){
                sL[v].setTarget(std::max(2.0f, base+amp*loL[v].next()));
                sR[v].setTarget(std::max(2.0f, base+amp*loR[v].next()));
                wL+=lL[v].readCubic(sL[v].next());
                wR+=lR[v].readCubic(sR[v].next());
                lL[v].write(dryL); lR[v].write(dryR);
            }
            float g=1.0f/voices;
            L[i]=dryL*(1-mix)+wL*g*mix; R[i]=dryR*(1-mix)+wR*g*mix;
        }
    }
private:
    float sr=44100, depth=7, mix=0.5f; int voices=2;
    DelayLine lL[kMaxVoices],lR[kMaxVoices];
    LFO loL[kMaxVoices],loR[kMaxVoices];
    Smoother sL[kMaxVoices],sR[kMaxVoices];
};
// ============================= Flanger ====================================
class Flanger
{
public:
    void prepare(double fs){
        sr=static_cast<float>(fs); int maxD=static_cast<int>(0.02f*sr);
        dL.prepare(maxD); dR.prepare(maxD);
        loL.prepare(fs,7); loR.prepare(fs,9); loR.setPhase(0.25f);
        sL.prepare(fs,5); sR.prepare(fs,5); fbL.reset(); fbR.reset();
    }
    void clear(){ dL.clear();dR.clear();loL.reset();loR.reset();zL=zR=0;fbL.reset();fbR.reset(); }
    void setRate(float hz){ loL.setFrequency(hz); loR.setFrequency(hz); }
    void setDepth(float ms){ depth=ms; }
    void setFeedback(float f){ fb=std::clamp(f,-0.95f,0.95f); }
    void setWaveform(LFO::Waveform w){ loL.setWaveform(w); loR.setWaveform(w); }
    void setHighCut(float c){ fbL.setCoefficient(c); fbR.setCoefficient(c); }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n){
        float base=depth*0.001f*sr;
        for(int i=0;i<n;++i){
            float dryL=L[i],dryR=R[i];
            sL.setTarget(std::max(2.0f, base+base*loL.next()));
            sR.setTarget(std::max(2.0f, base+base*loR.next()));
            float rL=dL.readCubic(sL.next()), rR=dR.readCubic(sR.next());
            dL.write(dryL+fbL.process(zL*fb));       // LP-filtered feedback
            dR.write(dryR+fbR.process(zR*fb));
            zL=rL; zR=rR;
            L[i]=dryL*(1-mix)+rL*mix; R[i]=dryR*(1-mix)+rR*mix;
        }
    }
private:
    float sr=44100, depth=2, fb=0.7f, mix=0.5f, zL=0,zR=0;
    DelayLine dL,dR; LFO loL,loR; Smoother sL,sR; OnePoleFilter fbL,fbR;
};
// ============================= Vibrato ====================================
// Pitch modulation = 100%-wet modulated delay (no dry in the wet path).
class Vibrato
{
public:
    void prepare(double fs){
        sr=static_cast<float>(fs); int maxD=static_cast<int>(0.03f*sr);
        dL.prepare(maxD); dR.prepare(maxD);
        loL.prepare(fs,3); loR.prepare(fs,5); loR.setPhase(0.25f);
        sL.prepare(fs,4); sR.prepare(fs,4);
    }
    void clear(){ dL.clear();dR.clear();loL.reset();loR.reset(); }
    void setRate(float hz){ loL.setFrequency(hz); loR.setFrequency(hz); }
    void setDepth(float ms){ depth=ms; }
    void setWaveform(LFO::Waveform w){ loL.setWaveform(w); loR.setWaveform(w); }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n){
        float base=depth, amp=depth*0.9f;
        for(int i=0;i<n;++i){
            float dryL=L[i],dryR=R[i];
            sL.setTarget(std::max(2.0f, base+amp*loL.next()));
            sR.setTarget(std::max(2.0f, base+amp*loR.next()));
            float wL=dL.readCubic(sL.next()), wR=dR.readCubic(sR.next());
            dL.write(dryL); dR.write(dryR);
            L[i]=dryL*(1-mix)+wL*mix; R[i]=dryR*(1-mix)+wR*mix;
        }
    }
private:
    float sr=44100, depth=6, mix=1.0f;
    DelayLine dL,dR; LFO loL,loR; Smoother sL,sR;
};
// ============================= Tremolo ====================================
// Amplitude modulation. DC-free LFO keeps the average level symmetric.
class Tremolo
{
public:
    void prepare(double fs){ loL.prepare(fs,11); loR.prepare(fs,13); loR.setPhase(0.25f); }
    void clear(){ loL.reset(); loR.reset(); }
    void setRate(float hz){ loL.setFrequency(hz); loR.setFrequency(hz); }
    void setDepth(float d){ depth=std::clamp(d,0.0f,1.0f); }
    void setWaveform(LFO::Waveform w){ loL.setWaveform(w); loR.setWaveform(w); }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n){
        for(int i=0;i<n;++i){
            float gL=1.0f-depth*0.5f*(1.0f-loL.next());
            float gR=1.0f-depth*0.5f*(1.0f-loR.next());
            L[i]=L[i]*(1-mix)+L[i]*gL*mix;
            R[i]=R[i]*(1-mix)+R[i]*gR*mix;
        }
    }
private:
    float depth=0.5f, mix=1.0f; LFO loL,loR;
};
// ============================= Phaser =====================================
// Cascade of first-order all-pass stages swept by the LFO, with feedback.
class Phaser
{
public:
    static constexpr int kMaxStages = 8;
    void prepare(double fs){
        sr=static_cast<float>(fs);
        loL.prepare(fs,21); loR.prepare(fs,23); loR.setPhase(0.25f);
        clear();
    }
    void clear(){ for(int s=0;s<kMaxStages;++s){zL[s]=0;zR[s]=0;} lastL=lastR=0; loL.reset(); loR.reset(); }
    void setRate(float hz){ loL.setFrequency(hz); loR.setFrequency(hz); }
    void setDepth(float d){ sweepOct=d*2.0f; }        // up to ±2 octaves
    void setFeedback(float f){ fb=std::clamp(f,0.0f,0.9f); }
    void setStages(int s){ stages=std::clamp(s & ~1, 2, kMaxStages); }
    void setWaveform(LFO::Waveform w){ loL.setWaveform(w); loR.setWaveform(w); }
    void setMix(float m){ mix=m; }
    void processStereo(float* L,float* R,int n){
        for(int i=0;i<n;++i){
            L[i]=processOne(L[i], loL.next(), zL, lastL);
            R[i]=processOne(R[i], loR.next(), zR, lastR);
        }
    }
private:
    float processOne(float x,float lfo,float* z,float& last){
        float fc=std::clamp(base*std::pow(2.0f, sweepOct*lfo), 20.0f, sr*0.45f);
        float t=std::tan(3.14159265f*fc/sr);
        float a=(t-1.0f)/(t+1.0f);
        float s=x + fb*last;
        for(int k=0;k<stages;++k){ float y=a*s+z[k]; z[k]=s-a*y; s=y; }
        last=s;
        return x*(1-mix)+s*mix;
    }
    float sr=44100, base=500, sweepOct=1.0f, fb=0.5f, mix=0.5f;
    int stages=6; float zL[kMaxStages]{}, zR[kMaxStages]{}, lastL=0,lastR=0;
    LFO loL,loR;
};