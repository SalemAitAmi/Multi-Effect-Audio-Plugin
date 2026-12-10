#pragma once
#include "DelayLine.h"
#include "OnePoleFilter.h"
#include "MixingMatrices.h"
#include <cmath>
#include <cstdint>
#include <algorithm>
namespace ReverbConstants { static constexpr int kMaxChannels=16, kMaxDiffSteps=12; }
namespace DelayUtils {
    inline bool isPrime(int n){ if(n<2)return false; if(n<4)return true;
        if(n%2==0||n%3==0)return false;
        for(int i=5;i*i<=n;i+=6) if(n%i==0||n%(i+2)==0) return false; return true; }
    inline int nextPrime(int n){ if(n<2)return 2; while(!isPrime(n))++n; return n; }
    inline uint32_t hash(uint32_t x){ x^=x>>16;x*=0x45d9f3bU;x^=x>>16;x*=0x45d9f3bU;x^=x>>16;return x; }
}
// -------------------------- Diffuse step ----------------------------------
class DiffuseStep {
public:
    void prepareMax(int maxDelay){ for(int c=0;c<ReverbConstants::kMaxChannels;++c) lines[c].prepare(maxDelay); }
    void configure(int numCh,int stepMaxDelay,int stepIdx){
        N=numCh;
        for(int c=0;c<N;++c){
            float r=(c+0.5f)/N;
            int tgt=std::max(1,static_cast<int>(r*stepMaxDelay));
            delays[c]=std::min(DelayUtils::nextPrime(tgt), stepMaxDelay);
            flip[c]=(DelayUtils::hash(static_cast<uint32_t>(stepIdx*1000+c))&1)!=0;
        }
    }
    void clear(){ for(int c=0;c<N;++c) lines[c].clear(); }
    void process(float* ch){
        float t[ReverbConstants::kMaxChannels];
        for(int c=0;c<N;++c) t[c]=lines[c].read(delays[c]);
        for(int c=0;c<N;++c) lines[c].write(ch[c]);
        for(int c=0;c<N;++c) if(flip[c]) t[c]=-t[c];
        MixingMatrices::hadamardTransform(t,N);
        for(int c=0;c<N;++c) ch[c]=t[c];
    }
private:
    int N=4; DelayLine lines[ReverbConstants::kMaxChannels];
    int delays[ReverbConstants::kMaxChannels]{}; bool flip[ReverbConstants::kMaxChannels]{};
};
// ----------------------------- Diffuser -----------------------------------
class Diffuser {
public:
    void prepareMax(double fs,float maxTotalMs){
        int maxPerStep=std::max(1,static_cast<int>(maxTotalMs*0.001*fs)); // steps==1 worst case
        for(int s=0;s<ReverbConstants::kMaxDiffSteps;++s) step[s].prepareMax(maxPerStep);
        sr=static_cast<float>(fs);
    }
    void configure(int numCh,int numSteps,float totalMs){
        N=numCh; steps=numSteps;
        int total=std::max(1,static_cast<int>(totalMs*0.001f*sr));
        int per=std::max(1,total/steps);
        for(int s=0;s<steps;++s) step[s].configure(N,per,s);
    }
    void clear(){ for(int s=0;s<steps;++s) step[s].clear(); }
    void process(float* ch){ for(int s=0;s<steps;++s) step[s].process(ch); }
private:
    float sr=44100; int N=4,steps=4; DiffuseStep step[ReverbConstants::kMaxDiffSteps];
};
// ------------------- Feedback Delay Network (modulated) -------------------
class FeedbackDelayNetwork {
public:
    void prepareMax(double fs,float maxBaseMs){
        sr=static_cast<float>(fs);
        int maxD=static_cast<int>(maxBaseMs*0.001*fs)*3;
        for(int c=0;c<ReverbConstants::kMaxChannels;++c) lines[c].prepare(maxD);
    }
    void configure(int numCh,float baseMs){
        N=numCh;
        int base=std::max(1,static_cast<int>(baseMs*0.001f*sr));
        for(int c=0;c<N;++c){
            float r=0.7f+0.6f*c/N;
            fdnDelays[c]=std::max(4,DelayUtils::nextPrime(static_cast<int>(base*r)));
            modInc[c]=(0.07f+0.06f*c/N)/sr;          // 0.07–0.13 Hz, per channel
            modPhase[c]=0.37f*c;
            dampers[c].reset();
        }
    }
    void clear(){ for(int c=0;c<N;++c){lines[c].clear();dampers[c].reset();} }
    void setDecay(float g){ decay=g; }
    void setDamping(float d){ for(int c=0;c<N;++c) dampers[c].setCoefficient(d); }
    void setModDepth(float samples){ modDepth=samples; }   // ~1–3 samples kills warble
    void process(const float* in,float* out){
        float fb[ReverbConstants::kMaxChannels];
        for(int c=0;c<N;++c){
            // Fractional, slowly-modulated read → smears comb resonances
            float d=fdnDelays[c]+modDepth*std::sin(6.2831853f*modPhase[c]);
            modPhase[c]+=modInc[c]; if(modPhase[c]>=1.0f) modPhase[c]-=1.0f;
            fb[c]=lines[c].readCubic(std::max(2.0f,d));
        }
        for(int c=0;c<N;++c) out[c]=fb[c];
        MixingMatrices::householderMix(fb,N);              // mixing INSIDE the loop
        for(int c=0;c<N;++c){ fb[c]*=decay; fb[c]=dampers[c].process(fb[c]); }
        for(int c=0;c<N;++c) lines[c].write(in[c]+fb[c]);
    }
private:
    float sr=44100, decay=0.85f, modDepth=2.0f;
    int N=4; DelayLine lines[ReverbConstants::kMaxChannels];
    int fdnDelays[ReverbConstants::kMaxChannels]{};
    float modPhase[ReverbConstants::kMaxChannels]{}, modInc[ReverbConstants::kMaxChannels]{};
    OnePoleFilter dampers[ReverbConstants::kMaxChannels];
};
// ------------------------------- Reverb -----------------------------------
class Reverb {
public:
    // Allocate ONCE at max sizes — reconfiguration afterwards is allocation-free.
    void prepare(double fs){
        sr=static_cast<float>(fs);
        preL.prepare(static_cast<int>(0.25*fs)); preR.prepare(static_cast<int>(0.25*fs));
        diffuser.prepareMax(fs, 100.0f);     // max 100 ms total diffuse
        fdn.prepareMax(fs, 200.0f);          // max 200 ms FDN base
    }
    // Real-time-safe: no heap allocation here.
    void setTopology(int numCh,int steps,float roomSize){
        N=numCh;
        diffuser.configure(N, steps, 10.0f + roomSize*90.0f);
        fdn.configure(N, 20.0f + roomSize*180.0f);
        clear();
    }
    void clear(){ preL.clear();preR.clear();diffuser.clear();fdn.clear(); }
    void setDecay(float v){ fdn.setDecay(v); } void setDamping(float v){ fdn.setDamping(v); }
    void setModDepth(float s){ fdn.setModDepth(s); }
    void setPreDelayMs(float ms){ pre=static_cast<int>(ms*0.001f*sr); }
    void setMix(float v){ mix=v; }
    void processStereo(float* L,float* R,int n){
        for(int i=0;i<n;++i){
            float dryL=L[i],dryR=R[i];
            float pL=preL.read(std::max(1,pre)), pR=preR.read(std::max(1,pre));
            preL.write(dryL); preR.write(dryR);
            float ch[ReverbConstants::kMaxChannels];
            for(int c=0;c<N;++c) ch[c]=(c%2==0)?pL:pR;
            diffuser.process(ch);
            float o[ReverbConstants::kMaxChannels]; fdn.process(ch,o);
            float wL=0,wR=0, half=N*0.5f;
            for(int c=0;c<N;++c){ if(c%2==0) wL+=o[c]; else wR+=o[c]; }
            wL/=half; wR/=half;
            L[i]=dryL*(1-mix)+wL*mix; R[i]=dryR*(1-mix)+wR*mix;
        }
    }
private:
    float sr=44100, mix=0.3f; int N=4, pre=0;
    DelayLine preL,preR; Diffuser diffuser; FeedbackDelayNetwork fdn;
};