#pragma once
#include <map>
#include <juce_audio_processors/juce_audio_processors.h>
#include "DSP/Reverb.h"
#include "DSP/TimeDomainEffects.h"
#include "DSP/STFTEngine.h"
#include "DSP/Distortion.h"

class AudioPluginProcessor : public juce::AudioProcessor
{
public:
    AudioPluginProcessor();
    ~AudioPluginProcessor() override;
    void prepareToPlay(double, int) override;
    void releaseResources() override {}
    void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const juce::String getName() const override { return JucePlugin_Name; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 6.0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return {}; }
    void changeProgramName(int,const juce::String&) override {}
    void getStateInformation(juce::MemoryBlock&) override;
    void setStateInformation(const void*,int) override;
    juce::AudioProcessorValueTreeState apvts;
    // Parameter documentation (id -> {description, recommended range}).
    static const std::map<juce::String, std::pair<juce::String,juce::String>>& paramDocs();
private:
    std::unique_ptr<juce::FileLogger> fileLogger;
    juce::AudioProcessorValueTreeState::ParameterLayout createLayout();
    static LFO::Waveform waveFromIndex(int i){ return static_cast<LFO::Waveform>(i); }
    Reverb       reverb;
    StereoDelay  delay;
    Chorus       chorus;
    Flanger      flanger;
    Vibrato      vibrato;
    Tremolo      tremolo;
    Phaser       phaser;
    STFTEngine   spectral;
    Distortion   overdrive, distortion, fuzz;
    juce::AudioBuffer<float> monoBuf;
    float fs = 44100.0f;
    int   cCh=4, cSteps=4; float cRoom=0.5f;   // cached reverb topology
    void updateReverbTopology();
    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(AudioPluginProcessor)
};