#include "PluginProcessor.h"
#include "PluginEditor.h"
using APF=juce::AudioParameterFloat; using APB=juce::AudioParameterBool;
using API=juce::AudioParameterInt;   using APC=juce::AudioParameterChoice;
using NR =juce::NormalisableRange<float>; using PID=juce::ParameterID;
static const juce::StringArray kWaves {
    "Sine","Triangle","Exponential","Square","Saw","Reverse Saw","Random Step","Random Smooth" };
juce::AudioProcessorValueTreeState::ParameterLayout AudioPluginProcessor::createLayout()
{
    std::vector<std::unique_ptr<juce::RangedAudioParameter>> p;
    auto fp=[&](const char* id,const char* nm,NR r,float d){ p.push_back(std::make_unique<APF>(PID{id,1},nm,r,d)); };
    auto bp=[&](const char* id,const char* nm,bool d){ p.push_back(std::make_unique<APB>(PID{id,1},nm,d)); };
    auto ip=[&](const char* id,const char* nm,int lo,int hi,int d){ p.push_back(std::make_unique<API>(PID{id,1},nm,lo,hi,d)); };
    auto cp=[&](const char* id,const char* nm,const juce::StringArray& c,int d){ p.push_back(std::make_unique<APC>(PID{id,1},nm,c,d)); };
    // Reverb
    bp("rev_on","Reverb On",true);
    fp("rev_pre","Pre-Delay ms",NR(0,250,0.1f),12);
    fp("rev_size","Room Size",NR(0,1,0.01f),0.5f);
    fp("rev_decay","Decay",NR(0,0.99f,0.01f),0.85f);
    fp("rev_damp","Damping",NR(0,1,0.01f),0.3f);
    fp("rev_mod","Tail Mod",NR(0,4,0.01f),2.0f);
    ip("rev_steps","Diffuse Steps",1,8,4);
    cp("rev_ch","Channels",{"4","8","16"},1);
    fp("rev_mix","Reverb Mix",NR(0,1,0.01f),0.3f);
    // Delay
    bp("dly_on","Delay On",false);
    fp("dly_tL","Delay L ms",NR(1,2000,1),250);
    fp("dly_tR","Delay R ms",NR(1,2000,1),250);          // default L == R
    fp("dly_fb","Delay Feedback",NR(0,0.95f,0.01f),0.3f);
    bp("dly_pp","Ping Pong",false);
    fp("dly_hc","Delay High-Cut",NR(0,1,0.01f),0.2f);
    fp("dly_mix","Delay Mix",NR(0,1,0.01f),0.5f);
    // Chorus
    bp("chr_on","Chorus On",false);
    fp("chr_rate","Chorus Rate Hz",NR(0.1f,10,0.01f),1.0f);
    fp("chr_dep","Chorus Depth ms",NR(0.5f,20,0.1f),7);
    ip("chr_v","Chorus Voices",1,4,2);
    cp("chr_w","Chorus Wave",kWaves,0);
    fp("chr_mix","Chorus Mix",NR(0,1,0.01f),0.5f);
    // Flanger
    bp("fln_on","Flanger On",false);
    fp("fln_rate","Flanger Rate Hz",NR(0.1f,5,0.01f),0.5f);
    fp("fln_dep","Flanger Depth ms",NR(0.1f,5,0.01f),2);
    fp("fln_fb","Flanger Feedback",NR(-0.95f,0.95f,0.01f),0.7f);
    fp("fln_hc","Flanger High-Cut",NR(0,1,0.01f),0.2f);
    cp("fln_w","Flanger Wave",kWaves,0);
    fp("fln_mix","Flanger Mix",NR(0,1,0.01f),0.5f);
    // Vibrato
    bp("vib_on","Vibrato On",false);
    fp("vib_rate","Vibrato Rate Hz",NR(0.1f,12,0.01f),5);
    fp("vib_dep","Vibrato Depth ms",NR(0.5f,15,0.1f),6);
    cp("vib_w","Vibrato Wave",kWaves,0);
    fp("vib_mix","Vibrato Mix",NR(0,1,0.01f),1.0f);
    // Tremolo
    bp("trm_on","Tremolo On",false);
    fp("trm_rate","Tremolo Rate Hz",NR(0.1f,20,0.01f),5);
    fp("trm_dep","Tremolo Depth",NR(0,1,0.01f),0.5f);
    cp("trm_w","Tremolo Wave",kWaves,0);
    fp("trm_mix","Tremolo Mix",NR(0,1,0.01f),1.0f);
    // Phaser
    bp("phs_on","Phaser On",false);
    fp("phs_rate","Phaser Rate Hz",NR(0.05f,5,0.01f),0.3f);
    fp("phs_dep","Phaser Depth",NR(0,1,0.01f),0.6f);
    fp("phs_fb","Phaser Feedback",NR(0,0.9f,0.01f),0.5f);
    ip("phs_stg","Phaser Stages",2,8,6);
    cp("phs_w","Phaser Wave",kWaves,0);
    fp("phs_mix","Phaser Mix",NR(0,1,0.01f),0.5f);
    // Spectral (engine)
    bp("pv_on","Spectral On",false);
    cp("pv_fft","FFT Size",{"256","512","1024","2048","4096","8192"},3);   // index + 8 = order
    cp("pv_ovl","Overlap",{"50%","75%","87.5%","93.75%"},1);               // index + 1 = hop exponent
    fp("pv_mix","Spectral Mix",NR(0,1,0.01f),1.0f);
    // Spectral stages
    // Pitch Shift
    bp("pv_pitch_on","Pitch Shift On",false);
    fp("pv_pitch","Pitch Semitones",NR(-24,24,0.1f),0);
    bp("pv_pitch_formant","Preserve Formants",false);
    fp("pv_pitch_mix","Pitch Mix",NR(0,1,0.01f),1.0f);
    // Freq Shift
    bp("pv_shift_on","Freq Shift On",false);
    fp("pv_shift","Freq Shift Hz",NR(-1000,1000,1),0);
    fp("pv_shift_mix","Freq Shift Mix",NR(0,1,0.01f),1.0f);
    // Robotize
    bp("pv_robot_on","Robotise On",false);
    fp("pv_robot_mix","Robotise Mix",NR(0,1,0.01f),1.0f);
    // Whisperize
    bp("pv_whisper_on","Whisperise On",false);
    fp("pv_whisper_smooth","Whisper Smooth",NR(0,1,0.01f),0.5f);
    fp("pv_whisper_scatter","Whisper Scatter",NR(0,1,0.01f),0);
    fp("pv_whisper_rand","Whisper Randomness",NR(0,1,0.01f),1.0f);
    fp("pv_whisper_width","Whisper Width",NR(0,1,0.01f),1.0f);
    fp("pv_whisper_tilt","Whisper Tilt dB/oct",NR(-6,6,0.1f),0);
    fp("pv_whisper_tsmooth","Whisper Temporal ms",NR(0,200,1),25);
    fp("pv_whisper_hp","Whisper High-Pass Hz",NR(0,4000,1,0.5f),0);
    fp("pv_whisper_mix","Whisperise Mix",NR(0,1,0.01f),1.0f);
    // Freeze
    bp("pv_freeze_on","Freeze On",false);
    fp("pv_freeze","Freeze Blend",NR(0,1,0.001f),0.85f);     // hold time; >=0.999 = infinite
    fp("pv_freeze_jit","Freeze Jitter",NR(0,1,0.01f),0);
    cp("pv_freeze_phase","Freeze Phase",{"Locked","Free","Noisy"},1);
    fp("pv_freeze_smear","Freeze Smear",NR(0,1,0.01f),0.15f);
    fp("pv_freeze_decay","Freeze Decay",NR(0.8f,1.0f,0.001f),1.0f);
    fp("pv_freeze_blur","Freeze Spectral Blur",NR(0,0.5f,0.01f),0);
    fp("pv_freeze_pitch","Freeze Pitch st",NR(-24,24,0.1f),0);
    fp("pv_freeze_xover","Freeze Band Hz",NR(0,8000,1,0.35f),0);
    cp("pv_freeze_xmode","Freeze Band Mode",{"Below","Above"},0);
    fp("pv_freeze_retrig","Freeze Retrigger ms",NR(0,2000,1),0);
    fp("pv_freeze_follow","Freeze Input Follow",NR(0,1,0.01f),0);
    ip("pv_freeze_scan","Freeze Capture Frames",1,8,3);
    fp("pv_freeze_mix","Freeze Mix",NR(0,1,0.01f),1.0f);
    // Drive (three characters)
    bp("od_on","Overdrive On",false);
    fp("od_drive","Overdrive Drive",NR(1,50,0.1f),15);    // default 15
    fp("od_tone","Overdrive Tone",NR(0,1,0.01f),0.3f);
    fp("od_mix","Overdrive Mix",NR(0,1,0.01f),1.0f);
    bp("ds_on","Distortion On",false);
    fp("ds_drive","Distortion Drive",NR(1,100,0.1f),25);
    fp("ds_tone","Distortion Tone",NR(0,1,0.01f),0.4f);
    fp("ds_mix","Distortion Mix",NR(0,1,0.01f),1.0f);
    bp("fz_on","Fuzz On",false);
    fp("fz_drive","Fuzz Drive",NR(1,200,0.1f),40);
    fp("fz_tone","Fuzz Tone",NR(0,1,0.01f),0.5f);
    fp("fz_mix","Fuzz Mix",NR(0,1,0.01f),1.0f);
    return { p.begin(), p.end() };
}
AudioPluginProcessor::AudioPluginProcessor()
    : AudioProcessor(BusesProperties()
        .withInput ("Input", juce::AudioChannelSet::stereo(), true)
        .withOutput("Output",juce::AudioChannelSet::stereo(), true)),
      apvts(*this,nullptr,"PARAMS",createLayout()) 
{
    fileLogger.reset (juce::FileLogger::createDefaultAppLogger ("B", "B.log", "B editor trace"));
    juce::Logger::setCurrentLogger (fileLogger.get());
}
AudioPluginProcessor::~AudioPluginProcessor()
{
    juce::Logger::setCurrentLogger (nullptr);
}
void AudioPluginProcessor::prepareToPlay(double sampleRate,int samplesPerBlock)
{
    fs=(float)sampleRate;
    const int order = kMinFFTOrder + (int) apvts.getRawParameterValue("pv_fft")->load();
    const int ovl   = 1            + (int) apvts.getRawParameterValue("pv_ovl")->load();
    reverb.prepare(sampleRate);
    delay.prepare(sampleRate); chorus.prepare(sampleRate); flanger.prepare(sampleRate);
    vibrato.prepare(sampleRate); tremolo.prepare(sampleRate); phaser.prepare(sampleRate);
    spectral.prepare(sampleRate, STFTEngine::kMaxChannels, order, ovl);
    overdrive.prepare(sampleRate); distortion.prepare(sampleRate); fuzz.prepare(sampleRate);
    monoBuf.setSize(1, juce::jmax(1, samplesPerBlock));
    cCh=-1; cSteps=-1; cRoom=-1.0f; updateReverbTopology();
    setLatencySamples(spectral.getLatencySamples());   // once; constant regardless of pv_on
}
void AudioPluginProcessor::updateReverbTopology()
{
    auto* chParam = apvts.getRawParameterValue("rev_ch");
    auto* stParam = apvts.getRawParameterValue("rev_steps");
    auto* rmParam = apvts.getRawParameterValue("rev_size");

    // SAFETY GUARD: If Element queries this before APVTS is linked, 
    // abort early to prevent a fatal Null-Pointer Dereference crash.
    if (chParam == nullptr || stParam == nullptr || rmParam == nullptr)
        return;

    int chIdx = (int)chParam->load();
    int ch = (chIdx == 0) ? 4 : (chIdx == 1 ? 8 : 16);
    int st = (int)stParam->load();
    float rm = rmParam->load();
    
    if (ch != cCh || st != cSteps || std::fabs(rm - cRoom) > 0.02f) {
        cCh = ch; cSteps = st; cRoom = rm;
        reverb.setTopology(ch, st, rm); 
    }
}
void AudioPluginProcessor::processBlock(juce::AudioBuffer<float>& buf, juce::MidiBuffer&)
{
    juce::ScopedNoDenormals nd;
    const int numCh = buf.getNumChannels();
    const int n     = buf.getNumSamples();
    if (numCh == 0 || n == 0) return;
    if (n > monoBuf.getNumSamples()) monoBuf.setSize(1, n, false, false, true);
    float* L = buf.getWritePointer(0);
    float* R;
    if (numCh >= 2) R = buf.getWritePointer(1);
    else { monoBuf.copyFrom(0,0,buf,0,0,n); R = monoBuf.getWritePointer(0); }  // mono: duplicate, process, fold back

    auto v=[&](const char* id){ return apvts.getRawParameterValue(id)->load(); };
    auto on=[&](const char* id){ return v(id)>0.5f; };
    // --- Drive chain ---
    if(on("od_on")){ overdrive.setCharacter(Distortion::Character::Overdrive);
        overdrive.setDrive(v("od_drive")); overdrive.setTone(v("od_tone")); overdrive.setMix(v("od_mix"));
        overdrive.processStereo(L,R,n); }
    if(on("ds_on")){ distortion.setCharacter(Distortion::Character::Distortion);
        distortion.setDrive(v("ds_drive")); distortion.setTone(v("ds_tone")); distortion.setMix(v("ds_mix"));
        distortion.processStereo(L,R,n); }
    if(on("fz_on")){ fuzz.setCharacter(Distortion::Character::Fuzz);
        fuzz.setDrive(v("fz_drive")); fuzz.setTone(v("fz_tone")); fuzz.setMix(v("fz_mix"));
        fuzz.processStereo(L,R,n); }
    // --- Modulation chain ---
    if(on("chr_on")){ chorus.setRate(v("chr_rate")); chorus.setDepth(v("chr_dep"));
        chorus.setVoices((int)v("chr_v")); chorus.setWaveform(waveFromIndex((int)v("chr_w")));
        chorus.setMix(v("chr_mix")); chorus.processStereo(L,R,n); }
    if(on("fln_on")){ flanger.setRate(v("fln_rate")); flanger.setDepth(v("fln_dep"));
        flanger.setFeedback(v("fln_fb")); flanger.setHighCut(v("fln_hc"));
        flanger.setWaveform(waveFromIndex((int)v("fln_w"))); flanger.setMix(v("fln_mix"));
        flanger.processStereo(L,R,n); }
    if(on("vib_on")){ vibrato.setRate(v("vib_rate")); vibrato.setDepth(v("vib_dep"));
        vibrato.setWaveform(waveFromIndex((int)v("vib_w"))); vibrato.setMix(v("vib_mix"));
        vibrato.processStereo(L,R,n); }
    if(on("trm_on")){ tremolo.setRate(v("trm_rate")); tremolo.setDepth(v("trm_dep"));
        tremolo.setWaveform(waveFromIndex((int)v("trm_w"))); tremolo.setMix(v("trm_mix"));
        tremolo.processStereo(L,R,n); }
    if(on("phs_on")){ phaser.setRate(v("phs_rate")); phaser.setDepth(v("phs_dep"));
        phaser.setFeedback(v("phs_fb")); phaser.setStages((int)v("phs_stg"));
        phaser.setWaveform(waveFromIndex((int)v("phs_w"))); phaser.setMix(v("phs_mix"));
        phaser.processStereo(L,R,n); }
    // --- Delay ---
    if(on("dly_on")){ delay.setTimeL(v("dly_tL")); delay.setTimeR(v("dly_tR"));
        delay.setFeedback(v("dly_fb")); delay.setPingPong(on("dly_pp"));
        delay.setHighCut(v("dly_hc")); delay.setMix(v("dly_mix")); delay.processStereo(L,R,n); }
    // --- Reverb ---
    updateReverbTopology();
    if(on("rev_on")){ reverb.setDecay(v("rev_decay")); reverb.setDamping(v("rev_damp"));
        reverb.setModDepth(v("rev_mod")); reverb.setPreDelayMs(v("rev_pre")); reverb.setMix(v("rev_mix"));
        reverb.processStereo(L,R,n); }
    // --- Spectral ---
    spectral.setConfig(kMinFFTOrder + (int) v("pv_fft"), 1 + (int) v("pv_ovl"));
    if (spectral.applyPendingConfig())
        setLatencySamples(spectral.getLatencySamples());     // structural change; see engine header
    spectral.setEnabled(on("pv_on"));
    spectral.setMix(v("pv_mix"));
    spectral.setPitch  (on("pv_pitch_on"),   v("pv_pitch_mix"),   v("pv_pitch"), on("pv_pitch_formant"));
    spectral.setShift  (on("pv_shift_on"),   v("pv_shift_mix"),   v("pv_shift"));
    spectral.setRobot  (on("pv_robot_on"),   v("pv_robot_mix"));
    spectral.setWhisper(on("pv_whisper_on"), v("pv_whisper_mix"), v("pv_whisper_hp"),
                        v("pv_whisper_smooth"), v("pv_whisper_scatter"),
                        v("pv_whisper_rand"), v("pv_whisper_width"),
                        v("pv_whisper_tilt"), v("pv_whisper_tsmooth"));
    spectral.setFreeze (on("pv_freeze_on"), v("pv_freeze_mix"), v("pv_freeze"), v("pv_freeze_jit"),
                        (int) v("pv_freeze_phase"), v("pv_freeze_smear"),
                        v("pv_freeze_decay"), v("pv_freeze_blur"), v("pv_freeze_pitch"),
                        v("pv_freeze_xover"), v("pv_freeze_xmode") < 0.5f, v("pv_freeze_retrig"),
                        v("pv_freeze_follow"), (int) v("pv_freeze_scan"));
    float* chans[2] = { L, R };
    spectral.processBlock(chans, 2, n);

    if (numCh < 2)
        for (int i = 0; i < n; ++i) L[i] = 0.5f * (L[i] + R[i]);
}
void AudioPluginProcessor::getStateInformation(juce::MemoryBlock& d)
{ if(auto xml=apvts.copyState().createXml()) copyXmlToBinary(*xml,d); }
void AudioPluginProcessor::setStateInformation(const void* data,int size)
{ if(auto xml=getXmlFromBinary(data,size))
    if(xml->hasTagName(apvts.state.getType()))
        apvts.replaceState(juce::ValueTree::fromXml(*xml)); }
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter(){ return new AudioPluginProcessor(); }

const std::map<juce::String,std::pair<juce::String,juce::String>>&
AudioPluginProcessor::paramDocs()
{
    static const std::map<juce::String,std::pair<juce::String,juce::String>> d = {
      // id            { description,                                          recommended }
      {"rev_pre",    {"Gap before the reverb begins; adds depth/separation.", "10-40 ms"}},
      {"rev_size",   {"Scales all delay lengths (small box → large hall).",   "0.3-0.7"}},
      {"rev_decay",  {"Feedback gain; controls tail length (RT60).",          "0.7-0.9"}},
      {"rev_damp",   {"High-frequency absorption in the tail.",               "0.2-0.5"}},
      {"rev_mod",    {"Subtle tail modulation that removes metallic warble.", "1-3 samples"}},
      {"rev_steps",  {"Diffusion density; more = smoother early reflections.","4-8"}},
      {"rev_ch",     {"Internal channel count; more = denser/smoother.",      "8"}},
      {"rev_mix",    {"Dry/wet blend.",                                       "0.2-0.4 (send: 1.0)"}},
      {"dly_tL",     {"Left delay time.",                                     "250-500 ms"}},
      {"dly_tR",     {"Right delay time (offset from L for stereo spread).",  "250-500 ms"}},
      {"dly_fb",     {"Echo feedback / repeat count.",                        "0.2-0.5"}},
      {"dly_hc",     {"Darkens each repeat (tape-like).",                     "0.1-0.4"}},
      {"dly_pp",     {"Cross-feeds L/R for ping-pong echoes.",                "on for wide fx"}},
      {"dly_mix",    {"Dry/wet blend.",                                       "0.2-0.4"}},
      {"chr_rate",   {"LFO speed.",                                           "0.3-1.5 Hz"}},
      {"chr_dep",    {"Pitch-warble amount.",                                 "4-10 ms"}},
      {"chr_v",      {"Number of detuned voices (thickness).",                "2-3"}},
      {"chr_w",      {"LFO shape; Sine/Triangle are classic.",                "Sine/Triangle"}},
      {"chr_mix",    {"Dry/wet blend.",                                       "0.3-0.5"}},
      {"fln_rate",   {"Sweep speed of the comb notches.",                     "0.1-0.6 Hz"}},
      {"fln_dep",    {"Sweep depth.",                                         "1-3 ms"}},
      {"fln_fb",     {"Resonance of the notches (neg = hollow).",             "0.5-0.8"}},
      {"fln_hc",     {"Tames harsh feedback highs.",                          "0.1-0.3"}},
      {"fln_mix",    {"Best near 50% for full comb effect.",                  "0.5"}},
      {"vib_rate",   {"Pitch-wobble speed.",                                  "4-7 Hz"}},
      {"vib_dep",    {"Pitch-wobble amount.",                                 "3-8 ms"}},
      {"vib_mix",    {"Keep at 1.0 for true vibrato.",                        "1.0"}},
      {"trm_rate",   {"Amplitude-wobble speed.",                              "3-8 Hz"}},
      {"trm_dep",    {"Depth of level modulation.",                          "0.3-0.7"}},
      {"trm_w",      {"Square = choppy; Sine = smooth.",                      "Sine/Square"}},
      {"phs_rate",   {"Sweep speed.",                                         "0.1-0.8 Hz"}},
      {"phs_dep",    {"Sweep range of the notches.",                          "0.4-0.8"}},
      {"phs_fb",     {"Notch resonance.",                                     "0.3-0.7"}},
      {"phs_stg",    {"Number of notches (must be even).",                    "4-6"}},
      {"phs_mix",    {"Best near 50%.",                                       "0.5"}},
      
      {"pv_on", {"Master spectral wet. FFT Size & Overlap set latency (= FFT Size) and the analysis grid for every stage. Stages react differently to them - see each stage's On toggle.", "2048 @ 75%"}},
      {"pv_mix",        {"Dry/wet for the whole spectral section; dry is latency-compensated.","0.5-1.0"}},
      {"pv_fft",   {"Window length. Small = tight transients, smeared pitch; large = precise pitch, smeared time. Changes latency.", "2048 (1024 for drums, 4096 for pads)"}},
      {"pv_ovl",   {"Frame overlap. Higher = smoother/more CPU; 50% exposes hop-rate modulation artefacts when stages are active.", "75%"}},
      {"pv_pitch_on", {"FFT/Overlap: use 2048-4096 so the window resolves partials for peak-locking; small windows smear and warble. Keep overlap >=75% or shifted partials beat at the hop rate. Latency grows with FFT Size.", "4096 @ 75-87.5% for voice"}},
      {"pv_shift_on", {"FFT/Overlap: the shift is quantised to bin spacing (fs/FFTSize Hz), so a larger window gives finer, more in-tune shifts. Overlap >=75%; 50% exposes a hop-rate image of the shifted spectrum.", "2048-4096 @ 75%"}},
      {"pv_robot_on", {"FFT/Overlap: phase is zeroed every hop, so the buzz pitch IS the hop rate = fs / (FFTSize >> overlap). Bigger window or more overlap => higher, thinner buzz; 256-512 @ 50-75% => classic low robot. Intentionally overlap-dependent.", "512 @ 75%"}},
      {"pv_whisper_on", {"FFT/Overlap: >=1024 so Smooth can resolve the harmonic comb; >=75% overlap so the random-phase grains average into smooth air (50% = the chorused grain tone). Large windows keep formants sharp => more intelligible residual; use Scatter/Smooth/HP/Temporal to de-voice. Residual whispered words at Mix 1.0 are normal - that is the effect.", "2048 @ 75-87.5%"}},
      {"pv_freeze_on", {"FFT/Overlap + Phase + Smear decide the character. Clean hold: 2048-4096 @ 75-87.5%, Phase=Free, Smear 0.15+. Robotic/metallic at small FFT + 50% overlap is the window, not a bug - raise FFT Size/overlap or Smear, or lean into it with Phase=Noisy. Capture auto-re-arms if it locked onto a dip or you keep playing a much louder signal.", "2048 @ 75%, Free"}},
 
      {"pv_pitch",   {"Chromatic pitch shift.",                              "-12/-7/+5/+7/+12 st"}},
      {"pv_pitch_mix",  {"Wet amount of the pitch-shift stage (spectral crossfade).","1.0"}},
      {"pv_pitch_formant", {"Cepstral envelope correction: keeps vocal/instrument timbre in place while pitch moves.", "on for voice"}},
      {"pv_shift",   {"Linear (inharmonic) frequency shift.",                "±50-300 Hz (fx)"}},
      {"pv_shift_mix",  {"Wet amount of the frequency-shift stage.","1.0"}},
      
      {"pv_robot_mix",  {"Wet amount of robotise; 0.25 adds a metallic edge without full robot.","0.25-1.0"}},
      
      {"pv_whisper_mix",{"Wet amount of whisperise; partial values give breathy diffusion.","0.5-1.0"}},
      {"pv_whisper_smooth", {"Blends |X| toward its cepstral envelope; removes the harmonic comb that makes random-phase vocals hoarse.", "0.5-0.9"}},
      {"pv_whisper_scatter",{"Per-frame energy-preserving smear of magnitude inside each peak region; dissolves the formant partials that keep the whisper voiced. The most direct 'kill the dry ghost' control.", "0.3-0.7"}},
      {"pv_whisper_rand",   {"Phase random-walk step. 1 = re-scrambled every frame; lower leaves a tonal/whistly residue.", "1.0"}},
      {"pv_whisper_width",  {"Scales a fixed per-bin L/R phase offset. 0 = mono, 1 = fully decorrelated.", "0.6-1.0"}},
      {"pv_whisper_tilt",   {"Spectral tilt, 0 dB at 1 kHz.", "0 to +3 dB/oct"}},
      {"pv_whisper_tsmooth",{"One-pole on the magnitudes across frames; removes the f0 amplitude-buzz and smooths Scatter.", "20-60 ms"}},
      {"pv_whisper_hp",     {"2nd-order magnitude high-pass. Much less needed once Smooth/Scatter are up.", "0-400 Hz"}},
      
      {"pv_freeze", {"Hold time, not a gate: 0 ~ 30 ms, 0.5 ~ a few s, 0.85 ~ tens of s, >=0.999 = infinite static. Below ~0.999 the live spectrum slowly bleeds back in, which also lets a bad capture self-heal. Dry/wet is Freeze Mix.", "0.85 (max for literal infinite hold)"}},
      {"pv_freeze_mix", {"Wet amount of the freeze stage.","1.0"}},
      {"pv_freeze_phase", {"Locked = rigid harmonic partials, valley bins may flutter. Free = every bin rides its own captured frequency, clean at any FFT/overlap (use Smear to taste). Noisy = valley bins re-randomised each frame (hovering-UFO bed).", "Free"}},
      {"pv_freeze_smear", {"Free phase mode only: blends every bin's per-hop phase step toward a perfectly overlap-coherent value. 0 = exact captured pitch (metallic on coarse windows); 0.1-0.3 removes the robotic edge; 1 = rock-solid drone, pitch quantised to bin centres.", "0.1-0.3"}},
      {"pv_freeze_jit",    {"Per-frame random phase on frozen partials. 0 = static drone, small = shimmer, 1 = frozen noise.", "0.05-0.2"}},
      {"pv_freeze_decay",  {"Per-frame magnitude multiplier (<1): turns the hold into a slow fade.", "1.0 (0.97-0.999)"}},
      {"pv_freeze_blur",   {"Each frame convolves the frozen magnitude with [a,1,a]; detail dissolves into a drone.", "0.05-0.2"}},
      {"pv_freeze_pitch",  {"Re-pitches/glides the frozen layer (its own free-running oscillators, so it stays clean in any Phase Mode).", "0 (±12 for octaves)"}},
      {"pv_freeze_xover",  {"Band-freeze crossover. 0 = whole spectrum; otherwise one side freezes, the other passes live.", "80-300 Hz"}},
      {"pv_freeze_xmode",  {"Which side of the crossover is frozen.", "Below"}},
      {"pv_freeze_retrig", {"Auto re-capture interval -> rhythmic granular stutter. 0 = off.", "0 (125-500 ms)"}},
      {"pv_freeze_follow", {"Scales the frozen output by a live input-envelope follower; makes the freeze playable.", "0 (0.5-1.0)"}},
      {"pv_freeze_scan",   {"Above-threshold frames scanned at capture: phase from the loudest, magnitude averaged over all. Avoids clicky transients and noise-floor freezes.", "3-4"}},
      
      {"od_drive",   {"Soft tube-style clipping gain.",                       "10-25"}},
      {"od_tone",    {"Post-distortion low-pass (higher = darker).",          "0.2-0.4"}},
      {"ds_drive",   {"Harder clipping; tighter, more aggressive.",           "20-50"}},
      {"fz_drive",   {"Extreme gated/asymmetric clipping.",                   "30-120"}},
    };
    return d;
}