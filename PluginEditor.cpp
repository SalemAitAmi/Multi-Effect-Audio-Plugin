#include "PluginEditor.h"

SectionPage::SectionPage(AudioPluginProcessor& p, std::vector<juce::String> entries)
    : proc(p)
{
    addAndMakeVisible(view);
    view.setViewedComponent(&inner,false);
    const auto& docs = AudioPluginProcessor::paramDocs();
    for(auto& e : entries)
    {
        Row row;
        if(e.startsWith("#"))                           // header entry
        {
            auto* lbl=new juce::Label({}, e.substring(1));
            lbl->setFont(juce::Font(16.0f, juce::Font::bold));
            lbl->setColour(juce::Label::textColourId, juce::Colours::aqua);
            row.label.reset(lbl); row.header=true;
            inner.addAndMakeVisible(lbl);
            rows.push_back(std::move(row)); continue;
        }
        auto* param = proc.apvts.getParameter(e);   // RangedAudioParameter*
        if(param==nullptr) continue;
        auto* nameLbl=new juce::Label({}, param->getName(40));
        inner.addAndMakeVisible(nameLbl);
        row.label.reset(nameLbl);
        juce::String tip;
        if(auto it=docs.find(e); it!=docs.end())
            tip = it->second.first + "\nRecommended: " + it->second.second;
        if(auto* choice=dynamic_cast<juce::AudioParameterChoice*>(param))
        {
            auto* cb=new juce::ComboBox();
            cb->addItemList(choice->choices,1);
            cb->setTooltip(tip);
            inner.addAndMakeVisible(cb);
            row.ctrl.reset(cb);
            row.attachChoice = std::make_unique<juce::ComboBoxParameterAttachment>(
                                *param, *cb, proc.apvts.undoManager);
        }
        else if(dynamic_cast<juce::AudioParameterBool*>(param))
        {
            auto* tb=new juce::ToggleButton();
            tb->setTooltip(tip);
            inner.addAndMakeVisible(tb);
            row.ctrl.reset(tb);
            row.attachButton = std::make_unique<juce::ButtonParameterAttachment>(
                                *param, *tb, proc.apvts.undoManager);
        }
        else
        {
            auto* sl=new juce::Slider(juce::Slider::LinearHorizontal, juce::Slider::TextBoxRight);
            sl->setTooltip(tip);
            inner.addAndMakeVisible(sl);
            row.ctrl.reset(sl);
            row.attachSlider = std::make_unique<juce::SliderParameterAttachment>(
                                *param, *sl, proc.apvts.undoManager);
        }

        rows.push_back(std::move(row));
    }
}

void SectionPage::resized()
{
    view.setBounds(getLocalBounds());
    int y=6, w=getWidth()-24, rowH=26;
    for(auto& r:rows){
        if(r.header){ r.label->setBounds(6,y+6,w,22); y+=34; continue; }
        r.label->setBounds(6,y,180,rowH);
        r.ctrl ->setBounds(190,y,w-184,rowH);
        y+=rowH+4;
    }
    inner.setSize(getWidth(), y+8);
}

AudioPluginEditor::AudioPluginEditor(AudioPluginProcessor& p)
    : AudioProcessorEditor(p), proc(p)
{
    juce::Logger::writeToLog("[B] Editor CONSTRUCTED  this=" + juce::String::toHexString((juce::pointer_sized_int)this));
    setLookAndFeel(&inlineLNF);
    auto add=[&](const juce::String& nm, std::vector<juce::String> ids){
        pages.push_back(std::make_unique<SectionPage>(proc, std::move(ids)));
        tabs.addTab(nm, juce::Colours::darkgrey, pages.back().get(), false);
    };

    add("Reverb",{ "rev_on","rev_mix","rev_pre","rev_size","rev_decay",
                   "rev_damp","rev_mod","rev_steps","rev_ch" });

    add("Delay",{  "dly_on","dly_mix","dly_tL","dly_tR","dly_fb","dly_pp","dly_hc" });

    add("Modulation",{
        "#Chorus","chr_on","chr_mix","chr_rate","chr_dep","chr_v","chr_w",
        "#Flanger","fln_on","fln_mix","fln_rate","fln_dep","fln_fb","fln_hc","fln_w",
        "#Vibrato","vib_on","vib_mix","vib_rate","vib_dep","vib_w",
        "#Tremolo","trm_on","trm_mix","trm_rate","trm_dep","trm_w",
        "#Phaser","phs_on","phs_mix","phs_rate","phs_dep","phs_fb","phs_stg","phs_w" });

    add("Spectral",{
        "pv_on","pv_fft","pv_ovl","pv_mix",
        "#Pitch Shift","pv_pitch_on","pv_pitch","pv_pitch_formant","pv_pitch_mix",
        "#Frequency Shift","pv_shift_on","pv_shift","pv_shift_mix",
        "#Robotise","pv_robot_on","pv_robot_mix",
        "#Whisperise","pv_whisper_on","pv_whisper_smooth","pv_whisper_scatter","pv_whisper_rand",
                      "pv_whisper_width","pv_whisper_tilt","pv_whisper_tsmooth","pv_whisper_hp","pv_whisper_mix",
        "#Freeze","pv_freeze_on","pv_freeze","pv_freeze_phase","pv_freeze_smear","pv_freeze_jit",
                  "pv_freeze_decay","pv_freeze_blur","pv_freeze_pitch","pv_freeze_xover","pv_freeze_xmode",
                  "pv_freeze_retrig","pv_freeze_follow","pv_freeze_scan","pv_freeze_mix" });

    add("Drive",{
        "#Overdrive","od_on","od_mix","od_drive","od_tone",
        "#Distortion","ds_on","ds_mix","ds_drive","ds_tone",
        "#Fuzz","fz_on","fz_mix","fz_drive","fz_tone" });

    addAndMakeVisible(tabs);
    setResizable(true,true);
    setSize(560, 560);
}

AudioPluginEditor::~AudioPluginEditor()
{
    juce::Logger::writeToLog("[B] Editor DESTROYED    this=" + juce::String::toHexString((juce::pointer_sized_int)this));
    juce::Logger::writeToLog(juce::SystemStats::getStackBacktrace());   // who called us
    setLookAndFeel(nullptr);   // see fix below
}

void AudioPluginEditor::paint(juce::Graphics& g){ g.fillAll(juce::Colours::black); }
void AudioPluginEditor::resized(){ tabs.setBounds(getLocalBounds()); }

juce::AudioProcessorEditor* AudioPluginProcessor::createEditor(){ return new AudioPluginEditor(*this); }