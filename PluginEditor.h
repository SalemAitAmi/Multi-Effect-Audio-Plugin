#pragma once
#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_graphics/juce_graphics.h>
#include "PluginProcessor.h"
#include <memory>
#include <vector>
#include <deque>
// A scrollable page built from a list of parameter IDs and section headers.
class SectionPage : public juce::Component
{
public:
    SectionPage(AudioPluginProcessor& p, std::vector<juce::String> entries);
    void resized() override;
private:
    struct Row {
    std::unique_ptr<juce::Component> ctrl;
    std::unique_ptr<juce::Component> label;

    // modern standalone attachments (still stored via unique_ptr: non-movable)
    std::unique_ptr<juce::ComboBoxParameterAttachment> attachChoice;
    std::unique_ptr<juce::ButtonParameterAttachment>   attachButton;
    std::unique_ptr<juce::SliderParameterAttachment>   attachSlider;
    bool header = false;
};

    AudioPluginProcessor& proc;
    juce::Component inner;
    juce::Viewport   view;
    std::deque<Row> rows; //modified
};
class AudioPluginEditor : public juce::AudioProcessorEditor
{
public:
    explicit AudioPluginEditor(AudioPluginProcessor&);
    ~AudioPluginEditor() override;
    void resized() override;
    void paint(juce::Graphics&) override;
private:
    struct InlinePopupLNF : juce::LookAndFeel_V4
    {
        juce::PopupMenu::Options
        getOptionsForComboBoxPopupMenu (juce::ComboBox& box, juce::Label& label) override
        {
            return juce::LookAndFeel_V4::getOptionsForComboBoxPopupMenu (box, label)
                    .withParentComponent (box.findParentComponentOfClass<AudioPluginEditor>());
        }
    };
    InlinePopupLNF inlineLNF;
    AudioPluginProcessor& proc;
    juce::TooltipWindow tooltips { this, 500 };
    juce::TabbedComponent tabs { juce::TabbedButtonBar::TabsAtTop };
    std::vector<std::unique_ptr<SectionPage>> pages;
};