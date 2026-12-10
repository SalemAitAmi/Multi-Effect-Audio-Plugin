cmake_minimum_required(VERSION 3.22)
project(A VERSION 1.0.0)
# ---------- Fetch JUCE (or point to a local checkout) ----------------------
include(FetchContent)
FetchContent_Declare(
    JUCE
    GIT_REPOSITORY https://github.com/juce-framework/JUCE.git
    GIT_TAG        7.0.9)
FetchContent_MakeAvailable(JUCE)
# ---------- Plugin target ---------------------------------------------------
juce_add_plugin(A
    COMPANY_NAME            "YourCompany"
    PLUGIN_MANUFACTURER_CODE Yrcm
    PLUGIN_CODE              Mefx
    FORMATS                  VST3 AU Standalone
    PRODUCT_NAME             "A"
    IS_SYNTH                 FALSE
    NEEDS_MIDI_INPUT         FALSE
    NEEDS_MIDI_OUTPUT        FALSE)
# No "Source/" prefix — this CMakeLists lives in the project root.
target_sources(A PRIVATE
    PluginProcessor.cpp
    PluginEditor.cpp)
# Make "DSP/..." quote-includes resolve from here.
target_include_directories(A PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# NOTE: we deliberately do NOT call juce_generate_juce_header(), so there is
#       no JuceHeader.h — every translation unit includes modules directly.
target_compile_definitions(A PUBLIC
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0)
target_link_libraries(A
    PRIVATE
        juce::juce_audio_utils
        juce::juce_dsp
    PUBLIC
        juce::juce_recommended_config_flags
        juce::juce_recommended_lto_flags          # keep LTO
        juce::juce_recommended_warning_flags)
# ---------- Linux: resolve ALSA symbols that LTO leaves dangling ------------
if(UNIX AND NOT APPLE)
    find_package(ALSA REQUIRED)
    target_link_libraries(A PRIVATE ALSA::ALSA)
endif()