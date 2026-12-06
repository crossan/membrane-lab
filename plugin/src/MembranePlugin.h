#pragma once

// CLAP wrapper around DrumEngine: note and audio ports, parameters, state,
// and the editor window (see EditorBridge.h).

#include "DrumEngine.h"
#include "EditorBridge.h"

#include <clap/helpers/plugin.hh>

#include <atomic>
#include <memory>

namespace membrane {

#ifdef NDEBUG
using PluginBase = clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Ignore,
                                         clap::helpers::CheckingLevel::Minimal>;
#else
using PluginBase = clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Terminate,
                                         clap::helpers::CheckingLevel::Maximal>;
#endif

class MembranePlugin final : public PluginBase, private EditorHost {
public:
    static const clap_plugin_descriptor* descriptor();
    explicit MembranePlugin(const clap_host* host);

protected:
    bool activate(double sampleRate, uint32_t minFrames, uint32_t maxFrames) noexcept override;
    void deactivate() noexcept override;
    void reset() noexcept override;
    clap_process_status process(const clap_process* process) noexcept override;

    bool implementsAudioPorts() const noexcept override { return true; }
    uint32_t audioPortsCount(bool isInput) const noexcept override;
    bool audioPortsInfo(uint32_t index, bool isInput, clap_audio_port_info* info) const noexcept override;

    bool implementsNotePorts() const noexcept override { return true; }
    uint32_t notePortsCount(bool isInput) const noexcept override;
    bool notePortsInfo(uint32_t index, bool isInput, clap_note_port_info* info) const noexcept override;

    bool implementsLatency() const noexcept override { return true; }
    uint32_t latencyGet() const noexcept override { return 0; }

    bool implementsParams() const noexcept override { return true; }
    uint32_t paramsCount() const noexcept override { return kParamCount; }
    bool paramsInfo(uint32_t index, clap_param_info* info) const noexcept override;
    bool paramsValue(clap_id id, double* value) noexcept override;
    bool paramsValueToText(clap_id id, double value, char* display, uint32_t size) noexcept override;
    bool paramsTextToValue(clap_id id, const char* display, double* value) noexcept override;
    void paramsFlush(const clap_input_events* in, const clap_output_events* out) noexcept override;

    bool implementsState() const noexcept override { return true; }
    bool stateSave(const clap_ostream* stream) noexcept override;
    bool stateLoad(const clap_istream* stream) noexcept override;

    // The editor: a Cocoa view on macOS, embedded in the host's window.
    bool implementsGui() const noexcept override;
    bool guiIsApiSupported(const char* api, bool isFloating) noexcept override;
    bool guiGetPreferredApi(const char** api, bool* isFloating) noexcept override;
    bool guiCreate(const char* api, bool isFloating) noexcept override;
    void guiDestroy() noexcept override;
    bool guiSetParent(const clap_window* window) noexcept override;
    bool guiSetScale(double) noexcept override { return false; } // Cocoa works in points
    bool guiGetSize(uint32_t* width, uint32_t* height) noexcept override;
    bool guiAdjustSize(uint32_t* width, uint32_t* height) noexcept override { return guiGetSize(width, height); }
    bool guiShow() noexcept override;
    bool guiHide() noexcept override;

private:
    // EditorHost: what the window asks of the plugin (main thread).
    double paramValue(uint32_t id) const override;
    void paramText(uint32_t id, double value, char* text, uint32_t size) const override;
    void beginEdit(uint32_t id) override;
    void edit(uint32_t id, double value) override;
    void endEdit(uint32_t id) override;
    const HeadPicture* newPicture() override;
    void handBow(bool held, double speed) override;

    // Apply the window's edits and tell the host about them (audio thread,
    // or a parameter flush).
    void applyEdits(const clap_output_events* out) noexcept;
    // After rendering a block: meters, and a new picture now and then.
    void observe(const float* left, const float* right, uint32_t frames) noexcept;

    void handleEvent(const clap_event_header* e) noexcept;
    void setParam(uint32_t id, double value) noexcept;
    void pullParamsFromMainThread() noexcept;

    DrumEngine engine_;
    // What the main thread sees and saves. The audio thread writes these as
    // automation arrives; state loads write them and bump paramsVersion_ so
    // the audio thread picks them up at its next process() call.
    std::atomic<double> shown_[kParamCount];
    std::atomic<uint32_t> paramsVersion_{0};
    uint32_t appliedVersion_ = 0;

    std::unique_ptr<Editor> editor_;
    EditQueue edits_;
    TripleBuffer<HeadPicture> pictures_;
    std::atomic<bool> showing_{false}; // the window is open: make pictures
    std::atomic<bool> handHeld_{false};  // the window's hand on the bow marker
    std::atomic<double> handSpeed_{0.0}; // m/s
    double sampleRate_ = 48000.0;
    uint32_t sincePicture_ = 0;        // samples
    float peakLeft_ = 0, peakRight_ = 0;
};

} // namespace membrane
