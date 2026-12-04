#pragma once

// CLAP wrapper around DrumEngine: note and audio ports, parameters, state.

#include "DrumEngine.h"

#include <clap/helpers/plugin.hh>

#include <atomic>

namespace membrane {

#ifdef NDEBUG
using PluginBase = clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Ignore,
                                         clap::helpers::CheckingLevel::Minimal>;
#else
using PluginBase = clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Terminate,
                                         clap::helpers::CheckingLevel::Maximal>;
#endif

class MembranePlugin final : public PluginBase {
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

private:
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
};

} // namespace membrane
