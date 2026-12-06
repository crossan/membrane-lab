#include "MembranePlugin.h"

#include <clap/helpers/plugin.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

#if defined(__APPLE__) && defined(__aarch64__)
#include <fenv.h>
#endif

template class clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Ignore,
                                     clap::helpers::CheckingLevel::Minimal>;
template class clap::helpers::Plugin<clap::helpers::MisbehaviourHandler::Terminate,
                                     clap::helpers::CheckingLevel::Maximal>;

namespace membrane {

namespace {

// Flush denormals to zero for the duration of a process() call: a decaying
// head would otherwise spend its last seconds in subnormal arithmetic.
class FlushDenormals {
public:
#if defined(__APPLE__) && defined(__aarch64__)
    FlushDenormals() {
        fegetenv(&saved_);
        fenv_t env = saved_;
        env.__fpcr |= __fpcr_flush_to_zero;
        fesetenv(&env);
    }
    ~FlushDenormals() { fesetenv(&saved_); }

private:
    fenv_t saved_;
#endif
};

constexpr uint32_t kStateMagic = 0x4d424e31; // "MBN1"
constexpr uint32_t kStateVersion = 1;

bool writeAll(const clap_ostream* s, const void* data, int64_t size) {
    const char* p = static_cast<const char*>(data);
    while (size > 0) {
        const int64_t n = s->write(s, p, static_cast<uint64_t>(size));
        if (n <= 0) return false;
        p += n;
        size -= n;
    }
    return true;
}

bool readAll(const clap_istream* s, void* data, int64_t size) {
    char* p = static_cast<char*>(data);
    while (size > 0) {
        const int64_t n = s->read(s, p, static_cast<uint64_t>(size));
        if (n <= 0) return false;
        p += n;
        size -= n;
    }
    return true;
}

const char* unitOf(uint32_t id) {
    switch (id) {
    case kSize: return "cm";
    case kTension: return "m/s";
    case kDecay: return "s";
    case kHfDamping: return "e-3 m2/s";
    case kStiffness: return "m2/s";
    case kPickupAngle:
    case kPickupSpread: return "deg";
    case kMalletMass: return "g";
    case kHitSpeed: return "m/s";
    case kGain: return "dB";
    case kGridBudget: return "k pts";
    case kStretch:
    case kKeyTrack:
    case kPortMic:
    case kPlateSwell: return "%";
    case kShellDepth:
    case kPortSize: return "cm";
    case kMarbleMass: return "g";
    case kMarbleAngle:
    case kTilt:
    case kTiltDirection: return "deg";
    case kActDrive: return "N";
    case kActAngle: return "deg";
    case kActPreload: return "mm";
    case kActResonance: return "Hz";
    case kBowForce: return "N";
    case kBowSpeed:
    case kBowHand: return "m/s";
    case kBowAngle: return "deg";
    case kBowRod: return "g";
    case kSizeTrack: return "%";
    case kSnarePress:
    case kSnareTension: return "N";
    case kSnareWidth: return "cm";
    case kSnareDecay: return "s";
    case kSnareAngle: return "deg";
    case kShellMic: return "%";
    case kShellThickness: return "mm";
    case kBottomTune: return "st";
    case kBottomDecay: return "s";
    case kBottomMic: return "%";
    case kPlateThickness: return "mm";
    case kPlateDecay: return "s";
    case kGlide:
    case kBowSmoothing: return "ms";
    case kBendRange: return "st";
    default: return "";
    }
}

const char* const kExciterNames[3] = {"Mallet", "Bow", "Mallet + Bow"};
const char* const kMaterialNames[5] = {"Maple", "Birch", "Acrylic", "Brass", "Steel"};
const char* const kOffOn[2] = {"Off", "On"};
const char* const kSides[2] = {"Top", "Bottom"};
const char* const kHeadTypes[2] = {"Membrane", "Plate"};
const char* const kPlateMetalNames[4] = {"Bronze", "Brass", "Steel", "Aluminium"};
const char* const kMounts[2] = {"Hung", "Stand"};

// A choice's names, and how many.
const char* const* choiceNames(uint32_t id, int& count) {
    switch (id) {
    case kExciter: count = 3; return kExciterNames;
    case kShellMaterial: count = 5; return kMaterialNames;
    case kBottomHead: count = 2; return kOffOn;
    case kSnareSide: count = 2; return kSides;
    case kHeadType: count = 2; return kHeadTypes;
    case kPlateMaterial: count = 4; return kPlateMetalNames;
    case kPlateMount: count = 2; return kMounts;
    default: count = 0; return nullptr;
    }
}

} // namespace

const clap_plugin_descriptor* MembranePlugin::descriptor() {
    static const char* features[] = {CLAP_PLUGIN_FEATURE_INSTRUMENT, CLAP_PLUGIN_FEATURE_DRUM,
                                     CLAP_PLUGIN_FEATURE_STEREO, nullptr};
    static const clap_plugin_descriptor desc = {
        CLAP_VERSION,
        "dev.membrane-lab.membrane",
        "Membrane",
        "moamusic",
        "",
        "",
        "",
        MEMBRANE_VERSION,
        "A physically modelled drum: a finite-difference membrane struck by a felt mallet",
        features,
    };
    return &desc;
}

MembranePlugin::MembranePlugin(const clap_host* host) : PluginBase(descriptor(), host) {
    for (const auto& s : kParams) shown_[s.id].store(s.def);
}

bool MembranePlugin::activate(double sampleRate, uint32_t, uint32_t) noexcept {
    try {
        for (uint32_t i = 0; i < kParamCount; ++i) engine_.setParam(i, shown_[i].load());
        engine_.activate(sampleRate);
    } catch (...) {
        return false;
    }
    appliedVersion_ = paramsVersion_.load();
    sampleRate_ = sampleRate;
    return true;
}

void MembranePlugin::deactivate() noexcept { engine_.deactivate(); }

void MembranePlugin::reset() noexcept { engine_.choke(); }

void MembranePlugin::setParam(uint32_t id, double value) noexcept {
    if (id >= kParamCount) return;
    engine_.setParam(id, value);
    shown_[id].store(engine_.param(id));
}

void MembranePlugin::pullParamsFromMainThread() noexcept {
    const uint32_t v = paramsVersion_.load();
    if (v == appliedVersion_) return;
    appliedVersion_ = v;
    for (uint32_t i = 0; i < kParamCount; ++i) engine_.setParam(i, shown_[i].load());
}

void MembranePlugin::handleEvent(const clap_event_header* e) noexcept {
    if (e->space_id != CLAP_CORE_EVENT_SPACE_ID) return;
    switch (e->type) {
    case CLAP_EVENT_NOTE_ON: {
        const auto* n = reinterpret_cast<const clap_event_note*>(e);
        engine_.noteOn(n->velocity, n->key, n->channel, n->note_id); // key -1 (any): the pitch stays
        break;
    }
    case CLAP_EVENT_NOTE_OFF: {
        const auto* n = reinterpret_cast<const clap_event_note*>(e);
        engine_.noteOff(n->key, n->channel, n->note_id);
        break;
    }
    case CLAP_EVENT_NOTE_EXPRESSION: {
        const auto* x = reinterpret_cast<const clap_event_note_expression*>(e);
        switch (x->expression_id) {
        case CLAP_NOTE_EXPRESSION_TUNING: engine_.setTuning(x->value); break;
        case CLAP_NOTE_EXPRESSION_PRESSURE: engine_.setPressure(x->value, x->key, x->channel, x->note_id); break;
        case CLAP_NOTE_EXPRESSION_BRIGHTNESS: engine_.setBrightness(x->value, x->key, x->channel, x->note_id); break;
        default: break;
        }
        break;
    }
    case CLAP_EVENT_NOTE_CHOKE:
        engine_.choke();
        break;
    case CLAP_EVENT_MIDI: {
        const auto* m = reinterpret_cast<const clap_event_midi*>(e);
        const uint8_t status = m->data[0] & 0xf0;
        const int channel = m->data[0] & 0x0f;
        if (status == 0x90 && m->data[2] > 0) engine_.noteOn(m->data[2] / 127.0, m->data[1], channel);
        if (status == 0x80 || (status == 0x90 && m->data[2] == 0)) engine_.noteOff(m->data[1], channel);
        if (status == 0xa0) engine_.setPressure(m->data[2] / 127.0, m->data[1], channel); // polyphonic aftertouch
        if (status == 0xd0) engine_.setPressure(m->data[1] / 127.0, DrumEngine::kNoKey, channel); // channel pressure (MPE)
        if (status == 0xb0 && m->data[1] == 74) engine_.setBrightness(m->data[2] / 127.0, DrumEngine::kNoKey, channel); // MPE Y
        if (status == 0xe0) engine_.setPitchBend(((m->data[2] << 7 | m->data[1]) - 8192) / 8192.0);
        break;
    }
    case CLAP_EVENT_PARAM_VALUE: {
        const auto* p = reinterpret_cast<const clap_event_param_value*>(e);
        setParam(p->param_id, p->value);
        break;
    }
    default:
        break;
    }
}

clap_process_status MembranePlugin::process(const clap_process* process) noexcept {
    FlushDenormals ftz;
    pullParamsFromMainThread();
    applyEdits(process->out_events);

    const uint32_t frames = process->frames_count;
    if (process->audio_outputs_count < 1 || process->audio_outputs[0].channel_count < 2) return CLAP_PROCESS_ERROR;
    float* left = process->audio_outputs[0].data32[0];
    float* right = process->audio_outputs[0].data32[1];
    // The sidechain, if the host connected one: it drives the actuator.
    const float* sideLeft = nullptr;
    const float* sideRight = nullptr;
    if (process->audio_inputs_count >= 1 && process->audio_inputs[0].data32) {
        const clap_audio_buffer& side = process->audio_inputs[0];
        if (side.channel_count >= 1) sideLeft = side.data32[0];
        if (side.channel_count >= 2) sideRight = side.data32[1];
    }

    // Render up to each event, apply it, carry on: sample-accurate hits and automation.
    const clap_input_events* in = process->in_events;
    const uint32_t count = in->size(in);
    uint32_t done = 0;
    bool sounded = false; // any part of this block rendered by an awake drum
    auto renderTo = [&](uint32_t end) {
        if (end <= done) return;
        sounded = sounded || !engine_.asleep();
        engine_.render(left + done, right + done, end - done, sideLeft ? sideLeft + done : nullptr,
                       sideRight ? sideRight + done : nullptr);
        sounded = sounded || !engine_.asleep(); // the sidechain may have woken it
        done = end;
    };
    for (uint32_t i = 0; i < count; ++i) {
        const clap_event_header* e = in->get(in, i);
        renderTo(std::min(e->time, frames));
        handleEvent(e);
    }
    renderTo(frames);
    observe(left, right, frames);

    // Only a block the drum slept through is all zeros; the block it falls
    // asleep in still ends with its last quiet samples.
    process->audio_outputs[0].constant_mask = sounded ? 0 : 0x3;
    return engine_.asleep() ? CLAP_PROCESS_SLEEP : CLAP_PROCESS_CONTINUE;
}

uint32_t MembranePlugin::audioPortsCount(bool) const noexcept { return 1; }

bool MembranePlugin::audioPortsInfo(uint32_t index, bool isInput, clap_audio_port_info* info) const noexcept {
    if (index != 0) return false;
    if (isInput) { // not main: the host offers it as a sidechain
        info->id = 1;
        std::snprintf(info->name, sizeof(info->name), "%s", "Sidechain");
        info->flags = 0;
        info->channel_count = 2;
        info->port_type = CLAP_PORT_STEREO;
        info->in_place_pair = CLAP_INVALID_ID;
        return true;
    }
    info->id = 0;
    std::snprintf(info->name, sizeof(info->name), "%s", "Main");
    info->flags = CLAP_AUDIO_PORT_IS_MAIN;
    info->channel_count = 2;
    info->port_type = CLAP_PORT_STEREO;
    info->in_place_pair = CLAP_INVALID_ID;
    return true;
}

uint32_t MembranePlugin::notePortsCount(bool isInput) const noexcept { return isInput ? 1 : 0; }

bool MembranePlugin::notePortsInfo(uint32_t index, bool isInput, clap_note_port_info* info) const noexcept {
    if (!isInput || index != 0) return false;
    info->id = 0;
    info->supported_dialects = CLAP_NOTE_DIALECT_CLAP | CLAP_NOTE_DIALECT_MIDI;
    info->preferred_dialect = CLAP_NOTE_DIALECT_CLAP;
    std::snprintf(info->name, sizeof(info->name), "%s", "Notes");
    return true;
}

bool MembranePlugin::paramsInfo(uint32_t index, clap_param_info* info) const noexcept {
    if (index >= kParamCount) return false;
    const ParamSpec& s = kParams[index];
    std::memset(info, 0, sizeof(*info));
    info->id = s.id;
    info->flags = CLAP_PARAM_IS_AUTOMATABLE;
    if (isStepped(index)) info->flags |= CLAP_PARAM_IS_STEPPED; // whole notes, choices
    if (isChoice(index)) info->flags |= CLAP_PARAM_IS_ENUM;
    info->cookie = nullptr;
    std::snprintf(info->name, sizeof(info->name), "%s", s.name);
    std::snprintf(info->module, sizeof(info->module), "%s", s.module);
    info->min_value = s.min;
    info->max_value = s.max;
    info->default_value = s.def;
    return true;
}

bool MembranePlugin::paramsValue(clap_id id, double* value) noexcept {
    if (id >= kParamCount) return false;
    *value = shown_[id].load();
    return true;
}

bool MembranePlugin::paramsValueToText(clap_id id, double value, char* display, uint32_t size) noexcept {
    if (id >= kParamCount || size == 0) return false;
    switch (id) {
    case kHardness:
        std::snprintf(display, size, "%.2g", std::pow(10.0, value)); // K in N/m^alpha
        break;
    case kDecay: // the true time to fall by 60 dB, not the stored value
        std::snprintf(display, size, "%.3g s", decaySeconds(value));
        break;
    case kStrike:
    case kPickup:
    case kMarblePos:
    case kActPos:
    case kBowPos:
    case kSnarePos:
        std::snprintf(display, size, "%.0f%%", value * 100.0);
        break;
    case kSnarePress:
        if (value <= 0.0) std::snprintf(display, size, "off");
        else std::snprintf(display, size, "%.3g N", value);
        break;
    case kSnareStrands:
        std::snprintf(display, size, "%.0f", value);
        break;
    case kSnareAngle:
        std::snprintf(display, size, "%.0f deg", value);
        break;
    case kExciter:
    case kShellMaterial:
    case kBottomHead:
    case kSnareSide:
    case kHeadType:
    case kPlateMaterial:
    case kPlateMount: {
        int count = 0;
        const char* const* names = choiceNames(id, count);
        std::snprintf(display, size, "%s", names[std::clamp(static_cast<int>(std::lround(value)), 0, count - 1)]);
        break;
    }
    case kBottomTune:
        std::snprintf(display, size, "%+.1f st", value);
        break;
    case kBottomDecay:
    case kPlateDecay:
        std::snprintf(display, size, "%.3g s", value);
        break;
    case kBottomMic:
        std::snprintf(display, size, "%.0f%%", value);
        break;
    case kBowSmoothing:
        if (value <= 0.0) std::snprintf(display, size, "off");
        else std::snprintf(display, size, "%.3g ms", value);
        break;
    case kBowHand:
        if (value <= 0.0) std::snprintf(display, size, "off");
        else std::snprintf(display, size, "%.3g m/s", value);
        break;
    case kPlateSwell:
        if (value <= 0.0) std::snprintf(display, size, "off");
        else std::snprintf(display, size, "%.0f%%", value);
        break;
    case kShellMic:
        if (value <= 0.0) std::snprintf(display, size, "off");
        else std::snprintf(display, size, "%.0f%%", value);
        break;
    case kShellThickness:
    case kPlateThickness:
        std::snprintf(display, size, "%.3g mm", value);
        break;
    case kBowRod:
        if (value <= 0.0) std::snprintf(display, size, "bare head");
        else std::snprintf(display, size, "%.3g g", value);
        break;
    case kMarbleMass:
        if (value <= 0.0) std::snprintf(display, size, "none");
        else std::snprintf(display, size, "%.3g g", value);
        break;
    case kMarbleAngle:
    case kTilt:
    case kTiltDirection:
    case kActAngle:
    case kBowAngle:
        std::snprintf(display, size, "%.0f deg", value);
        break;
    case kActDrive:
        if (value <= 0.0) std::snprintf(display, size, "none");
        else std::snprintf(display, size, "%.3g N", value);
        break;
    case kActPreload: // negative: held off the head
        if (value < 0.0) std::snprintf(display, size, "%.2f mm (gap)", value);
        else std::snprintf(display, size, "%.2f mm", value);
        break;
    case kActResonance:
        std::snprintf(display, size, "%.0f Hz", value);
        break;
    case kPickupAngle:
    case kPickupSpread:
    case kGridBudget:
        std::snprintf(display, size, "%.0f %s", value, unitOf(id));
        break;
    case kStretch:
    case kKeyTrack:
    case kSizeTrack:
    case kPortMic:
        std::snprintf(display, size, "%.0f%%", value);
        break;
    case kShellDepth:
        if (value <= 0.0) std::snprintf(display, size, "open");
        else std::snprintf(display, size, "%.3g cm", value);
        break;
    case kPortSize:
        if (value <= 0.0) std::snprintf(display, size, "sealed");
        else std::snprintf(display, size, "%.3g cm", value);
        break;
    case kGlide:
    case kBendRange:
        std::snprintf(display, size, "%.0f %s", value, unitOf(id));
        break;
    case kRootKey: { // the number first, so text-to-value reads it back; Bitwig calls 60 C3
        static const char* names[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
        const int key = static_cast<int>(std::lround(value));
        std::snprintf(display, size, "%d (%s%d)", key, names[key % 12], key / 12 - 2);
        break;
    }
    default:
        std::snprintf(display, size, "%.3g %s", value, unitOf(id));
        break;
    }
    return true;
}

bool MembranePlugin::paramsTextToValue(clap_id id, const char* display, double* value) noexcept {
    if (id >= kParamCount) return false;
    char* end = nullptr;
    if ((id == kShellDepth && std::strncmp(display, "open", 4) == 0) ||
        (id == kPortSize && std::strncmp(display, "sealed", 6) == 0) ||
        ((id == kMarbleMass || id == kActDrive) && std::strncmp(display, "none", 4) == 0) ||
        (id == kBowRod && std::strncmp(display, "bare", 4) == 0) || ((id == kSnarePress || id == kShellMic || id == kPlateSwell || id == kBowHand || id == kBowSmoothing) && std::strncmp(display, "off", 3) == 0)) {
        *value = 0.0;
        return true;
    }
    if (isChoice(id)) { // a name, longest first ("Mallet + Bow" starts like "Mallet"), or a number
        int count = 0;
        const char* const* names = choiceNames(id, count);
        for (int i = count - 1; i >= 0; --i)
            if (strncasecmp(display, names[i], std::strlen(names[i])) == 0) {
                *value = i;
                return true;
            }
    }
    double v = std::strtod(display, &end);
    if (end == display) return false;
    if (id == kHardness) v = v > 0 ? std::log10(v) : kParams[id].min;
    if (id == kDecay) v = v / decaySeconds(1.0);
    if ((id == kStrike || id == kPickup || id == kMarblePos || id == kActPos || id == kBowPos || id == kSnarePos) && std::strchr(display, '%'))
        v /= 100.0;
    *value = std::clamp(v, kParams[id].min, kParams[id].max);
    return true;
}

void MembranePlugin::paramsFlush(const clap_input_events* in, const clap_output_events* out) noexcept {
    applyEdits(out);
    const uint32_t count = in->size(in);
    for (uint32_t i = 0; i < count; ++i) {
        const clap_event_header* e = in->get(in, i);
        if (e->space_id == CLAP_CORE_EVENT_SPACE_ID && e->type == CLAP_EVENT_PARAM_VALUE) {
            const auto* p = reinterpret_cast<const clap_event_param_value*>(e);
            setParam(p->param_id, p->value);
        }
    }
}

// State: magic, version, parameter count, then (id, value) pairs, so ids can
// be added later without breaking old projects.
bool MembranePlugin::stateSave(const clap_ostream* stream) noexcept {
    const uint32_t header[3] = {kStateMagic, kStateVersion, kParamCount};
    if (!writeAll(stream, header, sizeof(header))) return false;
    for (uint32_t i = 0; i < kParamCount; ++i) {
        const double v = shown_[i].load();
        if (!writeAll(stream, &i, sizeof(i)) || !writeAll(stream, &v, sizeof(v))) return false;
    }
    return true;
}

bool MembranePlugin::stateLoad(const clap_istream* stream) noexcept {
    uint32_t header[3];
    if (!readAll(stream, header, sizeof(header)) || header[0] != kStateMagic || header[1] > kStateVersion)
        return false;
    for (uint32_t n = 0; n < header[2]; ++n) {
        uint32_t id;
        double v;
        if (!readAll(stream, &id, sizeof(id)) || !readAll(stream, &v, sizeof(v))) return false;
        if (id < kParamCount && std::isfinite(v)) shown_[id].store(std::clamp(v, kParams[id].min, kParams[id].max));
    }
    paramsVersion_.fetch_add(1);
    // Not processing: apply now so the next activate() and paramsValue() agree.
    if (!isActive()) {
        for (uint32_t i = 0; i < kParamCount; ++i) engine_.setParam(i, shown_[i].load());
        appliedVersion_ = paramsVersion_.load();
    }
    if (_host.canUseParams()) _host.paramsRescan(CLAP_PARAM_RESCAN_VALUES);
    return true;
}

// ---- The editor ----

bool MembranePlugin::implementsGui() const noexcept {
#ifdef __APPLE__
    return true;
#else
    return false;
#endif
}

bool MembranePlugin::guiIsApiSupported(const char* api, bool isFloating) noexcept {
#ifdef __APPLE__
    return !isFloating && std::strcmp(api, CLAP_WINDOW_API_COCOA) == 0;
#else
    (void)api;
    (void)isFloating;
    return false;
#endif
}

bool MembranePlugin::guiGetPreferredApi(const char** api, bool* isFloating) noexcept {
#ifdef __APPLE__
    *api = CLAP_WINDOW_API_COCOA;
    *isFloating = false;
    return true;
#else
    (void)api;
    (void)isFloating;
    return false;
#endif
}

bool MembranePlugin::guiCreate(const char* api, bool isFloating) noexcept {
    if (!guiIsApiSupported(api, isFloating)) return false;
    editor_.reset(makeEditor(*this));
    return editor_ != nullptr;
}

void MembranePlugin::guiDestroy() noexcept {
    showing_.store(false);
    editor_.reset();
}

bool MembranePlugin::guiSetParent(const clap_window* window) noexcept {
    if (!editor_ || !window || !editor_->attach(window->cocoa)) return false;
    // Shown from here: some hosts never call show() (clap-wrapper's Audio
    // Unit view, so Logic), and the head would not move.
    guiShow();
    return true;
}

bool MembranePlugin::guiGetSize(uint32_t* width, uint32_t* height) noexcept {
    *width = Editor::kWidth;
    *height = Editor::kHeight;
    return true;
}

bool MembranePlugin::guiShow() noexcept {
    if (!editor_) return false;
    showing_.store(true);
    editor_->show();
    return true;
}

bool MembranePlugin::guiHide() noexcept {
    if (!editor_) return false;
    showing_.store(false);
    editor_->hide();
    return true;
}

double MembranePlugin::paramValue(uint32_t id) const { return id < kParamCount ? shown_[id].load() : 0.0; }

void MembranePlugin::paramText(uint32_t id, double value, char* text, uint32_t size) const {
    // value_to_text only formats; it changes nothing.
    if (!const_cast<MembranePlugin*>(this)->paramsValueToText(id, value, text, size) && size > 0) text[0] = 0;
}

void MembranePlugin::beginEdit(uint32_t id) {
    edits_.push({Edit::Begin, id, 0.0});
}

void MembranePlugin::edit(uint32_t id, double value) {
    if (id >= kParamCount) return;
    value = std::clamp(value, kParams[id].min, kParams[id].max);
    shown_[id].store(value); // the window sees its own edit at once
    edits_.push({Edit::Value, id, value});
    if (_host.canUseParams()) _host.paramsRequestFlush(); // applied at the next process() or flush
    if (id == kBowHand && value > 0.0) _host.requestProcess(); // a sleeping drum: the host may have stopped calling process()
}

void MembranePlugin::endEdit(uint32_t id) {
    edits_.push({Edit::End, id, 0.0});
    if (_host.canUseParams()) _host.paramsRequestFlush();
}

const HeadPicture* MembranePlugin::newPicture() { return pictures_.fetch() ? &pictures_.front() : nullptr; }

void MembranePlugin::applyEdits(const clap_output_events* out) noexcept {
    Edit e;
    while (edits_.pop(e)) {
        if (e.id >= kParamCount) continue;
        if (e.kind == Edit::Value) {
            setParam(e.id, e.value);
            if (!out) continue;
            clap_event_param_value v{};
            v.header = {sizeof(v), 0, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_PARAM_VALUE, 0};
            v.param_id = e.id;
            v.note_id = -1;
            v.port_index = -1;
            v.channel = -1;
            v.key = -1;
            v.value = e.value;
            out->try_push(out, &v.header);
        } else if (out) {
            clap_event_param_gesture g{};
            g.header = {sizeof(g), 0, CLAP_CORE_EVENT_SPACE_ID,
                        uint16_t(e.kind == Edit::Begin ? CLAP_EVENT_PARAM_GESTURE_BEGIN : CLAP_EVENT_PARAM_GESTURE_END), 0};
            g.param_id = e.id;
            out->try_push(out, &g.header);
        }
    }
}

void MembranePlugin::observe(const float* left, const float* right, uint32_t frames) noexcept {
    if (!showing_.load(std::memory_order_relaxed)) {
        sincePicture_ = 0;
        return;
    }
    for (uint32_t n = 0; n < frames; ++n) {
        peakLeft_ = std::max(peakLeft_, std::fabs(left[n]));
        peakRight_ = std::max(peakRight_, std::fabs(right[n]));
    }
    sincePicture_ += frames;
    if (sincePicture_ < sampleRate_ / 60.0) return;
    sincePicture_ = 0;
    HeadPicture& p = pictures_.back();
    engine_.picture(p);
    p.peakLeft = peakLeft_;
    p.peakRight = peakRight_;
    p.limiterGain = engine_.takeMinLimitGain();
    peakLeft_ = peakRight_ = 0.0f;
    pictures_.publish();
}

#ifndef __APPLE__
Editor* makeEditor(EditorHost&) { return nullptr; }
#endif

} // namespace membrane
