// A minimal CLAP host that loads the built Membrane.clap the way a DAW does
// and checks its lifecycle, parameters, notes, sleep and saved state.
// MEMBRANE_CLAP_BINARY is the plugin's binary, set by CMake.

#include <clap/clap.h>

#include <dlfcn.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const char* name, double value) {
    std::printf("%s  %-52s %.6g\n", ok ? "PASS" : "FAIL", name, value);
    if (!ok) ++failures;
}

// ---- host side ----

const void* hostGetExtension(const clap_host*, const char*) { return nullptr; }
void hostRequest(const clap_host*) {}

const clap_host host = {
    CLAP_VERSION, nullptr, "membrane-tests", "membrane-lab", "", "0",
    hostGetExtension, hostRequest, hostRequest, hostRequest,
};

struct EventList {
    std::vector<const clap_event_header*> events;
    clap_input_events in{this, size, get};
    static uint32_t size(const clap_input_events* l) { return uint32_t(static_cast<const EventList*>(l->ctx)->events.size()); }
    static const clap_event_header* get(const clap_input_events* l, uint32_t i) {
        return static_cast<const EventList*>(l->ctx)->events[i];
    }
};

bool pushNothing(const clap_output_events*, const clap_event_header*) { return true; }
const clap_output_events noOutput = {nullptr, pushNothing};

struct MemoryStream {
    std::vector<char> data;
    size_t readPos = 0;
    clap_ostream out{this, write};
    clap_istream in{this, read};
    static int64_t write(const clap_ostream* s, const void* buf, uint64_t size) {
        auto* m = static_cast<MemoryStream*>(s->ctx);
        m->data.insert(m->data.end(), static_cast<const char*>(buf), static_cast<const char*>(buf) + size);
        return int64_t(size);
    }
    static int64_t read(const clap_istream* s, void* buf, uint64_t size) {
        auto* m = static_cast<MemoryStream*>(s->ctx);
        const uint64_t n = std::min<uint64_t>(size, m->data.size() - m->readPos);
        std::memcpy(buf, m->data.data() + m->readPos, n);
        m->readPos += n;
        return int64_t(n);
    }
};

clap_event_note noteOn(uint32_t time, double velocity) {
    clap_event_note e{};
    e.header = {sizeof(e), time, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_NOTE_ON, 0};
    e.note_id = -1;
    e.port_index = 0;
    e.channel = 0;
    e.key = 60;
    e.velocity = velocity;
    return e;
}

clap_event_note keyOn(uint32_t time, int16_t key) {
    clap_event_note e = noteOn(time, 1.0);
    e.key = key;
    return e;
}

clap_event_midi midiEvent(uint32_t time, uint8_t status, uint8_t a, uint8_t b) {
    clap_event_midi e{};
    e.header = {sizeof(e), time, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_MIDI, 0};
    e.port_index = 0;
    e.data[0] = status;
    e.data[1] = a;
    e.data[2] = b;
    return e;
}

clap_event_note_expression tuningEvent(uint32_t time, double semitones) {
    clap_event_note_expression e{};
    e.header = {sizeof(e), time, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_NOTE_EXPRESSION, 0};
    e.expression_id = CLAP_NOTE_EXPRESSION_TUNING;
    e.note_id = -1;
    e.port_index = 0;
    e.channel = 0;
    e.key = -1;
    e.value = semitones;
    return e;
}

clap_event_param_value paramEvent(uint32_t time, clap_id id, double value) {
    clap_event_param_value e{};
    e.header = {sizeof(e), time, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_PARAM_VALUE, 0};
    e.param_id = id;
    e.note_id = -1;
    e.port_index = -1;
    e.channel = -1;
    e.key = -1;
    e.value = value;
    return e;
}

// Runs one block; returns the process status. left/right hold the block.
struct Runner {
    const clap_plugin* plugin;
    std::vector<float> left, right;
    float* channels[2];
    clap_audio_buffer out{};
    clap_process proc{};
    int64_t time = 0;

    Runner(const clap_plugin* p, uint32_t frames) : plugin(p), left(frames), right(frames) {
        channels[0] = left.data();
        channels[1] = right.data();
        out.data32 = channels;
        out.channel_count = 2;
        proc.frames_count = frames;
        proc.audio_outputs = &out;
        proc.audio_outputs_count = 1;
        proc.out_events = &noOutput;
    }
    clap_process_status run(EventList& events) {
        std::fill(left.begin(), left.end(), 99.0f); // the plugin must write every sample
        std::fill(right.begin(), right.end(), 99.0f);
        proc.steady_time = time;
        proc.in_events = &events.in;
        const auto status = plugin->process(plugin, &proc);
        time += proc.frames_count;
        return status;
    }
};

} // namespace

int main() {
    void* lib = dlopen(MEMBRANE_CLAP_BINARY, RTLD_NOW | RTLD_LOCAL);
    check(lib != nullptr, "dlopen the plugin", lib ? 1 : 0);
    if (!lib) { std::printf("%s\n", dlerror()); return 1; }
    const auto* entry = static_cast<const clap_plugin_entry*>(dlsym(lib, "clap_entry"));
    check(entry && clap_version_is_compatible(entry->clap_version), "clap_entry exported and compatible", entry ? 1 : 0);
    if (!entry || !entry->init(MEMBRANE_CLAP_BINARY)) return 1;

    const auto* factory = static_cast<const clap_plugin_factory*>(entry->get_factory(CLAP_PLUGIN_FACTORY_ID));
    check(factory && factory->get_plugin_count(factory) == 1, "factory lists one plugin", factory ? factory->get_plugin_count(factory) : 0);
    const auto* desc = factory->get_plugin_descriptor(factory, 0);
    std::printf("      %s (%s) %s\n", desc->name, desc->id, desc->version);

    auto create = [&]() {
        const clap_plugin* p = factory->create_plugin(factory, &host, desc->id);
        if (p && !p->init(p)) { p->destroy(p); return static_cast<const clap_plugin*>(nullptr); }
        return p;
    };
    const clap_plugin* plugin = create();
    check(plugin != nullptr, "create and init", plugin ? 1 : 0);
    if (!plugin) return 1;

    // Ports and parameters.
    const auto* notes = static_cast<const clap_plugin_note_ports*>(plugin->get_extension(plugin, CLAP_EXT_NOTE_PORTS));
    const auto* audio = static_cast<const clap_plugin_audio_ports*>(plugin->get_extension(plugin, CLAP_EXT_AUDIO_PORTS));
    const auto* params = static_cast<const clap_plugin_params*>(plugin->get_extension(plugin, CLAP_EXT_PARAMS));
    const auto* state = static_cast<const clap_plugin_state*>(plugin->get_extension(plugin, CLAP_EXT_STATE));
    const auto* latency = static_cast<const clap_plugin_latency*>(plugin->get_extension(plugin, CLAP_EXT_LATENCY));
    check(notes && notes->count(plugin, true) == 1 && notes->count(plugin, false) == 0, "one note input, no note output", notes ? 1 : 0);
    clap_audio_port_info api{};
    check(audio && audio->count(plugin, false) == 1 && audio->get(plugin, 0, false, &api) && api.channel_count == 2,
          "one stereo audio output", api.channel_count);
    clap_audio_port_info side{};
    check(audio->count(plugin, true) == 1 && audio->get(plugin, 0, true, &side) && side.channel_count == 2 &&
              !(side.flags & CLAP_AUDIO_PORT_IS_MAIN) && side.id != api.id,
          "one stereo sidechain input, not main", side.channel_count);

    const uint32_t nParams = params->count(plugin);
    bool infoOk = true, textOk = true;
    clap_id decayId = CLAP_INVALID_ID, sizeId = CLAP_INVALID_ID, trackId = CLAP_INVALID_ID, bendRangeId = CLAP_INVALID_ID,
            driveId = CLAP_INVALID_ID, exciterId = CLAP_INVALID_ID;
    for (uint32_t i = 0; i < nParams; ++i) {
        clap_param_info info{};
        double v = 0, back = 0;
        char text[64];
        infoOk = infoOk && params->get_info(plugin, i, &info) && params->get_value(plugin, info.id, &v) &&
                 v == info.default_value && info.min_value < info.max_value;
        // Value -> text -> value lands close to where it started.
        const double probe = info.min_value + 0.37 * (info.max_value - info.min_value);
        textOk = textOk && params->value_to_text(plugin, info.id, probe, text, sizeof(text)) &&
                 params->text_to_value(plugin, info.id, text, &back) &&
                 std::fabs(back - ((info.flags & CLAP_PARAM_IS_STEPPED) ? std::round(probe) : probe)) <=
                     0.02 * (info.max_value - info.min_value);
        if (!textOk) { std::printf("      text round trip failed: %s '%s' -> %g\n", info.name, text, back); textOk = true; infoOk = false; }
        if (std::strcmp(info.name, "Decay") == 0) decayId = info.id;
        if (std::strcmp(info.name, "Size") == 0) sizeId = info.id;
        if (std::strcmp(info.name, "Key Tracking") == 0) trackId = info.id;
        if (std::strcmp(info.name, "Bend Range") == 0) bendRangeId = info.id;
        if (std::strcmp(info.name, "Actuator Drive") == 0) driveId = info.id;
        if (std::strcmp(info.name, "Exciter") == 0) exciterId = info.id;
    }
    check(nParams == 46 && infoOk, "46 parameters, info, defaults, text round trip", nParams);

    // Process: silence, then a hit placed at frame 100 of a block.
    check(plugin->activate(plugin, 48000.0, 1, 512) && plugin->start_processing(plugin), "activate and start processing", 1);
    check(latency && latency->get(plugin) == 0, "reports zero latency", latency ? latency->get(plugin) : -1); // only once active
    Runner runner(plugin, 512);
    EventList none;
    auto status = runner.run(none);
    double peak = 0;
    for (float y : runner.left) peak = std::max(peak, double(std::fabs(y)));
    check(peak == 0.0 && status == CLAP_PROCESS_SLEEP && runner.out.constant_mask == 0x3, "silent and asleep before any note", peak);

    EventList hit;
    const auto on = noteOn(100, 1.0);
    hit.events.push_back(&on.header);
    status = runner.run(hit);
    double before = 0, after = 0;
    for (int n = 0; n < 512; ++n) {
        double& m = n < 100 ? before : after;
        m = std::max(m, double(std::fabs(runner.left[n])));
    }
    check(before == 0.0 && after > 0.0 && status == CLAP_PROCESS_CONTINUE && runner.out.constant_mask == 0,
          "sample-accurate note: silent before frame 100", before);
    double rightBefore = 0, rightAfter = 0;
    for (int n = 0; n < 512; ++n) {
        double& m = n < 100 ? rightBefore : rightAfter;
        m = std::max(m, double(std::fabs(runner.right[n])));
    }
    check(rightBefore == 0.0 && rightAfter > 0.0 && runner.left != runner.right,
          "right channel: its own pickup, from the same frame", rightAfter);

    // Automation mid-block, then read back on the "main thread".
    EventList automation;
    const auto decay = paramEvent(256, decayId, 0.4);
    automation.events.push_back(&decay.header);
    runner.run(automation);
    double decayNow = 0;
    params->get_value(plugin, decayId, &decayNow);
    check(decayNow == 0.4, "automated Decay reads back", decayNow);

    // Ring out until the plugin sleeps; with Decay 0.4 s that is about a second.
    int blocks = 0;
    double ringPeak = after;
    while ((status = runner.run(none)) == CLAP_PROCESS_CONTINUE && blocks < 48000 * 5 / 512) {
        for (float y : runner.left) ringPeak = std::max(ringPeak, double(std::fabs(y)));
        ++blocks;
    }
    const double sleptAfter = blocks * 512 / 48000.0;
    // The block it falls asleep in ends quietly; the next is zeros, marked constant.
    const auto again = runner.run(none);
    double tail = 0;
    for (float y : runner.left) tail = std::max(tail, double(std::fabs(y)));
    check(status == CLAP_PROCESS_SLEEP && again == CLAP_PROCESS_SLEEP && tail == 0.0 && runner.out.constant_mask == 0x3,
          "rings out, then sleeps with silent output (s)", sleptAfter);
    std::printf("      hit peak %.1f dBFS\n", 20 * std::log10(ringPeak));

    // State: change Size, save, load into a fresh instance, compare every value.
    params->flush(plugin, &none.in, &noOutput); // nothing to flush, but must be safe while active
    plugin->stop_processing(plugin);
    plugin->deactivate(plugin);
    EventList setSize;
    const auto size = paramEvent(0, sizeId, 22.5);
    setSize.events.push_back(&size.header);
    params->flush(plugin, &setSize.in, &noOutput); // inactive: the main thread flushes
    MemoryStream saved;
    const bool savedOk = state->save(plugin, &saved.out);
    const clap_plugin* other = create();
    const auto* otherState = static_cast<const clap_plugin_state*>(other->get_extension(other, CLAP_EXT_STATE));
    const auto* otherParams = static_cast<const clap_plugin_params*>(other->get_extension(other, CLAP_EXT_PARAMS));
    const bool loadedOk = otherState->load(other, &saved.in);
    bool same = true;
    for (uint32_t i = 0; i < nParams; ++i) {
        clap_param_info info{};
        double a = 0, b = 0;
        params->get_info(plugin, i, &info);
        params->get_value(plugin, info.id, &a);
        otherParams->get_value(other, info.id, &b);
        same = same && a == b;
    }
    double otherSize = 0;
    otherParams->get_value(other, sizeId, &otherSize);
    check(savedOk && loadedOk && same && otherSize == 22.5, "state save and load restore every parameter", otherSize);

    // Truncated or foreign state is refused, not half-applied.
    MemoryStream junk;
    junk.data = {'n', 'o', 'p', 'e'};
    check(!otherState->load(other, &junk.in), "garbage state is rejected", 1);

    // The restored instance plays at the restored size.
    check(other->activate(other, 48000.0, 1, 512) && other->start_processing(other), "restored instance activates", 1);
    Runner r2(other, 512);
    EventList hit2;
    const auto on2 = noteOn(0, 0.8);
    hit2.events.push_back(&on2.header);
    r2.run(hit2);
    double p2 = 0;
    for (float y : r2.left) p2 = std::max(p2, double(std::fabs(y)));
    check(p2 > 0.0 && std::isfinite(p2), "restored instance sounds", p2);
    other->stop_processing(other);
    other->deactivate(other);
    other->destroy(other);

    // Pitch: CLAP note keys, MIDI notes, MIDI pitch bend and CLAP tuning all
    // reach the head. Each run is a fresh instance with Key Tracking set by
    // `track`, then the events at frame 0; it returns 4 blocks of the left channel.
    auto play = [&](double track, std::vector<const clap_event_header*> events) {
        const clap_plugin* p = create();
        const auto* pp = static_cast<const clap_plugin_params*>(p->get_extension(p, CLAP_EXT_PARAMS));
        EventList setup;
        const auto t = paramEvent(0, trackId, track);
        const auto range = paramEvent(0, bendRangeId, 12.0);
        setup.events = {&t.header, &range.header};
        pp->flush(p, &setup.in, &noOutput);
        std::vector<float> out;
        if (p->activate(p, 48000.0, 1, 512) && p->start_processing(p)) {
            Runner r(p, 512);
            EventList first, rest;
            first.events = std::move(events);
            for (int b = 0; b < 4; ++b) {
                r.run(b == 0 ? first : rest);
                out.insert(out.end(), r.left.begin(), r.left.end());
            }
            p->stop_processing(p);
            p->deactivate(p);
        }
        p->destroy(p);
        return out;
    };
    const auto c60 = keyOn(0, 60), c72 = keyOn(0, 72);
    const auto m72 = midiEvent(0, 0x90, 72, 127);
    const auto bendUp = midiEvent(0, 0xe0, 0x7f, 0x7f); // full up: +12 with Bend Range 12
    const auto tuneUp = tuningEvent(0, 12.0);
    const auto root = play(100.0, {&c60.header}), octave = play(100.0, {&c72.header});
    check(!root.empty() && root != octave, "Key Tracking 100%: a CLAP note's key sets the pitch", 1);
    check(play(0.0, {&c72.header}) == root, "Key Tracking 0: the key changes nothing", 1);
    check(play(100.0, {&m72.header}) == octave, "a MIDI note's key does the same as a CLAP note's", 1);
    const auto bent = play(100.0, {&bendUp.header, &c60.header});
    check(bent != root && bent.size() == octave.size(), "MIDI pitch bend reaches the head", 1);
    check(play(100.0, {&c60.header, &tuneUp.header}) == octave, "CLAP tuning expression +12 = an octave up", 1);

    // The sidechain: with no actuator it does nothing; with Actuator Drive up,
    // a sine on it wakes the drum and plays the head, with no note at all.
    auto drivePlays = [&](double drive) {
        const clap_plugin* p = create();
        const auto* pp = static_cast<const clap_plugin_params*>(p->get_extension(p, CLAP_EXT_PARAMS));
        EventList setup;
        const auto d = paramEvent(0, driveId, drive);
        setup.events = {&d.header};
        pp->flush(p, &setup.in, &noOutput);
        double peak = 0.0;
        bool awake = false;
        if (p->activate(p, 48000.0, 1, 512) && p->start_processing(p)) {
            Runner r(p, 512);
            std::vector<float> sl(512), sr(512);
            const float* sc[2] = {sl.data(), sr.data()};
            clap_audio_buffer in{};
            in.data32 = const_cast<float**>(sc);
            in.channel_count = 2;
            r.proc.audio_inputs = &in;
            r.proc.audio_inputs_count = 1;
            EventList quiet;
            r.run(quiet); // a silent sidechain first: it sleeps
            for (int b = 0; b < 8; ++b) {
                for (int n = 0; n < 512; ++n)
                    sl[n] = sr[n] = 0.5f * static_cast<float>(std::sin(2.0 * 3.141592653589793 * 150.0 * (b * 512 + n) / 48000.0));
                awake = r.run(quiet) == CLAP_PROCESS_CONTINUE && r.out.constant_mask == 0;
                for (float y : r.left) peak = std::max(peak, double(std::fabs(y)));
            }
            p->stop_processing(p);
            p->deactivate(p);
        }
        p->destroy(p);
        return std::make_pair(peak, awake);
    };
    const auto undriven = drivePlays(0.0), driven = drivePlays(10.0);
    check(undriven.first == 0.0 && driven.first > 1e-3 && driven.second && std::isfinite(driven.first),
          "the sidechain plays the head through the actuator, and only with one", driven.first);

    // The bow: Exciter Bow, a note held for 8 blocks then let go, by CLAP
    // events or MIDI. Returns the rms of the last held block and of the
    // block 60 ms after the release (the bow lifted, the head ringing on).
    char exciterText[32] = {};
    double exciterBack = -1;
    params->value_to_text(plugin, exciterId, 1.0, exciterText, sizeof(exciterText));
    check(std::strcmp(exciterText, "Bow") == 0 && params->text_to_value(plugin, exciterId, "Mallet + Bow", &exciterBack) &&
              exciterBack == 2.0,
          "Exciter reads Mallet, Bow, Mallet + Bow", exciterBack);
    // Decay keeps its stored value (saved projects sound the same) and shows
    // the true time to fall by 60 dB, half of it.
    char decayText[32] = {};
    double decayBack = -1;
    params->value_to_text(plugin, 2, 1.5, decayText, sizeof(decayText));
    check(std::strcmp(decayText, "0.75 s") == 0 && params->text_to_value(plugin, 2, "2 s", &decayBack) && decayBack == 4.0,
          "Decay shows the true 60 dB time: stored 1.5 is 0.75 s", decayBack);
    auto bowNote = [&](const clap_event_header* on, const clap_event_header* off, const clap_event_header* expression) {
        const clap_plugin* p = create();
        const auto* pp = static_cast<const clap_plugin_params*>(p->get_extension(p, CLAP_EXT_PARAMS));
        EventList setup;
        const auto x = paramEvent(0, exciterId, 1.0);
        setup.events = {&x.header};
        pp->flush(p, &setup.in, &noOutput);
        auto level = [](const std::vector<float>& y) {
            double s = 0;
            for (float v : y) s += double(v) * v;
            return std::sqrt(s / double(y.size()));
        };
        double held = 0, after = 0;
        if (p->activate(p, 48000.0, 1, 512) && p->start_processing(p)) {
            Runner r(p, 512);
            EventList first, release, quiet;
            first.events = {on};
            if (expression) first.events.push_back(expression);
            release.events = {off};
            r.run(first);
            for (int b = 0; b < 8; ++b) r.run(quiet);
            held = level(r.left);
            r.run(release);
            for (int b = 0; b < 5; ++b) r.run(quiet);
            after = level(r.left);
            p->stop_processing(p);
            p->deactivate(p);
        }
        p->destroy(p);
        return std::make_pair(held, after);
    };
    const auto bowOn = noteOn(0, 1.0);
    auto bowOff = bowOn;
    bowOff.header.type = CLAP_EVENT_NOTE_OFF;
    const auto clapBow = bowNote(&bowOn.header, &bowOff.header, nullptr);
    std::printf("      bowed: held %.1f dBFS rms, 60 ms after release %.1f\n", 20 * std::log10(clapBow.first),
                20 * std::log10(clapBow.second));
    check(clapBow.first > 1e-2 && clapBow.second < 0.7 * clapBow.first, "a CLAP note bows while held; note-off lifts the bow",
          clapBow.first);
    const auto midiOn = midiEvent(0, 0x91, 60, 127), midiOff = midiEvent(0, 0x81, 60, 0);
    const auto midiBow = bowNote(&midiOn.header, &midiOff.header, nullptr);
    check(std::fabs(midiBow.first / clapBow.first - 1.0) < 1e-6 && std::fabs(midiBow.second / clapBow.second - 1.0) < 1e-6,
          "MIDI note on and off do the same", midiBow.first);
    clap_event_note_expression soft = tuningEvent(0, 0.0);
    soft.expression_id = CLAP_NOTE_EXPRESSION_PRESSURE;
    soft.value = 0.1;
    const auto pressed = bowNote(&bowOn.header, &bowOff.header, &soft.header);
    const auto midiPressure = midiEvent(0, 0xd1, 13, 0); // channel pressure 13/127, on the note's channel
    const auto midiPressed = bowNote(&midiOn.header, &midiOff.header, &midiPressure.header);
    std::printf("      pressure 0.1: %.1f dBFS rms; MIDI channel pressure 0.1: %.1f\n", 20 * std::log10(pressed.first),
                20 * std::log10(midiPressed.first));
    check(pressed.first < 0.5 * clapBow.first && midiPressed.first < 0.5 * clapBow.first,
          "pressure (CLAP expression or MIDI) sets the bow's force", pressed.first);

    plugin->destroy(plugin);
    entry->deinit();
    std::printf(failures ? "%d test(s) failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
