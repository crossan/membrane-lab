// A tiny CLAP host for the editor window: loads Membrane.clap, opens its
// window off screen, plays, saves a picture of the window, and checks that
// dragging a knob reaches the host as a gesture.
//
//   membrane-gui-snapshot <Membrane.clap binary> <out.png> [seconds] [id=value ...]
//
// Parameters are set before the note (see DrumEngine.h for ids). The note is
// held for the whole run, so a bowed drum keeps sounding. Exits non-zero if
// the window can't be opened or the drag doesn't reach the host.

#import <AppKit/AppKit.h>

#include <clap/clap.h>

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <dlfcn.h>
#include <string>
#include <vector>

namespace {

bool flushRequested = false;

const clap_host_params hostParams = {
    [](const clap_host*, clap_param_rescan_flags) {},
    [](const clap_host*, clap_id, clap_param_clear_flags) {},
    [](const clap_host*) { flushRequested = true; },
};

const void* hostExtension(const clap_host*, const char* id) {
    return std::strcmp(id, CLAP_EXT_PARAMS) == 0 ? &hostParams : nullptr;
}

const clap_host host = {CLAP_VERSION, nullptr, "gui-snapshot", "membrane-lab", "", "1",
                        hostExtension, [](const clap_host*) {}, [](const clap_host*) {}, [](const clap_host*) {}};

struct InEvents {
    std::vector<const clap_event_header*> events;
    clap_input_events list{this, [](const clap_input_events* l) { return uint32_t(static_cast<const InEvents*>(l->ctx)->events.size()); },
                           [](const clap_input_events* l, uint32_t i) { return static_cast<const InEvents*>(l->ctx)->events[i]; }};
};

struct OutEvents {
    std::vector<std::vector<char>> events;
    clap_output_events list{this, [](const clap_output_events* l, const clap_event_header* e) {
                                auto* self = static_cast<OutEvents*>(l->ctx);
                                const char* p = reinterpret_cast<const char*>(e);
                                self->events.emplace_back(p, p + e->size);
                                return true;
                            }};
};

clap_event_param_value paramEvent(clap_id id, double value) {
    clap_event_param_value e{};
    e.header = {sizeof(e), 0, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_PARAM_VALUE, 0};
    e.param_id = id;
    e.note_id = e.port_index = e.channel = e.key = -1;
    e.value = value;
    return e;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s <Membrane.clap binary> <out.png> [seconds] [id=value ...]\n", argv[0]);
        return 2;
    }
    const double seconds = argc > 3 ? std::atof(argv[3]) : 1.0;
    @autoreleasepool {
        [NSApplication sharedApplication];
        void* lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
        if (!lib) { std::fprintf(stderr, "%s\n", dlerror()); return 1; }
        const auto* entry = static_cast<const clap_plugin_entry*>(dlsym(lib, "clap_entry"));
        entry->init(argv[1]);
        const auto* factory = static_cast<const clap_plugin_factory*>(entry->get_factory(CLAP_PLUGIN_FACTORY_ID));
        const clap_plugin* plugin = factory->create_plugin(factory, &host, factory->get_plugin_descriptor(factory, 0)->id);
        plugin->init(plugin);
        const auto* params = static_cast<const clap_plugin_params*>(plugin->get_extension(plugin, CLAP_EXT_PARAMS));
        const auto* gui = static_cast<const clap_plugin_gui*>(plugin->get_extension(plugin, CLAP_EXT_GUI));
        if (!gui || !gui->is_api_supported(plugin, CLAP_WINDOW_API_COCOA, false)) { std::fprintf(stderr, "no Cocoa GUI\n"); return 1; }

        // Settings, then activate.
        std::vector<clap_event_param_value> settings;
        for (int i = 4; i < argc; ++i) {
            unsigned id;
            double v;
            if (std::sscanf(argv[i], "%u=%lf", &id, &v) == 2) settings.push_back(paramEvent(id, v));
        }
        InEvents setup;
        for (auto& s : settings) setup.events.push_back(&s.header);
        OutEvents ignored;
        params->flush(plugin, &setup.list, &ignored.list);
        plugin->activate(plugin, 48000.0, 1, 1024);
        plugin->start_processing(plugin);

        // The window, off screen.
        uint32_t w = 0, h = 0;
        gui->create(plugin, CLAP_WINDOW_API_COCOA, false);
        gui->get_size(plugin, &w, &h);
        NSWindow* window = [[NSWindow alloc] initWithContentRect:NSMakeRect(-20000, -20000, w, h)
                                                       styleMask:NSWindowStyleMaskBorderless
                                                         backing:NSBackingStoreBuffered
                                                           defer:NO];
        clap_window cw{CLAP_WINDOW_API_COCOA, {}};
        cw.cocoa = (__bridge void*)window.contentView;
        if (!gui->set_parent(plugin, &cw) || !gui->show(plugin)) { std::fprintf(stderr, "set_parent or show failed\n"); return 1; }
        [window orderFront:nil];

        // Play: a note held throughout; run the window's timer in real time.
        std::vector<float> l(800), r(800);
        float* channels[2] = {l.data(), r.data()};
        clap_audio_buffer out{};
        out.data32 = channels;
        out.channel_count = 2;
        clap_process proc{};
        proc.frames_count = 800;
        proc.audio_outputs = &out;
        proc.audio_outputs_count = 1;
        clap_event_note on{};
        on.header = {sizeof(on), 0, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_NOTE_ON, 0};
        on.note_id = -1;
        on.key = 60;
        on.velocity = 1.0;
        InEvents first, none;
        first.events.push_back(&on.header);
        OutEvents produced;
        auto block = [&](InEvents& in) {
            proc.in_events = &in.list;
            proc.out_events = &produced.list;
            plugin->process(plugin, &proc);
        };
        const int blocks = int(seconds * 60);
        for (int b = 0; b < blocks; ++b) {
            block(b == 0 ? first : none);
            [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:1.0 / 60.0]];
        }

        // The picture.
        NSView* view = window.contentView.subviews.firstObject;
        NSBitmapImageRep* rep = [view bitmapImageRepForCachingDisplayInRect:view.bounds];
        [view cacheDisplayInRect:view.bounds toBitmapImageRep:rep];
        NSData* png = [rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        [png writeToFile:[NSString stringWithUTF8String:argv[2]] atomically:YES];
        std::printf("saved %s (%ux%u points)\n", argv[2], w, h);

        // Drag the Decay knob (Head card, third of six) up by 40 points.
        produced.events.clear();
        flushRequested = false;
        const NSPoint knob = NSMakePoint(376 + 12 + (588 - 24) / 6.0 * 2.5, 430 + 34 + 21); // view coordinates, y down
        auto mouse = [&](NSEventType type, CGFloat dy) {
            const NSPoint p = NSMakePoint(knob.x, h - (knob.y - dy)); // window coordinates, y up
            NSEvent* e = [NSEvent mouseEventWithType:type location:p modifierFlags:0 timestamp:0 windowNumber:window.windowNumber
                                             context:nil eventNumber:0 clickCount:1 pressure:1];
            if (type == NSEventTypeLeftMouseDown) [view mouseDown:e];
            else if (type == NSEventTypeLeftMouseDragged) [view mouseDragged:e];
            else [view mouseUp:e];
        };
        double before = 0, after = 0;
        params->get_value(plugin, 2, &before);
        mouse(NSEventTypeLeftMouseDown, 0);
        mouse(NSEventTypeLeftMouseDragged, 20);
        mouse(NSEventTypeLeftMouseDragged, 40);
        mouse(NSEventTypeLeftMouseUp, 40);
        block(none);
        params->get_value(plugin, 2, &after);
        int begins = 0, values = 0, ends = 0;
        for (const auto& raw : produced.events) {
            const auto* e = reinterpret_cast<const clap_event_header*>(raw.data());
            const bool decay = reinterpret_cast<const clap_event_param_value*>(e)->param_id == 2;
            if (e->type == CLAP_EVENT_PARAM_GESTURE_BEGIN && decay) ++begins;
            if (e->type == CLAP_EVENT_PARAM_VALUE && decay) ++values;
            if (e->type == CLAP_EVENT_PARAM_GESTURE_END && decay) ++ends;
        }
        bool ok = flushRequested && begins == 1 && values == 2 && ends == 1 && after > before;
        std::printf("%s  dragging Decay: %g -> %g s; host got begin %d, values %d, end %d; flush requested %d\n", ok ? "PASS" : "FAIL",
                    before, after, begins, values, ends, int(flushRequested));

        // Bow by hand: Exciter to Bow, no note, and drag the bow marker round
        // in circles. It should sound while it moves and stop when let go.
        {
            clap_event_note off{};
            off.header = {sizeof(off), 0, CLAP_CORE_EVENT_SPACE_ID, CLAP_EVENT_NOTE_OFF, 0};
            off.note_id = -1;
            off.key = 60;
            auto bow = paramEvent(32, 1.0), pos = paramEvent(35, 0.5);
            InEvents change;
            change.events = {&off.header, &bow.header, &pos.header};
            block(change);
            for (int b = 0; b < 120; ++b) block(none); // let the note's ring die away
            auto level = [&](int blocks) {
                double top = 0;
                for (int b = 0; b < blocks; ++b) {
                    block(none);
                    for (float s : l) top = std::max(top, double(std::fabs(s)));
                    [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:1.0 / 120.0]];
                }
                return top;
            };
            const double quiet = level(10);
            [view setNeedsDisplay:YES];
            [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.05]];
            const NSPoint centre = NSMakePoint(547, 248); // the head's centre (radius 155), view coordinates, y down
            auto at = [&](NSEventType type, double angle) {
                // Bow Position 50%, Angle 0: on the left of the drawn head (mirrored).
                const NSPoint q = NSMakePoint(centre.x - 77.5 * std::cos(angle), centre.y - 77.5 * std::sin(angle));
                NSEvent* e = [NSEvent mouseEventWithType:type location:NSMakePoint(q.x, h - q.y) modifierFlags:0 timestamp:0
                                            windowNumber:window.windowNumber context:nil eventNumber:0 clickCount:1 pressure:1];
                if (type == NSEventTypeLeftMouseDown) [view mouseDown:e];
                else if (type == NSEventTypeLeftMouseDragged) [view mouseDragged:e];
                else [view mouseUp:e];
            };
            produced.events.clear();
            at(NSEventTypeLeftMouseDown, 0);
            double bowed = 0;
            for (int i = 1; i <= 60; ++i) { // about a turn a second
                at(NSEventTypeLeftMouseDragged, i * 2 * M_PI / 60);
                bowed = std::max(bowed, level(2));
            }
            const double still = (level(30), level(10)); // held still: the bow slows and stops
            at(NSEventTypeLeftMouseUp, 0);
            const double after = (level(60), level(10));
            const bool bowOk = bowed > 100 * std::max(quiet, 1e-7) && still < 0.3 * bowed && after < 0.1 * bowed;
            std::printf("%s  bowing by dragging the bow: before %.2g, while moving %.2g, held still %.2g, let go %.2g\n",
                        bowOk ? "PASS" : "FAIL", quiet, bowed, still, after);
            // The host saw it all as Bow Hand (60), so it can record it: one gesture, speeds while
            // the hand moved, off at the end.
            int handBegins = 0, handEnds = 0, moving = 0;
            double top = 0, last = -1;
            for (const auto& raw : produced.events) {
                const auto* e = reinterpret_cast<const clap_event_header*>(raw.data());
                if (reinterpret_cast<const clap_event_param_value*>(e)->param_id != 60) continue;
                if (e->type == CLAP_EVENT_PARAM_GESTURE_BEGIN) ++handBegins;
                if (e->type == CLAP_EVENT_PARAM_GESTURE_END) ++handEnds;
                if (e->type == CLAP_EVENT_PARAM_VALUE) {
                    last = reinterpret_cast<const clap_event_param_value*>(e)->value;
                    top = std::max(top, last);
                    if (last > 0.01) ++moving;
                }
            }
            const bool handOk = handBegins == 1 && handEnds == 1 && moving > 10 && last == 0.0;
            std::printf("%s  the host gets the hand as Bow Hand: begin %d, end %d, %d moving values up to %.2g m/s, last %g\n",
                        handOk ? "PASS" : "FAIL", handBegins, handEnds, moving, top, last);
            ok = ok && bowOk && handOk;
        }

        gui->destroy(plugin);
        plugin->stop_processing(plugin);
        plugin->deactivate(plugin);
        plugin->destroy(plugin);
        entry->deinit();
        return ok ? 0 : 1;
    }
}
