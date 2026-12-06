// Opens the Membrane Audio Unit's window the way Logic does (its Cocoa view,
// kAudioUnitProperty_CocoaUI), from the component installed in
// ~/Library/Audio/Plug-Ins/Components, and saves a picture of it.
//
//   membrane-au-view-snapshot <out.png>

#import <AppKit/AppKit.h>
#import <AudioToolbox/AudioToolbox.h>
#import <AudioToolbox/AUCocoaUIView.h>

#include <cstdio>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <out.png>\n", argv[0]);
        return 2;
    }
    @autoreleasepool {
        [NSApplication sharedApplication];
        AudioComponentDescription d{kAudioUnitType_MusicDevice, 'Mbrn', 'Mlab', 0, 0};
        AudioComponent c = AudioComponentFindNext(nullptr, &d);
        AudioUnit unit = nullptr;
        if (!c || AudioComponentInstanceNew(c, &unit) != noErr) { std::fprintf(stderr, "no Membrane Audio Unit\n"); return 1; }
        AudioUnitInitialize(unit);
        UInt32 size = 0;
        Boolean writable = false;
        if (AudioUnitGetPropertyInfo(unit, kAudioUnitProperty_CocoaUI, kAudioUnitScope_Global, 0, &size, &writable) != noErr) {
            std::fprintf(stderr, "no Cocoa view offered\n");
            return 1;
        }
        AudioUnitCocoaViewInfo* info = (AudioUnitCocoaViewInfo*)malloc(size);
        AudioUnitGetProperty(unit, kAudioUnitProperty_CocoaUI, kAudioUnitScope_Global, 0, info, &size);
        NSBundle* bundle = [NSBundle bundleWithURL:(__bridge NSURL*)info->mCocoaAUViewBundleLocation];
        Class factoryClass = [bundle classNamed:(__bridge NSString*)info->mCocoaAUViewClass[0]];
        id<AUCocoaUIBase> factory = [[factoryClass alloc] init];
        NSView* view = [factory uiViewForAudioUnit:unit withSize:NSMakeSize(0, 0)];
        if (!view) { std::fprintf(stderr, "the view factory gave no view\n"); return 1; }
        NSWindow* window = [[NSWindow alloc] initWithContentRect:NSMakeRect(-20000, -20000, view.frame.size.width, view.frame.size.height)
                                                       styleMask:NSWindowStyleMaskBorderless
                                                         backing:NSBackingStoreBuffered
                                                           defer:NO];
        window.releasedWhenClosed = NO; // ARC owns it
        window.contentView = view;
        [window orderFront:nil];
        // Play a note for a second, as a host would, with the window's timer
        // running: the head should be drawn moving.
        MusicDeviceMIDIEvent(unit, 0x90, 60, 127, 0);
        constexpr UInt32 frames = 512;
        std::vector<float> left(frames), right(frames);
        AudioBufferList* list = (AudioBufferList*)malloc(sizeof(AudioBufferList) + sizeof(AudioBuffer));
        AudioTimeStamp stamp{};
        stamp.mFlags = kAudioTimeStampSampleTimeValid;
        for (int b = 0; b < 48000 / int(frames); ++b) {
            list->mNumberBuffers = 2;
            list->mBuffers[0] = {1, frames * 4, left.data()};
            list->mBuffers[1] = {1, frames * 4, right.data()};
            AudioUnitRenderActionFlags flags = 0;
            AudioUnitRender(unit, &flags, &stamp, 0, frames, list);
            stamp.mSampleTime += frames;
            [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:frames / 48000.0]];
            if (b == 20) break; // early, while it rings
        }
        free(list);
        [[NSRunLoop currentRunLoop] runUntilDate:[NSDate dateWithTimeIntervalSinceNow:0.1]];
        NSBitmapImageRep* rep = [view bitmapImageRepForCachingDisplayInRect:view.bounds];
        [view cacheDisplayInRect:view.bounds toBitmapImageRep:rep];
        [[rep representationUsingType:NSBitmapImageFileTypePNG properties:@{}] writeToFile:[NSString stringWithUTF8String:argv[1]]
                                                                                atomically:YES];
        std::printf("saved %s (%.0fx%.0f points, view class %s)\n", argv[1], view.frame.size.width, view.frame.size.height,
                    [NSStringFromClass([factoryClass class]) UTF8String]);
        [window close];
        AudioUnitUninitialize(unit);
        AudioComponentInstanceDispose(unit);
        free(info);
    }
    return 0;
}
