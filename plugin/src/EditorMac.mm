// The editor window on macOS: one AppKit view, drawn with Core Graphics.
//
// Exciters on the left (what drives the head), the membrane in the centre
// (the head as it moves, everything on it where it sits, and the head's
// settings), output on the right (what listens to it). Grid Budget, a CPU
// setting, is in the Settings menu.
//
// Knobs: drag up and down (Shift for fine), scroll, double-click for the
// default. Markers on the head: drag to move them. Every edit goes to the
// plugin through EditorHost, which reports it to the host as a gesture.
//
// Main thread only. A 30 Hz timer reads the plugin's values and the newest
// picture of the head, and redraws what changed.

#import <AppKit/AppKit.h>

#include "DrumEngine.h"
#include "EditorBridge.h"

#include <algorithm>
#include <cmath>
#include <vector>

// Objective-C class names are process-wide: one per build, so two versions
// loaded at once (a CLAP and an Audio Unit, or two builds) don't collide.
#define MEMBRANE_CAT2(a, b) a##b
#define MEMBRANE_CAT(a, b) MEMBRANE_CAT2(a, b)
#ifndef MEMBRANE_OBJC_SUFFIX
#define MEMBRANE_OBJC_SUFFIX dev
#endif
#define MembraneView MEMBRANE_CAT(MembraneView_, MEMBRANE_OBJC_SUFFIX)

using namespace membrane;

namespace {

constexpr CGFloat kW = Editor::kWidth, kH = Editor::kHeight;

NSColor* rgb(int r, int g, int b, CGFloat a = 1.0) {
    return [NSColor colorWithSRGBRed:r / 255.0 green:g / 255.0 blue:b / 255.0 alpha:a];
}

// The palette: amber for what drives the head, teal for what listens to it.
NSColor* ground() { return rgb(22, 24, 27); }
NSColor* panel() { return rgb(30, 33, 37); }
NSColor* line() { return rgb(44, 48, 54); }
NSColor* ink() { return rgb(232, 234, 237); }
NSColor* muted() { return rgb(160, 166, 174); }
NSColor* amber() { return rgb(242, 165, 65); }
NSColor* teal() { return rgb(79, 179, 191); }
NSColor* stone() { return rgb(138, 144, 153); }
NSColor* steel() { return rgb(196, 202, 210); }
NSColor* track() { return rgb(53, 58, 65); }

enum class Tint { Amber, Teal, Ink, Stone };
NSColor* colourOf(Tint t) {
    switch (t) {
    case Tint::Amber: return amber();
    case Tint::Teal: return teal();
    case Tint::Stone: return stone();
    default: return ink();
    }
}

void fillRound(NSRect r, CGFloat radius, NSColor* fill, NSColor* stroke = nil) {
    NSBezierPath* p = [NSBezierPath bezierPathWithRoundedRect:r xRadius:radius yRadius:radius];
    [fill setFill];
    [p fill];
    if (stroke) {
        [stroke setStroke];
        p.lineWidth = 1.0;
        [p stroke];
    }
}

// Text in a box, aligned; shrunk (down to 8 pt) to fit on one line if `fit`.
void text(NSString* s, NSRect r, CGFloat size, NSColor* colour, NSFontWeight weight = NSFontWeightRegular,
          NSTextAlignment align = NSTextAlignmentLeft, bool fit = false, CGFloat kern = 0) {
    NSFont* font = [NSFont monospacedDigitSystemFontOfSize:size weight:weight];
    if (fit) {
        for (CGFloat sz = size; sz >= 8.0; sz -= 0.5) {
            font = [NSFont monospacedDigitSystemFontOfSize:sz weight:weight];
            if ([s sizeWithAttributes:@{NSFontAttributeName : font, NSKernAttributeName : @(kern)}].width <= r.size.width) break;
        }
    }
    NSMutableParagraphStyle* para = [[NSMutableParagraphStyle alloc] init];
    para.alignment = align;
    para.lineBreakMode = fit ? NSLineBreakByTruncatingTail : NSLineBreakByWordWrapping;
    [s drawWithRect:r
            options:NSStringDrawingUsesLineFragmentOrigin
         attributes:@{NSFontAttributeName : font, NSForegroundColorAttributeName : colour,
                      NSParagraphStyleAttributeName : para, NSKernAttributeName : @(kern)}];
}

// A point on a circle, angle in degrees counterclockwise from the right, in a
// view whose y runs down.
NSPoint polar(NSPoint c, CGFloat r, CGFloat degrees) {
    const CGFloat a = degrees * M_PI / 180.0;
    return NSMakePoint(c.x + r * std::cos(a), c.y - r * std::sin(a));
}

NSBezierPath* arc(NSPoint c, CGFloat r, CGFloat fromDeg, CGFloat toDeg) {
    NSBezierPath* p = [NSBezierPath bezierPath];
    const int steps = std::max(2, int(std::fabs(toDeg - fromDeg) / 3.0));
    for (int i = 0; i <= steps; ++i) {
        const NSPoint q = polar(c, r, fromDeg + (toDeg - fromDeg) * i / steps);
        if (i == 0) [p moveToPoint:q];
        else [p lineToPoint:q];
    }
    return p;
}

// ---- Layout ----

struct Knob {
    uint32_t id;
    const char* label;
    Tint tint;
    NSRect slot; // the knob, its label and value
    int card;
    bool big = false;
    int shows = 0; // 0 always; 1 with a membrane, 2 with a plate (Head Type)
};

struct Card {
    const char* title;
    NSRect frame;
};

enum CardId { cMallet, cBow, cActuator, cPitch, cPlaying, cMembrane, cHead, cBottom, cOnHead, cBody, cPickups, cLevel, cCount };

constexpr CGFloat kLeftX = 20, kLeftW = 340, kCentreX = 376, kCentreW = 588, kRightX = 980, kRightW = 370;
constexpr CGFloat kCardH = 120;

const NSRect kExciterRect = NSMakeRect(kLeftX, 78, kLeftW, 40);
const NSRect kSettingsRect = NSMakeRect(kW - 20 - 96, 10, 96, 26);
// The head: centre and radius on screen.
constexpr CGFloat kHeadR = 155;
const NSPoint kHeadCentre = NSMakePoint(kCentreX + 16 + kHeadR, 78 + 15 + kHeadR);
// A head drawn on screen.
struct Disc {
    NSPoint centre;
    CGFloat r;
};
const Disc kTopDisc = {kHeadCentre, kHeadR};
// The bottom head, in its card below the Head card, and the card's controls.
constexpr CGFloat kBottomY = 562, kBottomR = 95;
const Disc kBottomDisc = {NSMakePoint(kCentreX + 20 + kBottomR, kBottomY + 42 + kBottomR), kBottomR};
constexpr CGFloat kBottomCtlX = kCentreX + 244, kBottomCtlW = kCentreX + kCentreW - 16 - kBottomCtlX;
const NSRect kBottomOnRect = NSMakeRect(kBottomCtlX, kBottomY + 38, 116, 28);
const NSRect kSnareSideRect = NSMakeRect(kBottomCtlX + 128, kBottomY + 38, kBottomCtlW - 128, 28);
// Head Type, in the Head card's title row.
const NSRect kHeadTypeRect = NSMakeRect(kCentreX + kCentreW - 16 - 190, 430 + 7, 190, 24);

Card kCards[cCount] = {
    {"Mallet", NSMakeRect(kLeftX, 130, kLeftW, kCardH)},
    {"Bow", NSMakeRect(kLeftX, 262, kLeftW, kCardH)},
    {"Actuator", NSMakeRect(kLeftX, 394, kLeftW, kCardH)},
    {"Pitch", NSMakeRect(kLeftX, 526, kLeftW, kCardH)},
    {"Playing", NSMakeRect(kLeftX, 658, kLeftW, 158)},
    {"", NSMakeRect(kCentreX, 78, kCentreW, 2 * kHeadR + 30)},
    {"Head", NSMakeRect(kCentreX, 430, kCentreW, kCardH)},
    {"Bottom head", NSMakeRect(kCentreX, kBottomY, kCentreW, 254)},
    {"On the head", NSMakeRect(kRightX, 78, kRightW, 284)},
    {"Body and shell", NSMakeRect(kRightX, 374, kRightW, kCardH)},
    {"Pickups", NSMakeRect(kRightX, 506, kRightW, kCardH)},
    {"Level", NSMakeRect(kRightX, 638, kRightW, 178)},
};
constexpr CGFloat kMarbleRowY = 78 + 34 + 2 * 82; // the On the head card's third row

const char* cardNote(int card) {
    switch (card) {
    case cActuator: return "driven by the sidechain";
    case cPitch: return "notes, bend and MPE";
    case cOnHead: return "snare wires, a marble";
    case cPickups: return "two points, left and right";
    default: return "";
    }
}

std::vector<Knob> makeKnobs() {
    std::vector<Knob> ks;
    auto row = [&](int card, std::initializer_list<std::pair<uint32_t, const char*>> items, Tint tint, int shows = 0) {
        const NSRect f = kCards[card].frame;
        const CGFloat inner = f.size.width - 24, w = inner / items.size();
        int i = 0;
        for (auto [id, label] : items)
            ks.push_back({id, label, tint, NSMakeRect(f.origin.x + 12 + w * i++, f.origin.y + 34, w, 80), card, false, shows});
    };
    row(cMallet, {{kStrike, "Strike"}, {kHardness, "Hardness"}, {kMalletMass, "Mass"}, {kHitSpeed, "Hit Speed"}}, Tint::Amber);
    row(cBow, {{kBowForce, "Force"}, {kBowSpeed, "Speed"}, {kBowPos, "Position"}, {kBowAngle, "Angle"}, {kBowRod, "Rod Mass"},
               {kBowSmoothing, "Smoothing"}},
        Tint::Amber);
    row(cActuator, {{kActDrive, "Drive"}, {kActPos, "Position"}, {kActAngle, "Angle"}, {kActPreload, "Preload"}, {kActResonance, "Resonance"}},
        Tint::Amber);
    row(cHead, {{kSize, "Size"}, {kTension, "Tension"}, {kDecay, "Decay"}, {kHfDamping, "HF Damping"}, {kStiffness, "Stiffness"}, {kStretch, "Stretch"}},
        Tint::Ink, 1);
    row(cHead, {{kSize, "Size"}, {kPlateMaterial, "Metal"}, {kPlateThickness, "Thickness"}, {kPlateDecay, "Decay"}, {kHfDamping, "HF Damping"},
                {kPlateMount, "Mount"}, {kPlateSwell, "Swell"}},
        Tint::Ink, 2);
    row(cPitch, {{kKeyTrack, "Key Track"}, {kSizeTrack, "Size Track"}, {kRootKey, "Root Key"}, {kGlide, "Glide"}, {kBendRange, "Bend Range"}},
        Tint::Ink);
    row(cBody, {{kShellDepth, "Depth"}, {kPortSize, "Port"}, {kShellMaterial, "Material"}, {kShellThickness, "Thickness"}}, Tint::Ink);
    row(cPickups, {{kPickup, "Position"}, {kPickupAngle, "Angle"}, {kPickupSpread, "Spread"}, {kPortMic, "Port Mic"}, {kShellMic, "Shell Mic"}},
        Tint::Teal);
    { // the snares in two rows of four, then the marble in a row of five
        const NSRect f = kCards[cOnHead].frame;
        const CGFloat w = (f.size.width - 24) / 4;
        const std::pair<uint32_t, const char*> items[] = {{kSnarePress, "Snares"},     {kSnareStrands, "Strands"}, {kSnareWidth, "Width"},
                                                          {kSnareTension, "Tension"}, {kSnareDecay, "Decay"},    {kSnarePos, "Position"},
                                                          {kSnareAngle, "Angle"}};
        int i = 0;
        for (auto [id, label] : items) {
            ks.push_back({id, label, Tint::Ink, NSMakeRect(f.origin.x + 12 + w * (i % 4), f.origin.y + 34 + 82 * (i / 4), w, 80), cOnHead});
            ++i;
        }
        const std::pair<uint32_t, const char*> marble[] = {
            {kMarbleMass, "Marble"}, {kMarblePos, "Position"}, {kMarbleAngle, "Angle"}, {kTilt, "Tilt"}, {kTiltDirection, "Downhill"}};
        const CGFloat w5 = (f.size.width - 24) / 5;
        i = 0;
        for (auto [id, label] : marble) ks.push_back({id, label, Tint::Stone, NSMakeRect(f.origin.x + 12 + w5 * i++, kMarbleRowY, w5, 80), cOnHead});
    }
    { // under the bottom head's two choices
        const CGFloat w = kBottomCtlW / 4;
        const std::pair<uint32_t, const char*> items[] = {{kBottomTune, "Tune"}, {kBottomDecay, "Decay"}, {kBottomMic, "Bottom Mic"}};
        int i = 0;
        for (auto [id, label] : items) ks.push_back({id, label, Tint::Ink, NSMakeRect(kBottomCtlX + w * i++, kBottomY + 78, w, 80), cBottom});
    }
    const NSRect level = kCards[cLevel].frame;
    ks.push_back({kGain, "Output Gain", Tint::Teal, NSMakeRect(level.origin.x + 16, level.origin.y + 38, 110, 120), cLevel, true});
    return ks;
}

// Things on the head that can be dragged.
enum class HeadMark { Marble, Actuator, PickupLeft, PickupRight, Mallet, Bow, Snares, SnareTurn, None };

const uint32_t kGridBudgetChoices[] = {5, 10, 20, 30, 40, 60};

} // namespace

@interface MembraneView : NSView
@end

@implementation MembraneView {
@public
    EditorHost* host_;
    std::vector<Knob> knobs_;
    double values_[kParamCount];
    double drawn_[kParamCount];
    NSTimer* timer_;
    // The head's picture and how strongly to draw it.
    HeadPicture picture_;
    bool havePicture_;
    float envelope_, bottomEnvelope_;
    float meterLeft_, meterRight_;
    int limiterHold_; // ticks the limiter light stays on
    double notedRadius_; // the head's radius the shell's note was drawn for
    float snareGlow_; // how brightly the wires are drawn: their buzz, falling away
    // Dragging.
    int dragKnob_;
    HeadMark dragMarker_;
    uint32_t dragIds_[3];
    int dragIdCount_;
    CGFloat dragLastY_;
    double dragValue_;
    // A hand on the bow marker: it bows as fast as the marker moves.
    bool handBowing_;
    double handX_, handY_, handTime_; // the last place (units of the radius) and when (s)
    double handRate_;                 // radii per second, smoothed
}

- (instancetype)initWithHost:(EditorHost*)host {
    self = [super initWithFrame:NSMakeRect(0, 0, kW, kH)];
    if (!self) return nil;
    host_ = host;
    knobs_ = makeKnobs();
    for (uint32_t i = 0; i < kParamCount; ++i) values_[i] = drawn_[i] = host->paramValue(i);
    havePicture_ = false;
    envelope_ = bottomEnvelope_ = 0;
    meterLeft_ = meterRight_ = 0;
    limiterHold_ = 0;
    snareGlow_ = 0;
    dragKnob_ = -1;
    dragMarker_ = HeadMark::None;
    dragIdCount_ = 0;
    handBowing_ = false;
    handX_ = handY_ = handTime_ = handRate_ = 0;
    return self;
}

- (BOOL)isFlipped { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent*)event { return YES; }
- (BOOL)isOpaque { return YES; }

- (void)startTimer {
    if (timer_) return;
    __weak MembraneView* weakSelf = self;
    timer_ = [NSTimer timerWithTimeInterval:1.0 / 30.0
                                    repeats:YES
                                      block:^(NSTimer*) { [weakSelf tick]; }];
    [[NSRunLoop mainRunLoop] addTimer:timer_ forMode:NSRunLoopCommonModes];
}

- (void)stopTimer {
    [timer_ invalidate];
    timer_ = nil;
}

- (double)value:(uint32_t)id { return values_[id]; }

// Read the plugin's values and the newest picture; redraw what changed.
- (void)tick {
    if (!host_) return;
    if (handBowing_) [self handMovedTo:handX_ y:handY_]; // held still: the bow slows to a stop
    bool changed = false;
    for (uint32_t i = 0; i < kParamCount; ++i) {
        values_[i] = host_->paramValue(i);
        if (values_[i] != drawn_[i]) changed = true;
    }
    if (const HeadPicture* p = host_->newPicture()) {
        picture_ = *p;
        havePicture_ = true;
        float top = 0;
        for (float u : picture_.u) top = std::max(top, std::fabs(u));
        envelope_ = std::max(top, envelope_);
        float below = 0;
        for (float u : picture_.bottomU) below = std::max(below, std::fabs(u));
        bottomEnvelope_ = std::max(below, bottomEnvelope_);
        meterLeft_ = std::max(meterLeft_, picture_.peakLeft);
        meterRight_ = std::max(meterRight_, picture_.peakRight);
        if (picture_.limiterGain < 0.999f) limiterHold_ = 15;
        snareGlow_ = std::max(snareGlow_, 4.0f * picture_.snareBuzz);
    }
    snareGlow_ *= 0.8f;
    envelope_ *= 0.97f; // the picture's contrast follows the sound down over about a second
    bottomEnvelope_ *= 0.97f;
    meterLeft_ *= 0.85f;
    meterRight_ *= 0.85f;
    if (limiterHold_ > 0) --limiterHold_;
    if (changed) {
        std::copy(values_, values_ + kParamCount, drawn_);
        [self setNeedsDisplay:YES];
    } else {
        [self setNeedsDisplayInRect:kCards[cMembrane].frame];
        [self setNeedsDisplayInRect:kCards[cBottom].frame];
        [self setNeedsDisplayInRect:kCards[cLevel].frame];
        if (havePicture_ && picture_.radius != notedRadius_) // notes resize the head, and the shell's modes with it
            [self setNeedsDisplayInRect:kCards[cBody].frame];
    }
    if (havePicture_) notedRadius_ = picture_.radius;
}

// ---- Drawing ----

- (void)drawRect:(NSRect)dirty {
    [ground() setFill];
    NSRectFill(dirty);
    if (NSIntersectsRect(dirty, NSMakeRect(0, 0, kW, 48))) [self drawHeader];
    text(@"EXCITERS", NSMakeRect(kLeftX, 56, 200, 16), 11, amber(), NSFontWeightSemibold, NSTextAlignmentLeft, false, 1.3);
    text(@"MEMBRANE", NSMakeRect(kCentreX, 56, 200, 16), 11, ink(), NSFontWeightSemibold, NSTextAlignmentLeft, false, 1.3);
    text(@"OUTPUT", NSMakeRect(kRightX, 56, 200, 16), 11, teal(), NSFontWeightSemibold, NSTextAlignmentLeft, false, 1.3);
    if (NSIntersectsRect(dirty, kExciterRect)) [self drawExciter];
    for (int c = 0; c < cCount; ++c)
        if (NSIntersectsRect(dirty, kCards[c].frame)) [self drawCard:c];
    for (std::size_t i = 0; i < knobs_.size(); ++i)
        if ([self shown:knobs_[i]] && NSIntersectsRect(dirty, knobs_[i].slot)) [self drawKnob:knobs_[i]];
}

- (bool)plate { return values_[kHeadType] > 0.5; }
- (bool)shown:(const Knob&)k { return k.shows == 0 || k.shows == ([self plate] ? 2 : 1); }

- (void)drawHeader {
    text(@"MEMBRANE", NSMakeRect(20, 12, 200, 24), 18, ink(), NSFontWeightBold, NSTextAlignmentLeft, false, 1.0);
    NSString* version = [NSString stringWithFormat:@"moamusic · %s", MEMBRANE_VERSION];
    text(version, NSMakeRect(136, 17, 220, 16), 12, muted());
    text(@"exciters drive the head  →  the head  →  pickups listen", NSMakeRect(380, 17, 460, 16), 12, muted(), NSFontWeightRegular,
         NSTextAlignmentCenter);
    fillRound(kSettingsRect, 7, panel(), line());
    char budget[32];
    host_->paramText(kGridBudget, values_[kGridBudget], budget, sizeof(budget));
    text(@"Settings  ▾", NSInsetRect(kSettingsRect, 8, 5), 12, ink(), NSFontWeightMedium, NSTextAlignmentCenter);
    text([NSString stringWithFormat:@"Grid Budget %s", budget], NSMakeRect(kSettingsRect.origin.x - 200, 17, 190, 16), 12, muted(),
         NSFontWeightRegular, NSTextAlignmentRight);
    [line() setFill];
    NSRectFill(NSMakeRect(0, 47, kW, 1));
}

- (int)exciter { return int(std::lround(values_[kExciter])); }

- (void)drawExciter {
    fillRound(kExciterRect, 10, panel(), line());
    NSString* names[3] = {@"Mallet", @"Bow", @"Mallet + Bow"};
    const CGFloat w = (kExciterRect.size.width - 8) / 3;
    for (int i = 0; i < 3; ++i) {
        const NSRect r = NSMakeRect(kExciterRect.origin.x + 4 + w * i, kExciterRect.origin.y + 4, w - (i < 2 ? 4 : 0), 32);
        const bool on = [self exciter] == i;
        if (on) fillRound(r, 7, amber());
        text(names[i], NSMakeRect(r.origin.x, r.origin.y + 8, r.size.width, 18), 13, on ? ground() : ink(), NSFontWeightSemibold,
             NSTextAlignmentCenter);
    }
}

- (bool)dimmed:(uint32_t)id card:(int)card {
    const int ex = [self exciter];
    if (card == cMallet) return ex == 1;
    if (card == cBow) return ex == 0;
    if (card == cActuator) return id != kActDrive && values_[kActDrive] <= 0;
    if (id == kSnareStrands || id == kSnareWidth || id == kSnareTension || id == kSnareDecay || id == kSnarePos || id == kSnareAngle)
        return values_[kSnarePress] <= 0;
    if (card == cBody || id == kShellMic || id == kPortMic) { // a plate hangs free: no shell, no air
        if ([self plate]) return true;
    }
    if (id == kShellMaterial || id == kShellThickness) return values_[kShellMic] <= 0;
    if (id == kBottomTune || id == kBottomDecay || id == kBottomMic) return ![self bottomOn];
    switch (id) {
    case kMarblePos:
    case kMarbleAngle:
    case kTilt:
    case kTiltDirection: return values_[kMarbleMass] <= 0;
    case kPortSize: return values_[kShellDepth] <= 0;
    case kPortMic: return values_[kShellDepth] <= 0 || values_[kPortSize] <= 0;
    case kGlide: return values_[kKeyTrack] <= 0;
    case kRootKey: return values_[kKeyTrack] <= 0 && values_[kSizeTrack] <= 0;
    default: return false;
    }
}

- (NSString*)cardNoteFor:(int)card {
    const int ex = [self exciter];
    if (card == cMallet) return ex == 1 ? @"off" : @"strikes on each note";
    if (card == cBow) return ex == 0 ? @"off" : @"while a key is held";
    if (card == cActuator && values_[kActDrive] <= 0) return @"off: raise Drive";
    if (card == cBody) return [self plate] ? @"not with a plate" : [self shellNote];
    if (card == cBottom && [self plate]) return @"not with a plate";
    if (card == cBottom)
        return values_[kBottomHead] <= 0.5 ? @"off" : values_[kShellDepth] <= 0 ? @"needs Shell Depth" : @"joined to the top by the air";
    if (card == cLevel) return havePicture_ && picture_.awake ? @"sounding" : @"asleep: no CPU until the next note";
    return [NSString stringWithUTF8String:cardNote(card)];
}

- (void)drawCard:(int)c {
    const NSRect f = kCards[c].frame;
    fillRound(f, 10, panel(), line());
    if (c == cMembrane) {
        [self drawMembrane];
        return;
    }
    const bool off = (c == cMallet && [self exciter] == 1) || (c == cBow && [self exciter] == 0) ||
                     (c == cOnHead && values_[kSnarePress] <= 0 && values_[kMarbleMass] <= 0) || (c == cBottom && ![self bottomOn]) || (c == cBody && [self plate]);
    text([NSString stringWithUTF8String:kCards[c].title], NSMakeRect(f.origin.x + 16, f.origin.y + 11, 200, 18), 13,
         off ? muted() : ink(), NSFontWeightSemibold);
    text([self cardNoteFor:c], NSMakeRect(f.origin.x + 150, f.origin.y + 13, f.size.width - 166, 16), 11, muted(), NSFontWeightRegular,
         NSTextAlignmentRight);
    if (c == cPlaying) [self drawPlaying];
    if (c == cOnHead) [self drawOnHead];
    if (c == cBottom) [self drawBottom];
    if (c == cHead) [self drawChoice:kHeadType in:kHeadTypeRect names:@[ @"Membrane", @"Plate" ] dim:false];
    if (c == cLevel) [self drawLevel];
}

- (void)drawKnob:(const Knob&)k {
    const ParamSpec& s = kParams[k.id];
    const double v = values_[k.id];
    const double x = std::clamp((v - s.min) / (s.max - s.min), 0.0, 1.0);
    const double zero = (s.min < 0 && s.max > 0) ? -s.min / (s.max - s.min) : 0.0; // bipolar knobs grow from 0
    const CGFloat ring = k.big ? 30 : 19, disc = k.big ? 23 : 14;
    const NSPoint c = NSMakePoint(NSMidX(k.slot), k.slot.origin.y + ring + 2);
    NSGraphicsContext* g = [NSGraphicsContext currentContext];
    [g saveGraphicsState];
    if ([self dimmed:k.id card:k.card]) CGContextSetAlpha(g.CGContext, 0.4);
    auto angle = [](double f) { return 225.0 - 270.0 * f; };
    NSBezierPath* t = arc(c, ring, angle(0), angle(1));
    t.lineWidth = k.big ? 5 : 4;
    t.lineCapStyle = NSLineCapStyleRound;
    [track() setStroke];
    [t stroke];
    if (std::fabs(x - zero) > 1e-6) {
        NSBezierPath* a = arc(c, ring, angle(zero), angle(x));
        a.lineWidth = t.lineWidth;
        a.lineCapStyle = NSLineCapStyleRound;
        [colourOf(k.tint) setStroke];
        [a stroke];
    }
    NSBezierPath* d = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(c.x - disc, c.y - disc, 2 * disc, 2 * disc)];
    [rgb(36, 40, 45) setFill];
    [d fill];
    [rgb(58, 63, 70) setStroke];
    d.lineWidth = 1;
    [d stroke];
    NSBezierPath* pointer = [NSBezierPath bezierPath];
    [pointer moveToPoint:polar(c, disc * 0.35, angle(x))];
    [pointer lineToPoint:polar(c, disc * 0.85, angle(x))];
    pointer.lineWidth = 2;
    pointer.lineCapStyle = NSLineCapStyleRound;
    [ink() setStroke];
    [pointer stroke];
    char value[64];
    host_->paramText(k.id, v, value, sizeof(value));
    const CGFloat below = c.y + ring + 6;
    text([NSString stringWithUTF8String:k.label], NSMakeRect(k.slot.origin.x, below, k.slot.size.width, 14), 10.5, muted(),
         NSFontWeightRegular, NSTextAlignmentCenter, true);
    text([NSString stringWithUTF8String:value], NSMakeRect(k.slot.origin.x, below + 15, k.slot.size.width, 16), k.big ? 13 : 11.5, ink(),
         NSFontWeightMedium, NSTextAlignmentCenter, true);
    [g restoreGraphicsState];
}

// Where each marker sits, in units of the radius, and whether it is on.
- (bool)marker:(HeadMark)m x:(double*)x y:(double*)y on:(bool*)on {
    auto at = [&](double r, double deg) {
        *x = r * std::cos(deg * M_PI / 180.0);
        *y = r * std::sin(deg * M_PI / 180.0);
    };
    const double half = 0.5 * values_[kPickupSpread];
    switch (m) {
    case HeadMark::Marble:
        *on = values_[kMarbleMass] > 0;
        if (*on && havePicture_ && picture_.marbleOn) { // where it has rolled to
            *x = picture_.marbleX;
            *y = picture_.marbleY;
        } else {
            at(values_[kMarblePos], values_[kMarbleAngle]);
        }
        return true;
    case HeadMark::Actuator:
        *on = values_[kActDrive] > 0;
        at(values_[kActPos], values_[kActAngle]);
        return true;
    case HeadMark::PickupLeft:
        *on = true;
        at(values_[kPickup], values_[kPickupAngle] - half);
        return true;
    case HeadMark::PickupRight:
        *on = true;
        at(values_[kPickup], values_[kPickupAngle] + half);
        return true;
    case HeadMark::Mallet:
        *on = [self exciter] != 1;
        at(values_[kStrike], 0.0);
        return true;
    case HeadMark::Bow:
        *on = [self exciter] != 0;
        at(values_[kBowPos], values_[kBowAngle]);
        return true;
    case HeadMark::Snares: // on the band's middle line, one end to move it across...
    case HeadMark::SnareTurn: { // ...the other to turn it
        *on = values_[kSnarePress] > 0;
        const double a = values_[kSnareAngle] * M_PI / 180.0, off = values_[kSnarePos];
        const double along = (m == HeadMark::SnareTurn ? 0.72 : -0.72) * std::sqrt(std::max(0.0, 1.0 - off * off));
        *x = -off * std::sin(a) + along * std::cos(a);
        *y = off * std::cos(a) + along * std::sin(a);
        return true;
    }
    default: return false;
    }
}

// The head is drawn mirrored left to right, as if seen from below, so the
// left pickup (at Pickup Angle minus half the spread) is on the left and the
// strike line points left.
- (NSPoint)screenX:(double)x y:(double)y { return [self screenX:x y:y on:kTopDisc]; }
- (NSPoint)screenX:(double)x y:(double)y on:(Disc)d { return NSMakePoint(d.centre.x - x * d.r, d.centre.y - y * d.r); }

// Whether there is a bottom head (switched on, with air to join it), and the snares lie on it.
- (bool)bottomOn { return values_[kBottomHead] > 0.5 && values_[kShellDepth] > 0 && ![self plate]; }
- (bool)snaresBelow { return [self bottomOn] && values_[kSnareSide] > 0.5; }
// The head a marker is drawn on.
- (Disc)discFor:(HeadMark)m {
    return (m == HeadMark::Snares || m == HeadMark::SnareTurn) && [self snaresBelow] ? kBottomDisc : kTopDisc;
}

// A head's motion inside its disc: light where it bulges up, dark where it dips.
- (void)drawPicture:(const float*)u disc:(Disc)d scale:(float)loudest {
    constexpr int n = HeadPicture::kSide;
    static unsigned char pixels[n * n * 4];
    const float scale = std::max(loudest, 1e-6f); // 1 µm: quieter than that is drawn flat
    for (int i = 0; i < n * n; ++i) {
        const float s = havePicture_ ? std::clamp(u[i] / scale, -1.0f, 1.0f) : 0.0f;
        const float m = std::pow(std::fabs(s), 0.7f) * 0.85f;
        // Base 38,42,48; up towards a warm light, down towards a cool shade.
        const float tr = s > 0 ? 242 : 30, tg = s > 0 ? 196 : 92, tb = s > 0 ? 138 : 104;
        pixels[4 * i + 0] = (unsigned char)(38 + (tr - 38) * m);
        pixels[4 * i + 1] = (unsigned char)(42 + (tg - 42) * m);
        pixels[4 * i + 2] = (unsigned char)(48 + (tb - 48) * m);
        pixels[4 * i + 3] = 255;
    }
    CGColorSpaceRef space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGContextRef bitmap = CGBitmapContextCreate(pixels, n, n, 8, n * 4, space, kCGImageAlphaNoneSkipLast);
    CGImageRef image = CGBitmapContextCreateImage(bitmap);
    CGContextRef cg = [NSGraphicsContext currentContext].CGContext;
    CGContextSaveGState(cg);
    CGContextAddEllipseInRect(cg, CGRectMake(d.centre.x - d.r, d.centre.y - d.r, 2 * d.r, 2 * d.r));
    CGContextClip(cg);
    CGContextSetInterpolationQuality(cg, kCGInterpolationHigh);
    // The view is flipped: flip the image back so row 0 is at the top.
    CGContextTranslateCTM(cg, 0, d.centre.y + d.r);
    CGContextScaleCTM(cg, 1, -1);
    CGContextTranslateCTM(cg, 2 * d.centre.x, 0); // mirrored left to right, like the markers
    CGContextScaleCTM(cg, -1, 1);
    CGContextDrawImage(cg, CGRectMake(d.centre.x - d.r, 0, 2 * d.r, 2 * d.r), image);
    CGContextRestoreGState(cg);
    CGImageRelease(image);
    CGContextRelease(bitmap);
    CGColorSpaceRelease(space);
}

// A head's rim, dark ground and motion.
- (void)drawRim:(Disc)d u:(const float*)u scale:(float)loudest {
    NSBezierPath* rim = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(d.centre.x - d.r - 4, d.centre.y - d.r - 4, 2 * d.r + 8, 2 * d.r + 8)];
    [rgb(16, 18, 20) setFill];
    [rim fill];
    const bool plate = d.r == kHeadR && [self plate]; // a plate's own edge, thin and free, not a hoop
    rim.lineWidth = plate ? 1 : 3;
    [(plate ? rgb(150, 140, 110) : rgb(74, 80, 88)) setStroke];
    [rim stroke];
    [self drawPicture:u disc:d scale:loudest];
}

- (void)drawMembrane {
    [self drawRim:kTopDisc u:picture_.u scale:envelope_];
    if ([self plate] && values_[kPlateMount] > 0.5) { // the stand's clamp, held still at the centre
        const CGFloat r = 0.13 * kHeadR;
        NSBezierPath* clamp = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(kHeadCentre.x - r, kHeadCentre.y - r, 2 * r, 2 * r)];
        [rgb(40, 44, 50) setFill];
        [clamp fill];
        clamp.lineWidth = 1.5;
        [rgb(150, 140, 110) setStroke];
        [clamp stroke];
    }
    // The strike line: the mallet hits along it, and angles count from it.
    NSBezierPath* strike = [NSBezierPath bezierPath];
    [strike moveToPoint:kHeadCentre];
    [strike lineToPoint:NSMakePoint(kHeadCentre.x - kHeadR, kHeadCentre.y)];
    const CGFloat dash[2] = {6, 4};
    [strike setLineDash:dash count:2 phase:0];
    [[amber() colorWithAlphaComponent:0.45] setStroke];
    [strike stroke];

    if (![self snaresBelow]) [self drawSnares];
    const HeadMark order[] = {HeadMark::Snares, HeadMark::SnareTurn, HeadMark::Marble, HeadMark::Actuator, HeadMark::PickupLeft,
                              HeadMark::PickupRight, HeadMark::Mallet, HeadMark::Bow};
    for (HeadMark m : order)
        if ([self discFor:m].r == kHeadR) [self drawMark:m];
    [self drawLegend];
}

- (void)drawMark:(HeadMark)m {
    double x, y;
    bool on;
    [self marker:m x:&x y:&y on:&on];
    if ((m == HeadMark::Snares || m == HeadMark::SnareTurn) && !on) return; // no snares, no handles
    const NSPoint p = [self screenX:x y:y on:[self discFor:m]];
    const NSRect r = NSMakeRect(p.x - 11, p.y - 11, 22, 22);
    NSColor* colour = m == HeadMark::Marble ? stone()
                      : (m == HeadMark::PickupLeft || m == HeadMark::PickupRight) ? teal()
                      : (m == HeadMark::Snares || m == HeadMark::SnareTurn) ? steel()
                                                                             : amber();
    const bool filled = m == HeadMark::Mallet || m == HeadMark::Marble || m == HeadMark::PickupLeft || m == HeadMark::PickupRight;
    NSGraphicsContext* g = [NSGraphicsContext currentContext];
    [g saveGraphicsState];
    if (!on) CGContextSetAlpha(g.CGContext, 0.4);
    NSBezierPath* shape = m == HeadMark::Actuator ? [NSBezierPath bezierPathWithRoundedRect:NSInsetRect(r, 1, 1) xRadius:5 yRadius:5]
                                                : [NSBezierPath bezierPathWithOvalInRect:NSInsetRect(r, 1, 1)];
    [(filled ? colour : panel()) setFill];
    [shape fill];
    shape.lineWidth = 2;
    [colour setStroke];
    [shape stroke];
    NSString* tag = m == HeadMark::Marble ? @"" : m == HeadMark::Actuator ? @"A" : m == HeadMark::PickupLeft ? @"L"
                  : m == HeadMark::PickupRight ? @"R" : m == HeadMark::Mallet ? @"M" : m == HeadMark::Snares ? @"S"
                  : m == HeadMark::SnareTurn ? @"\u21BB" : @"B";
    text(tag, NSMakeRect(r.origin.x, r.origin.y + 4, 22, 14), 11, filled ? ground() : colour, NSFontWeightBold, NSTextAlignmentCenter);
    [g restoreGraphicsState];
}

// Two or more choices side by side; the chosen one filled.
- (void)drawChoice:(uint32_t)id in:(NSRect)f names:(NSArray<NSString*>*)names dim:(bool)dim {
    NSGraphicsContext* g = [NSGraphicsContext currentContext];
    [g saveGraphicsState];
    if (dim) CGContextSetAlpha(g.CGContext, 0.4);
    fillRound(f, 7, rgb(30, 34, 39), line());
    const NSUInteger n = names.count;
    const CGFloat w = (f.size.width - 4) / n;
    const int chosen = int(std::lround(values_[id]));
    for (NSUInteger i = 0; i < n; ++i) {
        const NSRect r = NSMakeRect(f.origin.x + 2 + w * i, f.origin.y + 2, w, f.size.height - 4);
        if (int(i) == chosen) fillRound(r, 5, ink());
        text(names[i], NSMakeRect(r.origin.x, r.origin.y + 5, r.size.width, 16), 11.5, int(i) == chosen ? ground() : muted(),
             NSFontWeightSemibold, NSTextAlignmentCenter);
    }
    [g restoreGraphicsState];
}

// The bottom head: its motion, the snares when they lie on it, its choices
// and what it rings at.
- (void)drawBottom {
    const bool on = [self bottomOn];
    NSGraphicsContext* g = [NSGraphicsContext currentContext];
    [g saveGraphicsState];
    if (!on) CGContextSetAlpha(g.CGContext, 0.4);
    static const float flat[HeadPicture::kSide * HeadPicture::kSide] = {};
    [self drawRim:kBottomDisc u:(on && havePicture_ && picture_.bottomOn ? picture_.bottomU : flat) scale:bottomEnvelope_];
    [g restoreGraphicsState];
    if ([self snaresBelow]) {
        [self drawSnares];
        [self drawMark:HeadMark::Snares];
        [self drawMark:HeadMark::SnareTurn];
    }
    [self drawChoice:kBottomHead in:kBottomOnRect names:@[ @"Off", @"On" ] dim:false];
    [self drawChoice:kSnareSide in:kSnareSideRect names:@[ @"Snares on top", @"Below" ] dim:!on || values_[kSnarePress] <= 0];
    // What it rings at, against the top head.
    const double radius = havePicture_ && picture_.cells > 0 ? picture_.radius : values_[kSize] * 1e-2;
    const double top = havePicture_ && picture_.cells > 0 ? picture_.waveSpeed : values_[kTension];
    const double speed = havePicture_ && picture_.bottomOn ? picture_.bottomWaveSpeed : top * std::pow(2.0, values_[kBottomTune] / 12.0);
    const double hz = 2.404825557695773 * speed / (2.0 * M_PI * radius);
    NSString* s = [self plate] ? @"A plate has no shell, air or bottom head. Switch Head to Membrane for the drum."
                  : values_[kShellDepth] <= 0
                      ? @"The bottom head is joined to the top one by the air between them: raise Shell Depth to close the drum."
                      : [NSString stringWithFormat:@"About %.0f Hz on its own. Through the air, the two heads ring together.", hz];
    text(s, NSMakeRect(kBottomCtlX, kBottomY + 172, kBottomCtlW, 60), 11, muted());
}

// The snare wires: a line for each, along its chord, brighter while they buzz.
- (void)drawSnares {
    if (values_[kSnarePress] <= 0) return;
    const double radius = havePicture_ && picture_.cells > 0 ? picture_.radius : values_[kSize] * 1e-2;
    const double a = values_[kSnareAngle] * M_PI / 180.0, off = values_[kSnarePos];
    const double width = values_[kSnareWidth] * 1e-2 / radius;
    const int strands = int(std::lround(values_[kSnareStrands]));
    NSBezierPath* wires = [NSBezierPath bezierPath];
    for (int s = 0; s < strands; ++s) {
        const double across = off + (strands > 1 ? (double(s) / (strands - 1) - 0.5) * width : 0.0);
        if (std::fabs(across) >= 0.995) continue;
        const double half = std::sqrt(1.0 - across * across);
        const double mx = -across * std::sin(a), my = across * std::cos(a);
        const Disc d = [self discFor:HeadMark::Snares];
        [wires moveToPoint:[self screenX:mx - half * std::cos(a) y:my - half * std::sin(a) on:d]];
        [wires lineToPoint:[self screenX:mx + half * std::cos(a) y:my + half * std::sin(a) on:d]];
    }
    wires.lineWidth = 1.2;
    [[steel() colorWithAlphaComponent:0.3 + 0.7 * std::min(1.0f, snareGlow_)] setStroke];
    [wires stroke];
}

- (void)drawLegend {
    const CGFloat x = kCentreX + 16 + 2 * kHeadR + 28, w = kCentreX + kCentreW - 16 - x;
    CGFloat y = kCards[cMembrane].frame.origin.y + 16;
    // The head now: notes, tracking and bends move it.
    const double radius = havePicture_ && picture_.cells > 0 ? picture_.radius : values_[kSize] * 1e-2;
    NSString* grid = havePicture_ && picture_.cells > 0 ? [NSString stringWithFormat:@" · grid %d across", picture_.cells] : @"";
    if (havePicture_ && picture_.cells > 0 && picture_.plate) { // a free plate: its lowest mode, the (2,0) saddle
        static NSString* const metals[4] = {@"bronze", @"brass", @"steel", @"aluminium"};
        const int metal = std::clamp(int(std::lround(values_[kPlateMaterial])), 0, 3);
        // Hung: the free plate's saddle; on a stand, the clamp brings a lower
        // umbrella mode (DrumEngine::kStandClamp): 3.6 on a fine grid, 2.8-4.0
        // on the plugin's, as the clamp covers more or fewer points; 3.3 typical.
        const double lambda2 = values_[kPlateMount] > 0.5 ? 3.3 : 5.262;
        const double hz = lambda2 * picture_.stiffness / (2.0 * M_PI * radius * radius);
        text([NSString stringWithFormat:@"%.0f cm across · %.1f mm %@", radius * 200.0, values_[kPlateThickness], metals[metal]], NSMakeRect(x, y, w, 16),
             12, ink());
        y += 18;
        text([NSString stringWithFormat:@"lowest about %.0f Hz%@", hz, grid], NSMakeRect(x, y, w, 16), 12, muted());
    } else {
        const double speed = havePicture_ && picture_.cells > 0 ? picture_.waveSpeed : values_[kTension];
        const double hz = 2.404825557695773 * speed / (2.0 * M_PI * radius);
        text([NSString stringWithFormat:@"%.0f cm across · %.0f m/s", radius * 200.0, speed], NSMakeRect(x, y, w, 16), 12, ink());
        y += 18;
        text([NSString stringWithFormat:@"about %.0f Hz%@", hz, grid], NSMakeRect(x, y, w, 16), 12, muted());
    }
    y += 28;
    [line() setFill];
    NSRectFill(NSMakeRect(x, y, w, 1));
    y += 12;
    auto where = [&](double r, double deg) {
        if (r < 0.005) return [NSString stringWithFormat:@"centre"];
        return [NSString stringWithFormat:@"%.0f%% · %.0f°", r * 100.0, deg];
    };
    const int ex = [self exciter];
    struct Row { NSString* name; NSString* place; NSColor* colour; bool filled; };
    const Row rows[] = {
        {@"Mallet", ex == 1 ? @"off" : where(values_[kStrike], 0), amber(), true},
        {@"Bow", ex == 0 ? @"off" : where(values_[kBowPos], values_[kBowAngle]), amber(), false},
        {@"Actuator", values_[kActDrive] <= 0 ? @"off" : where(values_[kActPos], values_[kActAngle]), amber(), false},
        {@"Marble", values_[kMarbleMass] <= 0 ? @"off" : where(values_[kMarblePos], values_[kMarbleAngle]), stone(), true},
        {@"Snares", values_[kSnarePress] <= 0 ? @"off"
                                               : [NSString stringWithFormat:@"%.0f wires%@ · %+.0f%% · %.0f°", std::round(values_[kSnareStrands]),
                                                                            [self snaresBelow] ? @" below" : @"",
                                                                            values_[kSnarePos] * 100.0, values_[kSnareAngle]],
         steel(), false},
        {@"Pickups", [NSString stringWithFormat:@"%.0f%% · %.0f° ± %.0f°", values_[kPickup] * 100.0, values_[kPickupAngle],
                                                0.5 * values_[kPickupSpread]],
         teal(), true},
    };
    for (const Row& r : rows) {
        NSBezierPath* dot = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(x + 1, y + 3, 10, 10)];
        dot.lineWidth = 2;
        [r.colour setStroke];
        if (r.filled) {
            [r.colour setFill];
            [dot fill];
        }
        [dot stroke];
        text(r.name, NSMakeRect(x + 18, y, 70, 16), 12, ink());
        text(r.place, NSMakeRect(x + 80, y, w - 80, 16), 12, muted(), NSFontWeightRegular, NSTextAlignmentRight, true);
        y += 22;
    }
    text(@"Drag the markers to move them. The head shows its own motion as it sounds.", NSMakeRect(x, kCards[cMembrane].frame.origin.y + 222, w, 56),
         11, muted());
}

- (void)drawPlaying {
    const NSRect f = kCards[cPlaying].frame;
    const int ex = [self exciter];
    NSMutableArray<NSString*>* lines = [NSMutableArray array];
    if (ex == 0) [lines addObject:@"Notes strike the head; velocity sets how hard (Hit Speed is full velocity)."];
    if (ex == 1) [lines addObject:@"Hold a key to bow the head; let go and the bow lifts."];
    if (ex == 2) [lines addObject:@"Notes strike the head, then bow it while the key is held."];
    if (ex >= 1)
        [lines addObject:@"Velocity, then pressure, sets the bow's force; slide (MPE Y) its speed. Or drag B: it bows as fast as you move it."];
    [lines addObject:@"Bends, MPE pitch and new notes retune the ringing head."];
    if (values_[kSnarePress] > 0) [lines addObject:@"Drag S to move the snares across, \u21BB to turn them."];
    [lines addObject:values_[kActDrive] > 0 ? @"The actuator plays the sidechain input, no note needed."
                                            : @"Raise Actuator Drive to play the sidechain input."];
    text([lines componentsJoinedByString:@"\n"], NSMakeRect(f.origin.x + 16, f.origin.y + 36, f.size.width - 32, f.size.height - 42), 11, muted());
}

- (void)drawLevel {
    const NSRect f = kCards[cLevel].frame;
    // Meters, left and right, -48 to 0 dBFS.
    const CGFloat mx = f.origin.x + 140, top = f.origin.y + 40, h = 104;
    const float peaks[2] = {meterLeft_, meterRight_};
    for (int ch = 0; ch < 2; ++ch) {
        const NSRect bar = NSMakeRect(mx + ch * 22, top, 14, h);
        fillRound(bar, 3, rgb(16, 18, 20));
        const float db = peaks[ch] > 0 ? 20.0f * std::log10(peaks[ch]) : -100.0f;
        const CGFloat level = std::clamp((db + 48.0f) / 48.0f, 0.0f, 1.0f) * h;
        if (level > 0) fillRound(NSMakeRect(bar.origin.x, top + h - level, 14, level), 3, db > -1.0f ? amber() : teal());
        text(ch ? @"R" : @"L", NSMakeRect(bar.origin.x, top + h + 6, 14, 14), 10.5, muted(), NSFontWeightRegular, NSTextAlignmentCenter);
    }
    const int marks[] = {0, -12, -24, -48};
    for (int m : marks) {
        const CGFloat y = top + h * (-m / 48.0) - 7;
        text([NSString stringWithFormat:@"%d", m], NSMakeRect(mx + 50, y, 40, 14), 10, muted());
    }
    // The safety limiter's light, to the right of the meters.
    const CGFloat lx = f.origin.x + 240, lw = f.origin.x + f.size.width - 16 - lx;
    const bool on = limiterHold_ > 0;
    NSBezierPath* light = [NSBezierPath bezierPathWithOvalInRect:NSMakeRect(lx, top + 3, 10, 10)];
    [(on ? amber() : rgb(58, 63, 70)) setFill];
    [light fill];
    text(on ? @"Limiter acting" : @"Limiter idle", NSMakeRect(lx + 16, top, lw - 16, 16), 12, on ? ink() : muted());
    text(@"Holds the output under 0 dBFS. If it lights often, lower Output Gain or Hit Speed.", NSMakeRect(lx, top + 24, lw, 96), 10.5,
         muted());
}

// The Body and shell card's note: the shell's lowest modes at the head's size now.
- (NSString*)shellNote {
    if (values_[kShellMic] <= 0) return @"shell silent: raise Shell Mic";
    const double radius = havePicture_ && picture_.cells > 0 ? picture_.radius : values_[kSize] * 1e-2;
    const bool open = values_[kShellDepth] <= 0;
    const auto material = static_cast<membrane::ShellMaterial>(std::clamp(int(std::lround(values_[kShellMaterial])), 0, 4));
    const membrane::ShellParams p = membrane::shellOf(material, values_[kShellThickness] * 1e-3, open ? 0.05 : values_[kShellDepth] * 1e-2);
    double modes[6];
    for (int i = 0; i < 6; ++i) modes[i] = membrane::shellModeFrequency(p, radius, 2 + i / 2, i % 2);
    std::sort(modes, modes + 6);
    return [NSString stringWithFormat:@"shell rings at %.0f, %.0f, %.0f Hz", modes[0], modes[1], modes[2]];
}

// The line between the snares and the marble.
- (void)drawOnHead {
    const NSRect f = kCards[cOnHead].frame;
    [line() setFill];
    NSRectFill(NSMakeRect(f.origin.x + 16, kMarbleRowY - 4, f.size.width - 32, 1));
}

// ---- Mouse ----

- (int)knobAt:(NSPoint)p {
    for (std::size_t i = 0; i < knobs_.size(); ++i) {
        const Knob& k = knobs_[i];
        if (![self shown:k]) continue;
        const NSRect hit = NSMakeRect(k.slot.origin.x, k.slot.origin.y, k.slot.size.width, k.big ? 120 : 76);
        if (NSPointInRect(p, hit)) return int(i);
    }
    return -1;
}

- (HeadMark)markerAt:(NSPoint)p {
    const HeadMark order[] = {HeadMark::Bow,      HeadMark::Mallet, HeadMark::PickupRight, HeadMark::PickupLeft,
                              HeadMark::Actuator, HeadMark::Marble, HeadMark::SnareTurn,   HeadMark::Snares};
    for (HeadMark m : order) {
        double x, y;
        bool on;
        [self marker:m x:&x y:&y on:&on];
        if ((m == HeadMark::Snares || m == HeadMark::SnareTurn) && !on) continue;
        const NSPoint q = [self screenX:x y:y on:[self discFor:m]];
        if (std::hypot(p.x - q.x, p.y - q.y) <= 13) return m;
    }
    return HeadMark::None;
}

// Start a drag that edits one parameter, or two (second < 0: none).
- (void)begin:(uint32_t)first and:(int)second {
    dragIdCount_ = 0;
    dragIds_[dragIdCount_++] = first;
    if (second >= 0) dragIds_[dragIdCount_++] = uint32_t(second);
    for (int i = 0; i < dragIdCount_; ++i) host_->beginEdit(dragIds_[i]);
}

- (void)endDrag {
    if (handBowing_) { // the hand lets go: Bow Hand off, within the drag's gesture
        handBowing_ = false;
        [self set:kBowHand to:0.0];
    }
    for (int i = 0; i < dragIdCount_; ++i) host_->endEdit(dragIds_[i]);
    dragIdCount_ = 0;
    dragKnob_ = -1;
    dragMarker_ = HeadMark::None;
}

- (void)set:(uint32_t)id to:(double)v {
    const ParamSpec& s = kParams[id];
    v = std::clamp(v, s.min, s.max);
    if (isStepped(id)) v = std::round(v);
    values_[id] = v;
    host_->edit(id, v);
    [self setNeedsDisplay:YES];
}

- (void)setOnce:(uint32_t)id to:(double)v {
    host_->beginEdit(id);
    [self set:id to:v];
    host_->endEdit(id);
}

// The hand on the bow marker moved (or didn't): the bow's speed follows how
// fast, smoothed over about 60 ms. Bow Speed is the speed at one radius a second.
- (void)handMovedTo:(double)x y:(double)y {
    const double now = [NSProcessInfo processInfo].systemUptime;
    const double dt = std::max(now - handTime_, 1e-3);
    const double rate = std::hypot(x - handX_, y - handY_) / dt;
    handRate_ += (1.0 - std::exp(-dt / 0.06)) * (rate - handRate_);
    handX_ = x;
    handY_ = y;
    handTime_ = now;
    [self set:kBowHand to:std::clamp(handRate_ * values_[kBowSpeed], DrumEngine::kHandStill, kParams[kBowHand].max)];
}

- (void)mouseDown:(NSEvent*)event {
    const NSPoint p = [self convertPoint:event.locationInWindow fromView:nil];
    if (NSPointInRect(p, kSettingsRect)) {
        [self showSettings:event];
        return;
    }
    if (NSPointInRect(p, kBottomOnRect)) {
        [self setOnce:kBottomHead to:p.x < NSMidX(kBottomOnRect) ? 0 : 1];
        return;
    }
    if (NSPointInRect(p, kSnareSideRect)) {
        [self setOnce:kSnareSide to:p.x < NSMidX(kSnareSideRect) ? 0 : 1];
        return;
    }
    if (NSPointInRect(p, kHeadTypeRect)) {
        [self setOnce:kHeadType to:p.x < NSMidX(kHeadTypeRect) ? 0 : 1];
        return;
    }
    if (NSPointInRect(p, kExciterRect)) {
        const int i = std::clamp(int((p.x - kExciterRect.origin.x) / (kExciterRect.size.width / 3)), 0, 2);
        [self setOnce:kExciter to:i];
        return;
    }
    const HeadMark m = [self markerAt:p];
    if (m != HeadMark::None) {
        dragMarker_ = m;
        switch (m) {
        case HeadMark::Mallet: [self begin:kStrike and:-1]; break;
        case HeadMark::Bow:
            [self begin:kBowPos and:kBowAngle];
            if ([self exciter] != 0) { // the bow is on: the hand plays it, through Bow Hand, so hosts record it
                host_->beginEdit(kBowHand);
                dragIds_[dragIdCount_++] = kBowHand;
                handBowing_ = true;
                handRate_ = 0;
                handTime_ = [NSProcessInfo processInfo].systemUptime;
                bool on;
                [self marker:HeadMark::Bow x:&handX_ y:&handY_ on:&on];
                [self set:kBowHand to:DrumEngine::kHandStill];
            }
            break;
        case HeadMark::Actuator: [self begin:kActPos and:kActAngle]; break;
        case HeadMark::Marble: [self begin:kMarblePos and:kMarbleAngle]; break;
        case HeadMark::Snares: [self begin:kSnarePos and:-1]; break;
        case HeadMark::SnareTurn: [self begin:kSnareAngle and:-1]; break;
        default: [self begin:kPickup and:kPickupAngle]; break;
        }
        return;
    }
    const int k = [self knobAt:p];
    if (k < 0) return;
    const uint32_t id = knobs_[k].id;
    if (event.clickCount == 2) {
        [self setOnce:id to:kParams[id].def];
        return;
    }
    dragKnob_ = k;
    dragLastY_ = p.y;
    dragValue_ = values_[id];
    [self begin:id and:-1];
}

- (void)mouseDragged:(NSEvent*)event {
    const NSPoint p = [self convertPoint:event.locationInWindow fromView:nil];
    if (dragKnob_ >= 0) {
        const uint32_t id = knobs_[dragKnob_].id;
        const ParamSpec& s = kParams[id];
        const double perPoint = (s.max - s.min) / ((event.modifierFlags & NSEventModifierFlagShift) ? 2000.0 : 200.0);
        dragValue_ = std::clamp(dragValue_ + (dragLastY_ - p.y) * perPoint, s.min, s.max);
        dragLastY_ = p.y;
        [self set:id to:dragValue_];
        return;
    }
    if (dragMarker_ == HeadMark::None) return;
    const Disc d = [self discFor:dragMarker_];
    const double x = (d.centre.x - p.x) / d.r, y = (d.centre.y - p.y) / d.r; // mirrored: see screenX
    const double r = std::hypot(x, y);
    double deg = std::atan2(y, x) * 180.0 / M_PI;
    if (deg < 0) deg += 360.0;
    switch (dragMarker_) {
    case HeadMark::Mallet: [self set:kStrike to:std::max(0.0, x)]; break; // along the strike line
    case HeadMark::Bow:
        [self set:kBowPos to:r];
        if (r > 0.01) [self set:kBowAngle to:deg];
        if (handBowing_) [self handMovedTo:std::min(r, kParams[kBowPos].max) * std::cos(deg * M_PI / 180.0)
                                         y:std::min(r, kParams[kBowPos].max) * std::sin(deg * M_PI / 180.0)];
        break;
    case HeadMark::Actuator:
        [self set:kActPos to:r];
        if (r > 0.01) [self set:kActAngle to:deg];
        break;
    case HeadMark::Marble:
        [self set:kMarblePos to:r];
        if (r > 0.01) [self set:kMarbleAngle to:deg];
        break;
    case HeadMark::Snares: { // across the wires only
        const double a = values_[kSnareAngle] * M_PI / 180.0;
        [self set:kSnarePos to:-x * std::sin(a) + y * std::cos(a)];
        break;
    }
    case HeadMark::SnareTurn: { // the wires point at the mouse from the band's middle
        const double a = values_[kSnareAngle] * M_PI / 180.0, off = values_[kSnarePos];
        const double dx = x + off * std::sin(a), dy = y - off * std::cos(a);
        if (std::hypot(dx, dy) > 0.05) [self set:kSnareAngle to:std::fmod(std::atan2(dy, dx) * 180.0 / M_PI + 360.0, 180.0)];
        break;
    }
    case HeadMark::PickupLeft:
    case HeadMark::PickupRight: {
        // The pair keeps its spread; the one dragged follows the mouse.
        [self set:kPickup to:r];
        double centre = deg + (dragMarker_ == HeadMark::PickupLeft ? 0.5 : -0.5) * values_[kPickupSpread];
        if (centre > 270.0) centre -= 360.0;
        if (r > 0.01) [self set:kPickupAngle to:centre];
        break;
    }
    default: break;
    }
}

- (void)mouseUp:(NSEvent*)event { [self endDrag]; }

- (void)scrollWheel:(NSEvent*)event {
    const int k = [self knobAt:[self convertPoint:event.locationInWindow fromView:nil]];
    if (k < 0) return;
    const uint32_t id = knobs_[k].id;
    const ParamSpec& s = kParams[id];
    const double delta = event.hasPreciseScrollingDeltas ? event.scrollingDeltaY * 0.002 : event.scrollingDeltaY * 0.02;
    [self setOnce:id to:values_[id] + delta * (s.max - s.min)];
}

// ---- Settings ----

- (void)showSettings:(NSEvent*)event {
    NSMenu* menu = [[NSMenu alloc] initWithTitle:@"Settings"];
    NSMenuItem* head = [menu addItemWithTitle:@"Grid Budget (CPU per instance)" action:nil keyEquivalent:@""];
    head.enabled = NO;
    for (uint32_t k : kGridBudgetChoices) {
        NSString* title = k == 20 ? [NSString stringWithFormat:@"%uk points (default)", k] : [NSString stringWithFormat:@"%uk points", k];
        NSMenuItem* item = [menu addItemWithTitle:title action:@selector(chooseBudget:) keyEquivalent:@""];
        item.target = self;
        item.tag = k;
        item.state = std::fabs(values_[kGridBudget] - k) < 0.5 ? NSControlStateValueOn : NSControlStateValueOff;
    }
    [menu addItem:[NSMenuItem separatorItem]];
    NSMenuItem* note = [menu addItemWithTitle:@"Lower it to run more instances; raise it for big drums' detail." action:nil keyEquivalent:@""];
    note.enabled = NO;
    [menu popUpMenuPositioningItem:nil atLocation:NSMakePoint(kSettingsRect.origin.x, NSMaxY(kSettingsRect) + 4) inView:self];
}

- (void)chooseBudget:(NSMenuItem*)item { [self setOnce:kGridBudget to:double(item.tag)]; }

@end

namespace membrane {

namespace {

class MacEditor final : public Editor {
public:
    explicit MacEditor(EditorHost& host) : view_([[MembraneView alloc] initWithHost:&host]) {}
    ~MacEditor() override {
        [view_ endDrag]; // a hand on the bow lets go
        [view_ stopTimer];
        view_->host_ = nullptr;
        [view_ removeFromSuperview];
    }
    bool attach(void* parent) override {
        NSView* p = (__bridge NSView*)parent;
        if (!p) return false;
        [p addSubview:view_];
        [view_ setFrame:NSMakeRect(0, 0, kW, kH)];
        return true;
    }
    void show() override {
        view_.hidden = NO;
        [view_ startTimer];
    }
    void hide() override {
        [view_ stopTimer];
        view_.hidden = YES;
    }

private:
    MembraneView* view_;
};

} // namespace

Editor* makeEditor(EditorHost& host) { return new MacEditor(host); }

} // namespace membrane
