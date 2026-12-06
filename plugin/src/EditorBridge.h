#pragma once

// What the editor window and the plugin share, with no AppKit and no CLAP in
// it. The window runs on the main thread, the drum on the audio thread:
//
// - Parameter values: the window reads the plugin's own (shown) values,
//   which host automation and state loads keep current.
// - Edits from the window go through EditQueue, a lock-free queue the audio
//   thread (or a parameter flush) empties, applies and reports to the host.
// - The head's motion, the meters and the limiter come back as a HeadPicture
//   through a TripleBuffer: the audio thread writes one about 60 times a
//   second while the window is open, the window reads the newest.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace membrane {

// The head as the window draws it.
struct HeadPicture {
    static constexpr int kSide = 64;
    float u[kSide * kSide] = {}; // displacement (m), row 0 at the top (y = +1); 0 outside the rim
    float peakLeft = 0, peakRight = 0; // output peaks since the last picture
    float limiterGain = 1;             // the safety limiter's lowest gain since the last picture
    float radius = 0, waveSpeed = 0;   // m, m/s: the head now (notes move them)
    int cells = 0;                     // grid cells across the diameter
    bool awake = false;
    bool marbleOn = false;
    float marbleX = 0, marbleY = 0;    // where the marble has rolled, units of the radius
    float snareBuzz = 0;               // the share of the snares' touch points off the head now
    bool bottomOn = false;             // the bottom head, when there is one:
    float bottomU[kSide * kSide] = {}; // its displacement, as u (seen from below, like the top head)
    float bottomWaveSpeed = 0;         // m/s
    bool plate = false;                // a hung metal plate, not a membrane:
    float stiffness = 0;               // its bending stiffness, m^2/s (notes move it)
};

// One writer, one reader, no locks, nothing allocated: the writer fills
// back(), then publish(); the reader calls fetch() and, if it says there is
// something new, reads front().
template <typename T>
class TripleBuffer {
public:
    T& back() { return slots_[back_]; }
    void publish() { back_ = middle_.exchange(back_ | kFresh) & kIndex; }
    bool fetch() {
        if (!(middle_.load(std::memory_order_acquire) & kFresh)) return false;
        front_ = middle_.exchange(front_) & kIndex;
        return true;
    }
    const T& front() const { return slots_[front_]; }

private:
    static constexpr int kFresh = 4, kIndex = 3;
    T slots_[3];
    int back_ = 0, front_ = 2;
    std::atomic<int> middle_{1};
};

// An edit from the window: a drag starts (Begin), moves (Value) and ends
// (End), so the host can record it as one gesture.
struct Edit {
    enum Kind : uint8_t { Begin, Value, End } kind;
    uint32_t id;
    double value;
};

// One writer (the main thread), one reader (the audio thread or a flush).
class EditQueue {
public:
    bool push(const Edit& e) {
        const std::size_t w = write_.load(std::memory_order_relaxed);
        const std::size_t next = (w + 1) % kSize;
        if (next == read_.load(std::memory_order_acquire)) return false; // full: the edit is dropped
        slots_[w] = e;
        write_.store(next, std::memory_order_release);
        return true;
    }
    bool pop(Edit& e) {
        const std::size_t r = read_.load(std::memory_order_relaxed);
        if (r == write_.load(std::memory_order_acquire)) return false;
        e = slots_[r];
        read_.store((r + 1) % kSize, std::memory_order_release);
        return true;
    }

private:
    static constexpr std::size_t kSize = 1024;
    std::array<Edit, kSize> slots_{};
    std::atomic<std::size_t> write_{0}, read_{0};
};

// What the window asks of the plugin. Main thread only.
class EditorHost {
public:
    virtual ~EditorHost() = default;
    virtual double paramValue(uint32_t id) const = 0;
    // The host's text for a value, with its unit ("15 cm").
    virtual void paramText(uint32_t id, double value, char* text, uint32_t size) const = 0;
    virtual void beginEdit(uint32_t id) = 0;
    virtual void edit(uint32_t id, double value) = 0;
    virtual void endEdit(uint32_t id) = 0;
    // A hand on the bow marker: held, and how fast it draws the bow (m/s).
    virtual void handBow(bool held, double speed) = 0;
    // The newest picture of the head, if one came since the last call.
    virtual const HeadPicture* newPicture() = 0;
};

// The window. Made by makeEditor(), on platforms that have one.
class Editor {
public:
    static constexpr uint32_t kWidth = 1370, kHeight = 830; // points

    virtual ~Editor() = default;
    virtual bool attach(void* parentView) = 0; // an NSView on macOS
    virtual void show() = 0;
    virtual void hide() = 0;
};

Editor* makeEditor(EditorHost& host); // nullptr where there is no editor

} // namespace membrane
