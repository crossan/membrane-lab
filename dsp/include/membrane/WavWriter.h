#pragma once

// Minimal mono 24-bit PCM WAV writer. Normalises to the given peak.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace membrane {

inline bool writeWav24(const std::string& path, const std::vector<float>& samples, int sampleRate,
                       float peakDb = -1.0f) {
    float peak = 0.0f;
    for (float s : samples) peak = std::max(peak, std::fabs(s));
    const float target = std::pow(10.0f, peakDb / 20.0f);
    const float gain = peak > 0.0f ? target / peak : 1.0f;

    std::ofstream f(path, std::ios::binary);
    if (!f) return false;

    auto u32 = [&](uint32_t v) { f.put(char(v)); f.put(char(v >> 8)); f.put(char(v >> 16)); f.put(char(v >> 24)); };
    auto u16 = [&](uint16_t v) { f.put(char(v)); f.put(char(v >> 8)); };

    const uint32_t dataBytes = static_cast<uint32_t>(samples.size() * 3);
    f.write("RIFF", 4); u32(36 + dataBytes); f.write("WAVE", 4);
    f.write("fmt ", 4); u32(16); u16(1); u16(1);
    u32(static_cast<uint32_t>(sampleRate)); u32(static_cast<uint32_t>(sampleRate * 3)); u16(3); u16(24);
    f.write("data", 4); u32(dataBytes);
    for (float s : samples) {
        const float x = std::clamp(s * gain, -1.0f, 1.0f);
        const int32_t v = static_cast<int32_t>(std::lrint(x * 8388607.0f));
        f.put(char(v)); f.put(char(v >> 8)); f.put(char(v >> 16));
    }
    return static_cast<bool>(f);
}

} // namespace membrane
