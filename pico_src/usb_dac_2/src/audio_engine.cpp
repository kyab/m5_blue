#include "audio_engine.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>

#include "DJFilter.hpp"
#include "Freezer.hpp"
#include "RingBuffer.hpp"
#include "Synth.hpp"
#include "hardware/dma.h"
#include "joystick2.hpp"
#include "pico/audio_i2s.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "usb_audio.h"

namespace {

constexpr uint32_t kI2sBufferCount = 4;
constexpr int kSynthSemitoneC4 = 12;
constexpr float kUsbFadeStep = 1.0f / static_cast<float>(kAudioFramesPerBuffer);
constexpr float kMasterGainSmoothing = 0.002f;

constexpr int16_t kJoystick2AxisOffsetFullScale = 4096;
// The rim angle is converted to an X-axis equivalent (4096 = 90 deg); both values below apply to that.
constexpr int16_t kJoystick2XChangeThreshold = 46;  // about 1 deg
constexpr int16_t kJoystick2XBypassHalfWidth = 200; // about 4.4 deg
// Full mechanical travel is about 1.2 in unclamped tilt, so 0.96 is about 80% of it. Straight left / up / right
// reads at most 4095 / 4096, so the enter value must stay below that. The gap to exit prevents chatter.
constexpr float kRimEnterTilt = 0.96f;
constexpr float kRimExitTilt = 0.91f;
// Slack below the horizontal so that jitter around full left / full right keeps the filter on.
constexpr float kRimLowerSlackDeg = 10.0f;
constexpr float kDjFilterBypassDeadzone = 0.03f;
constexpr int16_t kJoystick2XDeadbandPos = 30;
constexpr int16_t kJoystick2XDeadbandNeg = -30;
constexpr float kJoystick2FilterVHPFMin = 0.55f;
constexpr float kJoystick2FilterVHPFMax = 0.99f;
constexpr float kJoystick2FilterVLPFMin = -0.10f;
constexpr float kJoystick2FilterVLPFMax = -0.86f;
constexpr uint32_t kJoystick2PollMs = 8;
// Cold USB insert: probes in the first ~250 ms got NACK (-1). The probe at 501 ms read fw=1.
constexpr uint32_t kJoystick2ReadyMs = 500;
constexpr uint32_t kJoystick2RetryMs = 200;

static_assert(Synth::kSampleRateHz == static_cast<float>(kAudioSampleRateHz), "Synth must run at the I2S sample rate");

Synth g_synth;
std::atomic<bool> g_synth_gate{false};
std::atomic<uint32_t> g_loops{0};
std::atomic<uint32_t> g_usb_short_frames{0};

Joystick2 g_joystick2;
RingBufferInterleaved* g_ring = nullptr;
Freezer g_freezer(nullptr);
DJFilter g_dj_filter;
std::atomic<float> g_dj_filter_target_value{0.0f};
// X in the upper half, Y in the lower half, so that core0 never reads a mixed pair.
std::atomic<uint32_t> g_joystick_xy{0};
std::atomic<uint32_t> g_joystick_raw_xy{0};
std::atomic<bool> g_joystick_filter_zone{false};

uint32_t g_core1_stack[1024];

float map_joystick2_linear(int16_t y, int16_t y_start, int16_t y_end, float v_start, float v_end) {
    const int32_t span = static_cast<int32_t>(y_end) - static_cast<int32_t>(y_start);
    if (span == 0) {
        return v_end;
    }
    float t = static_cast<float>(static_cast<int32_t>(y) - static_cast<int32_t>(y_start)) / static_cast<float>(span);
    if (t < 0.0f) {
        t = 0.0f;
    } else if (t > 1.0f) {
        t = 1.0f;
    }
    return v_start + t * (v_end - v_start);
}

float map_joystick2_x_offset_to_filter_v(int16_t x_offset) {
    if (x_offset > kJoystick2XDeadbandPos) {
        const int16_t x_start = static_cast<int16_t>(kJoystick2XDeadbandPos + 1);
        return map_joystick2_linear(x_offset, x_start, kJoystick2AxisOffsetFullScale, kJoystick2FilterVHPFMin, kJoystick2FilterVHPFMax);
    }
    if (x_offset < kJoystick2XDeadbandNeg) {
        const int16_t x_start = static_cast<int16_t>(kJoystick2XDeadbandNeg - 1);
        return map_joystick2_linear(x_offset, x_start, static_cast<int16_t>(-kJoystick2AxisOffsetFullScale), kJoystick2FilterVLPFMin, kJoystick2FilterVLPFMax);
    }
    return 0.0f;
}

float apply_dj_filter_target_value(float v) {
    if (v > 1.0f) v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    if (fabsf(v) < kDjFilterBypassDeadzone) v = 0.0f;
    g_dj_filter_target_value.store(v, std::memory_order_relaxed);
    return v;
}

// 0 = left, 90 = up, 180 = right, 270 = down.
float joystick2_angle_deg(int16_t x, int16_t y) {
    float deg = atan2f(static_cast<float>(y), static_cast<float>(-static_cast<int32_t>(x))) * (180.0f / static_cast<float>(M_PI));
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

// Each axis clips at full scale before the stick reaches the rim, but a diagonal does not (measured up to 1.29).
// Clamping keeps the rim at 1.0 in every direction without changing the deflection needed for the thresholds.
float joystick2_tilt(int16_t x, int16_t y) {
    const float tilt = hypotf(static_cast<float>(x), static_cast<float>(y)) / static_cast<float>(kJoystick2AxisOffsetFullScale);
    return std::min(tilt, 1.0f);
}

// Maps the upper half of the rim (0..180 deg) onto the X range of the filter. Returns false in the lower half.
bool map_rim_angle_to_x_offset(float angle_deg, int16_t* x_offset) {
    if (angle_deg > 180.0f) {
        if (angle_deg >= 360.0f - kRimLowerSlackDeg) {
            angle_deg = 0.0f;
        } else if (angle_deg <= 180.0f + kRimLowerSlackDeg) {
            angle_deg = 180.0f;
        } else {
            return false;
        }
    }
    *x_offset = static_cast<int16_t>(lroundf((angle_deg / 90.0f - 1.0f) * static_cast<float>(kJoystick2AxisOffsetFullScale)));
    return true;
}

audio_buffer_pool_t* setup_i2s() {
    static audio_format_t audio_format;
    audio_format.format = AUDIO_BUFFER_FORMAT_PCM_S16;
    audio_format.sample_freq = kAudioSampleRateHz;
    audio_format.channel_count = 2;

    static audio_buffer_format_t producer_format;
    producer_format.format = &audio_format;
    producer_format.sample_stride = sizeof(StereoFrame);

    audio_buffer_pool_t* pool = audio_new_producer_pool(&producer_format, kI2sBufferCount, kAudioFramesPerBuffer);

    audio_i2s_config_t config;
    config.data_pin = PICO_AUDIO_I2S_DATA_PIN;
    config.clock_pin_base = PICO_AUDIO_I2S_CLOCK_PIN_BASE;
    config.dma_channel = static_cast<uint8_t>(dma_claim_unused_channel(true));
    config.pio_sm = 0;
    // audio_i2s_setup() claims the channel again (pico-extras issue #48).
    dma_channel_unclaim(config.dma_channel);

    if (!audio_i2s_setup(&audio_format, &config)) panic("I2S setup failed");
    if (!audio_i2s_connect(pool)) panic("I2S connect failed");
    audio_i2s_set_enabled(true);
    return pool;
}

void render(float* lr, uint32_t frames) {
    g_synth.gen(lr, frames);
}

void update_synth_trigger() {
    static bool pressed = false;
    const bool gate = g_synth_gate.load(std::memory_order_relaxed);
    if (gate == pressed) return;
    pressed = gate;
    if (pressed) {
        g_synth.setSemitone(kSynthSemitoneC4);
        g_synth.noteOn();
    } else {
        g_synth.noteOff();
    }
}

void apply_usb_effects(StereoFrame* usb, float* usb_lr, uint32_t frames) {
    static float s_applied_dj_filter_value = 0.0f;
    static float s_dj_left[kAudioFramesPerBuffer];
    static float s_dj_right[kAudioFramesPerBuffer];

    // Freezer expects interleaved int16 PCM.
    g_freezer.process(reinterpret_cast<int16_t*>(usb), frames);

    for (uint32_t i = 0; i < frames; ++i) {
        usb_lr[i * 2] = static_cast<float>(usb[i].l) * (1.0f / 32768.0f);
        usb_lr[i * 2 + 1] = static_cast<float>(usb[i].r) * (1.0f / 32768.0f);
    }

    const float target_v = g_dj_filter_target_value.load(std::memory_order_relaxed);
    if (target_v != s_applied_dj_filter_value) {
        g_dj_filter.setFilterValue(target_v);
        s_applied_dj_filter_value = target_v;
    }

    for (uint32_t i = 0; i < frames; ++i) {
        s_dj_left[i] = usb_lr[i * 2];
        s_dj_right[i] = usb_lr[i * 2 + 1];
    }
    g_dj_filter.process(s_dj_left, s_dj_right, frames);
    for (uint32_t i = 0; i < frames; ++i) {
        usb_lr[i * 2] = s_dj_left[i];
        usb_lr[i * 2 + 1] = s_dj_right[i];
    }
}

void mix_to_i2s(const float* synth, const float* usb_lr, uint32_t frames, StereoFrame* out) {
    static float usb_gain = 0.0f;
    static float master_gain = usb_audio_master_gain();

    const float usb_target = usb_audio_active() ? 1.0f : 0.0f;
    const float master_target = usb_audio_master_gain();

    for (uint32_t i = 0; i < frames; ++i) {
        if (usb_gain < usb_target) {
            usb_gain = std::min(usb_target, usb_gain + kUsbFadeStep);
        } else if (usb_gain > usb_target) {
            usb_gain = std::max(usb_target, usb_gain - kUsbFadeStep);
        }
        master_gain += (master_target - master_gain) * kMasterGainSmoothing;

        const float l = (synth[i * 2] + usb_lr[i * 2] * usb_gain) * master_gain;
        const float r = (synth[i * 2 + 1] + usb_lr[i * 2 + 1] * usb_gain) * master_gain;
        out[i].l = static_cast<int16_t>(std::clamp(l, -1.0f, 1.0f) * 32767.0f);
        out[i].r = static_cast<int16_t>(std::clamp(r, -1.0f, 1.0f) * 32767.0f);
    }
}

void core1_main() {
    audio_buffer_pool_t* pool = setup_i2s();

    float synth[kAudioFramesPerBuffer * 2];
    float usb_lr[kAudioFramesPerBuffer * 2];
    StereoFrame usb[kAudioFramesPerBuffer];

    uint32_t last_joystick_ms = to_ms_since_boot(get_absolute_time());
    for (;;) {
        // I2C stays off core0. A blocking read on that core was starving usb_audio_task.
        const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (now_ms - last_joystick_ms >= kJoystick2PollMs) {
            audio_engine_poll_joystick(now_ms);
            last_joystick_ms = to_ms_since_boot(get_absolute_time());
        }

        audio_buffer_t* buffer = take_audio_buffer(pool, true);
        const uint32_t frames = buffer->max_sample_count;

        update_synth_trigger();
        render(synth, frames);

        const uint32_t got = usb_audio_pull(usb, frames);
        if (got < frames) {
            for (uint32_t i = got; i < frames; ++i) usb[i] = StereoFrame{0, 0};
            if (usb_audio_active()) g_usb_short_frames.fetch_add(frames - got, std::memory_order_relaxed);
        }

        apply_usb_effects(usb, usb_lr, frames);
        mix_to_i2s(synth, usb_lr, frames, reinterpret_cast<StereoFrame*>(buffer->buffer->bytes));

        buffer->sample_count = frames;
        give_audio_buffer(pool, buffer);
        g_loops.fetch_add(1, std::memory_order_relaxed);
    }
}

}  // namespace

void audio_engine_init() {
    static RingBufferInterleaved ring;
    g_ring = &ring;
    g_freezer.setRingBuffer(g_ring);

    g_joystick2.init();
    if (!g_joystick2.ok()) {
        g_dj_filter_target_value.store(0.0f, std::memory_order_relaxed);
    }
}

void audio_engine_start() {
    multicore_launch_core1_with_stack(core1_main, g_core1_stack, sizeof(g_core1_stack));
}

void audio_engine_poll_joystick(uint32_t now_ms) {
    if (!g_joystick2.ok() && now_ms >= kJoystick2ReadyMs) {
        static uint32_t last_probe_ms = 0;
        if (last_probe_ms == 0 || now_ms - last_probe_ms >= kJoystick2RetryMs) {
            last_probe_ms = now_ms;
            g_joystick2.probe();
        }
    }

    if (!g_joystick2.ok()) return;

    static bool s_pressed = false;
    static int16_t s_x = 0;
    static int16_t s_y = 0;
    static bool s_on_rim = false;
    static int16_t s_filter_x = 0;

    uint8_t button_raw = 1;
    if (g_joystick2.readButton(&button_raw)) {
        const bool pressed = (button_raw == 0);
        if (pressed && !s_pressed) {
            // Click detected. Intentionally no action: Freezer will get its control elsewhere.
        }
        s_pressed = pressed;
    }

    // A failed read leaves s_x / s_y at their previous values.
    // The raw read is for logging only, so skip it after a failure instead of adding another I2C timeout.
    if (g_joystick2.readAxesOffset(&s_x, &s_y)) {
        uint16_t raw_x = 0;
        uint16_t raw_y = 0;
        if (g_joystick2.readAxesAdc16(&raw_x, &raw_y)) {
            g_joystick_raw_xy.store((static_cast<uint32_t>(raw_x) << 16) | raw_y, std::memory_order_relaxed);
        }
    }
    g_joystick_xy.store((static_cast<uint32_t>(static_cast<uint16_t>(s_x)) << 16) | static_cast<uint16_t>(s_y), std::memory_order_relaxed);

    const float tilt = joystick2_tilt(s_x, s_y);
    s_on_rim = s_on_rim ? (tilt >= kRimExitTilt) : (tilt >= kRimEnterTilt);

    int16_t x_offset = 0;
    const bool in_filter_zone = s_on_rim && map_rim_angle_to_x_offset(joystick2_angle_deg(s_x, s_y), &x_offset);
    g_joystick_filter_zone.store(in_filter_zone, std::memory_order_relaxed);
    if (x_offset <= kJoystick2XBypassHalfWidth && x_offset >= -kJoystick2XBypassHalfWidth) {
        s_filter_x = 0;
    } else if (std::abs(x_offset - s_filter_x) >= kJoystick2XChangeThreshold) {
        s_filter_x = x_offset;
    }

    apply_dj_filter_target_value(map_joystick2_x_offset_to_filter_v(s_filter_x));
}

AudioEngineJoystickState audio_engine_joystick_state() {
    const uint32_t xy = g_joystick_xy.load(std::memory_order_relaxed);
    const int16_t x = static_cast<int16_t>(xy >> 16);
    const int16_t y = static_cast<int16_t>(xy & 0xFFFF);
    const uint32_t raw_xy = g_joystick_raw_xy.load(std::memory_order_relaxed);
    const uint16_t raw_x = static_cast<uint16_t>(raw_xy >> 16);
    const uint16_t raw_y = static_cast<uint16_t>(raw_xy & 0xFFFF);
    return AudioEngineJoystickState{g_joystick2.ok(), x, y, raw_x, raw_y, joystick2_angle_deg(x, y), joystick2_tilt(x, y),
                                    g_joystick_filter_zone.load(std::memory_order_relaxed),
                                    g_dj_filter_target_value.load(std::memory_order_relaxed)};
}

void audio_engine_set_synth_gate(bool pressed) {
    g_synth_gate.store(pressed, std::memory_order_relaxed);
}

AudioEngineStats audio_engine_stats() {
    return AudioEngineStats{g_loops.load(std::memory_order_relaxed), g_usb_short_frames.load(std::memory_order_relaxed)};
}
