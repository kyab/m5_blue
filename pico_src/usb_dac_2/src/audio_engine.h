#pragma once

#include <cstdint>

constexpr uint32_t kAudioSampleRateHz = 48000;
constexpr uint32_t kAudioFramesPerBuffer = 48;

struct AudioEngineStats {
    uint32_t loops;
    uint32_t usb_short_frames;
};

struct AudioEngineJoystickState {
    bool connected;
    int16_t x;           // + = right
    int16_t y;           // + = up
    uint16_t raw_x;      // uncalibrated ADC value of the x axis
    uint16_t raw_y;      // uncalibrated ADC value of the y axis
    float angle_deg;     // 0 = left, 90 = up, 180 = right, 270 = down
    float tilt;          // 0..1, 1.0 = full scale of one axis
    bool in_filter_zone; // on the upper half of the rim; filter can still be 0 near straight up
    float filter;        // DJ Filter value in [-1, 1], 0 = bypass
};

// Init Joystick2 / Freezer / DJ Filter on core0 before launching core1.
void audio_engine_init();
// Launches the audio loop on core1.
void audio_engine_start();
// Called from core1, paced at ~8 ms. Core0 must not touch I2C after init.
// now_ms is to_ms_since_boot. The firmware probe runs here, after Joystick2 can ACK.
void audio_engine_poll_joystick(uint32_t now_ms);
// Safe to call from core0.
void audio_engine_set_synth_gate(bool pressed);
AudioEngineStats audio_engine_stats();
// Safe to call from core0.
AudioEngineJoystickState audio_engine_joystick_state();
