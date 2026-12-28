#include "usb_midi.h"

#include "audio_engine.h"
#include "pico/stdlib.h"
#include "tusb.h"

namespace {

constexpr uint kNoteButtonGpio = 6;

constexpr uint8_t kChannel = 0;
constexpr uint8_t kNoteC4 = 60;
constexpr uint8_t kVelocity = 100;
constexpr uint8_t kCableNumber = 0;

bool g_note_pressed = false;

void send_note(bool on) {
    const uint8_t msg[3] = {static_cast<uint8_t>((on ? 0x90 : 0x80) | kChannel), kNoteC4, on ? kVelocity : static_cast<uint8_t>(0)};
    tud_midi_stream_write(kCableNumber, msg, sizeof(msg));
}

}  // namespace

void usb_midi_init() {
    gpio_init(kNoteButtonGpio);
    gpio_set_dir(kNoteButtonGpio, GPIO_IN);

    g_note_pressed = (gpio_get(kNoteButtonGpio) == 0);
    audio_engine_set_synth_gate(g_note_pressed);
}

void usb_midi_task() {
    uint8_t discard[32];
    while (tud_midi_available()) tud_midi_stream_read(discard, sizeof(discard));
}

void usb_midi_poll_buttons() {
    const bool pressed = (gpio_get(kNoteButtonGpio) == 0);
    audio_engine_set_synth_gate(pressed);

    if (pressed != g_note_pressed) {
        g_note_pressed = pressed;
        if (tud_midi_mounted()) send_note(pressed);
    }
}
