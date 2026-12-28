#include <cstdio>

#include "audio_engine.h"
#include "pico/stdlib.h"
#include "tusb.h"
#include "usb_audio.h"
#include "usb_media.h"
#include "usb_midi.h"

namespace {

constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kButtonPollMs = 2;
constexpr uint32_t kJoystickPrintMs = 200;
// Active low, external pull-up.
constexpr uint kFreezerButtonGpio = 13;

void init_freezer_button() {
    gpio_init(kFreezerButtonGpio);
    gpio_set_dir(kFreezerButtonGpio, GPIO_IN);
}

void poll_freezer_button() {
    audio_engine_set_freezer_active(gpio_get(kFreezerButtonGpio) == 0);
}

void print_status() {
    static uint32_t last_loops = 0;

    const UsbAudioStats usb = usb_audio_take_stats();
    const AudioEngineStats engine = audio_engine_stats();
    printf("stream=%d primed=%d fifo[min=%lu max=%lu] rx_frames=%lu full=%lu underruns=%lu | core1 loops/s=%lu usb_short=%lu\n",
           usb.streaming, usb.primed, static_cast<unsigned long>(usb.fifo_min_bytes), static_cast<unsigned long>(usb.fifo_max_bytes),
           static_cast<unsigned long>(usb.rx_frames), static_cast<unsigned long>(usb.fifo_full_events),
           static_cast<unsigned long>(usb.underruns), static_cast<unsigned long>(engine.loops - last_loops),
           static_cast<unsigned long>(engine.usb_short_frames));
    last_loops = engine.loops;
}

void print_volume() {
    const UsbAudioVolume volume = usb_audio_volume();
    printf("volume raw=%d db=%.2f mute=%d gain=%.4f\n", volume.raw, volume.raw / 256.0f, volume.mute, volume.gain);
}

void print_joystick() {
    const AudioEngineJoystickState js = audio_engine_joystick_state();
    if (!js.connected) return;
    printf("js2 x=%d y=%d angle=%.1f tilt=%.2f", js.x, js.y, js.angle_deg, js.tilt);
    if (js.in_filter_zone) printf(" filter=%.2f", js.filter);
    printf("\n");
}

}  // namespace

int main() {
    tusb_rhport_init_t dev_init;
    dev_init.role = TUSB_ROLE_DEVICE;
    dev_init.speed = TUSB_SPEED_AUTO;
    tusb_init(BOARD_TUD_RHPORT, &dev_init);
    stdio_init_all();

    usb_audio_init();
    usb_midi_init();
    usb_media_init();
    init_freezer_button();
    audio_engine_init();
    audio_engine_start();

    uint32_t last_status_ms = to_ms_since_boot(get_absolute_time());
    uint32_t last_button_ms = last_status_ms;
    uint32_t last_joystick_print_ms = last_status_ms;
    for (;;) {
        tud_task();
        usb_audio_task();
        usb_midi_task();

        const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (now_ms - last_button_ms >= kButtonPollMs) {
            last_button_ms = now_ms;
            usb_midi_poll_buttons();
            usb_media_poll_buttons();
            poll_freezer_button();
        }
        if (now_ms - last_status_ms >= kStatusIntervalMs) {
            last_status_ms = now_ms;
            if (tud_cdc_connected()) {
                print_status();
                print_volume();
            }
        }
        if (now_ms - last_joystick_print_ms >= kJoystickPrintMs) {
            last_joystick_print_ms = now_ms;
            if (tud_cdc_connected()) print_joystick();
        }
    }
}
