#pragma once

void usb_midi_init();
// Drain host→device MIDI (call every core0 loop).
void usb_midi_task();
// Synth trigger and MIDI note on / off from one button. Caller paces (~2 ms).
void usb_midi_poll_buttons();
