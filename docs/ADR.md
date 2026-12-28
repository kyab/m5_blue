## Joystick2の扱い

### usb_dac_2 (pico_src/usb_dac_2)

Orientation:
 - cable side = right, non-cable side = left
 - left = x negative value, right = x positive value.
 - down = y negative value, up = y positive value.

Effect:
 - DJ filter only on the upper half of the rim: left = low pass, up = off, right = high pass.
 - Joystick2 click is detected but unused.
 - Order is always USB audio -> Freezer -> mix with Synth -> DJ filter -> host volume. Freezer affects only the USB audio; the DJ filter affects the USB audio and Synth.

The sections below apply to the other firmware (M5Stack Core2 and pico_src/first).

### Orientation: 
 - non-cable side = up, cable side = down
 - up = y positive value.
 - left = x negative value.

### Effect:
 - X axis for DJ fiter, left = low pass, right = hight pass.
 - Y axis for grain effect down = long grain, up = short grain, with Z button for activate.
