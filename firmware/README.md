# Dinosawr firmware 2.2 (Seeed XIAO nRF52840)

This firmware matches the current app. Everything new in the app (games, chess, music/movie sync, script files,
rhythm tracking, per-toy tabs, partner sync) runs on the phone, which sends the toy a level up to 40 times a second.

## Install

1. Install the Arduino IDE.
2. Settings → Additional boards manager URLs, add
   `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
3. Boards Manager → install **Seeed nRF52 Boards** (not the "mbed-enabled" one).
4. Open `Dinosawr/Dinosawr.ino`, pick **Tools → Board → Seeed XIAO nRF52840** (or the Sense version) and the XIAO's port, then Upload.
   If the port doesn't show up, double-tap the reset button and try again.

## Wiring (corded USB, 5VJQ24-35K270B motor, DRV8833)

| XIAO | DRV8833 | |
|---|---|---|
| D0 | AIN1 | |
| D1 | AIN2 | |
| 5V | VM | USB power while the cable is plugged in |
| GND | GND | |
| | nSLEEP → VM | keeps the driver on (or wire it to a pin and set `MOTOR_SLEEP`) |
| | AOUT1 / AOUT2 → motor | swap the motor wires, or set `MOTOR_REVERSE 1`, to change direction |

Put a 100 µF capacitor (and a 0.1 µF ceramic if you have one) across VM and GND near the DRV8833 so motor start-up spikes can't reset the XIAO.

## Settings at the top of the sketch

- `TOY_NAME`: give a second toy its own name (for example `"Dinosawr Sam"`), or rename it in the app.
- `MOTOR_IN1` / `MOTOR_IN2` / `MOTOR_SLEEP`: change if you used other pins.
- `SLOW_DECAY`: 1 is smoother and stronger at low levels, 0 is quieter.
- `SLEW_PER_MS`: how fast the motor may change (default 0 to full in 125 ms).

## What it does

- Bluetooth at +8 dBm (the radio's maximum). Up to 4 phones at once.
- Reports signal strength to the app, averaged over about 2 seconds.
- Stops the motor when every phone disconnects, ignores a phone that goes quiet for 4 s, and lets any phone stop everyone.
- Hardware watchdog: if the code ever hangs, the board restarts with the motor off.
- LED: blinking blue while waiting, green when connected.
