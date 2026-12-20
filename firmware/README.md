# Dinosawr firmware 2.0 (Seeed XIAO nRF52840)

1. Install the Arduino IDE.
2. Settings → Additional boards manager URLs, add
   `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
3. Boards Manager → install **Seeed nRF52 Boards** (not the "mbed-enabled" one).
4. Open `Dinosawr/Dinosawr.ino`, pick **Tools → Board → Seeed XIAO nRF52840** (or the Sense version) and the XIAO's port, then Upload.
   If the port doesn't show up, double-tap the reset button and try again.

Check the pin settings at the top of the sketch first. Defaults for the DRV8833: AIN1 on D0, AIN2 on D1, nSLEEP tied high.
For a second toy, change `TOY_NAME` (for example `"Dinosawr Sam"`) so the two are easy to tell apart, or rename it in the app.
