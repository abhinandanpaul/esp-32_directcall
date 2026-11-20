# ESP32 DirectCall

A DIY wireless phone built with two ESP32 boards and ESP-NOW. Press once to call, press on the other unit to answer, and speak in both directions at the same time. The units communicate directly without a router or internet connection.

## Build photos

| Breadboard prototype | Soldered build, front | Soldered build, back |
| :---: | :---: | :---: |
| <img src="docs/photos/breadboard-prototype.jpg" width="330" alt="ESP32 and audio components wired on the breadboard prototype"> | <img src="docs/photos/soldered-front.jpg" width="185" alt="Front of the soldered board with speaker, battery, amplifier, and ESP32"> | <img src="docs/photos/soldered-back.jpg" width="185" alt="Back of the soldered board showing point-to-point wiring"> |

The project moved from a breadboard to soldered perfboard with the same wiring and components.

## Upload to two ESP32 boards

1. Clone this repository or download and extract its ZIP from GitHub. Open [CallMode.ino](CallMode/CallMode.ino) in Arduino IDE. Keep the three headers in the same `CallMode` folder. This is the sketch for both boards.
2. Select **ESP32 Dev Module** from **esp32 by Espressif Systems 3.3.10**. Select **240 MHz CPU**, **4 MB flash**, **DIO**, **80 MHz flash**, and the **default partition scheme**. The build targets the original ESP32-WROOM-32 DevKit.
3. Turn the amplifier volume down and switch off the battery/boost supply for USB upload. Plug in one board using a USB data cable, select its port, and click **Upload**. Repeat with the other board using the same sketch and settings.
4. Power both units and wait a few seconds for pairing. Press Unit 1’s call button, wait about half a second after Unit 2 begins blinking, then press Unit 2’s button. With both LEDs solid, speak in both directions and raise the speaker volume gradually. Press either button to hang up.

For wiring, see the [bench guide](docs/BENCH-TESTS.md). Serial Monitor at **115200 baud** shows the board’s startup banner, peer pairing, and call statistics. Press **EN/RESET** to see startup output again. Automatic pairing is enabled with matching defaults on both boards.

## Controls

| LED | Meaning |
| --- | --- |
| Off | Idle |
| Blinking | Calling or ringing. Answer within about ten seconds |
| Solid | Call connected |
| Two quick flashes | Call ended |
| Three quick flashes | Missed, declined, or unanswered call |
| Five quick flashes | Peer unavailable or link lost |

## Documentation

| Guide | What it covers |
| --- | --- |
| [User manual](docs/USER-MANUAL.md) | Buttons, LEDs, and tones |
| [Bring-up and bench tests](docs/BENCH-TESTS.md) | Wiring, audio tuning, and tests for two physical units |
| [Design](docs/DESIGN.md) | Call signalling, wireless audio, and echo control |
| [Verification](docs/VERIFICATION.md) | How to repeat the builds and host tests, and which hardware results are pending |
| [Changelog](docs/CHANGELOG.md) | Changes from the original recorded-message firmware |

[Settings.h](CallMode/Settings.h) contains the pin assignments, pairing options, and audio settings. Start with the defaults. The 25 ms audio variant must be configured on both units.
