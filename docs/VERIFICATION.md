# Verification and self-review

## Build

The default sketch compiled and linked with Arduino CLI **1.2.0** and Arduino-ESP32 **3.3.10** for **ESP32 Dev Module**, 240 MHz CPU, 4 MB DIO flash at 80 MHz and the default partition scheme. The two compiler warnings come from the legacy I2S and ADC headers. The build reported **951,320 bytes** of application storage (72% of the app partition) and **84,128 bytes** of global/static data (25% of the Arduino-reported budget). [Arduino-ESP32 3.3.10 release](https://github.com/espressif/arduino-esp32/releases/tag/3.3.10)

```sh
arduino-cli compile --fqbn esp32:esp32:esp32:CPUFreq=240,FlashSize=4M,FlashMode=dio,FlashFreq=80,PartitionScheme=default --warnings all CallMode
```

The optional 25 ms build with 256-tap NLMS also compiled and linked on 3.3.10. It used 953,396 bytes of application storage and 83,288 bytes of global/static data. To reproduce it, set `BLOCK_SAMPLES = 200`, `AEC_NLMS_ENABLE = true`, and `NLMS_TAPS = 256` in a test copy of the sketch before repeating the command. The default uses 50 ms blocks with experimental NLMS disabled. Core 2.0.17 remains unverified.

## Host tests

Both block lengths passed with GCC 13.3, C++11, warnings as errors, AddressSanitizer and UndefinedBehaviorSanitizer. The 25 ms host variant also enabled the experimental 256-tap NLMS path. The test exercises the shipped portable code with a fake clock and stub radio.

```sh
g++ -std=c++11 -O1 -g -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined tests/logic_tests.cpp -o logic_tests
./logic_tests
```

| Host check | Result |
| --- | --- |
| Packet validation | Passed bad lengths, unknown types, wrong pair/version, incompatible block length, invalid ADPCM and invalid ACK/alternate fields |
| Calls and control | Passed no peer, all four states, accept retry, decline, cancel, stale control, exact timers across wrap, ACK cutoff, three END attempts, simultaneous calls with one request lost, equal call IDs, cancellation before both units learn the same call ID, keepalive, late media after link expiry, and reset bookkeeping |
| Debounce | Passed bounce, hold, re-press and 40 ms edge detection across time wrap. Passed the 400 ms transition guard |
| Jitter | Passed sequence wrap, reorder, duplicates, late packets, drift with a missing head, three concealments and re-prefill |
| DSP/safety | Passed independent ADPCM decoding, symmetric unity-DC FIR taps, both stated FIR response points, speech-switch thresholds, gain recovery and sampled limiting from −1,000,000 to +1,000,000 PCM counts |
| Optional NLMS | Converged on a simulated linear echo and passed the 25 ms host suite |

### Two-hour virtual-clock runs

| Block | Sender offset | Simulated loss | Sent | Decoded | Concealed | Drift skips | Re-prefills | Peak depth |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 50 ms | +40 ppm | 0% | 144,005 | 143,998 | 0 | 3 | 0 | 6 |
| 50 ms | −40 ppm | 0% | 143,994 | 143,994 | 3 | 0 | 0 | 3 |
| 50 ms | +40 ppm | 20% | 144,005 | 115,443 | 28,360 | 46 | 185 | 6 |
| 25 ms | +40 ppm | 0% | 288,011 | 287,998 | 0 | 9 | 0 | 6 |
| 25 ms | −40 ppm | 0% | 287,988 | 287,988 | 9 | 0 | 0 | 3 |
| 25 ms | +40 ppm | 20% | 288,011 | 230,643 | 56,944 | 92 | 391 | 6 |

The loss tests used deterministic random draws and no physical radio. Re-prefills during 20% loss represent silence followed by recovery after consecutive gaps. Counts cover one stream per run.

## Self-review

| Checklist item | Review |
| --- | --- |
| Function declarations and type order | Custom types precede explicit declarations. The Arduino preprocessor generated only setup/loop prototypes |
| Arduino macro collisions | Confirmed the base's `bitSet` failure, removed the bitmap path and compiled the replacement against the same core |
| Sequence and time wrap | Uses unsigned elapsed time, modular 16-bit audio sequence arithmetic and bounded tagged-window indexing |
| DAC and timer | One producer and one ISR reader. Voice and tones use `tanh` and the same clamp. The ISR independently clamps before writing the RTC DAC1 register and counts rejected values. Midpoint at idle. Checked that the shipped ISR and its literals/data are in internal RAM and its 64 reachable instructions contain no calls |
| Callbacks | RX validates and enqueues without a blocking wait. TX callback writes completion. Sender keeps one in-flight frame. The link timeout owns failure detection |
| Buffers and stack | Queues and worker stacks use static storage. Setup checks the hardware, queues and task handles. Runtime logging exposes current/minimum heap and four stack watermarks |
| State coverage | The host tests exercise the four states, retry and timeout paths. LED/tone timing and over-the-air pairing are covered by the bench procedure |
| Bench status | Windows enumerated Bluetooth serial ports only. Flashing, audible full-duplex and echo, current, speaker output, mouth-to-ear delay, CPU/stack usage and the on-device soak are pending the two physical units |

Record hardware results against the criteria in [Bench tests](BENCH-TESTS.md). The latency budget and CPU allowance in [Design](DESIGN.md) are estimates.
