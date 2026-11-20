# Changes from walkie_talkie.ino

## ESP32 DirectCall GitHub release

- Honor a cancel during a simultaneous call even if the sender still knows only its outgoing call ID.
- Apply the link timeout before processing late packets so an expired call cannot resume.
- Check transmit queue age after dequeueing to keep freshly queued frames eligible when tasks switch across a clock tick.
- Add regression tests for simultaneous-call cancellation and link expiry, plus the build photo gallery and setup guide.

The baseline was the original `walkie_talkie.ino` (SHA-256 `52e7bd0e3adfd1fe9a5d8f7ac309881fc1e176e56d64867a659ebf4c4b6905fb`). That build reproduced the Arduino `bitSet` macro conflict on core 3.3.10.

| Finding in the base | Change |
| --- | --- |
| The one-argument bitmap helper `bitSet(i)` collided with Arduino's `bitSet(value, bit)` at its definition and call site | Removed the message bitmap. Portable call/jitter code uses named methods and ESP32 glue uses `wt`-prefixed helpers |
| The ESP-NOW callback checked only the overall frame bounds. AUDIO relied on the header's claimed payload size, and DELIVERED read four data bytes without a length check | Enforce actual and declared length equality, exact opcode formats and ADPCM header bounds before enqueueing. Validate pair ID, MAC and boot token before session dispatch |
| Duplicate START reset received message progress. BUSY and delivery receipts could affect unintended operations after an 8-bit ID wrapped | Use stable 32-bit call IDs, idempotent handlers, matching ACKs, a per-boot request watermark and stale-call rejection |
| Per-send waits of up to 80 ms created backlog. An old callback could satisfy a later send after a timeout. Five local failures could abort the stream | One in-flight frame, asynchronously observed completion, control priority, expired-audio drop, bounded audio queue and 2 s end-to-end timeout |
| Several `volatile` flags and the two sides of the DAC ring were shared without a complete synchronization contract. UI tones and the playback task could both write to the ring | Use a single signalling/UI owner, a single DAC producer, acquire/release indices, fixed-size RTOS queues and short critical sections where needed |
| Tones and drain waits blocked the UI and could delay button handling | Schedule tone requests and mix them in the playout task |
| Some queue and task creation results were ignored. An I2S setup failure logged an error but allowed startup to continue | Static queues and task stacks, boot checks and visible fatal-init indication |
| The message buffer could consume about 80 KiB. Capture stopped after a finite recording | Remove the recording buffer and time limit. Use continuous per-call DMA capture and fixed live-audio buffers |
| Missing blocks relied on reading a message bitmap during later playback | Use a DAC-clocked sequence-tagged window with up to three concealment blocks, re-prefill and a drift crossfade |
| The old AGC gate disabled boost below threshold but did not actually attenuate low-level input. Its gain could amplify acoustic feedback | Apply a smoothed gate, freeze gain during far-end activity, add the voice-switched echo controller and retain a bypass diagnostic |
| DAC safety relied on the producer's scaling and there was no fault count | A shared limiter covers voice and tones, with an independent ISR clamp and cumulative fault counter |
| Min/max microphone plotting wrote every DMA chunk directly | Retain the serial plot data at about 12.5 rows/s, with a UART capacity check |

Kept the GPIOs, 16 kHz 32-bit left-slot legacy I2S, nominal 64 ms call-start discard, 49-tap/3.3 kHz FIR, original self-contained IMA ADPCM blocks, default 50 ms framing, Wi-Fi station mode with power save off, HELLO discovery, 8 kHz timer-driven RTC DAC1 and the 10-count DAC limit. The new control/wire protocol requires the new sketch on both units.
