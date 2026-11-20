# ESP32 DirectCall firmware design

## Assumptions

- A two-unit pair uses original dual-core ESP32-WROOM-32 DevKits at 240 MHz, Arduino-ESP32 3.3.10, no PSRAM, matching pair ID/channel/codec settings, and the existing wiring.
- In automatic pairing, the first compatible MAC learned in a boot becomes the peer. Give nearby pairs different IDs or configure both known MACs in `Settings.h`.
- Call mode replaces stored messages. Maximum transmit power, ring beeps, synthetic packet loss and NLMS are all disabled by default.
- Timing and CPU figures below are estimates until measured on the actual units. Host test results are in [Verification](VERIFICATION.md).

## Call state machine

The GPIO27 button is active low. A 40 ms debounced falling edge acts once. Every state change starts a 400 ms guard, which consumes presses during that interval. A held button must be released before another press can act. The receiver starts its own ten-second timer on the first accepted request.

| State | Event | Action and next state |
| --- | --- | --- |
| IDLE | Press, compatible peer seen | Send and retry CALL_REQ, blink at 2 Hz, enter CALLING |
| IDLE | Press, no peer seen | Five flashes, stay IDLE |
| IDLE | Fresh CALL_REQ | Send CALL_REQ_ACK, blink at 2 Hz, enter RINGING |
| CALLING | Matching CALL_REQ_ACK | Stop request retries, keep waiting for answer |
| CALLING | Matching CALL_ACCEPT | ACK, sound rising tone, start audio, enter IN_CALL |
| CALLING | CALL_DECLINE | ACK, show three flashes and low tone, enter IDLE |
| CALLING | Ten seconds elapse | Send CALL_CANCEL, show three flashes and low tone, enter IDLE |
| CALLING | Press | Send CALL_CANCEL, enter IDLE |
| CALLING | Fresh competing CALL_REQ | ACK and send CALL_ACCEPT. Lower STA MAC owns the session ID. Enter IN_CALL |
| CALLING | Request retries exhausted | Five flashes, send CALL_CANCEL in case only ACKs were lost, enter IDLE |
| RINGING | Press after guard and before deadline | Send and retry CALL_ACCEPT, sound rising tone, start audio, enter IN_CALL |
| RINGING | Ten seconds elapse | Send CALL_DECLINE, show three flashes and low tone, enter IDLE |
| RINGING | CALL_CANCEL or matching terminal frame | ACK, show three missed-call flashes, enter IDLE |
| IN_CALL | Press | Stop live audio locally, send three CALL_END copies, two flashes and falling tone, enter IDLE |
| IN_CALL | CALL_END | ACK, stop audio, two flashes and falling tone, enter IDLE |
| IN_CALL | Late matching CALL_CANCEL or CALL_DECLINE | Resolve answer-versus-timeout race by closing with the end pattern |
| IN_CALL | Two seconds without a valid matching call frame | Fade output, show five flashes, enter IDLE |
| Any | Duplicate or stale control | Preserve state. Reissue applicable ACKs |
| Outside IN_CALL | AUDIO | Discard |

An alternate ID in a simultaneous-call ACCEPT lets the high-MAC unit converge even if it never receives the low-MAC unit's initial request. A matching terminal control may arrive before a retried request. Recent closed IDs and a per-boot request high-water mark fence delayed requests. Press protection also applies to the serial call and end commands.

## Wire format

| Byte offset | Field | Encoding |
| --- | --- | --- |
| 0 | Type | Unsigned 8-bit opcode |
| 1 | Version | 1 |
| 2 | Pair | `PAIR_ID` in every frame |
| 3 | Payload length | Exact number of bytes after the header |
| 4–7 | Call ID | 32-bit little-endian. The caller increments from a random seed and skips zero. HELLO uses zero |
| 8–11 | Boot token | Nonzero 32-bit little-endian random value from the sending unit |
| 12–13 | Sequence or opcode | 16-bit little-endian. Interpretation depends on packet type |
| 14 onward | Payload | At most 204 bytes in the default build |

| Opcode | Packet | Sequence field and payload |
| --- | --- | --- |
| 1 | HELLO | Sequence field is samples per audio block. Payload is `W`, `T`, pair ID. Broadcast on boot and every two seconds |
| 2 | CALL_REQ | Zero sequence, empty payload |
| 3 | CALL_REQ_ACK | Zero sequence, empty payload |
| 4 | CALL_ACCEPT | Zero sequence, four-byte alternate caller ID for simultaneous calls. Zero for an ordinary answer |
| 5 | CALL_DECLINE | Zero sequence, empty payload |
| 6 | CALL_CANCEL | Zero sequence, empty payload |
| 7 | CALL_END | Zero sequence, empty payload |
| 8 | AUDIO | Modular 16-bit block sequence and one independently decodable IMA ADPCM block |
| 9 | PING | Zero sequence, empty payload. Sent every 500 ms during a call |
| 10 | CTRL_ACK | Sequence field is the opcode for ACCEPT, DECLINE, CANCEL or END. Empty payload |

The maximum frame is 218 bytes at 50 ms or 118 bytes at 25 ms. Non-HELLO frames use unicast to the paired station. The receiver checks the exact length, version, pair, structure, sender MAC and boot token. Six attempts are scheduled for request, accept, decline and cancel at 120 ms spacing, including the initial attempt. A matching application ACK stops retries. END schedules three attempts even after its ACK. ESP-NOW's send callback reports MAC-layer delivery. The application ACK confirms that the remote firmware handled the control packet. [Espressif ESP-NOW API](https://docs.espressif.com/projects/esp-idf/en/v5.5.4/esp32/api-reference/network/esp_now.html)

## Audio path

1. The INMP441 supplies signed 32-bit left-slot samples at 16 kHz. The capture task discards 1,024 samples when a call starts. It shifts the I2S word by 11 bits and applies the original high-pass equation, `y = x - x1 + 0.96*y1`. The near-end echo detector sees that signal before AGC.
2. A gated, slow-release AGC targets 3,000 mean-absolute PCM counts, with up to 10× gain. A normalized Hamming-windowed sinc at 3.3 kHz runs on alternate samples. The 49 taps give a 24-input-sample group delay of 1.5 ms. The measured host filter response is −6.01 dB at 3.3 kHz and −49.21 dB at 3.84 kHz.
3. IMA ADPCM emits 400 samples per 204-byte block by default. The header holds the signed starting predictor in little-endian order, 0–88 step index and one reserved zero byte. Nibbles are low-first. A 200-sample build uses 104-byte blocks. The four-slot audio TX queue drops the oldest on overflow and discards blocks older than one block interval plus 10 ms.
4. The jitter buffer has 16 sequence-tagged slots and starts after three distinct blocks by default. It accepts short reordering, ignores duplicate and late frames, and checks the modular window at 65,536 wrap. At more than five buffered blocks it walks past gaps, skips the oldest available block and crossfades over 5 ms. A missing block reuses the last good block at one-half, one-quarter and one-eighth amplitude on consecutive misses. At zero depth, one concealment interval holds the expected sequence to let a slightly slow clock catch up. Continued starvation fades to midpoint and triggers re-prefill.
5. The 8 kHz hardware timer is the playback clock. A 512-byte physical ring preserves the original geometry, while a low watermark limits queued audio to about 96 samples or 12 ms. A larger backing array leaves index margin without adding queued delay. One task mixes audio and tones, removes the mixed waveform's DC component, applies `tanh`, and clamps and rounds around code 128. The ISR clamps again before writing the RTC DAC1 register. Voice fades in and out over about 20 ms. Idle uses code 128, the DAC's physical midscale bias.

Hardware pins are GPIO32 SCK, GPIO33 WS, GPIO34 mic data, GPIO25 DAC1, GPIO27 button and GPIO4 LED. The INMP441 uses 3.3 V and the left slot. DAC1 feeds the PAM8403 left input. The 8 Ω, 0.5 W speaker connects across the left differential output. With the default setting the DAC code stays in 118–138. The code limit and the amplifier knob both matter when setting the speaker level. [Diodes PAM8403 product and datasheet](https://www.diodes.com/part/view/PAM8403)

## One-way latency budget

| Stage | Nominal | Clean-link planning allowance |
| --- | ---: | ---: |
| Packetization and sample position within decoded block | 50 ms | 50 ms |
| Legacy I2S DMA completion | 8 ms | 16 ms |
| FIR group delay | 1.5 ms | 1.5 ms |
| Radio and sender scheduling | 8 ms | 20 ms |
| Two blocks of additional jitter prefill | 100 ms | 100 ms |
| DAC ring | 12 ms | 12 ms |
| Supervisor and receive scheduling | 2 ms | 4 ms |
| **Total** | **181.5 ms** | **203.5 ms** |

Packetization uses a whole block in the budget because samples near the block start wait longer to transmit while later samples play farther into the decoded block. Lost packets, queue stalls and re-prefill can extend the delay. The first audio after accept also includes mic settling. The `one-way~` serial field estimates steady delay from the observed buffer depth and excludes RF measurements and mic settling.

## Echo control

The suppressor follows smoothed near- and far-end magnitude. Far level comes from decoded audio and local tones after speaker gain, ahead of the DAC ring by at most about 12 ms. When far audio is active, AGC and its noise gate hold their previous gains. During FAR_ONLY the estimator tracks the near/far ratio with a 1.5 s time constant. DOUBLE_TALK requires the near envelope to exceed both the near gate and estimated echo by the configured margin.

| Mode | TX gain | RX gain |
| --- | ---: | ---: |
| IDLE or NEAR_ONLY | 1 | 1 |
| FAR_ONLY | 0.063, approximately −24 dB | 1 |
| DOUBLE_TALK | 0.447, approximately −7 dB | 0.447, approximately −7 dB |

| Setting | Default | Unit or role |
| --- | ---: | --- |
| `ECHO_FAR_GATE` | 180 | decoded PCM envelope counts |
| `ECHO_NEAR_GATE` | 120 | pre-AGC shifted mic counts |
| `ECHO_COUPLING_START` | 0.20 | near/far ratio |
| `ECHO_COUPLING_MIN` / `MAX` | 0.01 / 20 | learning bounds |
| `ECHO_DOUBLE_RATIO` / `OFFSET` | 2.2 / 180 | multiplier and extra mic counts above predicted echo |
| `ECHO_ATTACK_MS` / `RELEASE_MS` | 5 / 50 | envelope and gain time constants |
| `ECHO_HANG_MS` / `LEARN_MS` | 200 / 1500 | far-active hold and coupling learning |

Serial `b` bypasses echo processing for comparison while retaining the capture filter and the DAC safety path. Experimental `AEC_NLMS_ENABLE` fits 128 taps by default, with 256 supported. It reads the exact post-clamp codes written by the ISR, timestamped against the DAC clock. Capture estimates the I2S sample time from DMA completion, compensates the FIR delay and applies `NLMS_DELAY_MS` for the remaining path. The tap weights adapt only in FAR_ONLY. The DAC reference already includes the DAC ring delay. DMA phase error, the 8-bit DAC, class-D behavior and speaker clipping limit the accuracy of a linear canceller. Perfect echo removal cannot be guaranteed. Lower the PAM8403 knob and orient the speaker away from the microphone to reduce coupling.

## Scheduling and budgets

| Work | Core, priority | Stack allowance | Estimated core-1 time |
| --- | --- | ---: | ---: |
| I2S capture, HP, AGC, FIR, echo switch and encode | 1, 5 | 6,144 B | 5–14% |
| Jitter, decode, PLC, mixing and DAC refill | 1, 5 | 6,144 B | 3–10% |
| ESP-NOW submission | 1, 4 | 4,096 B | 1–4% |
| Receive dispatch, control timers, UI and serial | Arduino loop, 1, 1 | 8,192 B Arduino default | 1–5% |
| DAC interrupt | 1, hardware interrupt | ISR stack | 1–4% |
| Wi-Fi RX/TX callbacks and stack | ESP-IDF Wi-Fi task on core 0 | SDK-managed | Core 0 |

Default engineering allowance totals 11–37% of one 240 MHz core. The FIR uses 392,000 multiply-adds per second, IMA uses 16,000 combined encodes/decodes per second, and the limiter runs at most 8,000 times per second. The NLMS inner loops add about 2.05 million tap iterations per second during far-only speech at 128 taps. At a provisional 15–35 cycles per tap iteration that is about 13–30% of one core. Leave NLMS disabled unless the bench measurement confirms enough headroom. The diagnostic `work%` columns time capture, playout and send work and can include preemption. They exclude most scheduler and ISR time.

| Static application allocation | Default approximate size |
| --- | ---: |
| Capture, play and send stacks | 16 KiB combined |
| Four FreeRTOS packet queues and four audio TX slots | 11 KiB plus queue control records |
| Sixteen jitter slots, capture/play PCM and FIR state | 6 KiB |
| DAC ring, logs, call state and other globals | 2 KiB |
| Legacy I2S DMA storage, allocated by the driver at boot | 6 KiB plus descriptors and driver state |

The sender polls completion without blocking capture or playout. It gives signalling priority and uses one outstanding ESP-NOW send to preserve callback association. On `ESP_ERR_ESPNOW_NO_MEM` it waits 5 ms before submitting a fresher frame. The three RTOS workers use static stacks and queues, and boot checks driver and task initialization. The firmware does not explicitly allocate per-call buffers. Wi-Fi uses SDK-managed buffers. Stack watermark reporting uses ESP-IDF's byte units. [ESP-IDF RAM usage guide](https://docs.espressif.com/projects/esp-idf/en/v5.5.2/esp32/api-guides/performance/ram-usage.html)

## Risks to check on the bench

| Risk | Observable check or mitigation |
| --- | --- |
| Echo and feedback | Start at minimum volume, measure returned speech in FAR_ONLY, then test simultaneous speech |
| Delay vs burst loss | Check depth and PLC logs, run artificial loss, measure acoustic delay, compare 25 ms blocks if needed |
| Radio stall | A delayed callback is counted and audio backlog is bounded. If the SDK permanently stops issuing callbacks, reset the affected unit. The peer exits on its link timeout |
| Reboot while linked | New boot traffic is accepted for a new call once the surviving unit returns to idle and discovers the rebooted peer |
| Analog power and speaker loading | Verify 5 V rail, current, amplifier input coupling, differential speaker wiring and measured speaker power. A digital clamp alone cannot validate the amplifier knob setting |
| Shared airspace | Pair IDs reduce accidental cross-pair selection. ESP-NOW application frames are unencrypted in this build. Encryption is a possible future extension |
