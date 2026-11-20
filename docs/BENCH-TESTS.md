# Two-unit bring-up and acceptance tests

## Wiring and first power-up

1. With power off, check GPIO32 → INMP441 SCK, GPIO33 → WS, GPIO34 ← SD, INMP441 VDD → 3.3 V, and L/R → GND. Check GPIO25 → PAM8403 left input with a shared ground. The speaker goes across LOUT+ and LOUT−. Both speaker terminals are driven. GPIO27 goes to GND through the button and GPIO4 goes to the LED through its series resistor. Confirm the module's input is AC-coupled. [Diodes PAM8403 datasheet and guide](https://www.diodes.com/part/view/PAM8403)
2. Verify the MT3608 output is 5.0 V before connecting the load. Start the amplifier knobs at minimum. Switch off the external boost supply while using ordinary USB power for upload. For full-current testing, use one known power source per unit and a suitable data-only or isolating serial setup if needed. Measure the loaded 5 V rail and current during simultaneous speech and tones. Use about **600 mA per unit on its 5 V rail** as the brief's ceiling, and record the rail at which the reading was taken. Battery-side current can be higher because of boost conversion.
3. Upload the same sketch to each board. With Serial Monitor at 115200 baud, confirm output like the example below. A continuous rapid LED blink indicates an initialization failure. An unplugged peer produces five flashes after the local user attempts a call.
4. Place the units apart and aim each speaker away from its own microphone. With a call connected, raise each knob only as far as needed. Stop and lower gain if the units squeal, reset, or the level exceeds the electrical checks below.

```text
CallMode ESP32 xx:xx:xx:xx:xx:xx pair=1 channel=1 block=50ms DAC=128+/-10 heap=...
Commands c call, e end/cancel, d debug, s statistics, b echo bypass
Paired with yy:yy:yy:yy:yy:yy
IN_CALL tx/s=... rx/s=... PLC-loss=... jb=... one-way~... DACclamp=0 ... echo=...
```

The figures shown during a call are live. The `jb` values are min/average/max buffered blocks sampled at playout decisions over the report interval. `PLC-loss` estimates the share of decoded or concealed audio slots that were concealed. It can include clock correction and excludes re-prefill silence. `DACund` counts ring starvation episodes and `rebuf` counts jitter re-prefills. `dropTx`, `dropRx`, `late`, `dup` and `drift` help identify the cause. `heap` is current/minimum and `stackB` gives the minimum remaining stack bytes for capture, playback, sender and Arduino loop, in that order.

## Tuning

- **Jitter.** Start at 400 samples and three blocks. Raise `JB_TARGET_BLOCKS` from 3 to 4 if clean speech has repeated dropouts and the log confirms low jitter depth, then remeasure latency. Use 200 samples on both units for 25 ms packets if delay is too high and the RF link supports 40 packets/s in each direction. For each configuration, rerun tests 6, 9 and 14. Affected link and buffer timings scale with `BLOCK_MS`.
- **Microphone.** Temporarily enable `DEBUG_MIC_PLOT` and use Serial Plotter at 115200. Confirm the extrema respond to local speech and show headroom below ±32,767. Increase `MIC_SHIFT` by one for a hot microphone or lower `AGC_MAX_GAIN` for a noisy room. Restore the normal plot setting for call diagnostics.
- **Echo.** Let one side speak continuously with the other room quiet. In the quiet room, read `near`, `far`, `coupling` and `echo`. If echo is classified as DOUBLE_TALK, first reduce the quiet unit's amplifier knob. If needed, start the coupling ratio near its measured `near/far` value and retest. Set `ECHO_FAR_GATE` above idle far noise and below ordinary playback. Set `ECHO_NEAR_GATE` above ambient mic noise. If real interruptions are missed, lower `ECHO_DOUBLE_RATIO` or `ECHO_DOUBLE_OFFSET` slightly and repeat the far-only comparison. If pure echo still triggers interruptions, raise one margin or reduce the knob. Change one parameter at a time.
- **Gain.** Use `PLAY_REF` or a smaller `DAC_LIMIT` for a softer output. Use the physical knob to meet the measured speaker limit. `b` temporarily toggles echo processing for a repeatable A/B test. Restore the normal setting afterward.
- **Experimental NLMS.** Before enabling it, record default CPU, stack, underrun and echo baselines. Use 128 taps first. Calibrate `NLMS_DELAY_MS` with a repeatable burst and select the value that gives the lowest returned echo at the same volume. Adopt NLMS only if echo improves and the worst sustained core-1 budget remains below 60%, with positive stack margin and no new DAC starvation. Leave it disabled for initial bring-up.

## Acceptance procedure

Run control tests in both directions where applicable. Keep a serial log for each unit and note settings, distance, supply and amp knob position. Initial hardware status for all rows is **pending**.

| # | Procedure | Pass criterion |
| --- | --- | --- |
| 1 | With both units paired, press Unit 1 and leave Unit 2 alone | Both LEDs blink at 2 Hz for about ten seconds, show the three-flash no-answer/missed pattern and return to idle |
| 2 | Press Unit 1. After the first half-second of ringing, press Unit 2. Count out loud in both directions | Solid LEDs, rising tones and intelligible two-way audio within about one second of answer |
| 3 | Hang up on one board. Repeat and hang up on the other | Both stop streaming within one second. LED shows two flashes and speakers play the falling tone |
| 4 | Press the caller again during ringing after the 400 ms guard | Both exit ringing. The receiver shows three missed-call flashes |
| 5 | Press both buttons as nearly simultaneously as possible. Repeat at least 10 times | Both connect to the same call with no stall. A clearly later press on the ringing side acts as an ordinary answer after the guard |
| 6 | Compile both units with `TEST_RX_LOSS_PERCENT` = 10, then 20. Run three answered calls at each setting, with one call lasting at least five minutes. Restore 0 afterward | `sim` and `plc` rise, gaps are concealed and simultaneous speech remains usable. No crash or spontaneous disconnect |
| 7 | Power off one unit during speech and time the other unit's LED | The survivor exits within roughly three seconds and gives five flashes |
| 8 | Reboot one unit during a call. Wait for the survivor to become idle and for HELLO discovery, then call again | A new call answers normally. Allow up to five seconds after the reboot for timeout and discovery |
| 9 | Hold a 30-minute default call and speak periodically. For explicit drift evidence, extend to two hours if possible | No crash or growing heap loss after warm-up. Jitter stays bounded and recovers after gaps. `DACund` and `rebuf` remain steady on a clean link. Verify a stable stack margin and a core-1 budget below 60% |
| 10 | Hold each button for several seconds, release and quickly repress during state transitions, and repeat with a bouncing input | One action per debounced press. Presses during the guard have no effect. A released button can act again after the guard |
| 11 | Cold-start Unit 1 first, then Unit 2 first, and finally both together. Repeat three times each | Each serial monitor prints the other's MAC and a call can be made in either direction |
| 12 | Run the echo comparison below, then speak concurrently from both ends | At least 15 dB median reduction of correlated returned echo in FAR_ONLY versus bypass at the same source level and knob setting. Each speaker remains understandable during double-talk |
| 13 | Run all call tones and drive louder-than-normal speech on both units. Check GPIO25 and amplifier output as described below | `DACclamp=0` throughout. DAC is centered at idle and the output tracks the intended code window. Sustained differential audio RMS is at or below 2.0 V across 8 Ω (0.5 W), with 1.8 V as a practical setup target |
| 14 | Record at least 20 near-mic and far-speaker bursts simultaneously using the procedure below | Report median, 95th percentile and maximum. Target 95th percentile ≤250 ms on a clean default link |

### Measurement setup

- **Echo.** Separate the units acoustically so the playback source cannot directly reach the source-side measurement mic. Play a repeatable speech clip toward Unit 1's microphone with Unit 2's room silent. Record the sound from Unit 1's speaker in two passes while toggling `b` only on Unit 2. Keep the volume and geometry fixed. Compare RMS of the delayed, source-correlated component over matched speech segments. Report `20 log10(RMS_bypass / RMS_enabled)` in dB. Repeat with live double-talk and listen for interruptions getting through.
- **Speaker safety.** Probe GPIO25 against circuit ground to observe midpoint and the output swing. Establish the board's DAC volts per code at the operating point before translating a scope reading to counts. Use a suitable audio-band filtered differential measurement across the PAM8403 speaker terminals. The raw PWM waveform contains switching energy and a grounded probe clip belongs on circuit ground, never on either speaker terminal. Compute speaker power with `V_rms² / 8 Ω`. Compare against the 0.5 W rating and record the peak current on the 5 V rail.
- **Latency.** Record two channels on the same time base. Channel 1 is a measurement microphone by the source unit's microphone. Channel 2 is another by the far speaker. Isolate the units acoustically and play twenty short, repeatable speech-like transients. Use cross-correlation or onset differences on the recordings. Run after the call has settled, and report both directions with the codec block length and jitter target.
