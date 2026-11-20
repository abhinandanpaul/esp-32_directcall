# ESP32 DirectCall user manual

Turn on both units and allow a few seconds for them to find each other. Keep the speaker volume low enough that the microphone does not pick up strong feedback.

| You see | What it means | What to do |
| --- | --- | --- |
| LED off | Ready | Press once to call the other unit |
| Both LEDs blinking twice a second | Outgoing or incoming call | Press the receiving unit to answer. The caller can press again to cancel. The call expires after about ten seconds |
| LED on steadily | Connected | Speak normally. Either unit can press once to hang up |
| Three quick flashes | No answer, declined, or missed call | Wait for idle and call again |
| Five quick flashes | No peer, unreachable peer, or link lost | Check that both units are on and in range, wait for pairing, then try again |
| Two quick flashes | Call ended | The unit is ready for the next call |

A rising tone marks connection, a falling tone marks hang-up, and a short low tone marks a decline or no answer. Periodic ringing audio is off by default. Use a short press and release. Brief presses in the first 400 ms after a change are ignored, so if a press during ringing does nothing, release and press again.

If you hear echo or a whistle, lower the amplifier knob and point the speaker away from the microphone. If one unit reboots during a call, wait for the other unit to return to idle and allow a few seconds for pairing before calling again.
