# Native terminal recording

At 01:11 in the captioned film, the display shows a terminal monitor recorded while a QNX 8.0.0 x86pc process was controlling the source arm. The host sampled newly arriving native requests and replies during the 300 s squared-heating adaptive-parking mission. The monitor retained four samples spanning 53 seconds of wall time. The film presents the start of that terminal recording. The plant is simulated and the controller ran on the emulated QNX guest.

The [terminal cast](native-monitor.cast) preserves the sequence and wall offsets. The [provenance](provenance.json) binds each sample to the native binary, exact observation bytes and exact torque reply. The [verification](verified.json) checked those bytes and the rendered numerals against the full completed tape. From the public repository root, reproduce that check with Python 3.10 or newer.

```sh
python film/verify_terminal.py film/native-monitor squared-feedback/evidence/qnx/qnx-adaptive-static-cold
```
