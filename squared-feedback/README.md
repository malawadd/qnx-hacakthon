# Squared-heating Hold Position

The controller follows a repeating joint path around the fixed point 8.7 mm from node 73. Every error in these tables is measured against the original node 73 point. The matched reserve controller acquires the original point as the adaptive controller does. It holds that exact posture until a two-second bridge can lead onto the offset orbit using the remaining modeled thermal headroom. In the Windows cold comparison, the first 42,133 physical samples match the adaptive controller byte for byte.

Both plant and controller use the same squared load. The drive model integrates `Ṫ = −α(T − 25) + βτ²/R` with `α = 0.0451`, `β = 1.848`, `R = 0.24404761904761904 Nm` and a 35 °C cap. `R` makes the stationary temperature agree with the absolute-torque model at its sustained rating. The arm uses the published URDF, 1 ms midpoint physics, the 400 Hz command cadence, a 2 rad/s joint-speed cap and a 2.7 Nm effort cap.

## Windows results from a cold start

The released start uses `q = [−0.6, 0.6, 0.6]` rad, zero joint velocity and `[25, 25, 25] °C`. Each 300-second course contributes 300,000 physical ticks and 120,000 native Windows replies. Every course in this table meets the modeled temperature, speed, effort and joint-position constraints.

| Controller, 300 s cold | Whole RMSE | Final-second RMSE | Peak modeled heat | Joint travel | Time within 9 mm | Squared-torque integral |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Direct offset | 10.164338 mm | 8.714833 mm | 34.873592 °C | 636.919444 rad | 298.572 s | 35.391678 Nm²·s |
| Adaptive original-point park | 9.132326 mm | 9.128934 mm | 34.999996 °C | 3.107461 rad | 45.798 s | 36.690955 Nm²·s |
| Matched reserve | 8.821200 mm | 8.714266 mm | 34.995087 °C | 547.971721 rad | 299.208 s | 36.170537 Nm²·s |

The matched reserve reduces whole-course error by 0.311126 mm, or 3.41%, relative to adaptive parking. It adds 544.864260 rad of joint travel and 121.414858 J of absolute mechanical joint work. The bridge leaves 0.004913 °C of fitted thermal margin. The final 60 seconds peak at 34.873623 °C. With the delivered efforts fixed, absolute-law heating peaks at 34.919739 °C. The hardware thermal model identification error reported in the original study was about 1.03 °C. These results measure simulated temperature. [Applied-effort thermal crosscheck](evidence/windows/signed-effort-heat-crosscheck.json) · [Original study](https://doi.org/10.1109/TCST.2026.3721130)

The 60-second finite incumbents below also start cold. The fixed postures are selected for the 60-second heat budget and evaluated from the released pose with their full acquisition included. Each qualifies under the same physical limits.

| Controller, 60 s cold | Whole RMSE | Final-second RMSE | Peak modeled heat | Joint travel |
| --- | ---: | ---: | ---: | ---: |
| Direct offset | 14.601021 mm | 8.710101 mm | 34.227575 °C | 128.542075 rad |
| Adaptive original-point park | 9.145880 mm | 9.128934 mm | 34.997330 °C | 3.107461 rad |
| Matched reserve | 9.256839 mm | 8.717271 mm | 34.995087 °C | 39.707319 rad |
| Fixed posture, full finite model budget | 9.111940 mm | 6.800153 mm | 35.000000 °C | 3.003713 rad |
| Fixed posture, startup temperature reserve | 9.420436 mm | 4.887279 mm | 34.944913 °C | 2.970546 rad |

The stationary search selects 4.202405 mm and 4.887279 mm placements, respectively. The full-budget feedback course uses its thermal reserve before the end and finishes farther from the original point. The extra-preview correction for the finite runs uses a 4 ms internal constraint preview, and the plant still receives commands on the original 2 ms/3 ms cadence. The frozen adaptive 300-second comparator uses the closest steady park, independently recovered numerically at 9.128906 mm. [Bridge selection](evidence/windows/handoff-screen.json) · [Stationary search](evidence/windows/stationary-search.json) · [Comparison](evidence/windows/matched-comparison.json)

## Separate warm Windows check

These two 60-second courses use the same released positions and velocities and warmer initial modeled temperatures `[31, 31, 27] °C`. Both qualify. The initial 25,958 physical samples match exactly. The reserve transition begins at 25.958 s. [Warm matched prefix](evidence/windows/warm-prefix-comparison.json)

| Controller, 60 s warm | Whole RMSE | Final-second RMSE | Peak modeled heat | Joint travel |
| --- | ---: | ---: | ---: | ---: |
| Matched reserve | 10.302053 mm | 8.715788 mm | 34.995092 °C | 74.116450 rad |
| Adaptive original-point park | 10.427649 mm | 9.128934 mm | 34.998805 °C | 3.107460 rad |

## Native QNX cold comparison

The same cold 300-second adaptive and matched-reserve courses ran in that order using rebuilt workers read back from QNX 8.0.0 x86pc. Each worker contributed 120,000 decisions to a synchronized Pinocchio source course. Both courses delivered all 300,000 physics ticks and meet the modeled joint-position, effort, speed and temperature limits. [Adaptive readback](evidence/qnx/qnx-adaptive-static-cold/native-readback.json) · [Matched-reserve readback](evidence/qnx/qnx-matched-reserve-cold/native-readback.json)

| Controller, 300 s cold | Whole RMSE | Final-second RMSE | Peak modeled heat | Joint travel | Time within 9 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| Adaptive original-point park | 9.132326 mm | 9.128934 mm | 34.999996 °C | 3.107461 rad | 45.798 s |
| Matched reserve | 8.821200 mm | 8.714266 mm | 34.995087 °C | 547.971721 rad | 299.208 s |

The exact common opening is 42,133 physical records. The reserve bridge begins at 42.133 s at temperatures `[34.724780, 34.602466, 25.084298] °C`, reaches 1.902508 rad/s and leaves 0.004913 °C of modeled thermal margin. The readbacks give separate native compute and host round-trip measurements. The synchronized plant applies each reply at its scheduled model tick. The QNX adaptive physics tape equals the Windows adaptive tape. The two matched-reserve tapes carry distinct full-precision digests and agree at the precision shown in the tables. [Common opening and bridge](evidence/qnx/native-matched-comparison.json)

## Replay and regrade

From this folder, use Python 3.12 and Pinocchio 4.1.0. Install the Python package named `pin` and fetch the pinned arm. The archived replies drive the source model. The runner checks every regenerated request and compares the complete decompressed physical trace with the original digest.

```sh
python -m pip install pin==4.1.0 numpy
python ../fetch_inputs.py build/upstream
python run.py --case matched-reserve-cold --urdf build/upstream/arm.urdf --tapes evidence/windows/matched-reserve-cold --output build/replay-matched
python regrade.py build/replay-matched build/replay-matched-score.json
```

Select another case from the case index, including `qnx-adaptive-static-cold` and `qnx-matched-reserve-cold` for the measured QNX tapes. Each case has the original compressed requests and replies, source model digest and signed score. A full replay regenerates the raw physical tape locally. `--seconds 5` checks the acquisition prefix. Replay uses the saved replies from the selected runtime. The verified Linux build used Python 3.12.3 and NumPy 1.26.4. It regenerated 456,013 exact requests and 1,140,000 exact physical ticks across the seven Windows cases, and then regraded each full horizon. [Case index](cases.json) · [Standalone verification](verification/signed-portable-windows.json)

Two isolated Linux replays also independently regraded the QNX tapes and exactly regenerated 120,002 wire requests and 300,000 physical records for each native case. [QNX adaptive verification](verification/signed-portable-qnx-adaptive.json) · [QNX matched verification](verification/signed-portable-qnx-matched.json)

## Build a live worker

Fetch upstream inputs once. For QNX, obtain your own QNX SDP 8.0 Windows installation. Set `SDP_ROOT` if it differs from `%USERPROFILE%\qnx800`. For Windows, use Visual Studio C++ Build Tools with `clang-cl`, and set `SQUARE_VCVARS64` to the local x64 environment script if needed. The scripts compile the pinned upstream solver and the provided controller C++ into fresh output directories.

```bat
python ..\fetch_inputs.py build\upstream
build-qnx.cmd build\upstream build\qnx
build-windows.cmd build\upstream build\windows
certutil -hashfile build\qnx\matched-reserve\orbit-control-tcp SHA256
```

The QNX build produces `adaptive-static` and `matched-reserve` workers. The Windows build additionally produces the direct offset worker. For either finite posture choose its case in the live runner and use the `direct-offset` Windows worker. [Recorded binary and source hashes](binary-fingerprints.json) · [Parent study guest setup](../guest-setup.md)

The live runner can take a local process via `--worker`, or a loopback socket via `--port`. For a QNX SSH alias configured as in the parent study, use the locally built binary as follows. Run adaptive first if reproducing the matched native comparison. The runner uses the same cold model arguments for both native courses.

```sh
ssh qnx-lab 'mkdir -p /tmp/hold-position-square'
scp build/qnx/adaptive-static/orbit-control-tcp qnx-lab:/tmp/hold-position-square/adaptive-static
scp build/qnx/matched-reserve/orbit-control-tcp qnx-lab:/tmp/hold-position-square/matched-reserve
ssh qnx-lab 'chmod 700 /tmp/hold-position-square/adaptive-static /tmp/hold-position-square/matched-reserve'
ssh -T qnx-lab 'cat /tmp/hold-position-square/adaptive-static' | sha256sum
ssh -T qnx-lab 'cat /tmp/hold-position-square/matched-reserve' | sha256sum
python run.py --case adaptive-static-cold --urdf build/upstream/arm.urdf --output build/live-adaptive --worker ssh -T qnx-lab /tmp/hold-position-square/adaptive-static --local-replay
python run.py --case matched-reserve-cold --urdf build/upstream/arm.urdf --output build/live-matched --worker ssh -T qnx-lab /tmp/hold-position-square/matched-reserve --local-replay
python regrade.py build/live-adaptive build/live-adaptive-score.json
python regrade.py build/live-matched build/live-matched-score.json
```

Check the two SSH readback hashes against the locally built files and the QNX build fingerprints. A clean SDK rebuild produced both QNX executables byte for byte. The Windows fingerprints identify the binaries used for the recorded trials. Fresh Windows builds reproduced all 456,013 response packets across the seven tapes with freshly measured elapsed-time fields. [Clean build verification](verification/clean-build.json)

These sources and native recording data accompany the original study. The SDK, third-party source downloads and compiled SDK or vendor artifacts are obtained or built locally. [Upstream provenance and licenses](../THIRD-PARTY.md) · [Project license](../LICENSE)
