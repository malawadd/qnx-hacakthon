# Hold Position

A robot can hold its tool still by moving its joints. On one point of the published Keep It Cool arm trajectory, every stationary posture within 3.5 mm eventually exceeds a modeled 35 °C driver limit. An explicit 3.023 s joint cycle holds the exact tip location indefinitely under the authors' fitted driver law. The [manuscript](manuscript.md) gives the proof, the alternate heating-law result, and the finite-mission limitations.

Open [the mission replay](replay/index.html) in a browser. It works offline. Drag the time slider, switch between accuracy, temperature and joint travel, or restart the recorded acquisition. Three trajectories come from five-minute source-Pinocchio missions driven step by step by QNX 8.0.0 x86pc. The released SS-Epi controller supplies the fourth comparison. The [captioned film](film/hold-position.mp4) shows how to interpret the measurements.

The [five-second Gazebo replay](replay/index.html?course=gazebo) shows acquisition from a common paused start in a second physics engine. Compare the released controller and periodic policies, then select joint speed to see when each crossed the 2 rad/s limit. Each trace names its execution platform. [Recorded plant states and controls](gazebo/README.md)

The exact holding result changes under squared driver heating. Allowing a small tool offset gives a stronger guarantee across models. At the adverse calibration a 2.716 s joint cycle keeps the tool within **8.401 mm** of the command. Every stationary posture within **9.10 mm** fails the adverse thermal constraint. The same motion works throughout the fitted coefficient range and for each fixed loss exponent from one to two, starting on the orbit at ambient. [Independent frontier audit](verification/independent-tight-frontier.json) · [Test of 63 exponent and calibration combinations](verification/frontier-power-family.json)

| Same 300 s public cold mission | Periodic hold | Adaptive park | Reserve then move |
|---|---:|---:|---:|
| Full-mission tool RMSE | 2.306 mm | 8.894 mm | 2.305 mm |
| Final-second tool RMSE | 0.140 mm | 9.129 mm | 0.150 mm |
| Highest modeled driver temperature | 34.931805 °C | 34.999998 °C | 34.995637 °C |
| Temperature, speed, torque-clipping violations | 0 | 0 | 0 |
| Total joint travel | 823.027 rad | 3.107 rad | 673.699 rad |

The fixed point comes from the authors' circle and the 300 s duration and 35 °C cap come from their physical experiment. Our robot is simulated in free space. Each recorded mission contains 120,000 actual native torque replies. The thermal identification error on hardware was 1.03 °C. [Published model, physical experiments and authors' controller](https://ddebenedittis.github.io/keep_it_cool_website/)

Two cases chosen in advance by a separate investigator reproduced the fitted-model advantage. Whole-mission tool error was 0.178 versus 8.928 mm on a warm start and 2.326 versus 8.830 mm after a 40 µm target shift. Each pair ran for five minutes on QNX. On the shifted target the moving arm traveled 822.985 rad and parking used 3.113 rad. Parking crossed the 2 rad/s bound by 0.000001337 rad/s for one tick. [Signed warm result](verification/independent-warm/held-warm-native-aggregate.json) · [Signed shifted-target result](verification/independent-transfer/README.md)

In the authors' Gazebo/DART world the native QNX controller scored **4.426 mm** whole-mission RMS error over 60 s. Adaptive parking on Windows scored **8.037 mm** and the published solver scored **38.606 mm**. Each received the same 24,000 decision opportunities. Parking reached the target band sooner and used 3.018 rad of joint travel, compared with 144.109 rad for the periodic controller. Open the [offline fixed-schedule Gazebo replay](replay/index.html?course=synchronous) or [regrade the original physics and wire recordings](gazebo/synchronous/README.md). The [squared-heating study](squared-feedback/README.md) includes the complete native cold comparison. Delaying joint motion gave 8.821 mm versus 9.132 mm for parking over five minutes, at 548 versus 3.1 rad travel. The moving policy lost to a strong stationary controller at 60 s.

The tool load can change which control works best. At this target the unloaded arm cannot remain exactly stationary within the modeled thermal cap. With 100 g at the tip it can. Independent source dynamics confirmed three stationary postures covering the entire 77.381–150.331 g interval at adverse calibration. At a 500 g point load the original periodic motions also exceeded the thermal cap. [Independent stationary-load check](verification/independent-stationary-payload.json) · [Independent moving-load check](verification/independent-point-payload.json)

In a five-minute closed-loop test with a known 100 g tool, a four-second approach to the load-specific posture reached the target and stayed there. Its whole-mission error was 5.663 mm against 99.397 mm for load-matched released SS-Epi. The two arms traveled 3.021 and 809.075 rad. Both five-minute host runs used the original Pinocchio arm. On a separate 60 s course the same stationary controller ran natively on QNX and returned all 24,000 torques. It averaged 12.663 mm including acquisition and reached the holding posture at 4.731 s. [Loaded mission recordings and regrade](verification/payload-cold/README.md)

## Reproduce the published-model feedback loop

The portable runner uses the original URDF, Pinocchio rigid-body dynamics, 1 ms midpoint physics, original frame and recorded native binary protocol. It regenerates the observation sent at every 400 Hz decision and checks it against the archived request before applying the recorded QNX reply. The public tapes preserve the three native development missions. The default 300 s runner refuses to overwrite existing output.

Use a Python 3.12 environment on Linux. The Pinocchio Python distribution is named `pin`. A Windows host can run these commands in a Linux environment. Start in this package folder.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install pin==4.1.0 numpy
python fetch_inputs.py build/upstream
python reproduce.py --urdf build/upstream/arm.urdf --policy direct-phase --tapes evidence/direct-phase --output build/direct.json
python reproduce.py --urdf build/upstream/arm.urdf --policy adaptive-static --tapes evidence/adaptive-static --output build/park.json
python reproduce.py --urdf build/upstream/arm.urdf --policy matched-reserve --tapes evidence/matched-reserve --output build/reserve.json
```

The verified Linux run regenerated all 120,001 requests of the periodic controller and all 120,002 requests of each of the parking and reserve controllers byte for byte. The extra operations inspect the target and configure the parking posture. A 10⁻¹⁰ absolute floating-point tolerance permits explicit cross-platform regrades. The output states whether the run matched byte for byte and gives the largest discrepancy. Use `--seconds 5` for the acquisition prefix. [Recorded public scores](replay/comparison.json)

## Build and run the native controllers

Obtain your own QNX SDP 8.0 Windows x86-64 installation through myQNX and QNX Software Center. This campaign used SDP 8.0.6. Generate an x86-64 guest from the licensed SDK with `mkqnximage`. Set `SDP_ROOT` to your installation folder if it differs from `%USERPROFILE%\qnx800`. The tested guest setup includes authenticated SSH for local development. [Official SDP setup](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html) · [Official image-generation utility](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html) · [Tested Windows software-emulation instructions](guest-setup.md)

In a Windows command prompt in the package folder, run the following. The fetcher checks pinned hashes. Give the build a new directory.

```bat
python fetch_inputs.py build\upstream
build-qnx.cmd build\upstream build\qnx
certutil -hashfile build\qnx\orbit_control SHA256
certutil -hashfile build\qnx\adaptive_control SHA256
certutil -hashfile build\qnx\reserve_control SHA256
```

| Native executable | Reference SHA-256 |
|---|---|
| orbit_control | 45069f9f07af79fc4bad08f84688da35402e0454579a550432e518e945ae1966 |
| adaptive_control | 1d47a90af248e678fb1eb6e61c109e8a1a234598ff1cf734101528c7c8d63817 |
| reserve_control | cc47c6025e6c84b48f711dc2ae8b6624c232ac2c0c2467d41e838b1705efaf5e |
| guard_control | 758762c99e5cd7c276ae245861d5ae931d85f94c1bd8718a66f410aab5ab1d23 |
| handoff_control | 42e3726eca38bfe06de4fcc4db1c0ecb271570fc278b06cc8afa998ba454bd8f |

From the Linux simulation host, configure an SSH host alias `qnx-lab` for your guest. The first three executables run the synchronized courses below. The two delay-aware builds run through the Gazebo field adapter. [Clean five-binary build receipt](verification/five-controller-build.json) The SSH session carries binary requests and replies. Inside QNX, the relay sends each request over a native channel to the control thread. A slow transport increases wall-clock time for this synchronized simulator.

```sh
ssh qnx-lab 'mkdir -p /tmp/hold-position'
scp build/qnx/orbit_control build/qnx/adaptive_control build/qnx/reserve_control qnx-lab:/tmp/hold-position/
ssh qnx-lab 'chmod 700 /tmp/hold-position/orbit_control /tmp/hold-position/adaptive_control /tmp/hold-position/reserve_control && uname -a'
python reproduce.py --urdf build/upstream/arm.urdf --policy direct-phase --seconds 5 --output build/live-five.json --worker ssh -T qnx-lab /tmp/hold-position/orbit_control --local-replay
python reproduce.py --urdf build/upstream/arm.urdf --policy adaptive-static --seconds 300 --output build/live-park.json --worker ssh -T qnx-lab /tmp/hold-position/adaptive_control --local-replay
```

The binary option `--local-replay` selects standard input and output. With `--worker`, fresh feedback from the simulator drives new QNX decisions at every update. With `--tapes`, the program checks the stored observations and uses previously recorded replies. Inspect `serve` and `relay` in [the native controller](native/orbit_control.cpp), the [clock distributions](verification/native-direct-phase-clocks-v1.json), and the [independent three-controller build receipt](verification/independent-rebuild.json) and [clean ZIP audit](verification/independent-v2-package.json).

## Contents and attribution

### Operate the live station

On the simulation host, complete the guest setup and upload the three binaries listed above. Start the local station from this folder. Open the displayed address, select a controller and click **Start mission**. During a run the station reports the simulated arm posture, temperature, joint travel and tool error from fresh QNX torque replies. The separate recorded view can be opened offline.

```sh
python station.py --ssh-host qnx-lab --urdf build/upstream/arm.urdf
```

The station writes a new directory under `build/station` for each run. Its final `score.json` includes every physical tick. A single guest handles one live mission at a time. Both live five-second operator actions were checked against the clean replay. [Station test results](verification/live-station-five-second-pair.jsonl)

### Run the original authors' controller

The [Gazebo field protocol](gazebo/README.md) also runs the released ROS effort interface and grades the motion observed in DART.

The released SS-Epi adapter calls the authors' hierarchical controller at the same 400 Hz on the same source plant, start, target and fitted thermal parameters. The first 5,000 physics states and 2,000 controller calls were reproduced byte for byte from the independent course. The full run takes a `--seconds 300` argument. [Pinned setup and invocation](published-baseline/README.md) · [Acquisition verification](published-baseline/prefix-verification.json) · [Five-minute grade](verification/published-ss-epi-300s.json)

### Check the mathematical certificates

Use Python with NumPy, SciPy and mpmath. Run the following from this folder after fetching the original URDF. Each command requires a fresh output filename. The region checker uses the locally published Fourier coefficients, the URDF inertias and the adverse absolute-torque thermal law. The mixed-occupation checker uses the released candidate storage function. Its threshold is expressed in the archived solver's normalization.

```sh
python proofs/referee/kic_fitted_continuous_thermal.py build/upstream/arm.urdf proofs/inputs/fitted-driver-interval-optimized-v1.json build/continuous.json --substeps 2 4 8
python proofs/thermal_kic/acceleration_audit/exclude_fitted_stationary_disks.py --urdf build/upstream/arm.urdf --nearby proofs/inputs/fitted-driver-near-static-v1.json --output build/static.json
python proofs/combine_target_cells.py build/region-check.json proofs/inputs/region-100um-8tiles-3040ms-32sub-block-v1.jsonl
python proofs/target_region.py build/upstream/arm.urdf build/region.jsonl --radius-um 100 --tiles 8 --period-ms 3040 --substeps 32 --blocked
python proofs/thermal_kic/acceleration_audit/certify_mixed_occupation.py --urdf build/upstream/arm.urdf --screen proofs/inputs/square-cubic-74-v1.jsonl --output build/square74.json --fraction 1.0 --threshold 0.40990 --centered --max-depth 22
python proofs/check_squared_certificates.py proofs/inputs build/upstream/arm.urdf build/squared-inventory.json --stronger-node-43
python proofs/offset_heating.py stationary build/upstream/arm.urdf proofs/inputs/squared-tool-offset-v1.jsonl proofs/inputs/fitted-driver-near-static-v1.json build/offset-static.jsonl
python proofs/offset_heating.py moving build/upstream/arm.urdf proofs/inputs/squared-tool-offset-v1.jsonl proofs/inputs/fitted-driver-near-static-v1.json build/offset-moving.jsonl
python proofs/offset_heating.py stationary build/upstream/arm.urdf proofs/inputs/squared-tool-offset-v1.jsonl proofs/inputs/fitted-driver-near-static-v1.json build/tight-static.jsonl --tight-static
python proofs/offset_heating.py moving build/upstream/arm.urdf proofs/inputs/squared-tool-offset-v1.jsonl proofs/inputs/fitted-driver-near-static-v1.json build/tight-moving.jsonl --substeps 128 --frontier proofs/inputs/robust-offset-frontier-v1.jsonl
python proofs/power_family.py build/upstream/arm.urdf proofs/inputs/robust-offset-frontier-certified-v1.jsonl > build/power-family.json
python proofs/payload_study.py build/upstream/arm.urdf proofs/inputs/robust-offset-frontier-certified-v1.jsonl model/model.json > build/point-load-samples.json
python proofs/payload_certificate.py build/upstream/arm.urdf proofs/inputs/robust-offset-frontier-certified-v1.jsonl model/model.json build/point-load-continuous.json
python proofs/stationary_payload.py build/upstream/arm.urdf model/model.json build/stationary-masses.json --depth 16
python heating_diagnostic.py build/heat-law-tape.json
```

The temperature, speed and travel observations are model outputs. The independent warm comparator used an initial state committed before native execution. The accompanying receipt authenticates the aggregate exported by the reviewer. Run its OpenSSH check from `verification/independent-warm` in a shell supporting input redirection.

```sh
ssh-keygen -Y verify -f allowed-signers -I qnx-outage-arm-referee -n qnx-hold-position-receipt -s projection-receipt.json.sig < projection-receipt.json
sha256sum held-warm-native-aggregate.json
```

Compare the displayed SHA-256 with `artifact_sha256` in the verified receipt. [Warm whole-mission results](verification/independent-warm/held-warm-native-aggregate.json) · [Independent replay sample](verification/independent-clean-replay/sample-provenance.json) · [Original controller comparison](verification/published-ss-epi-300s.json)

### Package contents

The editable paper, original research graphics, binary observation/reply evidence and replay are included alongside the source. The native model, SDK acquisition and upstream solver have separate provenance. [Third-party inputs](THIRD-PARTY.md) · [License for original project material](LICENSE)

## Prepare the Devpost copy after publication

The [English draft](devpost-draft.md) includes the code, evidence and film times. Once the public GitHub repository and YouTube video have their final URLs, substitute those URLs and the complete public commit in the following command. It writes a new Markdown file with clickable video timestamps, commit-pinned source links and a downloadable replay. The helper runs locally.

```sh
python prepare_devpost.py PUBLIC_GITHUB_REPO FULL_PUBLIC_COMMIT PUBLIC_YOUTUBE_VIDEO devpost-public.md
```
