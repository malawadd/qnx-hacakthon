# Known 100 g payload, stationary holding after acquisition

The frozen [protocol](protocol.json) uses the published arm and a known 0.1 kg point mass centered at the published EE frame. It fixes node 73, the first exact adverse stationary witness, the common cold start, the fitted absolute-effort heating law, and the original 1 ms Pinocchio plant with alternating 3 and 2 ms effort applications. The treatment approaches the prior certified posture along a fixed four-second rest-to-rest joint quintic and then holds it. The load-matched comparator uses the unchanged released fitted SS-Epi callback with the same loaded rigid-body terms and applied-effort heat.

The result applies to the specified simulated arm, load and model. The pose update, torque clamp and complete startup are included in the recorded course. Both controllers know the load, and the stationary entry also uses the prior exact joint witness for this fixed tip.

Stationary holding after acquisition entered and stayed inside the 3.5 mm target disk from 3.432 s. It captured the stationary joint posture at 4.731 s and had zero sampled speed, effort, joint or thermal violations throughout both scored horizons. The independently replayed model was Pinocchio 4.1.0. The 100 g stationary witness has a modeled asymptotic peak of 34.820171 °C.

| Course | Horizon (s) | Whole / final-second RMS (mm) | Peak speed (rad/s) | Peak applied effort (N·m) | Peak heat (°C) | Joint travel (rad) | Integrated absolute effort (N·m·s) | Absolute mechanical work (J) | Overspeed ticks |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Stationary holding after acquisition | 60 | 12.663 / <0.001 | 0.632 | 0.704 | 34.293 | 3.021 | 39.588 | 0.596 | 0 |
| Load-matched released fitted SS-Epi | 60 | 67.324 / 93.944 | 3.911 | 2.069 | 35.000 | 99.568 | 38.118 | 21.865 | 2,628 |
| Stationary holding after acquisition | 300 | 5.663 / <0.001 | 0.632 | 0.704 | 34.820 | 3.021 | 196.057 | 0.596 | 0 |
| Load-matched released fitted SS-Epi | 300 | 99.397 / 83.149 | 4.918 | 2.069 | 35.000 | 809.075 | 182.916 | 163.485 | 17,685 |

Each independent record charges all travel from the common cold start and reports absolute effort and work separately. Absolute mechanical work integrates the sum of each motor's absolute applied torque times midpoint joint speed. It measures simulated mechanical work. The fitted driver accumulates heat from applied absolute torque, and the parked posture draws steady holding effort. The [60 s audit](recordings/independent-source-60s.json), [300 s audit](recordings/independent-source-300s.json) and [recording manifest](recordings/manifest.json) identify the exact input and output digests.

A separate referee reconstructed torque with inverse dynamics and heat with a closed-form discrete convolution. The largest 300 s torque discrepancy was 1.97 × 10⁻¹¹ N·m. The referee also bound the live Windows input, output and exact controller image to the fresh and retained bulk readbacks. [Source referee audit](recordings/referee-source-300s.json) · [Windows referee audit](recordings/referee-windows-live-60s.json) · [Wire origins](recordings/referee-windows-origins.json)

The same fixed controller compiled for Windows completed a [60 s causal bridge](recordings/windows-live-60s.tar.gz). Each of its 24,000 fresh replies drove the subsequent host plant state. The [independent bridge audit](recordings/independent-windows-live-60s.json) compared the actual observed q, v, loaded inertia and bias against the host reference and verified each returned effort and state transition. The largest requested effort discrepancy was 1.45 × 10⁻¹⁵ N·m. The [transport record](recordings/windows-live-60s-transport.json) gives wall duration. The steady-clock sensitivity holds the next physical step while awaiting an effort. The timing reflects the desktop bridge and host load.

The complete QNX 8.0.0 controller course supplied all 24,000 replies to all 60,000 causal plant steps and had zero sampled violations. Its complete observation and reply files match the Windows course byte for byte. It entered 3.5 mm at 3.432 s, captured the stationary posture at 4.731 s, and reached 34.293 °C maximum modeled heat. The platform reply for the final release at tick 59,998 was recorded and the plant ran both remaining held steps. The transport wrapper returned 1 during teardown, with empty controller stderr, no relay error and a zero plant exit. The cause of that teardown status is unresolved. [Full QNX recording](recordings/qnx-live-60s.tar.gz) · [Independent QNX audit](recordings/independent-qnx-live-60s.json) · [Native teardown readback](recordings/independent-qnx-teardown.json)

The first QNX attempt used SSH as the data path and was stopped because its wall rate was too low. The longest audited complete causal prefix is 21.368 s and contains 8,547 correct QNX replies. The timing issue was addressed with a scoped TCP connection and the unmodified controller binary. [Interrupted SSH attempt](recordings/qnx-ssh-interrupted.tar.gz) · [Full observed prefix audit](recordings/independent-qnx-ssh-longest.json) · [Transport source](native/tcp_stdio_bridge.c)

## Independently grade and reproduce

Run the following commands from the release directory containing this README to regrade the [300 s signed source course](recordings/source-paired-300s.tar.gz).

```sh
python3 audit.py recordings/source-paired-300s.tar.gz protocol.json 60 /tmp/payload-audit-60s.json
python3 audit.py recordings/source-paired-300s.tar.gz protocol.json 300 /tmp/payload-audit-300s.json
```

With the pinned source URDF available, add `--urdf` to independently replay the loaded dynamics and recompute mechanical work.

Install and source the author ROS packages and pinned Pinocchio, HQP and Python environment as described in the [published controller baseline](../../published-baseline/README.md). The trial resolves the author's URDF through the ROS package index. It checks the released source and prior witness hashes before applying any effort.

```bash
python trial.py protocol.json stationary-certificate.json /tmp/payload-check/result --seconds 300
tar -C /tmp/payload-check -czf /tmp/payload-check/course.tar.gz result
python audit.py /tmp/payload-check/course.tar.gz protocol.json 60 /tmp/payload-check/audit-60s.json
python audit.py /tmp/payload-check/course.tar.gz protocol.json 300 /tmp/payload-check/audit-300s.json --urdf "$(ros2 pkg prefix arm_description)/share/arm_description/urdf/arm.urdf"
```

The compact included records bind the exact protocol, the frozen witness and the original physical trace hashes. The independent audit recomputes geometry, the complete applied-effort heating history, speed and force limits, sampled tracking cost and joint travel. Supplying the URDF also replays the loaded midpoint integration and mechanical work directly. The run emits distinct 60 s and 300 s checkpoints when it reaches them.

Run the following command from this directory to regrade the included Windows bridge recording.

```sh
python3 audit_live.py recordings/windows-live-60s.tar.gz protocol.json native/native-fixture-60s.tar.gz /tmp/payload-windows-live-audit.json
python3 audit_live.py recordings/qnx-live-60s.tar.gz protocol.json native/native-fixture-60s.tar.gz /tmp/payload-qnx-live-audit.json --windows recordings/windows-live-60s.tar.gz
python3 audit_live.py recordings/qnx-ssh-interrupted.tar.gz protocol.json native/native-fixture-60s.tar.gz /tmp/payload-qnx-prefix-audit.json --longest-completed --windows recordings/windows-live-60s.tar.gz
```

Add `--urdf` with the pinned source URDF to repeat the loaded integration check. To run a live loop on the installed ROS host, first build the [native controller](native/README.md). The controller and plant consume each other's standard output as their binary input. Run the following in Bash with the source ROS environment loaded and a fresh output directory.

```bash
coproc LOADED_CONTROLLER { /tmp/payload-stationary; }
controller_pid=$LOADED_CONTROLLER_PID
controller_out=${LOADED_CONTROLLER[0]} controller_in=${LOADED_CONTROLLER[1]}
exec 7<&"$controller_out" 8>&"$controller_in"
exec {controller_out}<&- {controller_in}>&-
python3 live_plant.py protocol.json stationary-certificate.json /tmp/payload-live/result local <&7 >&8
exec 7<&- 8>&-
wait "$controller_pid"
tar -C /tmp/payload-live -czf /tmp/payload-live/course.tar.gz result
python3 audit_live.py /tmp/payload-live/course.tar.gz protocol.json native/native-fixture-60s.tar.gz /tmp/payload-live/audit.json
```

For a reader-operated QNX guest, use the QNX-compiled image with a binary stdin/stdout channel and pass `qnx` to the plant. The transport helper exposes the unchanged controller over one scoped TCP connection. An authenticated SSH data path works with a larger `--wall-timeout`. The build and offline native tape can be checked independently of the simulation. [Native build and transport](native/README.md)
