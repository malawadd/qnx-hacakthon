# Run Hold Position

Start at the repository root for each command. The recorded replay, verification, and live controls have different setup needs.

## 1. Watch and replay

Open the [recorded mission replay](https://malawadd.github.io/qnx-hacakthon/) for an instant browser comparison. The [2:54 captioned film](../film/hold-position.mp4) shows the scored trial at **0:34**, the joint-travel tradeoff at **0:54**, and a terminal excerpt from a separate native QNX run at **1:11**. For offline access, use **Code → Download ZIP** on GitHub or clone the repository. Extract the whole archive before opening an HTML file.

```sh
git clone https://github.com/malawadd/qnx-hacakthon.git
cd qnx-hacakthon
```

Open `replay/index.html` from the checkout. It uses the bundled data and works offline in a browser. On Windows PowerShell, run `Start-Process .\replay\index.html`. Select a controller, scrub the timestamp slider, then switch between tool error, temperature, speed, and joint travel. The GitHub video file is a direct preview. For an actual QNX Devpost entry, the event requires the demo to be public on YouTube. [Official QNX hackathon rules](https://qnx.devpost.com/rules)

| Missions | Local page |
| --- | --- |
| 300-second Pinocchio cold start with the periodic, parking, reserve and published controllers | `replay/index.html` |
| 60-second Gazebo/DART fixed-schedule comparison | `replay/index.html?course=synchronous` |
| Five-second asynchronous Gazebo acquisition and speed-limit diagnostics | `replay/index.html?course=gazebo` |

For clickable links on a local web server, run `python -m http.server --bind 127.0.0.1 8000` from the checkout. Then open [Pinocchio](http://127.0.0.1:8000/replay/), [fixed-schedule Gazebo](http://127.0.0.1:8000/replay/?course=synchronous), or [asynchronous Gazebo](http://127.0.0.1:8000/replay/?course=gazebo).

## 2. Verify saved evidence

The first two checks read the existing release artifacts. They use Python's standard library and require no guest or network access. Run them in a fresh `build` directory or give the certificate result a new filename.

```sh
mkdir build
python film/verify_terminal.py film/native-monitor squared-feedback/evidence/qnx/qnx-adaptive-static-cold
python proofs/combine_target_cells.py build/region-check.json proofs/inputs/region-100um-8tiles-3040ms-32sub-block-v1.jsonl
```

The terminal check should report `all_displayed_packets_byte_identical: true`. It checks the film's terminal shots against the archived QNX replies from a separate squared-heating parking mission. The second check should report a complete 64-cell cover of the 200 × 200 µm command square. It validates the saved cell certificates and their coverage. The [full reproduction reference](../README.md#check-the-mathematical-certificates) includes commands to recompute continuous bounds.

For a feedback-level regrade, use a Linux host with Python 3.12. The fetcher downloads the original robot definition and native build inputs at pinned versions and checks their hashes.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install pin==4.1.0 numpy
python fetch_inputs.py build/upstream
python reproduce.py --urdf build/upstream/arm.urdf --policy direct-phase --seconds 5 --tapes evidence/direct-phase --output build/replay-five.json
```

The evaluator regenerates each plant observation, checks it against the archived request, and applies the recorded reply. Expect 5,000 physical steps and 2,000 control decisions in five simulated seconds. The receipt reports the number of request comparisons and their exactness. For a full regrade, omit `--seconds 5` and give the output a fresh filename. Use the `adaptive-static` or `matched-reserve` policy with its corresponding evidence folder. [Replay source](../reproduce.py) · [Full run instructions](../README.md#reproduce-the-published-model-feedback-loop)

## 3. Run fresh closed-loop missions on QNX

The reference build uses **QNX SDP 8.0.6** on Windows, `qcc` and `q++` with `-Vgcc_ntox86_64`, and an **x86-64 QNX OS 8.0.0** guest. The reference target is a licensed guest disk in **QEMU TCG**. The physics host uses Python 3.12 and Pinocchio and needs SSH reachability to the guest. [Official QNX SDK setup](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html) · [Tested Windows QEMU setup](../guest-setup.md)

On Windows Command Prompt, use fresh output directories and set `SDP_ROOT` to your SDK location if it differs from `%USERPROFILE%\qnx800`.

```bat
python fetch_inputs.py build\upstream
build-qnx.cmd build\upstream build\qnx
certutil -hashfile build\qnx\orbit_control SHA256
```

Skip the fetch if the pinned inputs are already present in `build\upstream`. Cross-compilation builds five controllers. Check the selected binary against the [five-controller build receipt](../verification/five-controller-build.json). The expected `orbit_control` SHA-256 for the tested build is `45069f9f07af79fc4bad08f84688da35402e0454579a550432e518e945ae1966`.

Configure `qnx-lab` on the Linux simulation host with your guest address or forwarded port, development key and pinned host key. Check `ssh qnx-lab uname -a` before deploying. Make the Windows-built binaries available to that host under `build/qnx/`. Set up Python and fetch the inputs on the physics host as in step 2.

```sh
ssh qnx-lab 'mkdir -p /tmp/hold-position'
scp build/qnx/orbit_control build/qnx/adaptive_control build/qnx/reserve_control qnx-lab:/tmp/hold-position/
ssh qnx-lab 'chmod 700 /tmp/hold-position/orbit_control /tmp/hold-position/adaptive_control /tmp/hold-position/reserve_control && uname -a'
python reproduce.py --urdf build/upstream/arm.urdf --policy direct-phase --seconds 5 --output build/live-five.json --worker ssh -T qnx-lab /tmp/hold-position/orbit_control --local-replay
```

`--local-replay` is the guest binary's standard-input/output mode. The `--worker` option opens a live SSH process, sends fresh observations, and uses fresh torque replies. The separate `--tapes` option plays back recorded replies. The first smoke run should complete 5,000 physical steps and 2,000 fresh decisions. See the [recorded five-second live station check](../verification/live-station-five-second-pair.jsonl).

For the operator interface, keep the guest running and start the station on the simulation host. Open the loopback URL it prints and select a controller and duration. Start with five seconds to validate the connection. A fresh mission writes its score under `build/station/`.

```sh
python station.py --ssh-host qnx-lab --urdf build/upstream/arm.urdf
```

The [Gazebo field protocol](../gazebo/README.md), [fixed-schedule Gazebo regrade](../gazebo/synchronous/README.md), and [upstream SS-Epi baseline](../published-baseline/README.md) describe the physics engines and separate baseline setups.
