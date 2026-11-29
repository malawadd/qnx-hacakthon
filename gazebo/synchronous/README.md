# Synchronous Gazebo and DART experiment

This is a fixed-clock sensitivity on the authored arm. It uses the same Gazebo world geometry, fixed base, arm link inertias and DART integration as the adjacent [asynchronous ROS study](../README.md). Both controller choices observe the same kind of engine state and use the same application schedule. The virtual clock waits for each required effort. Wall latency and deadline performance belong to the asynchronous study.

The public task fixes the tip at node 73 with the adverse driver law and a 25 °C cold start. The initial joints are −0.6, 0.6 and 0.6 rad at rest. DART advances every 1 ms under −9.8 m/s². Controller releases at 0 and 3 ms within each 5 ms period hold the resulting effort over the next 3 and 2 physics steps. The extent of the command clamp is 2.7 N·m. The driver heat update uses the effort recorded at the physics boundary. The available transmitted joint wrench and the signed joint state are retained separately. The direct motor-force ECS field was unavailable in the recorded runs. An inverse dynamics check compares the motor torque inferred from every signed state transition with the admitted effort.

The qualified travel-wave uses the pre-existing coefficient header and native code with −9.8 m/s² in the online rigid-body bias calculation. The authored SS-Epi callback uses its original Pinocchio model and gains. The held reference, world, physical start, driver law, effort clamp, control release times and scoring rules are common.

## Regrade the recorded courses

From the directory containing this README, run:

```bash
python audit_release.py
```

This requires only Python 3.10 or later and the release files. The reader checks the model and recording hashes, exact physics and controller clocks, fresh q/v and heat at each release, held effort and clip logic, the driver temperature replay, the arm geometry and every native wire frame. It compares the score with any accompanying independent audit. The compact archives retain original raw signed frames and original binary native requests and replies, plus digests for the source and derived plant inputs. The live runner regenerates the arm and world from the reader's installed author workspace. The [recording manifest](recordings/manifest.json) identifies each frozen input and experiment journal receipt. The [verification record](verification.json) documents the relocated audit and native build check.

To regrade one recorded or newly generated course directly, run:

```bash
python audit_course.py recordings/released-ss-epi-60s author-model.json 60 author-audit.json
python audit_course.py recordings/windows-travel-world-gravity-15s ../../native/travel/model.json 15 travel-audit.json
python audit_course.py recordings/windows-adaptive-parking-5s author-model.json 5 parking-audit.json --parking
```

An archived prefix with its own duration can be regraded without an entire completed course.

```bash
python audit_prefix.py /path/to/prefix-evidence.tar.gz ../../native/travel/model.json --output prefix-audit.json
python audit_prefix.py recordings/released-ss-epi-60s/guest-evidence.tar.gz author-model.json --source-seconds 15 --output source-prefix-15s.json
python audit_prefix.py recordings/released-ss-epi-60s/guest-evidence.tar.gz author-model.json --source-seconds 30 --output source-prefix-30s.json
```

Each duration identifies a separate recorded run from the declared cold start.

| Controller | Horizon (s) | Whole-course RMS (mm) | Final-second RMS (mm) | Speed violations (ms) |
|---|---:|---:|---:|---:|
| Released fitted SS-Epi | 60 | 38.606 | 60.499 | 962 |
| Canonical Windows direct | 5 | 17.817 | 0.130 | 7 |
| Windows travel-wave with actual world gravity | 15 | 8.852 | 0.075 | 0 |
| Windows finite adaptive parking with actual world gravity | 5 | 27.841 | <0.001 | 0 |
| Windows finite adaptive parking with actual world gravity, complete course | 60 | 8.037 | <0.001 | 0 |
| Native QNX travel-wave with actual world gravity, completed 15 s prefix of the 60 s course | 15 | 8.852 | 0.075 | 0 |
| Native QNX travel-wave with actual world gravity, completed 30 s prefix of the 60 s course | 30 | 6.259 | 0.075 | 0 |
| Native QNX travel-wave with actual world gravity, complete course | 60 | 4.426 | 0.073 | 0 |

The complete native trial reached 3.5 mm at 1.107 s and 34.311 °C maximum modeled driver heat. Windows adaptive parking reached 3.5 mm at 0.911 s and 34.933 °C maximum heat. Both complied with the sampled position, speed, effort and heat bounds. The native travel-wave had the lower integrated tracking error. The Windows parking controller settled closer to the target.

## Build against a pinned ROS install

Use ROS 2 Jazzy, Gazebo Harmonic with DART, the development libraries for Gazebo Sim 8 and its vendor dependencies, the released author arm/control workspace, and the published HQP dependency. The pinned source revisions and required Python environment are described in the [published source baseline](../../published-baseline/README.md) and the [asynchronous Gazebo setup](../README.md). The source callback verifies the installed arm URDF and released Python code before issuing an effort. Source the ROS setup and the author workspace setup. This directory resolves `arm_description` and `robot_gazebo` through the ROS package index.

```bash
. /opt/ros/jazzy/setup.bash
. /path/to/author-workspace/install/setup.bash
python build_plugins.py /tmp/hold-position-sync-plugins
```

Supply repeated `--vendor-root` options if the Jazzy vendor headers and libraries are installed in separate `opt` directories. Initialize their normal runtime library environment first. A CMake build can also use the installed package exports.

```bash
cmake -S . -B /tmp/hold-position-sync-cmake
cmake --build /tmp/hold-position-sync-cmake
```

## Rerun the physical course

```bash
python run_course.py source 60 /tmp/hold-position-source-60s --plugins /tmp/hold-position-sync-plugins
python audit_course.py /tmp/hold-position-source-60s author-model.json 60 /tmp/hold-position-source-audit.json
```

For a native comparison, build the frozen [travel-wave controller](../../native/travel/README.md) and make its binary socket available at a local forwarded port. This is the same request/reply interface used by the physical recorder. In another terminal, run:

```bash
python run_course.py qnx 60 /tmp/hold-position-travel-qnx-60s --plugins /tmp/hold-position-sync-plugins --port 12400 --controller-world-gravity
python audit_course.py /tmp/hold-position-travel-qnx-60s ../../native/travel/model.json 60 /tmp/hold-position-travel-audit.json
```

Use a fresh output directory for each attempt. The physical run retains the engine journal, exact sent/received efforts, controller observations and an offline-grading archive. The 60-second duration is simulation time, and the wall duration depends on the Gazebo runtime and controller transport. An interrupted run retains its surviving raw journals.
