# The published arm in Gazebo

These runs use ROS 2 Jazzy, Gazebo Harmonic and the DART physics engine. The simulator advances in 1 ms steps. It runs the released arm, world, gravity, joint-group effort controller and temperature node. We set the task to the exposed fixed point and the fitted 35 °C driver model. The source controller and the native peer receive the temperature published on the original command topic. A separate read-only plugin records the actual joint command sent into each DART step and the resulting joint state. That tape lets the scorer calculate the temperature predicted by applied effort and measure excursions between ROS callbacks.

## Score a recorded run

From the package root, fetch the pinned robot description once. Python's standard library is sufficient for the recording scorer. Use a fresh output path for each run.

```sh
python fetch_inputs.py build/upstream
python gazebo/support/score_gazebo_matched.py gazebo/recordings/published-ss-epi-5s build/upstream/arm.urdf model/model.json build/gazebo-source.json --seconds 5 --origin-ns 1000000
python gazebo/support/score_gazebo_matched.py gazebo/recordings/windows-periodic-5s build/upstream/arm.urdf model/model.json build/gazebo-windows.json --seconds 5 --origin-ns 1000000
python gazebo/support/score_gazebo_matched.py gazebo/recordings/windows-guard-5s build/upstream/arm.urdf model/model.json build/gazebo-guard.json --seconds 5 --origin-ns 1000000
python gazebo/support/score_gazebo_matched.py gazebo/recordings/published-ss-epi-60s build/upstream/arm.urdf model/model.json build/gazebo-source-60s.json --seconds 60 --origin-ns 1000000
```

The delay-aware Windows policy scored 18.027 mm whole-course tool error over five seconds. Its peak speed was 1.925 rad/s and the grader counted zero limit excursions. Over 60 s of its own field run, the released SS-Epi controller received modeled driver temperatures below the cap while the applied effort predicted a crossing at 41.074 s. Replay the thermal calculation on the archived commands and draw the curves with Matplotlib and NumPy.

```sh
python gazebo/observer_comparison.py gazebo/recordings/published-ss-epi-60s model/model.json build/observer.json --seconds 60 --plot-samples build/observer-series.json
python gazebo/field_figure.py build/observer-series.json gazebo/recordings/published-ss-epi-60s/common-grade.json build/observer.png
```

The shared physical start is the first paused Gazebo tick at 1 ms. Its three joint angles were −0.6, +0.6 and +0.6 radians. The whole-course score includes the delay until the first controller response. Each recording contains the applied-effort and position tapes, observed driver temperatures, controller decisions, completion receipt and both time origins. The two five-second runs use different executors and observed callback counts. The short acquisition comparison is a software integration result. [Published controller recording](recordings/published-ss-epi-5s/grade.json) · [Windows periodic recording](recordings/windows-periodic-5s/grade.json)

## Native command coverage and late physical motion

The first asynchronous QNX trial received 100 replies, with the last command at 0.440 s. Gazebo continued to move. The five-second physical score was 37.917 mm and 365 ms exceeded 2 rad/s. The last 4,454 physics steps held one identical applied command. Its archived execution status records the timeout separately from the complete physical tape. The source-controller course with an applied-effort thermal observer similarly stopped receiving timely commands after 42.565 s in its 60 s run. The original command stream and raw physics let readers reproduce both outcomes. [Native QNX recording](recordings/qnx-periodic-5s/execution-status.json) · [Applied-observer outcome](recordings/published-applied-feedback-60s/field-grade.json)

For matched 400 Hz controller releases in the same authored world, use the [synchronous Gazebo experiment](synchronous/README.md). That version pauses the simulation clock until the next torque decision arrives. Its signed measurements answer the separate question of what the algorithms accomplish with the same information and actuator timing.

## Run the original field interface

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, its C++ development packages and a local build of the pinned author repository. Install the dependencies listed in its ROS package manifests, including the Gazebo ROS control and bridge packages. In the original checkout, build the complete arm graph with its logger. Keep the sourced environment when running the commands below.

```sh
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to arm_description robot_model robot_gazebo robot_control hierarchical_qp whole_body_controller logger
source install/setup.bash
```

Return to the research package root. Build the read-only DART witness and engine-state probe, then launch the public case. The runner creates the output directory and refuses an existing path. During startup it checks the original grouped activation and verifies the physics state while paused. The retained `field.log` and `execution/field/author-launch.log` include startup failures. The observed asynchronous callback cadence depends on the host and is reported with the physical score.

```sh
python gazebo/build_observer.py build/gazebo-tools
python gazebo/run.py source build/gazebo-source-5s --seconds 5 --urdf build/upstream/arm.urdf --tools build/gazebo-tools
```

For live native control, build and deploy `orbit_control` as in the main guide. The argv file below starts the QNX executable on an SSH connection using binary standard input and output. Every valid feedback request reaches the native QNX controller thread. The same runner also accepts an existing loopback worker with `--port`. The full field task takes `--seconds 300`; set `--wall-timeout` to a value appropriate for your simulation machine.

```sh
printf '%s\n' '["ssh","-T","qnx-lab","/tmp/hold-position/orbit_control","--local-replay"]' > build/qnx-gazebo-worker.json
python gazebo/run.py direct-phase build/gazebo-qnx-5s --seconds 5 --domain 108 --urdf build/upstream/arm.urdf --tools build/gazebo-tools --worker-json build/qnx-gazebo-worker.json
```

To use a delay-aware build, deploy `guard_control` or `handoff_control` and set the SSH executable in the worker JSON accordingly. Pass `--delay-guard` with `direct-phase`. This supplies the authored DART gravity in the bias observation. The original and delay-aware executables have distinct recorded hashes. [Fixed acquisition guard](../native/guard/build.json) · [Guard with speed handoff](../native/handoff/build.json)

The system plugin reads the actuator command before each physical update and joint position and velocity afterward. The complete source adapter, scorer, hashed support files and asynchronous field recordings are included. [Pinned upstream checkout](../published-baseline/README.md) · [Observer source](support/arm_physics_witness.cc) · [QNX bridge](support/outage_gazebo_bridge.py) · [Grader](support/score_gazebo_matched.py)
