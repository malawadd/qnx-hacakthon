# Reproduce the public fitted SS-Epi source baseline

The adapter calls the released SS-Epi/HQP WBC simulator callback on the 1 ms Pinocchio arm.
It uses the authored 400 Hz cadence, the public node-73 target and the adverse 35 °C fitted driver model.
The same code runs the authored point reference with its stock driver coefficients when invoked without a model.

Use Ubuntu 24.04, Python 3.12 and ROS 2 Jazzy. Install rclpy, ament-index-python, nav-msgs,
sensor-msgs and std-msgs through your Jazzy environment, as well as the Jazzy Pinocchio package.
The verified numerical and solver versions were pinocchio 4.1.0, numpy 1.26.4, scipy 1.17.1, qpsolvers 4.3.2, quadprog 0.1.12, PyYAML 6.0.1.
Use an environment that can import these same libraries and source the ROS setup before building.

```sh
git clone https://github.com/ddebenedittis/optimal_control_temperature_constraints.git kic-ros
cd kic-ros
git checkout --detach 03bb8817ecaa8c4adbadf67b9f69136495f78cde
git clone https://github.com/ddebenedittis/hierarchical_qp.git src/control/hierarchical_qp
git -C src/control/hierarchical_qp checkout --detach 2139fa438300ac0fa14ad514f18a175319a93bab
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select arm_description robot_model hierarchical_qp whole_body_controller
source install/setup.bash
```

Run the following from the folder containing the adapter and the public model after sourcing the built workspace.
Choose fresh score and trace paths. Five seconds is a quick smoke check.

```sh
python3 source_benchmark.py --model model.json --seconds 300 --score source-score.json --trace source-trace.bin.gz
```

The verified five-second acquisition trace is included with its checksum comparison. The adapter checks the
actual imported solver and source robot files against the observed public benchmark hashes.
