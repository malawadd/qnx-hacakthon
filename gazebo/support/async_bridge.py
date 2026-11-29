"""Use the released Gazebo bridge with the simulator's gravity for the speed variant."""

import numpy as np

import outage_gazebo_bridge as bridge


class DARTGazeboController(bridge.GazeboController):
    def __init__(self, args, worker, ledger):
        super().__init__(args, worker, ledger)
        self.robot.gravity.linear = np.array([0., 0., -9.8])


if __name__ == "__main__":
    bridge.GazeboController = DARTGazeboController
    bridge.main()
