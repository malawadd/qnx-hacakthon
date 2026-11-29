"""Verify the common activation tick for the official grouped arm spawner."""

import json
import subprocess

from controller_manager_msgs.srv import ListControllers


CONTROLLERS = ("joint_state_broadcaster", "effort_controller")
FIRST_TICK_NS = 1_000_000


def read_engine_state(probe):
    call = subprocess.run([str(probe)], capture_output=True, text=True, timeout=35)
    marker = "ARM_PHYSICS_STATE="
    output = next((line[len(marker):] for line in call.stdout.splitlines() if line.startswith(marker)), None)
    return {"exit_code": call.returncode, "stdout": call.stdout, "stderr": call.stderr,
            "state": json.loads(output) if output is not None else None}


class MatchedStart:
    def __init__(self, witness, world_control, author_log, pose_probe=None, release_on_activation=True):
        self.witness = witness
        self.world = world_control
        self.log = author_log
        self.pose_probe = pose_probe
        self.release_on_activation = release_on_activation
        self.engine_state = None
        self.list_controllers = witness.create_client(ListControllers, "/controller_manager/list_controllers")
        self.first_common_tick_ns = None
        self.state_observation = None
        self.list_readback = None
        self.step_requested = False
        self.state_request = None
        self.next_check = 0.0
        self.step_response_acknowledged = None

    def group_is_waiting(self, now):
        if now < self.next_check or self.witness.tick_ns != 0:
            return False
        self.next_check = now + 0.5
        if not all(self.witness.count_publishers(topic) for topic in (
            "/joint_states/temperature", "/effort_controller/commands", "/ee_reference"
        )):
            return False
        return any("Activating controllers:" in row and all(name in row for name in CONTROLLERS)
                   for row in self.manager_messages())

    def manager_messages(self):
        return [row for row in self.log.read_text(encoding="utf-8", errors="replace").splitlines()
                if "[controller_manager]" in row]

    def update(self, now, start, attempts):
        if self.first_common_tick_ns is not None:
            still_paused = self.witness.tick_ns <= self.first_common_tick_ns
            self.world.update(now, start, attempts, requested=self.release_on_activation and still_paused
                              and not self.world.running_acknowledged)
            if attempts:
                self.step_response_acknowledged = attempts[0]["code"] == 0
            if not still_paused and self.state_request is None and self.list_controllers.service_is_ready():
                self.state_request = self.list_controllers.call_async(ListControllers.Request())
            if self.state_request is not None and self.state_request.done() and self.list_readback is None:
                states = {controller.name: controller.state for controller in self.state_request.result().controller}
                self.list_readback = {"observed_sim_ns": self.witness.tick_ns, "states": states}
                if any(states.get(name) != "active" for name in CONTROLLERS):
                    raise RuntimeError(f"Grouped controller states after release: {states}")
            return
        if not self.step_requested:
            ready = self.group_is_waiting(now)
            self.step_requested = self.world.update(now, start, attempts, requested=ready, pause=True, multi_step=1)
            return
        self.world.update(now, start, attempts, requested=False)
        if attempts:
            self.step_response_acknowledged = attempts[0]["code"] == 0
        if self.witness.tick_ns in (None, 0):
            if self.step_response_acknowledged is False:
                raise RuntimeError("No first plant tick arrived after the single-step request.")
            return
        if self.witness.tick_ns != FIRST_TICK_NS:
            raise RuntimeError(f"Expected one plant tick before activation check, observed {self.witness.tick_ns} ns.")
        if now < self.next_check:
            return
        self.next_check = now + 0.3
        messages = self.manager_messages()
        activation = next((index for index, row in enumerate(messages)
                           if "Activating controllers:" in row and all(name in row for name in CONTROLLERS)), None)
        if activation is None:
            return
        completion = next((row for row in messages[activation + 1:] if "Successfully switched controllers!" in row), None)
        if completion is None:
            return
        self.state_observation = {"sim_ns": self.witness.tick_ns, "observed_wall_s": now - start,
                                  "ordered_manager_messages": [messages[activation], completion]}
        self.first_common_tick_ns = self.witness.tick_ns
        if self.pose_probe is not None:
            self.engine_probe_attempts = []
            for read in range(3):
                try:
                    self.engine_state = read_engine_state(self.pose_probe)
                except subprocess.TimeoutExpired:
                    self.engine_state = {"exit_code": 1, "stdout": "", "stderr": "Engine probe timeout", "state": None}
                self.engine_probe_attempts.append(self.engine_state)
                if self.engine_state["state"] is not None:
                    break
            self.engine_state = dict(self.engine_state, read_attempts=self.engine_probe_attempts)
            expected = self.engine_state["state"]
            if self.engine_state["exit_code"] or expected is None or not expected["paused"] or expected["sim_ns"] != self.first_common_tick_ns:
                raise RuntimeError("The engine snapshot does not verify the first common paused tick.")

    def result(self):
        return {"single_step_requested": self.step_requested, "expected_step_ns": FIRST_TICK_NS,
                "single_step_response_acknowledged": self.step_response_acknowledged,
                "first_common_tick_ns": self.first_common_tick_ns, "controller_state": self.state_observation,
                "later_list_controllers_readback": self.list_readback,
                "engine_state": self.engine_state}
