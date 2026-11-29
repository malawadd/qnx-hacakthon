"""Reuse the author launch graph in a no-display, no-PTY chroot."""

import importlib.util
import json
import os
import shlex

from ament_index_python.packages import get_package_share_path
from launch.actions import ExecuteProcess, OpaqueFunction


def generate_launch_description():
    author_path = get_package_share_path("robot_gazebo") / "launch" / "arm.launch.py"
    spec = importlib.util.spec_from_file_location("keep_it_cool_author_launch", author_path)
    author = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(author)
    override_arm = os.environ.get("KIC_GZ_INITIAL_ARM")
    if override_arm:
        original_command = author.Command

        def expanded_arm(commands):
            if (len(commands) == 2 and commands[0] == "xacro "
                    and str(commands[1]).replace("\\", "/").endswith("/arm_description/urdf/arm.xacro")):
                return original_command(["cat ", override_arm])
            return original_command(commands)

        author.Command = expanded_arm
    include = author.IncludeLaunchDescription
    node = author.Node
    prefixes = json.loads(os.environ.get("KIC_NODE_PREFIXES", "{}"))
    grouped_start = os.environ.get("KIC_MATCHED_START") == "1"
    batched = os.environ.get("KIC_BATCH_SOURCE") == "1"

    def headless(source, *, launch_arguments):
        arguments = dict(launch_arguments)
        if "gz_args" in arguments:
            options = ["-s"]
            rate = os.environ.get("KIC_GZ_SERVER_UPDATE_HZ")
            if rate is not None:
                options.extend(("-z", str(float(rate))))
            world = os.environ.get("KIC_GZ_WITNESS_WORLD", arguments["gz_args"])
            if local_socket := os.environ.get("KIC_GZ_LOCAL_STEP_SOCKET"):
                server = os.environ["KIC_GZ_LOCAL_STEP_SERVER"]
                return ExecuteProcess(cmd=[server, world, local_socket], output="screen", emulate_tty=False)
            arguments["gz_args"] = shlex.join([*options, world])
        return include(source, launch_arguments=arguments.items())

    author.IncludeLaunchDescription = headless

    def runtime_node(*args, **kwargs):
        if kwargs.get("emulate_tty"):
            kwargs["emulate_tty"] = False
        executable = kwargs.get("executable")
        if batched and ((kwargs.get("package") == "whole_body_controller"
                         and executable in ("wbc_node", "temperature_node"))
                        or (kwargs.get("package") == "logger" and executable == "logger")):
            return OpaqueFunction(function=lambda context: [])
        if kwargs.get("package") == "whole_body_controller" and executable in prefixes:
            kwargs["prefix"] = shlex.join(prefixes[executable])
        if kwargs.get("package") == "logger" and executable == "logger" and executable in prefixes:
            kwargs["prefix"] = shlex.join(prefixes[executable])
        if grouped_start and kwargs.get("package") == "controller_manager" and executable == "spawner":
            controller, *manager_args = kwargs["arguments"]
            if controller == "effort_controller":
                return OpaqueFunction(function=lambda context: [])
            if controller != "joint_state_broadcaster":
                raise ValueError(f"Unexpected author spawner on grouped arm: {controller}")
            kwargs["arguments"] = [controller, "effort_controller", *manager_args, "--activate-as-group",
                                   "--switch-timeout", "90", "--service-call-timeout", "100"]
        return node(*args, **kwargs)

    author.Node = runtime_node
    return author.generate_launch_description()
