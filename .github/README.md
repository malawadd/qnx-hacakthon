# Hold Position

**A robot arm can hold its tool still by moving its joints.** On the published *Keep It Cool* arm model, a 3.023-second joint cycle holds the tool at one point below 35 °C. Under the fitted heating law, every stationary posture within 3.50 mm eventually exceeds that modeled limit.

**Journal manuscript.** Mohammed Alawad submitted *Holding Still by Moving in a Temperature-Limited Robot Arm* to *Robotica*. The public study report describes the proof, simulations, and limits. [Read the study report](../manuscript.md)

[Try the replay in your browser](https://malawadd.github.io/qnx-hacakthon/) · [Watch the 2:54 demo](../film/hold-position.mp4) · [Run on QNX](../docs/run.md#3-run-fresh-closed-loop-missions-on-qnx) · [Read the technical notes](../docs/technical.md)

![Four arm poses share one tool position. A 3.50 mm disk rules out sustainable stationary holds, and the temperature traces stay below the modeled 35 °C cap.](../figures/fixed-tip-node73.png)

In the same five-minute cold-start simulation, periodic holding reduced whole-mission tool RMSE from **8.894 mm to 2.306 mm**. Both QNX policies stayed within the modeled limits. Periodic holding used **823 rad** of joint travel versus **3.11 rad** for adaptive parking. Delaying the cycle until the arm spends its initial thermal reserve reduced travel to **673.7 rad** at nearly the same error. The results include acquisition and use a simulated plant. [Scores and traces](../replay/comparison.json)

## What runs on QNX

The physics host supplies joint state, thermal estimates, and dynamics to an x86-64 QNX guest on QEMU. The guest computes each new joint torque and returns it to the simulator for the next step. Inside the guest, a relay calls `MsgSend`, and a controller thread receives requests with `MsgReceive` and returns torque with `MsgReply`. Each five-minute mission produced 120,000 native control replies on a 400 Hz simulated schedule. [Native IPC code](../native/orbit_control.cpp#L385-L438) · [Execution and timing evidence](../verification/native-direct-phase-clocks-v1.json) · [Verified terminal excerpt](../film/native-monitor/README.md)

## Reproduce the result

| Goal | Start here |
| --- | --- |
| Compare arm motion, error, temperature, and joint travel | [Open the offline replay](../docs/run.md#1-watch-and-replay) |
| Check the recorded QNX feedback and the saved certificates | [Regrade a five-second replay](../docs/run.md#2-verify-saved-evidence) |
| Cross-compile and run a controller on the QNX guest | [Build, deploy, and run](../docs/run.md#3-run-fresh-closed-loop-missions-on-qnx) |
| Inspect the proof, second simulator, and failure cases | [Technical notes](../docs/technical.md) · [Full reproduction reference](../README.md) |

This project uses the published *Keep It Cool* robot and SS-Epi baseline. The repository includes original code, analysis, and recordings. The SDK and pinned third-party inputs are obtained separately. [MIT license](../LICENSE) · [Third-party notices](../THIRD-PARTY.md)
