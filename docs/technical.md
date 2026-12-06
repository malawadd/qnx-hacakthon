# Hold Position technical notes

This research led to *Holding Still by Moving in a Temperature-Limited Robot Arm*, a manuscript by Mohammed Alawad submitted to *Robotica*. The public study report and this repository provide the evidence and reproduction instructions. [Public study report](../manuscript.md) · [Run guide](run.md)

## The result

In the published *Keep It Cool* three-joint arm model, many joint poses can place the tool at the same location. The project verified a 3.023-second periodic joint trajectory that maintains an exact fixed tool point with a continuous modeled temperature bound below 35 °C. An interval calculation excludes every stationary posture within 3.50 mm under the fitted absolute-torque heating law. This certificate concerns a trajectory in the model. The cold-start simulations separately measure the cost of getting onto it. [Study report](../manuscript.md) · [Motion witness](../proofs/inputs/fitted-driver-interval-optimized-v1.json) · [Stationary exclusion](../proofs/inputs/fitted-driver-static-tolerance-v1.json) · [Published model](https://ddebenedittis.github.io/keep_it_cool_website/)

## The native control loop

```mermaid
flowchart LR
  subgraph Host[Linux simulation host]
    P[Pinocchio plant]
    R[Feedback runner and recorder]
  end
  subgraph Guest[QNX 8.0 guest on QEMU]
    L[Binary request relay]
    C[Controller thread]
    L -->|MsgSend| C
    C -->|MsgReply with torque| L
  end
  P -->|state, heat and dynamics| R
  R -->|SSH request| L
  L -->|SSH reply| R
  R -->|applied torque| P
```

The host advances the plant in 1 ms steps and sends two control requests per 5 ms of simulated time. The guest relay uses a channel created with `ChannelCreate` and connected with `ConnectAttach`. The controller receives with `MsgReceive`, solves for the next torque and responds with `MsgReply`. The simulator advances to the next decision with that torque. [Native server and relay](../native/orbit_control.cpp#L385-L438) · [Physics runner](../reproduce.py) · [QNX message-passing API](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.sys_arch/topic/ipc_Message_API.html)

| Same 300-second cold-start mission | Adaptive park | Periodic hold | Reserve then move |
| --- | ---: | ---: | ---: |
| Whole-mission tool RMSE | 8.894 mm | 2.306 mm | 2.305 mm |
| Final-second tool RMSE | 9.129 mm | 0.140 mm | 0.150 mm |
| Peak modeled driver temperature | 35.000 °C | 34.932 °C | 34.996 °C |
| Total joint travel | 3.107 rad | 823.027 rad | 673.699 rad |

All three missions respected the modeled temperature, speed and torque-clipping limits. Rounded temperature values are shown. [Per-mission scores](../replay/comparison.json) · [Signed warm run](../verification/independent-warm/held-warm-native-aggregate.json) · [Signed shifted-target run](../verification/independent-transfer/README.md)

## What the tests establish

- **Timing depends on the execution route.** In the synchronized periodic run, guest compute p99 was 0.626 ms, with 252 of 120,000 decisions over 2.5 ms. Host round-trip p99 was 31.906 ms, with 95,626 decisions over 2.5 ms. The synchronous plant waits for replies. In the asynchronous Gazebo/QEMU experiment, late actuation changed the robot outcome. These measurements apply to an emulated guest using a simulated plant. [Clock distributions](../verification/native-direct-phase-clocks-v1.json) · [Asynchronous Gazebo outcomes](../gazebo/README.md)
- **The heating law matters.** The exact hold result changes under equilibrium-matched squared heating. A different cycle certifies an 8.401 mm offset where stationary holding is excluded within 9.10 mm at adverse calibration. In the finite missions, parking can outperform periodic holding on short horizons. [Bound and assumption checks](../verification/independent-tight-frontier.json) · [Squared-heating missions](../squared-feedback/README.md)
- **The payload matters.** With a known 100 g point load, a stationary posture at the same target becomes feasible in the model. The loaded controller comparison includes acquisition and the native QNX run includes 24,000 decisions over 60 seconds. [Payload certificates and runs](../verification/payload-cold/README.md)
- **The second simulator tests transfer.** In the fixed-schedule 60-second Gazebo/DART comparison, native periodic QNX control scored 4.426 mm whole-mission RMSE. Adaptive parking on Windows scored 8.037 mm, and the published SS-Epi solver scored 38.606 mm. Parking acquired the target band sooner and required less joint travel. [Comparison protocol and archived states](../gazebo/synchronous/README.md)

The archived [study report](../hold-position-paper.pdf) covers the evidence in more detail. The tests use a modeled plant and a published thermal calibration. Physical driver behavior and hardware endurance remain open.
