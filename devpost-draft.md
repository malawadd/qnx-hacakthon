# Hold Position

**Tagline** — A QNX robot-arm controller that moves its joints to keep its tool still when the drivers heat up.

**Category** — Robotics & Medical. **Technology** — QNX SDP 8.0.6, native QNX message passing, C++17, Pinocchio and Python.

## Inspiration

A positioning arm can overheat while its tool is motionless. Gravity still loads the joints. In the Keep It Cool experiments, a physical three-joint manipulator changed posture when its drivers warmed. We asked whether joint motion could sustain a tool position that *every stationary posture in a neighborhood* would eventually lose. The potential user is a robotics engineer deciding whether a long positioning task can preserve accuracy without exceeding a driver limit. [Original experiments](https://ddebenedittis.github.io/keep_it_cool_website/)

## What we built

We found a 3.023-second joint cycle on the published arm model. The tool stays at one point. A mathematical certificate rules out every stationary posture within 3.5 mm of it under the reported driver law. Another certificate bounds all three moving driver temperatures. The interface lets a judge compare whole missions, scrub the warm-up, and inspect the cost in joint travel. [Interactive replay](replay/index.html) · [Research manuscript](manuscript.md)

## How QNX controls the robot

The original Pinocchio simulator sends observed joint motion, modeled heat and rigid-body terms to a QNX 8.0 guest. Each request goes through a native message channel. The server computes the next constrained joint torque and replies. That torque drives the next simulated movement. Jump to **01:11** in the film to see recorded torque replies from the native QNX worker. Find `serve`, `relay` and the call to `MsgSend` in the source. Each five-minute synchronized mission produced 120,000 native torque decisions. [Controller source](native/orbit_control.cpp) · [Verify the recorded terminal](film/native-monitor/README.md) · [Recorded clock distributions](verification/native-direct-phase-clocks-v1.json) · [Captioned demo](film/hold-position.mp4)

## What happened

Across a five-minute cold-start mission, periodic holding reduced the full-mission tool error from 8.89 mm to 2.31 mm against a controller that first holds the exact target and then parks to protect its drivers. Both respected the simulated temperature, speed and torque limits. The last-second errors were 9.13 mm and 0.14 mm. The accuracy required 823 radians of joint travel across the arm, compared with 3.11 for parking. Start at **00:34** for the two runs and **00:54** for the cost. The paper also tests sensitivity to the assumed heating law. [Full-resolution comparison](replay/comparison.json)

In a second physics engine we ran the authors' Gazebo arm for one minute. The same 24,000 control opportunities gave 4.43 mm whole-mission error for native QNX, 8.04 mm for adaptive parking on Windows and 38.61 mm for the published solver. Parking settled closer at the end and moved its joints only 3.02 radians. QNX paid 144.11 radians for the better whole-mission tracking. The comparison begins at **02:46** in the captioned demo. Select the fixed-schedule mission in the offline replay to inspect the physical measurements. [Recorded Gazebo comparison](replay/index.html?course=synchronous) · [Reproduction](gazebo/synchronous/README.md)

## What we learned

A second native QNX design lets the arm use its cold-start thermal reserve before it starts moving periodically. It reduced joint travel from 823.03 to 673.70 radians with practically the same whole-mission tool error. Its hottest modeled driver reached 34.996 °C. The replay lets judges select this control or the original researchers' SS-Epi solver. In the video, the published-controller comparison begins at **01:30** and the independent warm-start result at **01:48**. [Reserve controller source](native/reserve/orbit_control.cpp) · [Full course comparison](verification/matched-reserve-crosscheck.json)

An independent reviewer selected a warm start before seeing its outcome. Across five simulated minutes the periodic controller held the tool to 0.178 mm RMS error and adaptive parking scored 8.928 mm. Both respected the modeled limits. The periodic controller accumulated 821.6 radians of joint travel across the three joints. On the public cold case, the original researchers' released SS-Epi controller scored 70.806 mm with their fitted thermal law and this direct-torque simulation. [Signed warm comparison](verification/independent-warm/held-warm-native-aggregate.json) · [Published controller score](verification/published-ss-epi-300s.json)

A second sealed test moved the target 40 µm. Over five minutes the same native controller reduced whole-mission tool error from 8.830 to 2.326 mm. It used 823 radians of joint motion against 3.11 for parking. This bounds what we can claim about transfer to a neighboring point. [Signed transfer](verification/independent-transfer/README.md)

A cold one-minute test can finish before a stationary arm needs to move. An ideal simulator can also conceal a late actuator command. We report source-plant results, QNX compute time and host transport separately. On the emulated guest, 252 of 120,000 decisions exceeded 2.5 ms. The source physical calibration had about one degree of error. Physical driver behavior, hardware endurance and clinical use remain open questions.

In the authors’ asynchronous Gazebo simulator, our initial implementation exceeded the speed limit. Accounting for the measured actuation delay brought peak speed down from 2.224 to 1.925 rad/s on the Windows five-second test, with whole-course error of 18.03 mm versus 26.60 mm for the published controller. On the emulated QNX guest this improvement did not transfer. The arm reached 8.43 rad/s before the first nonzero torque arrived. A separate finding affects how these runs are scored. Over a minute, the published controller received temperatures below the cap while heat reconstructed from applied effort crossed it at 41.07 seconds. [Gazebo evidence](gazebo/README.md)

Under squared driver heating the direct transition to periodic motion lost to parking. Waiting until the arm had used its initial thermal reserve recovered a five-minute gain in matched native QNX runs and in the Windows reference. Error went from 9.132 to 8.821 mm and time within 9 mm rose from 46 to 299 seconds. Total joint travel increased from 3.1 to 548.0 radians. [Squared-heating tests and source](squared-feedback/README.md) · [Fixed-schedule Gazebo mission replay](replay/index.html?course=synchronous)

At this same target, the right tool load changes the decision. A known 100 g point load allows an exact stationary hold, while zero and 500 g rule one out in the modeled arm. Three certified postures cover every known mass from 77.381 to 150.331 g, including the least favorable fitted calibration. In the 100 g source simulation a four-second approach and subsequent stationary hold averaged 5.663 mm of error over five minutes. The published solver, supplied the same mass, averaged 99.397 mm. Joint travel was 3.021 versus 809.075 radians. A fresh 60 s test put the loaded controller on QNX and verified every one of its 24,000 torque decisions against the Windows reference. [Recorded loaded course](verification/payload-cold/README.md) [Independent load-sensitive posture audit](verification/independent-stationary-payload.json)

## Reproduce it

Even when both plausible heating laws must be satisfied, joint motion can keep the tool closer to the requested point. At the hottest calibration one cycle holds within 8.401 mm. Every stationary posture within 9.10 mm exceeds the steady-state limit. The same motion tolerates any fixed, equilibrium-matched loss exponent between one and two. That is a guarantee for steady operation on the modeled arm. The separate cold-start missions charge the time and error required to reach a cycle. [Independent verification](verification/independent-tight-frontier.json) · [Five-second Gazebo replay](replay/index.html?course=gazebo)

We used Codex research agents to develop the software, run the experiments and independently audit the recordings on one PC. The public film uses original graphics and English captions. The public source package includes a local SDK build, a portable regrade of the recorded feedback and original graphics. A second investigator fetched the pinned inputs and rebuilt all three QNX binaries byte for byte. The full source-plant replay regenerated every archived control input byte for byte for all three public controllers. [Build and run instructions](README.md) · [Independent build receipt](verification/independent-rebuild.json)
