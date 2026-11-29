# Holding still by moving

## A certified separation between stationary and periodic holding in a temperature-limited robot arm

Research manuscript · November 29, 2026 · Unpublished working draft

### Abstract

We study a planar robot arm whose motors can overheat while holding a tool still. On its published model, an explicit 3.023 s joint cycle maintains an exact tool position indefinitely under a 35 °C limit. Every stationary posture within 3.50 mm eventually exceeds the limit. The result depends on the fitted heating law. Across equilibrium-matched absolute and squared loss and every fixed exponent between them, another cycle holds within 8.401 mm while every stationary posture within 9.10 mm fails at adverse calibration. In a cold five-minute simulation controlled by native QNX, the original periodic strategy reduced whole-mission error from 8.894 to 2.306 mm and increased joint travel from 3.107 to 823.027 rad. In the authors’ Gazebo world under matched scheduling, native QNX, adaptive parking and the released SS-Epi controller scored 4.426, 8.037 and 38.606 mm over 60 s. Asynchronous startup reversed the native advantage. A known 100 g tool restored stationary feasibility at the same point. These are model and software results.


### Motivation and related work

Robot operators can encounter a limit while a tool is motionless. A joint motor continues to supply gravity torque, and its driver may reach its temperature limit long after the tool arrives. Peternel and colleagues used kinematic redundancy to redistribute load away from stressed motors. De Benedittis and colleagues used hierarchical predictive control to treat temperature as a constraint and demonstrated load redistribution on a physical planar arm. Their 300 s hold changes posture as the drivers warm. These results motivate a different question. Is there a position where the best possible stationary posture fails throughout a neighborhood, yet an explicit periodic motion preserves exact tool position indefinitely? [Peternel et al., IROS 2018](https://doi.org/10.1109/IROS.2018.8594196) · [De Benedittis et al., IEEE TCST 2026](https://doi.org/10.1109/TCST.2026.3721130)

Maciejewski analyzed the dynamics and torque limits of joint motion with a stationary tool. Jorgensen and colleagues tested thermally informed recovery postures on NASA's Valkyrie. Tan and colleagues optimized thermally constrained waypoint motions. A Siemens patent describes trajectory planning that accounts for heating during static holds. Our comparison bounds the error of every stationary posture and checks an explicit moving alternative across infinite time. [Stationary-tool dynamics](https://www.engr.colostate.edu/~aam/pdf/journals/7.pdf) · [Thermal inverse kinematics](https://arxiv.org/abs/1902.00187) · [Thermal trajectory optimization](https://doi.org/10.1007/978-3-319-96728-8_1) · [Siemens disclosure](https://patents.google.com/patent/DE102020210779B3/en)

### Robot and thermal model

The simulated robot is the authors' unloaded three-revolute-joint arm. The tool position constrains two coordinates in the vertical plane, leaving one internal degree of freedom. Each joint has a 2 rad/s speed bound and a 2.7 Nm effort bound. The driver model for motor j is dTⱼ/dt = −α(Tⱼ − Tₐ) + β|τⱼ|. We use 25 °C ambient and the authors' 35 °C physical-experiment cap. Their identified central values are α = 0.0456 s⁻¹ and β = 1.839 °C/(Nm·s). Favorable bounds use α = 0.0461, β = 1.830. Adverse bounds use α = 0.0451, β = 1.848. We use the rectangle formed from the reported marginal intervals as a sensitivity range. The authors measured driver temperatures on hardware. Our temperatures are model outputs. [Published derivation, calibration and experiments](https://ddebenedittis.github.io/keep_it_cool_website/)

<!-- page -->

### Certificates and search

For stationary q, motor j requires its gravity torque gⱼ(q). Its equilibrium temperature is Tₐ + (β/α)|gⱼ(q)|. We enclose the minimum over all admissible stationary configurations of the maximum over motors. A separate interval search covers permissible positions throughout a disk around the target. A second search constructs a nearby feasible posture as a positive control. The certificate at node 73 covers 12 position cells and 1,858 angle boxes. A pointwise best posture alone would leave the spatial tolerance unproved.

For moving postures, we describe the exact-tip inverse-kinematics curve by one scalar and give that scalar a degree-seven Fourier trajectory. Source geometry then determines joint position, velocity and acceleration. Inverse dynamics gives each required torque. For each motor, the heat update over one complete cycle is an affine contraction. Its fixed point gives the periodic steady thermal state without choosing a finite warm-up time. We enclose torque and speed between samples. For the continuous heat calculation, independently computed interval torque bounds feed upper and lower constant-forcing thermal equations on each interval. Positive comparison and periodic closure enclose every temperature throughout each cycle. The 0.5 and 0.25 ms refinements remained inconclusive at node 73. At 0.125 ms, 24,184 intervals gave the stated upper bound.

The original circle supplies 128 exposed locations. Thirty-two were stationary-infeasible at nominal fitted coefficients. An initial sinusoidal family failed at all 32. Later optimization searched selected locations. The solver reached its iteration cap on several candidate waveforms. The frozen coefficients, independent inverse-dynamics calculation and interval evaluations establish the two results below. Global optimality of the moving solution is open.

| Quantity | Node 73 | Node 74 |
|---|---:|---:|
| Stationary exclusion radius, favorable model | 3.50 mm | 0.25 mm |
| Distance to a feasible static posture, favorable model | ≤4.619 mm | ≤0.338 mm |
| Best exact static equilibrium peak, favorable lower bound | 35.31415 °C | 35.02307 °C |
| Moving cycle period | 3.023 s | 3.013 s |
| Moving steady peak, adverse, 1 ms upper bound | 34.931620 °C | 34.648486 °C |
| Moving steady peak, adverse, continuous upper bound | 34.994341 °C | Open |

The independently regraded set of 24 optimized waveforms agreed with source-URDF Pinocchio temperatures within 1.42 × 10⁻⁸ °C. A nonauthor reproduced the archived node-73 certificates byte for byte. The two target locations were selected during development.

![Four arm postures with a common tip, the stationary exclusion disk, and two driver temperature traces across a cycle.](figures/fixed-tip-node73.png)

**Figure 1.** Four positions within one joint cycle share a tool position. The open circle is one feasible nearby stationary control. The temperature curves use the adverse model. The dotted line bounds the most favorable stationary solution at the exact target.

<!-- page -->

### Finite missions and native execution

The source Pinocchio model integrates rigid-body dynamics at 1 kHz with a midpoint step. The controller sees 400 releases per simulated second. Each native QNX decision receives measured joint positions, velocities, modeled driver temperatures and rigid-body terms, then replies with joint torque. The source plant clamps the command to ±2.7 Nm and integrates the resulting motion and heating. Every acquisition tick counts. We retain the command request, native reply, applied torque and source state. A synchronized simulator waits for each reply. We report QNX computation, host-to-guest latency and any delayed-actuator tests as distinct measurements.

The published simulation uses 60 s and a 40 °C cap. The authors' hardware experiments use 300 s and 35 °C. Our five-minute endurance task selects the node-73 fixed point from their published circle and uses the latter duration and cap with the fitted model. This is a reference adaptation. Comparison runs share the target, initial condition, physics and limits. The primary outcomes are full-course Cartesian RMSE, highest temperature, and observed limit violations. We also report the final-second error, refusals, and wall-clock cost. A percentage improvement alone cannot establish a successful mission. [Original conditions and scoring](https://ddebenedittis.github.io/keep_it_cool_website/)

In complete 60 s nominal cold starts at nodes 73 and 74, the exact stationary controller reached its targets. Whole-course RMSE was 8.040 and 7.688 mm, respectively. Peak temperatures were 34.807 and 34.531 °C. Node 74 had one 1 ms speed excursion. From a cold start there is enough thermal reserve to hold the exact configuration for this length of time. This observation led to a stronger comparison that spends the available reserve at the target before changing posture.

### Matched native QNX missions

On the public cold endurance task, the adaptive comparison initially holds the exact minimax-gravity posture. Its temperature-dependent policy preserves enough thermal reserve to transfer to a nearby sustainable parked posture. Both controllers completed all 300,000 physical ticks, made 120,000 native control decisions, and had zero sampled speed, effort-clipping or temperature violations. Summed absolute joint motion includes acquisition and all three joints.

| Five-minute public task | Periodic hold | Adaptive park |
|---|---:|---:|
| Whole-mission Cartesian RMSE | 2.305641 mm | 8.893818 mm |
| Final-second Cartesian RMSE | 0.140133 mm | 9.128934 mm |
| Maximum modeled driver temperature | 34.931804 °C | 34.999998 °C |
| Accumulated joint travel | 823.027 rad | 3.107 rad |

A third native QNX controller used the same moving acquisition for the first 1.5 s, then spent the initial thermal reserve at the target before entering the same periodic orbit. It scored 2.304762 mm whole-mission error and 0.149876 mm in the final second. Total travel fell to 673.699 rad, 18.14% below continuous motion. Its highest driver temperature rose to 34.995637 °C. Both runs respected the modeled limits. Across 300,000 physics ticks, the corresponding Windows realization agreed to floating-point rounding. [Matched reserve grade](verification/matched-reserve-crosscheck.json)

<!-- page -->

### Independent tests of the unchanged periodic controller

The referee committed the initial conditions and a separate target shift before evaluating either controller. Each policy then made 120,000 fresh native QNX decisions per case, driving the source arm through all 300,000 physical steps. The original periodic controller retained its 3.023 s cycle. The parking controller used its frozen temperature-dependent retreat and, for the shifted task, its registered stationary-posture search. Both outcomes include acquisition and all three joints.

| Five-minute held case | Warm periodic | Warm park | Shifted periodic | Shifted park |
|---|---:|---:|---:|---:|
| Whole-mission tool RMSE (mm) | 0.178301 | 8.927778 | 2.326240 | 8.830053 |
| Final-second RMSE (mm) | 0.108757 | 9.128934 | 0.140105 | 9.089102 |
| Total joint travel (rad) | 821.623 | 0.098 | 822.985 | 3.113 |
| Sampled limits crossed (1 ms ticks) | 0 | 0 | 0 | 1 |

The warm case tests transfer to an unseen starting state at the original tool location. The second case tests a cold start after a 40 µm radial shift. Its maximum driver temperatures were 34.929330 and 34.999998 °C. Parking exceeded the 2 rad/s speed limit for one tick at 18 ms, reaching 2.000001337 rad/s. The protected comparisons support local transfer under the fitted model. Both show a substantial cost in joint travel.

The custodian signed the public results and the hashes of the private conditions and full assessment. The public release includes the verification key and commands for checking receipt integrity. [Signed warm comparison](verification/independent-warm/held-warm-native-aggregate.json) · [Signed shifted-target comparison and custody instructions](verification/independent-transfer/README.md)

<!-- page -->

### QNX timing and simulator pacing

The QNX process received each request through MsgReceive, evaluated the controller and returned torque through MsgReply. The source simulator waited for each reply. On this software-emulated guest, the periodic controller's median compute time was 0.113402 ms, its 99th percentile was 0.626444 ms, and its maximum was 175.030397 ms. Of 120,000 requests, 252 exceeded 2.5 ms and 275 exceeded the next scheduled 2 or 3 ms release. The host-to-guest median round trip was 3.3824 ms. Native preflight took 352.732 ms before simulated motion began. These observations qualify the synchronized mission score.

### Continuous target region

The constructive example covers a two-dimensional set of commands. Keep the same Fourier shape, set its period to 3.040 s and recompute the inverse-kinematic chart at each target. Sixty-four closed 25 by 25 µm boxes tile a 200 by 200 µm square centered on node 73 in the vertical plane. For every target in every box, the continuous periodic orbit satisfies the mechanical limits. The largest certified driver temperature is 34.997108 °C. An independent referee checked exact box coverage and the complete time interval in every box. Across 513 source Pinocchio samples at the center, corners and edge midpoints, the largest torque discrepancy was 1.03 × 10⁻⁸ Nm. The certificate describes steady periodic operation. Starts and controller transport are evaluated separately. [Region certificate](proofs/inputs/region-200um-cover-v1.json) · [Independent dynamics audit](verification/independent-target-region-200um.json)

### Comparison with the released controller

The original authors' released SS-Epi hierarchical controller also ran on the same cold 300 s target, plant, controller cadence and adverse thermal coefficients. Its temperature ceiling held and its effort requests stayed within the actuator range. Its whole-mission RMSE was 70.806340 mm, its final-second RMSE was 22.440775 mm and the simulated joints exceeded 2 rad/s on 20,688 of 300,000 physical ticks. The peak was 5.206895 rad/s. This comparison uses the released controller in the direct-torque simulator. The physical experiments also used a low-level motor controller whose exact gains were unavailable. [Independent source-controller grade](verification/published-ss-epi-300s.json)

The independent stationary controls explain the tracking advantage. Exact static holding was accurate until the modeled driver first crossed the cap at 60.558 s. The nearby sustainable posture respected the cap but scored 9.805 mm over five minutes. A separate exact-then-park implementation scored 8.942 mm within the limits. A variable-posture controller exceeded the speed limit after its instantaneous constrained solver ran out of admissible commands.

![Whole-course error, joint travel and constraint outcomes for the public cold simulation.](figures/benchmark-controls.png)

**Figure 2.** Every row uses the same five-minute cold start, tool target, thermal law and unconstrained free-space robot dynamics. Whole-mission tracking and aggregate travel are shown on logarithmic axes. The limit column reports failures of the modeled joint-speed or driver-temperature constraint. [Published controller and complete scores](verification/published-ss-epi-300s.json)

<!-- page -->

### Structural model sensitivity

For a second heating law, we replace absolute torque by squared torque divided by the constant torque sustainable at 35 °C. This preserves the stationary equilibrium boundary for each calibration corner. The published squared-fit coefficients were unavailable. A sustainable trajectory under this matched squared law requires every motor's long-run root-mean-square torque to stay below the corresponding rating. We search for a nonnegative weighted sum of squared motor torques plus the time derivative of a bounded periodic storage function. Its derivative averages to zero over indefinite operation. An interval lower bound on the whole exact-tip curve and speed range then applies to arbitrary sustained motion, including motions outside our Fourier search.

Among the 32 nominally stationary-infeasible points, the first directed calculation excluded 30 from indefinite exact holding under squared heating. At node 73 a refined cover gave a minimum worst-motor RMS of 0.25191678 Nm, above the favorable rating of 0.25191257 Nm. A richer storage function, cubic in phase velocity, also excluded node 74 at nominal calibration. Its lower bound was 0.2479617563 Nm against 0.2479608483 Nm. Both node-specific covers closed at dyadic depth 18 and their units and coverage were checked independently. The final point, node 43, required a new numerical search. We minimized the pure quadratic loss analytically over unrestricted acceleration and bounded squared phase speed, then used a linear program to refine the storage coefficients. A separate directed checker accepted 25,865 dyadic phase cells through depth 20. Its worst-motor RMS lower bound was 0.2481733387 Nm, above the nominal rating of 0.2479608483 Nm. An independent inventory verified complete nominal exclusion on all 32 nominated targets. [Whole-circle verification](verification/squared-inventory-v3.json) Thus both positive fixed-tip examples depend on the form of the loss law even when its stationary boundary is held fixed.

Reoptimizing the waveform for heating-law uncertainty changed the result again. At adverse calibration, a node-73 cycle of 3.017 s passed continuous mechanical and thermal checks with a 1.4% squared component (peak at most 34.985975 °C). At node 74 a 2.883 s cycle passed at 11% (34.977046 °C). For a normalized exponential heat kernel the mean squared load is at least the square of the mean absolute load. If the mixture stays below the common equilibrium rating, the absolute-load response also stays below it. Positivity and linearity in the mixture weight therefore extend each certificate down to zero squared weight. These fractions describe equilibrated model families. [Node 73 mixture certificate](proofs/inputs/region-0um-1tiles-3017ms-64sub-block-grid96-mix0.014-v1.jsonl) · [Node 74 mixture certificate](proofs/inputs/region-0um-1tiles-2883ms-64sub-block-grid96-mix0.11-node74-v1.jsonl)

The same recorded actuator commands can discriminate the two assumptions in simulation. Replaying the cold native course reconstructed every observed temperature to within 5 × 10⁻¹² °C. For periodic holding, the absolute and matched squared predictions first differed by more than the source's 1.03 °C calibration RMSE at 2.932 s, while both still respected the cap. Under matched squared heating the predicted cap crossing occurred at 15.211 s. Mixing even a small squared term matters on this particular trace. The largest weight consistent with the cap over all 300,000 steps was 0.006360 at the adverse corner. This is a sensitivity calculation using identical torques. A controller receiving different measured temperatures could change its actions. [Reproducible torque-tape analysis](verification/heat-law-tape.json)

When the source simulator instead sent the changed temperatures back to the controller, full squared heating produced a different failure. Over 60 s the frozen periodic controller's Windows build scored 66.116 mm whole-course error, reached 35.00447 °C, and exceeded the modeled cap on 906 ms. Its final-second error was only 0.133 mm. Adaptive parking scored 9.150 mm with 19 ms over cap. Feedback changed both motion and temperature. A final-second score alone would conceal the periodic controller's lost accuracy. [Periodic feedback grade](verification/heat-feedback/direct-phase-square-60s.json) · [Adaptive feedback grade](verification/heat-feedback/adaptive-static-square-60s.json)

<!-- page -->

### Approximate holding under uncertainty in driver loss

How close can a tool remain to its command when driver loss is uncertain? We searched from published circle node 73 toward a known sustainable stationary posture. For each calibration we optimized four periodic candidates. We sampled the better shapes at 0.1 mm offset increments and eleven candidate periods, regraded the finalists at 1 ms with the source dynamics, then bounded the selected orbit over continuous time. We separately covered all stationary postures inside each reported disk. The cutoffs are feasible moving witnesses and excluded stationary radii. Global optimality of the moving witnesses is open.

| Calibration | Moving offset | Static disk excluded | Absolute-loss upper | Squared-loss upper |
|---|---:|---:|---:|---:|
| Favorable | 3.300 mm | 4.600 mm | 34.978247 °C | 34.995072 °C |
| Nominal | 6.100 mm | 6.870 mm | 34.978555 °C | 34.992487 °C |
| Adverse | 8.400 mm | 9.100 mm | 34.970582 °C | 34.974536 °C |

Offsets in the table are rounded to 0.001 mm. The adverse witness has directed distance at most 8.400000000004 mm and a 2.716 s period. Nearby positive controls show sustainable stationary positions at 4.6185, 6.8942 and 9.1290 mm. A nonauthor independently reconstructed all three critical motions from the source URDF, using Pinocchio inverse dynamics. [Independent frontier audit](verification/independent-tight-frontier.json) · [Moving enclosures](proofs/inputs/robust-offset-frontier-certified-v1.jsonl) · [Stationary exclusions](proofs/inputs/robust-offset-tight-static-v1.jsonl)

Let u denote absolute motor torque and r = 10α/β its continuous 35 °C rating. For any fixed exponent p between one and two, the normalized driver loss is r(u/r)ᵖ. Weighted arithmetic–geometric mean bounds this load by (2−p)u + (p−1)u²/r, including at zero torque. Temperature rise is a positive linear filter. The periodic temperature for that upper load is the same fixed mixture of the two endpoint temperatures, both certified below 35 °C. The least cooling and largest forcing across the fitted coefficients occur at the adverse corner. Each motor may have its own fixed exponent. A stationary motor is feasible exactly when u ≤ r for every exponent. From ambient on the adverse orbit, one waveform therefore works throughout this model family. A 1 ms source-Pinocchio check covered 21 exponents per calibration. [Reproducible power-law check](verification/frontier-power-family.json)

These bounds imply a neighborhood of robot commands. Move the request at most 0.349 mm from node 73. The same orbit then holds within 8.750 mm while every stationary posture safe throughout the family has error greater than 8.751 mm. This follows directly from the triangle inequality. Cold-start acquisition requires a separate feedback test.

The conclusion depends on how the heating law varies. When dissipation could switch at each torque to the larger endpoint loss, a 1 ms regrade of the earlier 8.7 mm orbit reached 35.470 °C. A separate four-seed optimization at an adverse 9.029 mm offset still reached 35.0144 °C. We found no feasible orbit in that stronger search. A historical constant-joint-speed self-motion circuit adapted to the same offsets also failed the cap at all 42 screened rate/direction choices per case. [Switching-loss search](proofs/inputs/pointwise-offset-edge-v1.jsonl) · [Constant-speed circuit](proofs/inputs/constant-joint-speed-circuits-v1.jsonl)

<!-- page -->

### Adding weight can restore stationary holding

Payload-dependent balancing and its effect on joint torque have been studied for decades. Lim, Cho and Chung analyzed these effects for balanced manipulators. Here we ask which masses permit indefinite stationary operation at a specified tool target under a measured driver model. The source authors tested robustness with an unmodeled 0.5 kg payload. We placed an ideal point mass at the EE frame and held the same joint paths in the original Pinocchio arm. At a fixed tip its acceleration vanishes. The required torque at each joint changes affinely with mass through the gravity wrench. At 500 g the unchanged exact-tip orbit reached 54.516 °C under the fitted absolute-loss law. The 8.4 mm orbit reached 56.359 °C with absolute loss and 123.651 °C with matched squared loss. These are steady thermal model predictions for the prescribed kinematics. Independent inverse kinematics, differentiated trajectories and planar gravity calculations reproduced the temperatures to within 10⁻⁷ °C. [Task and protocol](proofs/payload-design.json) · [Independent source inverse dynamics](verification/independent-point-payload.json)

Moderate loads behaved differently. At 100 g the continuous absolute-loss temperature bound for the exact-tip orbit was 34.599 °C. On the 8.4 mm orbit the upper bounds were 33.945 °C for absolute loss and 33.147 °C for squared loss. Both orbits satisfied their mechanical limits. The torques that realize each orbit depend on the attached mass. For a fixed exponent the heat input is convex in that mass. The positive thermal filter therefore bounds the full interval of constant loads from 0 to 100 g by the unloaded and loaded endpoint temperature histories. This applies from ambient on the orbit. It gives no guarantee for an unknown payload suddenly attached during motion. [Continuous endpoint certificates](verification/continuous-point-payload-100g.json)

At exactly 100 g a stationary posture also became feasible. We covered the complete exact-tip configuration curve and 0–500 g payload domain with outward-rounded torque constraints. With 65,536 angle cells the adverse inner mass band was 77.381–150.331 g after inward rounding. Every possible mass lies inside 76.965–150.357 g after outward rounding. Three overlapping fixed-posture witnesses cover the inner band. A separate calculation confirmed the inner interval to within 0.000005 g at its lower end and independently excluded zero and 500 g even at favorable calibration. At a known intermediate payload a robot can remain on target without accumulating joint travel. For an unknown constant payload that can include zero, a guarantee based only on stationary postures still fails. [Full mass coverage](verification/static-payload-band.json) · [Independent stationary witnesses](verification/independent-stationary-payload-refined.json)

![Thermal response of the moving orbit and certified stationary load bands.](figures/point-payload.png)

**Figure 3.** Left, the hotter of three modeled drivers at each sampled point load for the adverse 8.4 mm orbit. Right, the dark band consists of proven feasible stationary loads. The gray edges bound the remaining uncertainty. The kinematic center and URDF are the same across all three calibrations.

<!-- page -->

### Reaching the stationary posture with a 100 g tool

A steady-state certificate leaves out the work of getting to the posture. We added a known 100 g point load at the end-effector frame of the published Pinocchio arm. Both controllers started in the authors’ cold pose. The stationary controller followed a frozen four-second quintic approach and then held the certified posture. The released fitted SS-Epi solver received the same payload in its optimization model. Both controllers ran in Python on Ubuntu 24.04 under WSL on the same PC. Each arm ran for 300 s with 300,000 physical ticks and 120,000 control decisions. The entire approach counts toward the error.

| Loaded, cold, 300 s in source Pinocchio | Approach and hold | Released SS-Epi |
|---|---:|---:|
| Whole-mission tool error | 5.663 mm | 99.397 mm |
| Final-second tool error | <0.001 mm | 83.149 mm |
| Highest modeled temperature | 34.820 °C | 35.000 °C |
| Maximum joint speed | 0.632 rad/s | 4.918 rad/s |
| Time over 2 rad/s | 0 s | 17.685 s |
| Accumulated joint travel | 3.021 rad | 809.075 rad |
| Absolute mechanical work | 0.596 J | 163.485 J |
| Integral of absolute torque | 196.057 Nm·s | 182.916 Nm·s |

The stationary arm remained within 3.5 mm from 3.432 s onward and reached the holding posture by 4.731 s. It used less travel and mechanical work, but more integrated torque. The stationary method receives the certified posture as a joint reference. The comparison tests the entire choice of posture and feedback for one known payload and target. Other controllers could use the same reference. Separately, a frozen Windows C++ process supplied 24,000 causal decisions to a fresh 60 s run of the same Pinocchio plant under WSL. A separate reviewer reconstructed all 300,000 loaded steps per controller. Independent inverse dynamics agreed with every applied effort within 2 × 10⁻¹¹ Nm. For the Windows causal run, independent wire and dynamics checks also matched every applied effort. [Code, protocol and retained recordings](verification/payload-cold/README.md)

The same frozen C++ controller then ran on QNX. Across 60 s of lockstep source physics all 24,000 native replies drove the next movement. The full request and effort tapes matched the Windows causal run byte for byte. Whole-course error was 12.662683 mm and travel was 3.020783 rad. No sampled limit was crossed. The TCP relay took 167.75 s of wall time. The plant exited successfully. The transport wrapper returned 1 at teardown after the last torque had been applied. A slower SSH attempt preserved 21.368 simulated seconds. [Native and host traces](verification/payload-cold/README.md)

![One-second tool error and peak joint speed during the complete cold acquisition and hold with a known 100 g point load.](figures/known-load-300s.png)

**Figure 4.** Each interval shows RMS tool error or maximum joint speed over 1,000 consecutive signed physics ticks. The curves include the first four seconds of acquisition. Every physical sample contributes to the five-minute scores. [Figure reproduction](payload_figure.py)

<!-- page -->

### Can the squared-loss orbit help a robot that starts cold?

A proof from an already moving orbit leaves open the cost of getting there. We returned the arm to the authors' original pose, with all three drivers at 25 °C. We compared controllers on the same 300 s source-Pinocchio course under squared heating. Each received 120,000 feedback decisions. We scored all 300,000 physical steps against the original requested point. The finite controller used the earlier certified 8.7 mm orbit. The tighter 8.4 mm orbit has a separate steady-operation certificate.

| Windows closed-loop result | Whole RMS | Final-second RMS | Joint travel | Peak heat |
|---|---:|---:|---:|---:|
| Direct transition to orbit | 10.164 mm | 8.715 mm | 636.92 rad | 34.874 °C |
| Adaptive stationary park | 9.132 mm | 9.129 mm | 3.11 rad | 35.000 °C |
| Park first, then enter orbit | 8.821 mm | 8.714 mm | 547.97 rad | 34.995 °C |

The direct transition lost on whole-mission accuracy. The revised controller used the same first 42,133 physical samples as adaptive parking. It then joined the orbit through a two-second transition. This recovered 0.311 mm of whole-course RMS error and increased time within 9 mm of the requested point from 45.798 to 299.208 s. It incurred an additional 544.86 radians of joint travel and 121.41 joules of absolute mechanical work. All three controllers met the modeled constraints. A thermal headroom of 0.004913 °C is much smaller than the published hardware calibration error. [Models, wire tapes and reproduction](squared-feedback/README.md)

Both cold five-minute finalists then ran on the QNX guest. Adaptive parking scored 9.132326 mm and the delayed moving policy scored 8.821200 mm. Both completed 300,000 ticks and 120,000 native decisions. The hottest driver during motion reached 34.995087 °C and the peak speed was 1.999986 rad/s. Every sampled temperature, torque and speed remained inside the modeled limits. The QNX and Windows missions agreed to the precision shown. [Native and Windows squared-loss evidence](squared-feedback/README.md)

Horizon mattered. On the cold 60 s course the revised controller scored 9.257 mm, adaptive parking 9.146 mm, and a posture selected for the finite thermal budget 9.112 mm. In a separate warm 60 s check the revised controller scored 10.302 mm against adaptive parking at 10.428 mm. These are deterministic course comparisons. The warm condition was a development check. [Case definitions and signed results](squared-feedback/cases.json)

<!-- page -->

### Transfer to the published Gazebo world under matched timing

Gazebo Harmonic integrated the authors' three-joint arm in DART with its authored −9.8 m/s² gravity and 1 ms physics step. The same signed gate released a controller action every alternating three and two physics ticks, preserving the published 400 Hz opportunities. DART advanced using the returned torque. Each controller received its own resulting state, including heat integrated from applied effort. The native QNX build used the field gravity and its previously selected periodic trajectory. SS-Epi used the released optimization code. The platform comparison tests the resulting control policies. It does not isolate an operating-system effect.

Each controller received all 24,000 decision opportunities. An independent regrade checked the 60,000 physical steps, every native request and reply, and the torque used by DART. We also ran our strongest finite adaptive parking control from the same cold start on Windows, with the same gravity compensation and timing. [Fixed-schedule Gazebo runner and signed tapes](gazebo/synchronous/README.md) · [Common-horizon replay](replay/index.html?course=synchronous)

| Same 60 s physical mission | Whole RMS | Final-second RMS | Joint travel | Over-speed |
|---|---:|---:|---:|---:|
| Periodic hold, QNX | 4.426 mm | 0.073 mm | 144.109 rad | 0 ms |
| Adaptive park, Windows | 8.037 mm | <0.001 mm | 3.018 rad | 0 ms |
| Published SS-Epi | 38.606 mm | 60.499 mm | 58.325 rad | 962 ms |

Compared with parking, periodic holding reduced whole-course RMS error by 44.9% and peak modeled temperature from 34.933 to 34.311 °C. Parking reached 3.5 mm sooner, at 0.911 s compared with 1.107 s, and settled to a smaller final error. The periodic controller incurred 141.091 rad of extra joint travel. All three stayed below the modeled thermal cap. The published solver crossed the 2 rad/s limit, reaching 4.875 rad/s.

![Tool error and joint speed from matched recorded Gazebo courses.](figures/gazebo-fixed-schedule.png)

**Figure 5.** Common-time samples from the Gazebo physics witness. The broken horizontal line is the published joint speed limit. The offline plot displays each tenth physical sample. The reported scores use every 1 ms physics sample.

<!-- page -->

### Asynchronous field check

We also ran the released ROS 2 Jazzy effort interface in Gazebo Harmonic with DART physics. A read-only observer sampled all three joint states and the effort at the physics boundary every millisecond. From the identical paused physical epoch, the first five seconds gave 26.602 mm whole-course error for the released controller and 17.997 mm for the periodic controller's Windows build. The periodic policy exceeded the 2 rad/s limit on 465 ms and peaked at 2.224 rad/s. The released controller stayed within the speed limit. The two runs dispatched 1,003 and 1,513 control callbacks inside the common window, respectively. In the source run the simulated temperature published by the observer peaked at 27.783 °C across its controller-release window. Heat reconstructed from effort actually applied in DART reached 29.495 °C in that window. On a separate uninterrupted 60 s source run, applied-effort heat crossed 35 °C at 41.074 s from the common paused epoch and peaked at 36.135 °C. The controller observed at most 34.531 °C. Whole-course tracking error was 22.588 mm. This exposes a concrete failure of command-topic thermal feedback in the asynchronous field simulator. [Source field recording and independent score](gazebo/recordings/published-ss-epi-5s/grade.json) · [Periodic field recording and independent score](gazebo/recordings/windows-periodic-5s/grade.json)

A revised periodic controller uses an observed range of sample-to-actuation delays and a lower acquisition speed. On the five-second Windows field run its whole-course error was 18.027 mm, its final-second error was 1.427 mm and it peaked at 1.925 rad/s. All 5,000 physical ticks respected the limits. Source SS-Epi scored 26.602 mm on the same horizon. This short course tests acquisition. [Revised field recording](gazebo/recordings/windows-guard-5s/grade.json)

![Observed and reconstructed temperatures over the first 60 seconds of the published controller's asynchronous field mission.](figures/gazebo-thermal-observer.png)

**Figure 6.** The original observer advances its thermal model by a fixed step per timer callback. Its 35,935 publications covered 60,000 actual physics steps. Integrating the previously observed effort over elapsed simulated time reduced temperature RMSE from 1.145 °C to 0.00231 °C on the same command history. The left panel compares the hottest modeled driver and the observer. The right panel plots the hottest-driver error of the elapsed-time calculation. The modeled heat from applied effort first crossed the cap at 41.074 s. [Field recordings and independent grade](gazebo/recordings/published-ss-epi-60s/common-grade.json) · [Matched observer evaluation](gazebo/recordings/published-ss-epi-60s/observer-time-controls.json)

<!-- page -->

### What happened when asynchronous feedback stopped

With the emulated QNX worker connected to the original ROS graph, the canonical controller issued 100 native commands. Its last command carried a simulated time of 0.440 s. DART continued through the five-second evaluation. For the final 4,454 physics steps the applied joint-command vector stayed identical. Whole-course error reached 37.917 mm, with 365 over-speed steps and a 2.665 rad/s peak. The field runner recorded an incomplete course. The same controller's synchronized five-minute result therefore establishes an algorithmic gain under its specified schedule. [Native transport failure and signed trajectory](gazebo/recordings/qnx-periodic-5s/execution-status.json)

The delay-aware QNX worker finished all five simulated seconds and issued 1,408 native control replies. Its first nonzero effort reached DART at 165 ms. The arm had already reached its fastest measured speed, 8.434 rad/s, at 135 ms. The run scored 41.915 mm whole-course error with 181 over-speed ticks. The corresponding Windows run delivered its first nonzero effort at 18 ms. The native result rules out a general asynchronous acquisition advantage on this PC. [Independent native field grades](verification/independent-async-five-second.json)

A 60 s experiment gave the released controller temperatures reconstructed causally from signed, applied actuator effort. It stopped receiving control callbacks at 42.565 s, while physics continued through 60 s. Tracking RMSE reached 64.719 mm and modeled heat peaked at 36.648 °C. The final received temperature was bounded by 35 °C. Correcting the sensor calculation alone could not contain the stale actuator command in this run. At the last available observer sample the underlying physics was at 42.720 s. [Field grade](gazebo/recordings/published-applied-feedback-60s/field-grade.json) · [Observer coverage](gazebo/recordings/published-applied-feedback-60s/applied-observer.json)

A separate elapsed-time observer corrected the time integration of the most recently consumed torque. In live Gazebo its last control input arrived at 44.531 s. Every one of the 60,000 physical steps was retained, although the source runner timed out. Whole-course error reached 51.148 mm, the hottest driver reached 41.010 °C and 17,283 physical steps exceeded the thermal cap. The last 15.470 s passed without a fresh command. Accurate retrospective sensing and timely closed-loop actuation are distinct requirements. [Independent physical timeline](gazebo/recordings/published-elapsed-feedback-60s/coverage.json) · [Effort-based grade](gazebo/recordings/published-elapsed-feedback-60s/field-grade.json)

With the same per-step recorder flush and original observer, control messages stopped even earlier at 18.840 s. The arm remained comparatively close under its held torque, scoring 22.604 mm, yet exceeded the modeled cap for 18,638 ms and peaked at 36.093 °C. The three feedback runs therefore have different physical histories after message delivery stops. None kept the plant within the thermal limit. [Matched original observer](gazebo/recordings/published-original-flush-60s/field-grade.json) · [Actual control coverage](gazebo/recordings/published-original-flush-60s/coverage.json)

A longer run requested 300 s from the source ROS controller. The wall-clock limit cut the physical recording at 283.814 s. The last control callback carried time 189.557 s. Effort stayed unchanged over the last 93.010 s, and the observed physical course reached 166.544 mm RMS error, 42.469 °C and 31.827 rad/s. These measurements include the uncontrolled tail. [Wall-limited source recording grade](verification/published-source-through-wall-limit.json)

<!-- page -->

### What caused the initial native speed violation?

The asynchronous QNX trace first exceeded 2 rad/s at 27 ms. Applied effort stayed zero on all joints through 164 ms. We tested that observation in the same DART world. Both courses waited 165 ms before starting the same released SS-Epi solver. One applied zero torque while waiting. The other used conventional local gravity compensation, with the world's gravitational acceleration. The predeclared outcome included all five seconds, starting at the initial pose. [Protocol and field references](gazebo/synchronous/recordings/startup-165ms/design.json)

| Before SS-Epi takes over | Whole RMS | Final-second RMS | Peak speed | Over-speed ticks |
|---|---:|---:|---:|---:|
| Zero effort | 45.582 mm | 22.593 mm | 8.434 rad/s | 359 |
| Local gravity compensation | 26.398 mm | 22.573 mm | 1.979 rad/s | 0 |

Under zero torque the arm reached the independently observed native peak speed to within 0.000001 rad/s. Aligning the first post-release sample left less than 6 × 10⁻¹¹ rad/s joint-speed difference over 162 common samples. The raw comparison also reports the mismatch at identical absolute timestamps. Local gravity compensation eliminated the startup speed breach under this fixed handoff. Both runs used identical downstream software. An asynchronous deployment must still supply the initial effort in time. [Raw-tape calculation](gazebo/synchronous/recordings/startup-165ms/comparison.json) · [Independent URDF and free-fall audit](verification/independent-gazebo-startup.json)

### Scope and limitations

The fitted-law separation depends on torque history as well as geometry. A squared-torque term achieved 0.98 °C calibration RMSE on the same 25 constant-torque experiments used for the linear-in-absolute-torque fit. The source authors report comparable accuracy at their measurement resolution. The 0.006 °C margin of the continuous upper certificate is smaller than the fit error. Thus coefficient sensitivity within the stated law and structural uncertainty in the law lead to different conclusions. Independent sensing on a physical arm would be needed to establish hardware-level endurance or a temperature margin. No patient task or clinical outcome was tested.

Holding error, maximum temperature and amount of joint motion answer different operator questions. A moving arm incurs travel and may need clearance around its links even while the tool stays on target. The closed-loop QNX missions use unloaded free-space motion, ideal actuation and a software-emulated guest. The payload study separately prescribes trajectories on a loaded model. They establish neither physical clearances in a work cell nor hard real-time performance on production hardware.

### Reproducibility

The standalone package includes the source-plant reconstruction, request and reply tapes, interval checkers and the native build. A separate investigator fresh-extracted the source ZIP, checked its complete manifest, fetched the pinned inputs and rebuilt the three synchronized-course QNX binaries byte for byte. A clean five-second replay regenerated all 2,001 periodic and 2,002 adaptive requests exactly, including preflight. Full public replays regenerated all 120,001 periodic, 120,002 parking and 120,002 reserve requests. The SDK and guest are obtained locally through QNX. [Build and run instructions](README.md) · [Continuous trajectory certificate](proofs/inputs/fitted-driver-continuous-exponential-v1.json) · [Stationary exclusion certificate](proofs/inputs/fitted-driver-static-tolerance-v1.json) · [Clean replay](verification/independent-clean-replay/sample-provenance.json)

<!-- page -->

### References

Davide De Benedittis, Franco Angelini, Riccardo Incerpi, Lucia Pallottino and Manolo Garabini. “Keep It Cool: Optimal Control of Robotic Systems Under Temperature Constraints.” IEEE Transactions on Control Systems Technology 34, 3128–3139, 2026. The fitted driver model, arm and reference solver come from this work. [Article](https://doi.org/10.1109/TCST.2026.3721130) · [Authors' software and experiments](https://ddebenedittis.github.io/keep_it_cool_website/)

Luka Peternel, Nikos Tsagarakis and Arash Ajoudani. “A Method for Robot Motor Fatigue Management in Physical Interaction and Human-Robot Collaboration Tasks.” IEEE/RSJ International Conference on Intelligent Robots and Systems, 2850–2856, 2018. [Article](https://doi.org/10.1109/IROS.2018.8594196)

Anthony A. Maciejewski. “Kinetic Limitations on the Use of Redundancy in Robotic Manipulators.” IEEE Transactions on Robotics and Automation 7, 205–210, 1991. [Article](https://doi.org/10.1109/70.75903)

Steven Jens Jorgensen, James Holley, Frank Mathis, Joshua S. Mehling and Luis Sentis. “Thermal Recovery of Multi-Limbed Robots With Electric Actuators.” IEEE Robotics and Automation Letters 4, 1077–1084, 2019. [Article](https://doi.org/10.1109/LRA.2019.2894068)

Wei Xin Tan, Martim Brandão, Kenji Hashimoto and Atsuo Takanishi. “Trajectory Optimization for High-Power Robots with Motor Temperature Constraints.” Towards Autonomous Robotic Systems, 3–14, 2018. [Article](https://doi.org/10.1007/978-3-319-96728-8_1)

T. G. Lim, H. S. Cho and W. K. Chung. “Payload Capacity of Balanced Robotic Manipulators.” Robotica 8, 117–123, 1990. [Article](https://doi.org/10.1017/S0263574700007682)

### Verification roles and software

Development, custody of the protected inputs and reproduction were assigned to separate Codex agents within this project on one PC. The custodian retained protected conditions until the frozen policies had both completed. The independent checks in this draft refer to that separation of roles and to the separately implemented evaluators. Physical validation and external laboratory replication remain open.

The repository includes executable certificate checkers, the released model fetcher, native C++ sources, all build instructions and signed field recordings. The Git commit of the upstream model, source solver versions and receipt hashes identify what was actually run. The independent data in the package include untouched native missions, whole-course consumer replays and field failures. Each recorded result names the controller and execution platform. [Pinned upstream software](THIRD-PARTY.md) · [Native whole-mission reproduction](verification/independent-v5-synchronized-replay.json) · [Independent second-engine reproduction](verification/independent-synchronous-gazebo-60s.json)
