# Independent 40 µm native transfer

The evaluator committed the cold start and 40 µm radial target displacement before the trial. Both controllers received that same start and target in the adverse fitted-law, 1 ms source-Pinocchio simulation. They used the original QNX 8 binaries for 300 s and counted acquisition. The periodic controller used its existing 3.023 s trajectory and admission rule. The adaptive controller used the registered shifted-target stationary-pose search with its compiled retreat and transition constants. The evaluator retains the exact target, initial joint state, and the other reserved case.

The full grade recorded 300,000 physical steps and 120,000 native decisions for each arm. The periodic arm stayed within all sampled position, velocity, temperature and torque limits. The adaptive arm crossed 2 rad/s on one 1 ms step at 18 ms, reaching 2.000001337 rad/s. It passed the other sampled constraints. These results cover simulated lockstep operation at one nearby fixed point and one cold start under the registered unloaded fitted model.

From this directory in a POSIX shell, verify the locally signed custody receipt and then check its data digest.

```sh
ssh-keygen -Y verify -f allowed-signers -I qnx-outage-arm-referee \
  -n qnx-hold-position-receipt -s projection-receipt.json.sig < projection-receipt.json
sha256sum -c SHA256SUMS
```

The receipt binds the aggregate checksum, frozen grader, sealed case manifest and full private assessment. The SHA-256 of `held-transfer-native-aggregate.json` is `1faae747aef06281664a4014580f1450ae7cd12d79d13daa706dd8402b5b6301`. The public key identifies the local referee signing key for this study. The paired grade receipt is `20261129T024355Z-404c44278e` and the projection receipt is `20261129T024523Z-8f89317ec6`.
