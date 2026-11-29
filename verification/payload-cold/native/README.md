# Native loaded stationary controller

The executable accepts each observed 1 ms plant tick at the declared 3 and 2 ms release intervals. The binary little-endian request contains one unsigned 64-bit tick, three joint positions, three joint velocities, nine row-major loaded inertia entries and three loaded bias torques. The 32-byte reply returns that tick and the three requested efforts. The caller applies the effort clamps, advances the midpoint plant, and updates the fitted driver heat from the applied effort.

The [frozen parameters](native_parameters.hpp) specify the four-second cold acquisition followed by stationary holding. The [offline tape](native-fixture-60s.tar.gz) contains the observation-release tuples and reference efforts from the signed host trajectory. The [Windows bulk replay](windows-bulk.json) compared every release at a tolerance of 1 × 10⁻¹² N·m. The largest measured error was 7.78 × 10⁻¹⁶ N·m.

Build on a Windows host with QNX SDP 8, LLVM and the Visual Studio C++ build environment available. The batch file emits both the x86-64 QNX image and the Windows executable.

```powershell
./build-native.cmd C:\temp\payload-controller
python verify_native_fixture.py native-fixture-60s.tar.gz C:\temp\payload-controller\payload-stationary.exe C:\temp\payload-windows-replay.json
```

Run the following for a local smoke check on Linux with an x86-64 C++ toolchain.

```sh
c++ -std=c++17 -O2 -ffp-contract=off native_park.cpp -o /tmp/payload-stationary
python3 verify_native_fixture.py native-fixture-60s.tar.gz /tmp/payload-stationary /tmp/payload-linux-replay.json
```

The Windows live bridge and its independent audit are described in the [course record](../README.md).

For the faster QNX transport, build the single-connection standard I/O adapter with the same SDK.

```powershell
./build-transport.cmd C:\temp\payload-controller\tcp-stdio-bridge
```

Copy both QNX executables to the guest and run the adapter with the QNX controller executable's path as its sole argument. It prints the ephemeral port to use. Use a host-local guest forwarding rule and a binary client with TCP_NODELAY, such as `socat - TCP:127.0.0.1:HOST_PORT,nodelay` in the parent guide's Bash `coproc` command. The adapter assigns its accepted connection as the frozen controller's input and output and executes the original binary. [Adapter source](tcp_stdio_bridge.c) · [Live course commands](../README.md)
