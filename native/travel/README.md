# Frozen grid-128 travel-wave controller

This directory carries the model and generated coefficient header for the pre-existing node 73 travel-wave. The compiler uses the parent [native source](../orbit_control.cpp) and [harmonic routines](../harmonic_hold.hpp) unchanged. The observed [build hashes](observed-build.json) bind those same sources, the portable solver objects and both tested native binaries.

From the release root on Windows with QNX SDP 8 installed, fetch the pinned dependencies as described in the [release README](../../README.md), then run:

```powershell
.\native\travel\build-qnx.cmd C:\path\to\fetched-inputs C:\path\to\new-travel-build
```

The output `travel_control` accepts the fixed target and measured state through the native QNX TCP solver interface. Copy the image to the QNX guest and start it there. Use the listening port from its `SOCKET-READY PORT` banner with your guest's normal SSH destination.

```bash
ssh -o ExitOnForwardFailure=yes -N -L "127.0.0.1:12400:127.0.0.1:$QNX_PORT" "$QNX_GUEST"
```

The [synchronous DART runner](../../gazebo/synchronous/README.md) connects to this forward and supplies the actual −9.8 m/s² gravity in the online bias input.
