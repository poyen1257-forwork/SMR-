# FARO / Xsens Wi-Fi data path

```text
FARO Vantage / TrackerKeystoneSim
  -> official Tracker SDK C++ client (readMeasurePointData)
  -> TCP 127.0.0.1:5022
  -> remote faro_tcp_publisher.py
  -> TCP 127.0.0.1:5020
  -> SSH reverse forward over Wi-Fi -> local TCP 5020
  -> local tracker_simulator.py
  -> local TCP 127.0.0.1:5010 (FARO) -------+
  -> local TCP 127.0.0.1:5012 (Xsens) ------+-> local faro_yaw_follow.py
                                                   -> Wi-Fi TCP ESP32:5007
                                                   -> CAN -> MF5015V2
Xsens MTi-630R -> remote mti630r_reader.py -> remote TCP 127.0.0.1:5021
  -> SSH reverse forward over Wi-Fi -> local TCP 5021 -> local tracker_simulator.py

Local faro_yaw_follow.py --local TCP 5011--> local tracker_simulator.py (display telemetry)
```

## Ports

| Host | Port | Purpose |
|---|---:|---|
| Remote FARO PC | 5022 loopback | Official SDK publisher to `faro_tcp_publisher.py` |
| Remote FARO PC | 5020 loopback | FARO publisher destination, forwarded over SSH to local 5020 |
| Remote FARO PC | 5021 loopback | Xsens publisher destination, forwarded over SSH to local 5021 |
| Remote FARO PC | 22 | SSH connection and sensor forwarding |
| Local control PC | 5020 / 5021 loopback | `tracker_simulator.py` sensor listeners |
| Local control PC | 5010 loopback | FARO data to local controller |
| Local control PC | 5012 loopback | IMU data to local controller |
| Local control PC | 5011 loopback | yaw / motor direction display telemetry |
| ESP32 | 5007 | Motor command TCP server |

The local GUI initiates SSH to the remote PC; sensor traffic returns through
that connection. No inbound Wi-Fi firewall rule for local 5010/5012 is required.
Keep `FOLLOW_HOST` at `127.0.0.1` when GUI and controller share a computer.
Set `ESP32_HOST`/`SMR_ESP32_HOST` for the ESP32 endpoint.

## Start order

1. On the local control PC, run `python -m python.tracker_simulator` from the
   repository root. Enter the remote SSH password when prompted. The GUI
   creates local sensor listeners and remote loopback forwarding ports.
2. On the local control PC, run `python python/faro_yaw_follow.py --arm` when
   motor following is required. The GUI keeps retrying the local controller.
3. On the remote PC, run `python python/faro_tcp_publisher.py`, then start the
   matching-architecture FARO SDK publisher built from
   `faro/FaroSdkTcpPublisher.cpp` with the installed Tracker SDK. Select simulator
   or hardware in the EXE's `faro_sdk.ini`; the downstream data contract is unchanged.
   See [SDK bridge configuration](../faro/README_SDK_BRIDGE.md) for hardware setup.
4. On the remote PC, start the Xsens reader using its reconnecting TCP client:

   ```powershell
   python python/xsens/mti630r_reader.py --rate 100 --tcp-client-host 127.0.0.1 --tcp-client-port 5021 --print-rate 1
   ```

The FARO SDK is not itself a network service: its official API is called inside
the C++ SDK process. `faro_tcp_publisher.py` is the Python network adapter for that
process. `tracker_simulator.py` no longer creates samples from mouse movement;
it visualizes official FARO-derived XYZ and received Xsens yaw.

FARO raw fields remain radians/metres until the local visualization program. It converts
them to X/Y/Z relative to the Tracker origin using `x=d sin(zenith) cos(azimuth)`,
`y=d sin(zenith) sin(azimuth)`, `z=d cos(zenith)`. The controller receives the
project contract in degrees/mm. IMU acceleration is not integrated into position;
the Tracker supplies SMR position while Xsens supplies base orientation.

## Process control and verified result

Remote API initialization and measurement acquisition have been verified with
`status=0` at simulated nests `(1,1,0)` and `(2,1,0)` metres. A 20-second local
receiver test obtained 92 forwarded packets covering both positions. The maximum
observed packet gap was 3.063 seconds; this does not establish real-time motor
following performance.

The older SDK client switched its aim between two fixed simulated nests during
the test above; this was a position-switch test, not a continuous target trajectory.
The current configurable client aims once at `(1,1,0)` and keeps that target fixed.
Simulator and hardware now use the same measurement and JSON conversion code;
physical Tracker connectivity still requires a hardware acceptance test.
The NDJSON transport is a project adapter around official SDK measurements;
it is not FARO's native network protocol.

Record the process IDs returned when starting the remote programs. Stop those
specific processes through SSH with `Stop-Process -Id <PID>`. In the current
SSH launch arrangement, closing the launching SSH session also terminates its
child processes, so keep that session open during testing. Do not stop unrelated
Tracker or Python processes by name.
