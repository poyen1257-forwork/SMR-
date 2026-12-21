# FARO SDK simulator review and handoff

Reviewed locally on 2026-10-22. No SDK executable, remote connection, or motor
command was run by reviewer A. Python files were reviewed but not edited.

## Confirmed model ownership

The simulator is an in-process driver, not a network simulator server. Two
independent `Tracker("TrackerKeystoneSim")` constructions create independent
models, including when they use the same IP and the same `temp.dat` file.
The same warning applies to two objects inside one process.

Evidence in the supplied SDK:

- `TrackerSimulator.doc`, Installation: construct `TrackerKeystoneSim`, connect,
  then invoke `startApplicationFrame("SimulatorAPI", "")` on that same object.
- `TrackerSimulator.doc`, General / Simulator Model File / Limitations: the
  model is persisted in `temp.dat`. Save/Open is not a live IPC mechanism.
- `Tracker.jar!smx/tracker/TrackerKeystoneSim.class`: constructor allocates
  instance `trackerList`, `nestList`, `targetList`, temperature and noise objects,
  then calls `loadData("temp.dat")`. These model fields are not static.
- Its `connect()` searches its own tracker list for the supplied IP; it does not
  connect a socket to a simulator process. The IP identifies a model record.
- Its `startApplication()` passes the supplied Tracker and an implementer bound
  to this simulator instance to the SimulatorAPI application constructor.

Consequently, a publisher's status=0 stream and a separate Utilities window
showing plausible coordinates do NOT prove that both observe the same model.
Changing a nest in one process must not be assumed to change the other process.

## Same-instance official UI route

The supplied SDK registers `SimulatorAPI`, `TrackerPad`, and `MeasurePad` as
application names in `TrackerKeystoneSim.setAppInfo()`.
There is no registered application named `TrackerUtilities` in that list.

Use the existing, connected simulator Tracker object in the owning application:

```cpp
// tracker is the existing Tracker("TrackerKeystoneSim"), not a new Tracker.
tracker.startApplicationFrame((char*)"SimulatorAPI", (char*)"");
tracker.startApplicationFrame((char*)"MeasurePad", (char*)"");
```

These are SDK calls, not shell commands. They have NOT been added automatically
to the continuous publisher. Run the UI path in the intended interactive desktop.
Before measuring through MeasurePad, arrange for one owner of acquisition and
stop any conflicting measurements in that same Tracker session. MeasurePad is
not established here as a passive subscriber to the publisher's foreground stream.

`Interface User's Guide.pdf`, section 8.6 (printed pp. 150-151, PDF pp. 157-158):
MeasurePad displays/collects tracker data, supports file and socket output, and
uses user-selected display units. Its socket output is `A: X@Y@Z I@J@K ...` /
`S: X@Y@Z`, NOT the project's raw rad/m NDJSON contract. Section 8.6.3 explicitly
warns about same-session factory-background measurement conflicts. Do not replace
the raw `MeasurePointData` publisher with that protocol without a separate design.

Official C++2017 demo route: Connect dialog -> enter `Simulator` -> connect to
model IP `128.128.128.100`; then use its Run Applications dialog to select an
available application. Source evidence:

- `32 bit SDK/TrackerDriverDemo_VC++2017/ConnectDlg.cpp:61` selects simulator mode.
- `MainFrm.cpp:179` constructs `TrackerKeystoneSim`.
- `Blocking.cpp:29` connects the model IP.
- `Blocking.cpp:219` enumerates `availableApplications()`.
- `Blocking.cpp:291` starts the selected app on the existing `gpTracker`.
- `Blocking.cpp:320` implements foreground measurement using that `gpTracker`.

That demo is a separate model from an already running publisher. To demonstrate
the publisher's exact instance, integrate the official UI call in the publisher
owner, or show the exact samples it emits. Merely launching the official demo is
not sufficient evidence of shared state.

The specified local SDK/project contains no standalone `TrackerUtilities`
launcher/source/configuration file. Its external config path therefore remains
unverified. If that external application creates its own Tracker, selecting
`TrackerKeystoneSim` is necessary for simulation but is NOT sufficient to attach
to the publisher's instance. Do not invent an INI/registry path.

## Official API versus project/GUI repair

Both project C++ clients are custom wrappers using the official SDK. They are not
vendor-supplied publisher/demo binaries.

The locally supplied `Tracker.jar` resolves SimulatorAPI to
`smx.tracker.AppsKeystoneSim.SimulatorAPI.SimulatorAPI`. The supplied
`AppsKeystoneSim.jar` does not contain that class, although it contains the GUI
panels and `TrackerSimInterface`. A repaired remote JAR may supply that missing
entry point; its content and behavior were not inspected here. API availability
and a repaired GUI entry point must be reported separately.

Local SHA-256:

```text
Tracker.jar         D334C980F164038DF0EDB9724FE4E7878E3B8FB581984B352D1734A47EAEB344
AppsKeystoneSim.jar 23A90450449D82E0C6F07D548163B8E1FADA85A5A419AFB7E1AEEAA8BDBB4CE8
Apps4xxx.jar        72B5DAABB978133594AE30948D7D9EE734D1F50E81A5C77052B325474FBC1481
```

All three match the supplied SDK ZIP entry sizes and CRC32 values. The ZIP is
encrypted, so its contents were not independently decompressed/hashed; CRC match
is consistency evidence, not cryptographic proof of vendor authenticity.

## Minimal client changes

- Publisher: resolve/check EXE directory and use it as CWD, matching the existing
  demo deployment model. Deploy `temp.dat` beside the EXE. This prevents an SSH
  launch directory from silently selecting another/missing simulator model.
- Publisher: `--no-gui` skips only `startApplicationFrame("SimulatorAPI", "")`.
  Default GUI behavior remains. This is NOT JVM headless mode, and does not fix
  SSH job lifetime or guarantee operation without a desktop.
- Both clients: identify entry/constructor/connect/GUI stages. Demo log records
  PID and mode, checks log redirection, and no longer labels loaded JARs as
  unmodified solely because the GUI was skipped.
- Publisher: report SMX wrapper errors and standard exception messages; remove
  the one-shot waiting-message flag and an unused include.
- SDK rad/m extraction, status, JSON schema, target coordinates, three-second
  target switching, measurement configuration and event rate are unchanged.

The C++ wrapper loads the JRE on first SDK-object instantiation (guide section
7.1, printed p.122 / PDF p.129). `trackerSetInstallDir` and
`trackerSetAndCheckInstallDir` must be called BEFORE this if deployment uses a
different SDK directory (section 7.2). These APIs are not a model-sharing switch.
The local Tracker.dll references `jre/bin/server/jvm.dll` / `client/jvm.dll`,
`JNI_CreateJavaVM`, and the SDK JAR classpath. No custom JVM flags were injected.

## Verification and remaining work

Mainline reports that keeping the SSH parent PowerShell command alive with
`Wait-Process` allowed connection and status=0 two-point samples. This supersedes
the unproven Session 0/JVM/bitness hypothesis. A GUI/no-GUI switch is independent
of keeping the launched process alive. These remote facts were supplied by
mainline, not observed by reviewer A.

Local independent verification: Python312 `-B -m unittest
python.tests.test_faro_tcp_publisher python.tests.test_tracker_simulator
python.tests.test_ssh_reverse_tunnel -v`: all 18 tests passed. These tests use
mocks/local socket pairs, not SSH or hardware. No local C++ compiler was found
on PATH or in the inspected Visual Studio install roots; C++ compile/run remains
with mainline.

Read-only cross-review of B: timeout preserves partial SDK frames; a dedicated
sender with a one-slot queue keeps reconnect waits off the SDK receive loop.
Two malformed-number cases remain reproducible with mocks and no connections:

- `tracker_simulator.py:279`: an accepted finite `distance_m=1e308` overflows
  during conversion to mm; `encode_faro_for_controller` raises ValueError for
  infinity outside the parser's try/except, terminating the FARO source worker.
- `tracker_simulator.py:369-374`: telemetry `yaw_deg=10**400` raises OverflowError
  during float conversion, which the telemetry handler does not catch. The
  telemetry worker exits instead of reading the following valid packet.

These are residual parser-isolation findings, not established regressions from
an available before/after diff. B's files remain unchanged by reviewer A. Add
focused recovery tests when B fixes them; normal 18-test success does not cover
these boundary cases.

For mainline after B reviews C++ changes:

1. Build both clients with the same architecture/SDK as the working deployment.
2. Preserve SSH parent-command lifetime. Verify a fresh PID/mode log, not an old
   VERIFICATION_PASS. Check constructor, connect and GUI stage markers separately.
3. Run publisher default and `--no-gui` as separate planned checks. Confirm both
   still emit actual status=0 SDK rad/m samples and existing two-point behavior.
4. For official UI validation, use the same Tracker object and serialize
   acquisition ownership. A second process is a negative control, not a shared UI.
5. Compare remote JAR hashes and identify any SimulatorAPI wrapper before calling
   that GUI path an unmodified vendor implementation.

SDK root used for all relative evidence above:
`C:/Users/e11512/Documents/Codex/smr/FARO/FARO_ LaserTrackerSDK/530-000009-000 FARO Tracker SDK 5.2.0.1/FARO Tracker SDK 5.2.0.1`.
