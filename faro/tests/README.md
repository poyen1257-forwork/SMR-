# Offline Windows Tests

These tests use synthetic fixtures, not real measurements. No SSH, device,
vendor SDK library, JVM, or GUI is needed. Only loopback TCP is opened.

## Build With MSVC32

Use an x86 MSVC developer environment, C++17, and the Windows SDK. From the repo
root in PowerShell:

```powershell
$tests = (Resolve-Path .\faro\tests).Path
$faro = Split-Path $tests -Parent
if (Test-Path "$faro\tracker.h") { throw 'A local tracker.h would shadow the fake SDK; stop.' }
New-Item -ItemType Directory -Force "$tests\build" | Out-Null
Push-Location "$tests\build"
try {
    cl /nologo /std:c++17 /EHsc /W4 "$tests\config_tests.cpp" /Fe:config_tests.exe /link Ws2_32.lib /MACHINE:X86
    if ($LASTEXITCODE -ne 0) { throw 'Config test build failed' }
    cl /nologo /std:c++17 /EHsc /W4 /I"$tests\fake_sdk" "$faro\FaroSdkTcpPublisher.cpp" /Fe:FaroSdkTcpPublisher.fake.exe /link Ws2_32.lib /MACHINE:X86
    if ($LASTEXITCODE -ne 0) { throw 'Fake publisher build failed' }
    .\config_tests.exe
    if ($LASTEXITCODE -ne 0) { throw 'Config tests failed' }
} finally {
    Pop-Location
}
$env:FAKE_PUBLISHER_EXE = "$tests\build\FaroSdkTcpPublisher.fake.exe"
python -B "$tests\test_fake_publisher.py"
```

`FaroSdkConfig.h` currently implements the parser inline, so there is no config
`.cpp` to link. Do NOT link the real SDK into the fake build. The fake include
directory must supply `tracker.h`; use `/showIncludes` to diagnose include paths.
Compiler intermediates should stay in `tests/build`. Compile the test source by
absolute path as above so its tests-local scratch directory resolves correctly.

## Coverage And Interpretation

- Native config tests cover defaults, complete mapping, constructor selection,
  bad/missing settings, finite numeric validation, integer overflow, port bounds,
  INI section/whitespace handling, and ignoring simulation fields in hardware.
- Hardware addresses may be IP addresses or SDK serial numbers. TCP output host
  must be a valid IPv4 literal. The documentation-only hardware IP used here is
  never contacted by the fake.
- The fake emits `FAKE_SDK TRACE` JSON calls and exactly two deterministic
  `MeasurePointData` objects. `connected()` then returns false for clean exit.
  Fake hardware starts initialized; fake simulator starts uninitialized.
- `FAKE_SDK_FAIL_CONNECT=1` injects a pointer `TrackerException`, exercising the
  publisher's diagnostic/string cleanup path without a device.
- Python verifies two NDJSON rows from both modes, schema and fixture values,
  common SDK getters, headless defaults, no hardware move, credential overload,
  no password disclosure, no fallback after connect failure, rejection before
  construction, missing files, and `--check-config` without SDK construction.
- The runner rejects EXEs without the fake marker before launching anything.
  It copies the EXE into a temporary directory under `tests`, creates an explicit
  INI plus a dummy `temp.dat` there, and deletes its fixtures afterward. The dummy
  only satisfies the main's existence check and is NOT a real SDK model.
- Without `FAKE_PUBLISHER_EXE`, four harness tests run and nine integration tests
  are explicitly skipped. A skipped integration suite is NOT a validation pass.

All persistent source changes belong under `faro/tests`. These tests do not
establish real SDK ABI compatibility, real hardware behavior, motor safety,
tracking accuracy, or real measurement validity.
