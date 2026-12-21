# Python Motor Control

## FARO 單馬達：非同步 Python 收發

入口維持 `python python/faro_yaw_follow.py --arm`，資料入口仍為 FARO TCP 5010、
IMU TCP 5012，馬達端仍為 ESP32 Wi-Fi TCP 5007。
配套韌體為 `esp32/wifi_faro_yaw_follow/wifi_faro_yaw_follow.ino` 與同目錄的 `async_motor_engine.h`。

- 啟動停止、搜尋與初始編碼器基準流程保持原樣，這部分仍使用同步交易。
- 開始跟隨後，`streaming_motor.py` 接管原 TCP 連線與剩餘接收資料，只有背景執行緒操作 socket。
- 主迴圈發布最新 `t <絕對角度> <速度> <序號> <IMU時間> <主機時間>`，不等待 ACK、位置回覆或到位。
- 未送出的舊目標可被覆蓋；已送出的 TCP 資料無法撤回。半行命令必須送完才能送下一行。
- 最多 4 筆目標在途，回讀最多 1 筆；在途額滿時主迴圈仍更新最新目標，但背景暫不增加 TCP 積壓。
  成功或失敗結果均釋放在途名額；完全沒有結果時，UNKNOWN 不釋放名額，避免失去回應的韌體仍收到無限舊指令。
- `p` 以 10 ms 的排程週期非同步要求回讀，與目標交替安排；這是請求頻率，不保證實際回覆達 100 Hz。
- 沒有新回讀時保留最後有效角度並告警，修正目標仍受該角度的單筆修正上限約束，不逐筆累加推估成實測位置。
- 相同未到位的絕對目標可每 50 ms 刷新；不重送相對增量。CAN 失敗結果不讓 Python 跟隨流程退出。
- 收到 `RESULT,<序號>,OK` / `FAILED,<原因>` / `SUPERSEDED` / `REJECTED` 即顯示；也相容現有 `LAT`、`TX_FAIL`。
- 沒有序號的舊 ACK／錯誤照常顯示，但不猜測屬於哪一筆。2 秒未取得結果標為 `LOCAL_RESULT,...,UNKNOWN,RESULT_TIMEOUT`，不是確認失敗。
- ACK 只代表傳送確認，不代表到位。`LOCAL_RESULT,...,SUPERSEDED` 是本機覆蓋事件，不是 ESP32 回報。
- Ctrl+C 取消未送出的目標並優先寫出 `s`；寫出停止指令不代表已確認馬達停止。

真正 TCP 斷線、感測資料過期及既有實測錯向／過大誤差處理，與單筆 CAN 結果是不同機制。
新版韌體以單一在途 CAN TX、最新運動槽及獨立讀取槽運作，不以等待 ACK／RX 的迴圈阻塞 TCP。
每輪先處理 CAN 事件，再接收 Wi-Fi／USB 各最多 8 行或 768 bytes，最後才派送一次 CAN。
未解析輸入尚有資料時，先繼續更新最新運動槽；未送出的舊目標回報 SUPERSEDED，不逐筆補完。
由於指令與馬達回包使用相同 CAN ID，CAN 派送槽會保留到對應回包或 100 ms 期限，
避免上一筆回包尚未完成就派送下一筆；期間 Wi-Fi、USB、最新目標更新仍持續執行，不等待馬達到位。
每次硬體 TX 成功或失敗回傳 `RESULT`，未送出的目標被取代時回傳 `SUPERSEDED`。
手動 `n` 仍先非同步讀取 0x92，再凍結為單一 A4 目標；不會因失敗重新加角度。
`s`、`m 0` 使用停止優先路徑；它們尚未確認時，新運動可以暫存但不能取消停止。
一般運動 TX 失敗不會設定停止鎖定，後續最新指令仍可嘗試；斷線與明確停止的保護保留。
連續至少 3 次 TX 失敗且 TEC／REC 達 128 時，會以既有非阻塞流程恢復控制器，
避免 error-passive 卻永遠未到 bus-off 時只是不斷失敗。恢復不等於取得馬達 ACK。
一般恢復有 500 ms 退避，但在途 TX 的取消與停止處理不受該退避拖延；重複 s 不延後原緩停期限。
USB 指令的 RESULT／LAT／POS 只回 USB；Wi-Fi 指令結果同時回 Wi-Fi 及 USB，避免兩個來源的序號互相污染。
請燒入上述配套韌體後再測，不能把非阻塞實作或 CAN ACK 當成全程指向精度已驗收的證據。

This folder contains PC-side Python programs. The ESP32 converts these serial
commands into CAN frames for the selected motor.

## Install

```powershell
python -m pip install pyserial paramiko
```

## Find the ESP32 port

```powershell
python python/esp32_motor_control.py --list-ports
```

## Interactive control

Close Arduino Serial Monitor and VS Code Serial Monitor first, then run:

```powershell
python python/esp32_motor_control.py --port COM7
```

Commands:

```text
r        Read motor state
m 0      Command zero speed
m 30     Run continuously at 30 dps
m 360    Run continuously at 360 dps
n 180 30 Run at 30 dps for 6 seconds, then send m 0 (about 180 degrees)
s        Soft stop: reduce 10 dps every 100 ms
q        Send s, close the serial port, and exit Python
```

The valid speed range is `0..360` dps. For `n`, the angle range is `0..360`
degrees. A nonzero angle requires a speed from `1..360` dps. The ESP32 only
receives `m <speed>` and `m 0`; Python calculates `seconds = angle / speed`.
The program also sends `s` when it exits.

## One-command test

```powershell
python python/esp32_motor_control.py --port COM7 --command r
```

Do not open the same COM port in Arduino Serial Monitor and Python at the same
time. Only one program can own `COM7`.

## Xsens control system

The MTi reader defaults to 100 Hz (and can request up to 400 Hz) and streams each
received sensor packet as one newline-delimited JSON record over TCP. The
magnetometer output is capped at 100 Hz, so the combined packet cadence can be
lower; consumers should use the included device counter and timestamp. Records include calibrated acceleration,
angular rate, magnetic field, gravity-compensated `free_acc_x/y/z`, orientation
Euler angles and quaternion, SDI `dv_x/y/z` and `dq_w/x/y/z`, Xsens
`packet_counter` and `sample_time_fine`, plus host read/transmit timestamps and
counter-rate metadata.
Unavailable per-sample signals are JSON `null`, not fabricated zeros. The
standalone `yaw_follow.py` consumer uses the device timestamp and packet
counter, not remote host arrival intervals, for integration and stops on a
missing sample.

Xsens expresses free acceleration in its local earth-fixed frame (ENU by
default), with gravity removed. SDI velocity/orientation increments are
coning/sculling compensated but sensor-frame values; they are included in the
stream for diagnostics and future algorithms. `yaw_follow.py` currently
integrates Xsens free acceleration after a startup bias calibration, rotated
into the startup XY frame. This is still inertial dead reckoning, not an
absolute position solution. With continuous motion and no external position or
velocity updates, small acceleration and heading errors inevitably accumulate;
use wheel odometry, optical tracking, UWB, or GNSS to maintain accurate
long-term coordinates. The MTi-630R AHRS does not provide the fused velocity
and position solution available on Xsens GNSS/INS models.

Start the paired remote reader and local controller with:

```powershell
python python/control_system.py --esp-port COM7
```

At `system>`, use:

```text
start             Start the Xsens reader and display sensor data only
yaw_follow        Make m1 counter-rotate Xsens yaw
pitch_follow      Make m2 counter-rotate Xsens pitch
all_follow        Run yaw_follow and pitch_follow together
origin_follow n   Point m1 toward the origin; n is the initial X distance in mm
status            Show reader and current mode state
end               Stop the local mode and remote Xsens reader
quit              Stop everything and exit
```

By default, follow commands are **dry-run** and print the motor commands without
writing to the ESP32. Use `python python/control_system.py --arm --esp-port COM7`
only after checking the dry-run direction and connecting the correct motor
channels. Follow modes use the `m1`/`m2` command protocol and require
`esp32/dual_mf5015v2_sample/dual_mf5015v2_sample.ino`; the single-motor sample
firmware is not compatible. Armed mode first issues read-only motor-state
checks for every motor it will control. `origin_follow n` requires the Xsens sensor to remain stationary for
the startup free-acceleration bias calibration. For example, `origin_follow 200` places
the fixed origin 200 mm along the MCU's initial +X direction.
`origin_follow` uses Xsens gravity-compensated free acceleration, rotates it
into the startup XY frame, and integrates it using device `SampleTimeFine` with
trapezoidal acceleration averaging. Its target calculation counter-rotates yaw
and accounts for movement relative to the fixed origin. This remains inertial
dead reckoning and will drift without external position aiding. It stops if the
reader reports dropped packets or the device-clock interval exceeds 50 ms. Small
packet-counter gaps are logged and tolerated using `SampleTimeFine`; duplicate
samples are ignored, and five consecutive duplicates stop the loop. It also
stops if the estimated path enters the 10 mm zone around the origin, where the pointing direction is undefined.
The reader's ENU frame label reflects the
expected/default configuration; it is not read back from the sensor, so confirm
the MT Manager coordinate-system setting and sensor mounting before arming.
`yaw_follow` and `pitch_follow` also command relative movement opposite to the
corresponding Xsens angle change.

Follow and origin-follow movement commands are limited to one command every
0.2 seconds by default. In `all_follow`, the two motors take turns, so each
motor can receive a movement update at most about every 0.4 seconds. Stop
commands are sent immediately when leaving an armed mode.

An accumulated angle smaller than 0.01 degrees is held and not sent. At 0.01
degrees or more it becomes eligible for transmission; the remainder stays
queued until confirmed by the ESP32.

The host sends relative `m1|m2 n <delta> <speed> ...` commands to the dual
firmware. It accumulates each increment into the motor's multi-turn target and
sends the A4 position frame; the speed limit defaults to 180 dps and cannot
exceed 180 dps. Each relative-angle command is quantized to 0.01 degrees and
capped at 10 degrees per command. Larger accumulated
movement is split across successive confirmed commands, not discarded. This is
the position controller's speed limit; actual speed can be lower due to
acceleration settings, load, and short moves.

Angle changes from each received IMU sample are accumulated per motor. The PC
subtracts a movement step from that pending amount only after the ESP32 reports
the matching sequence after a matching motor CAN response. `LAT` confirms a
CAN response only; it does not confirm that the shaft completed the move or
reached the commanded angle. On a missing or failed confirmation, the ESP32 retries the same absolute A4 target up to five
times; it never adds the relative angle again during a retry. If all five
attempts fail, follow mode stops and reports the unconfirmed accumulated angle.
The PC waits up to eight seconds for this bounded retry sequence to finish.

Origin tracking uses inertial dead reckoning, not an absolute position
measurement. Validate dry-run estimates against an external position reference
before allowing motor motion. Switching away from an armed follow mode requests
a soft stop for the motor or motors used by that mode.

## Single MF5015V2 origin-follow script

`yaw_follow.py` is an independent single-motor program for
`esp32/mf5015v2_sample/mf5015v2_sample.ino`. It does not call
`control_system.py` or `esp32_motor_control.py`. On launch it uses SSH to copy
the reader into a separate remote filename, starts its own reader on TCP 5007,
connects to that stream, opens the ESP32 serial port, and begins following.
It does not stop or modify the reader or workflow used by
`control_system.py` on TCP 5006. On exit, it stops only the remote reader
process it started itself. This standalone reader requests MTi output at 100 Hz
and forwards each received sample over TCP 5007.

Start it with the current position relative to the fixed origin:

```powershell
python python/yaw_follow.py -x 300 -y 0
```

Connection settings (sensor IP, TCP port, ESP32 COM port, and SSH paths) are at
the top of `yaw_follow.py`. `-x` and `-y` are the current Xsens position
relative to the origin in millimeters, measured in the startup Xsens XY frame.
Subsequent IMU-integrated movement updates this position. Dry-run is the
default; add `--arm` to enable movement only after validating the estimated
trajectory against a position reference. At startup the script captures the
calculated target as its relative reference and sends no alignment move; the
motor must already be aimed at the origin. In a live stationary dry-run, the
integrated position drifted by over 1 m in about 30 seconds, so do not arm this
algorithm for motion tracking until that drift is corrected. Keep the IMU still
during its two-second free-acceleration bias calibration.
`Ctrl+C` sends the sample firmware's `s` soft-stop command.
The script checks for a command every 0.1 s by default and sends only after
the accumulated relative-angle error reaches 0.01 degrees. Positive Xsens yaw
change produces a negative motor step, counter-rotating the MCU to keep its
heading toward the fixed origin. Commands sent to the ESP32 are relative
increments (`n <delta>`); the ESP32 adds each accepted increment to its last
confirmed multi-turn position before forming the motor's CAN target. The host
does not send an absolute motor angle.
`--command-period` defaults to 0.1 s, `--follow-speed-dps` to 180 dps, and
`--max-angle-step` to 10 degrees. Angle increments are quantized to 0.01 degrees;
the command angle and speed are capped at 10 degrees and 180 dps, respectively.
The script requires a matching
`mf5015v2_sample.ino` build: it sends `n <delta> <speed> <sequence> <imu_ns> <host_ns>`
and waits for the matching `LAT` CAN-transmit confirmation. A missed
confirmation does not immediately stop the loop; five consecutive misses stop
follow mode.

Origin tracking integrates gravity-compensated acceleration using elapsed time
from the Xsens device clock without checking packet-counter continuity. Missing
samples reduce integration accuracy. Invalid device-clock intervals still stop
integration to avoid using an unreliable `dt`. This reduces timing, gravity and
startup bias errors compared with raw-acceleration integration, but does not
remove long-term inertial drift or provide absolute position. Validate against an
external position reference before arming; long continuous motion needs
external aiding.

## FARO Vantage live Azimuth-follow prototype

`faro_yaw_follow.py` defaults to spherical FARO data
(`FARO_MODE = "azimuth"` near the top of the file). The adapter must send
`distance_mm`, `azimuth_deg`, and `zenith_deg` for each measurement. Horizontal
pointing uses Azimuth; distance must be positive and zenith must be within 0-180
degrees. Distance and zenith are retained for validation and logs.
This mode is geometrically valid only when the Vantage is physically at the
fixed origin and the measured SMR represents the motor axis, or the adapter
compensates for any offset. The controller assumes the Vantage is at the origin.

The program uses SSH to copy and start a dedicated
`mti630r_reader.py` instance on the remote Xsens computer, then tunnels its TCP
stream from remote port 5008 through SSH. No separate remote firewall port is
needed; SSH TCP forwarding must be enabled on the remote SSH server. The MTi
and Xsens SDK must be available on that remote computer. On exit, the program
stops only the Python reader process created for this session. It refuses to
start if another matching reader, TCP 5006, or the requested remote reader
port is already occupied; it never terminates that existing process. Reader
logs are stored on the remote computer beside the copied reader script. The
reader binds only to remote loopback, and exits itself if the SSH-forwarded TCP
client disconnects. SSH host keys are checked against the local `known_hosts`;
unknown hosts are rejected instead of silently trusted. Verify/add the remote
host key with the system `ssh` client before first use.
FARO Azimuth is reversed by 180 degrees to point from the SMR back to the
origin; distance and zenith are retained as measurement data but do not affect
horizontal pointing.

Direct Azimuth mode is only geometrically valid when the Vantage is positioned
at the fixed origin and the SMR horizontal position represents the motor axis
(otherwise the offset must be compensated by the adapter). The controller
assumes Xsens yaw and FARO Azimuth use the same heading frame. The adapter must
normalize Azimuth to positive counter-clockwise degrees from the FARO frame's
+X axis; verify this convention with a known target movement before arming. `timestamp_ns`
should be the Unix acquisition time. Cross-host source timestamp difference is
logged as `source_skew` but no longer blocks tracking. Pairing instead requires
both samples to be recently received (250 ms by default) and their local
receipt times to be within 20 ms. Armed mode cannot raise the 20 ms arrival
limit. When TCP has queued multiple records, the controller drains the socket
and uses only the newest complete valid sample from that stream; it does not
replay buffered measurements as a sequence of motor moves. Synchronize clocks
when possible so the logged source skew remains meaningful. The adapter should
timestamp each FARO measurement as close to acquisition as possible.

The Python script does not call the native FARO SDK directly. TCP 5010 is this
project's own newline-delimited JSON contract, not a FARO SDK wire protocol. A
separate adapter must read the official SDK measurement, normalize it, and send
one UTF-8 JSON object per line. The default Azimuth mode expects:

```json
{"distance_mm":300.0,"azimuth_deg":0.0,"zenith_deg":90.0,"valid":true,"timestamp_ns":1750000000123456789}
```

Run a dry-run:

```powershell
python python/faro_yaw_follow.py
```

Connection and movement settings (FARO mode, ESP32 Wi-Fi host/port, sensor IP/port,
SSH account/paths, bind host, speed, feedback period, step/deadband, retry count,
and sample timing limits) are constants near the top of `faro_yaw_follow.py`;
edit them there instead of passing them on the command line. Defaults include
remote host `10.127.162.57`, motor TCP 5007, 180 dps, and FARO TCP 5010. Enter the SSH password
when prompted, or set `IMU_SSH_PASSWORD` in the environment. The reader stream
is tunneled over SSH; the FARO adapter still connects to the local TCP 5010
listener. Source clocks do not need to match for pairing; local receipt
freshness and arrival skew determine whether samples are paired.

For this yaw-follow path, fill `WIFI_SSID` and `WIFI_PASSWORD` at the top of
`esp32/wifi_faro_yaw_follow/wifi_faro_yaw_follow.ino`, then flash it to the XIAO ESP32-S3
with **USB CDC On Boot enabled** and motor power off. Do not commit the file
after inserting real credentials into a public repository. No Serial input is
required. The USB Serial Monitor at 115200 baud prints the ESP32 IP address
after Wi-Fi connects. The PC running Python must be able to reach that IP;
the remote Xsens reader is still reached separately over SSH. Set the host in
PowerShell, then run the same yaw follower:

The sketch now assigns `10.127.162.235/24` before joining the current hotspot
(`10.127.162.164` gateway/DNS). This is specific to that hotspot network. If
its gateway or subnet changes, update the four `WIFI_*` address constants in
the sketch and flash it again. Reserve `.235` in the hotspot's DHCP settings
if supported; otherwise ensure no other client uses that address.

```powershell
$env:SMR_ESP32_HOST = "10.127.162.235"
python python\faro_yaw_follow.py --motor_test
python python\faro_yaw_follow.py --arm
```

The ESP32 accepts one TCP controller at a time, without an application-level
token or handshake. Its `p`/`n`/`s` responses and CAN diagnostics go back over
the same connection; raw TX frames are printed only on USB Serial. The firmware
sends each CAN frame once, then reports `TX ACK: OK` when another CAN node
acknowledges the frame. This bus-level ACK does not by itself prove that the
motor completed a movement. Read commands also report the motor's matching
CAN reply; the relative `n` command reports `LAT` after CAN ACK, while the
Python controller reads position separately to check movement.
For a direct Wi-Fi motor test without Xsens or FARO, use `tests/tools/wifi_test.py`. It
connects to the ESP32 IP printed on COM7; update `SMR_ESP32_HOST` whenever the
hotspot assigns a different IP. Start without arguments to keep one TCP
connection open. Enter commands at `motor>` and press `Ctrl+C` to exit. Begin
with read-only commands, then try a small relative angle with the motor secured
and its travel area clear:

```powershell
$env:SMR_ESP32_HOST = "<ESP32_IP_FROM_COM7>"
python python\wifi_test.py
# At motor>: r, p, n 2 30, n -2 30, m 30 1, s
```

`r` reads state; `p` reads multi-turn angle. `n <degrees> <dps>` moves by a
relative angle, periodically reads position during a long move, verifies the
change with `p`, and sends `s`. `m <dps> <seconds>` runs for the requested time,
then sends `s`. The allowed angle, speed, and duration are defined near the
top of `tests/tools/wifi_test.py`; check them before a test. A single command can still be
supplied on the command line.
The script does not retry an ambiguous movement command. If it
reports `STOP NOT CONFIRMED`, disconnect motor power if it is still moving.
`--motor_test` sends only read-only `p` and `r`; it does not start Xsens, FARO,
or motor motion. Turn motor power on only after the firmware is flashed and the
Wi-Fi connection is configured, then use this test before `--arm`.
Use an isolated, trusted Wi-Fi network: **any device that can reach TCP 5007 can
send motor commands**, and the connection is not encrypted. Loss of the
controller connection, or six seconds without a command after motion, requests
a motor stop. Continuous `m` speed control must be refreshed before that lease
expires. A failed stop is retried while CAN is available. These measures cannot
guarantee a stop if CAN or motor power has also failed. Recheck direction and
physical clearance before arming. The other Python motor programs and the
single-motor sample sketch still use their existing COM/CAN paths.

The adapter connects to `127.0.0.1:5010` by default. To accept it on a separate
PC, change `FARO_BIND_HOST` to this computer's LAN IP and permit TCP 5010 in the
firewall. To arm the default Azimuth mode, the Vantage must be at the origin.
On the first fresh paired sample, the script calculates the bearing to the
origin from FARO Azimuth and Xsens yaw, reads the motor's current multi-turn
angle, then sends relative movement commands to align it. This requires the
motor encoder's zero direction, the Xsens forward axis, and FARO +X to be
aligned in the installation; without that mechanical frame alignment, the
calculated direction may be offset. Verify this before arming:

```powershell
python python/faro_yaw_follow.py --arm
```

The script first reads motor position with `p` (`0x92`), aligns on the first
fresh sample, then follows
changes from that target. If the angle cannot be read, it sends no alignment
movement. Defaults are 180 dps, 30
degrees maximum per command, a 10 ms feedback schedule, and a 0.5-degree
command deadband. Xsens sampling/TCP and the tracker simulator target 100 Hz.
Moves require a fresh paired sample and sufficient position error; blocking
Wi-Fi/CAN transactions can lower the achieved rate below 100 Hz. `Ctrl+C`
sends the Wi-Fi firmware's `s` soft stop. The reader's `--print-rate 1` setting
controls terminal logging only, not its
100 Hz sensor/TCP stream. Old queued IMU packets are discarded rather than
being presented as fresh measurements. This prototype has not been validated
against a live FARO SDK stream; use dry-run
until angle direction, clock alignment, and the SDK adapter are verified.
For Xsens yaw, each successive raw sample change below 0.1 degree is discarded
and is not accumulated later. Tracker azimuth updates are still processed.

### FARO pitch follow (m2)

`faro_pitch_follow.py` uses the same local FARO NDJSON adapter (TCP 5010) and
remote Xsens reader as the yaw prototype, but follows Tracker `zenith_deg` and
Xsens `pitch`. It sends `m2 p`, `m2 n`, and `m2 s` to the **dual-motor** ESP32
firmware (`dual_mf5015v2_sample.ino`, m2 = MF4015V2). It is a separate
controller: stop the yaw follower before starting pitch because both use the
same FARO port and remote reader. Pitch still uses its existing ESP32 serial path.

```powershell
python python/faro_pitch_follow.py
python python/faro_pitch_follow.py --arm
```

The first fresh Tracker/Xsens pair is the no-move baseline; it does not
automatically align the motor. The setpoint change is
`(zenith_deg - 90 - pitch_deg) - startup_value`. Positive Xsens pitch commands
negative m2 motion, assuming the mounted m2 positive direction points upward.
Pitch uses its own 0.01-degree per-sample noise filter: smaller Xsens pitch
changes are discarded rather than accumulated. Xsens pitch outside +/-30
degrees is discarded, and the m2 target is limited to +/-30 degrees from its startup
encoder position, in addition to the calibrated absolute soft limits.
Check this sign and the available physical pitch travel on the actual machine
before `--arm`. Armed mode is disabled until `M2_MIN_POSITION_DEG` and
`M2_MAX_POSITION_DEG` near the top of `faro_pitch_follow.py` are set from the
measured **multi-turn encoder** travel, with margin from physical stops. The
current XY simulator fixes zenith at 90 degrees, so it can
exercise IMU pitch compensation but cannot simulate tracker height changes.
Pitch-only follow also assumes the yaw axis remains aligned with the tracker;
it cannot correct an independent yaw change. Armed mode checks local FARO time
and SSH-synchronized IMU time, but the current dual firmware does not enforce
a per-command expiration before transmitting a delayed CAN increment. Treat
this as a supervised prototype, not an unattended safety controller; keep a
physical power cut available.

### XY tracker simulator

`tracker_simulator.py` provides a Tkinter GUI for a fixed tracker and a movable
IMU marker. Set both points in millimeters, drag the IMU marker, and the panel
shows relative X/Y, distance, and azimuth. While connected, it sends only the
spherical measurement fields (`distance_mm`, `azimuth_deg`, `zenith_deg`) plus
validity and timestamp metadata as newline-delimited JSON at 100 Hz. The
simulator's CSV keeps the XY points for diagnostics.

The JSON line is this project's transport envelope, not the FARO SDK's native
binary/API object. The measurement values model the FARO tracker's documented
distance-and-two-angle measurements. The exact SDK object/member names must be
verified against the SDK version used by the real adapter; FARO supplies the
Laser Tracker SDK and its developer documentation through an approval process.

Start the controller in its default dry-run Azimuth mode. The simulator
computes distance and angles from the Tracker and movable IMU marker positions:

```powershell
python python/faro_yaw_follow.py
```

In another terminal, start the simulator and press **連線並開始傳送**:

```powershell
python python/tracker_simulator.py
```

The simulator connects to `127.0.0.1:5010` by default. The controller still
needs a live Xsens yaw stream to calculate its target; the simulator replaces
the FARO XY position input, not the Xsens orientation input. Its coordinates
and the controller must use the same XY orientation and millimeter units. The
GUI only sends measurements and never arms or commands the motor.
