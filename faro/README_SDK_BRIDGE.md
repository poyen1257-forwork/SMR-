# FARO SDK 共用資料轉接層

`FaroSdkTcpPublisher.exe` 是本專案的 SDK 轉接程式，不是 FARO 官方原附的 EXE。
模擬與真機共用同一個程式、同一段 `MeasurePointData` 讀取與 JSON 編碼，
由 EXE 旁的 `faro_sdk.ini` 選擇來源，不需更改後段 Python 或 ESP32。

## 模擬模式

預設設定為 `source_mode=simulator`，建立官方 `TrackerKeystoneSim`。
`temp.dat` 必須放在 EXE 旁。啟動時只瞄準一次設定的 `(1,1,0)` 公尺，
不會再自動切換 Nest。修改初始座標時，模型也必須有相應的反射球／Nest。

```powershell
.\FaroSdkTcpPublisher.exe
```

將 `show_simulator_gui=true` 可要求同一個 Tracker 物件開啟 SimulatorAPI。
既有 `--no-gui` 仍可覆蓋此設定。不需要視窗時保持 false。
這個 Tracker 物件與另外開啟的 `TrackerDriverDemo.exe` 不共用模型。
SimulatorAPI 的可用性取決於已安裝的 SDK／JAR；顯示視窗不等於量測串流已就緒。

若要由同一個 SimulatorAPI 視窗自行選擇初始目標，設定
`aim_initial_target=false`，並在量測前完成目標設定。不要同時啟動
MeasurePad 或另一個前景量測來源來爭用同一個 Tracker 的量測流程。

## 真機模式

以 `faro_sdk.hardware.example.ini` 建立自己的設定檔，填入真實 IP 或序號：

```ini
[tracker]
source_mode=hardware
tracker_address=192.168.1.10
username=
password=
initialize_tracker=false
enable_tracking=false
show_simulator_gui=false
```

上面的 IP 只是示例，不是目前已驗證的儀器位址。帳密若有填入，使用
`faro_sdk.local.ini` 等本機私有檔案；此名稱模式已列入 Git 忽略清單。

```powershell
.\FaroSdkTcpPublisher.exe --config .\faro_sdk.local.ini --check-config
.\FaroSdkTcpPublisher.exe --config .\faro_sdk.local.ini
```

也可把部署端的預設 `faro_sdk.ini` 改成 hardware，再以原本無參數方式啟動。
真機分支依官方 C++ 範例使用 `Tracker(address_or_serial)` 及 `connect()`。
有明確 username 時則呼叫 SDK 的帶位址與帳密 connect 多載；密碼不會印出。
真機分支不讀取 `temp.dat`、不執行模擬瞄準、不開啟 SimulatorAPI，
連線失敗會回報錯誤，**絕不自動切換模擬來源**。

硬體範例預設不發出初始化或啟用 Tracker 馬達／追蹤的命令。先在官方工具
完成儀器初始化、追蹤鎖定，再停止該工具的前景量測以交出量測控制權。
若要由本程式執行這些動作，需明確設定 `initialize_tracker=true`、
`enable_tracking=true`；初始化可能使真實 Tracker 頭部動作。
無法只靠更換 IP 保證所有 Vantage 型號相容：仍需核對 SDK 版本、授權、
32/64 位元、儀器網路、座標軸向及 IMU／馬達安裝校正。

## 設定項目

| 區段 | 參數 | 用途 |
| --- | --- | --- |
| tracker | source_mode | simulator 或 hardware，必填；不接受未知模式 |
| tracker | tracker_address | 模型 IP 或真實儀器 IP／序號 |
| tracker | username / password | SDK connect 帳密；真機留空時沿用官方 connect() 流程 |
| tracker | initialize_tracker | 尚未初始化時是否呼叫 initialize |
| tracker | enable_tracking | 是否啟用 Tracker 本體馬達與追蹤，不是 ESP32 馬達 |
| tracker | show_simulator_gui | 僅模擬模式可開 SimulatorAPI |
| measurement | interval_s | SDK IntervalTrigger 的間隔，秒；實際頻率仍受儀器與量測設定限制 |
| measurement | samples_per_observation | SDK 每筆量測的取樣數 |
| output | tcp_host / tcp_port | 本程式主動連入的 TCP 接收端，預設 127.0.0.1:5022 |
| simulation | aim_initial_target | 是否在模擬啟動時瞄準一次設定點 |
| simulation | initial_x_m / initial_y_m / initial_z_m | 初始模擬目標，公尺；真機分支忽略 |

`--check-config` 只解析設定，不建立 Tracker 物件，不連接儀器。
未指定 --config 時讀 EXE 旁的 faro_sdk.ini；明確指定的相對路徑以呼叫端目錄為準。
設定不會在執行期間自動重載，變更來源後需重新啟動 EXE。

## 不變的資料契約

官方 SDK 回傳 `MeasurePointData` 物件。本程式取出以下欄位，包裝成每行一筆 JSON：

```json
{"type":"faro_measurement","status":0,"azimuth_rad":0.785398163397,"zenith_rad":1.570796326795,"distance_m":1.414213562373,"timestamp_ns":1790000000000000000}
```

- `status`：SDK 原始狀態，不強制改成有效。
- `azimuth_rad`、`zenith_rad`、`distance_m`：SDK 角度／距離值；轉送端保留弧度／公尺。
- `timestamp_ns`：本程式讀取後產生的主機時間，不是 SDK `time()` 或儀器取樣時間。
- JSON 是專案轉接格式，並非 FARO 原生網路封包；double 目前以 12 位小數格式化。

下游仍是 `faro_tcp_publisher.py` → SSH 反向隧道 → `tracker_simulator.py`
→ `faro_yaw_follow.py`。現有 Python 只轉送 status=0 的有效點，
不代表失鎖狀態不存在；沒有有效資料時控制端仍須依資料新鮮度暫停。
本次不改 Python／ESP32 的命令格式，也不啟動馬達。

## 驗證範圍

離線 fake SDK 用來檢查兩種來源走相同轉接流程與設定隔離，不能冒充真機實測。
官方 SDK 模擬模式須另外執行編譯／連線／固定點量測驗證。
在取得實際 Tracker 前，不宣稱真機連線、頻率、失鎖恢復或光學對準已通過。
