# 正式方案（2026-12-18 起）與整體架構

使用者 12/18 決定：「將2b方案設定為目前正式方案」。之後不再用模擬資料驗證，改用實際 Xsens IMU 和 FARO Tracker API 驗證。

## 1. 正式方案內容

| 部分 | 檔案 | 設定 |
|---|---|---|
| ESP32 韌體 | `esp32/wifi_faro_yaw_follow/wifi_faro_yaw_follow.ino`、`async_motor_engine.h` | fw_opt2b：以 fix2 為基礎（回覆等待 20 ms），ESP 每 10 ms 內插 A4，中間步成功時不印 USB |
| Python 跟隨 | `python/faro_yaw_follow.py` | 前饋 `FEEDFORWARD_LEAD_S = 0.07`；`SPEED_MATCH_ENABLED = False`（方案 1 不採用）；速度 180 dps |

- 韌體原始碼 SHA256：`.ino` `185ae5e7…`，`.h` `39c9e2a7…`。編譯後 app `4d445c26…`，就是目前板子上的版本。
- 韌體的重要常數（`.ino`）：
  - `CAN_REPLY_TIMEOUT_MS = 20`
  - `MOTION_COMMAND_PERIOD_MS = 50`
  - `INTERP_ENABLED = true`
  - `INTERP_STEP_MS = 10`
  - `INTERP_DURATION_MS = 50`
  - `INTERP_SUBSTEP_USB_LOG = false`
- 未採用的版本：
  - **fw_fix3**（讀取單發、不延遲運動）從沒上機，不併入。原始碼留在 `.build/hwtest_20261218/fw_fix3/`，本機保留，不在 git 裡。
  - **方案 1**（A4 速度跟著目標速率）的程式碼還在 Python 裡，但預設關閉。

### 1.1 用模擬資料得到的實機結果（tangent 兩圈圓角方形，70.6 s，四輪）

- RMS 0.56～0.87°。轉角平均 |誤差| 0.68～0.86°，直線段 0.26～0.38°。
- 最大誤差依序是 3.64°、5.67°、1.96°、4.67°。剩下的峰值是轉角入口的超前，大約是 0.1 s 的路徑延遲造成。
- 四輪運動指令失敗都是 0 筆，停止後都確認速度為 0。
- 回覆逾時每輪 24～62 次。逐筆檢查（方案 2 那輪，41 次）的結果：
  - 40 次可以確認馬達已執行那筆指令，只是回覆沒有傳回來；剩下 1 次那筆指令幾乎沒有位移，無法判斷。
  - 41 次都在 300 ms 內回到指令位置的 0.5° 以內。
- 照 harness 的 `run_passed`（要求 `rx_timeouts == 0`）判定，四輪都未通過。詳細紀錄在 `CAN_OUTAGE_FIX_20261218.md` §9.3～§9.7。

## 2. 整體架構

```text
【遠端量測 PC】
  FARO Tracker（實機）
    └─ FARO Tracker SDK（C++，faro/FaroSdkTcpPublisher.cpp，設定檔 faro_sdk.ini）
         └─ TCP 127.0.0.1:5022 ─> faro_tcp_publisher.py（Python 網路轉接，轉成專案 NDJSON）
              └─ TCP 127.0.0.1:5020 ─┐
  Xsens MTi-630R（固定在馬達底座）       │
    └─ python/xsens/mti630r_reader.py   │
         └─ TCP 127.0.0.1:5021 ─────────┤
                                         │  SSH reverse forward（由本機發起，走 Wi-Fi）
【本機控制 PC】                          ▼
  tracker_simulator.py（GUI：接收、顯示、轉送；不產生模擬資料）
    ├─ FARO ─> TCP 127.0.0.1:5010 ─┐
    ├─ IMU  ─> TCP 127.0.0.1:5012 ─┤
    └─ <── TCP 5011（yaw／馬達方向，只用來顯示）
                                    ▼
  faro_yaw_follow.py --arm（幾何計算 + 前饋）
    └─ streaming_motor.py（背景執行緒：約 50 ms 送一筆 t 目標、約 1 s 讀一次 p 位置、RESULT/LAT 記帳、失敗停止）
         └─ Wi-Fi TCP ─> ESP32（XIAO ESP32-S3，10.127.162.235:5007）
【馬達端】
  faro_yaw_follow.ino（Wi-Fi、USB、指令解析）
    └─ async_motor_engine.h（CAN 編碼、排程、每 10 ms 內插 A4、ACK/RX、恢復、停止）
         └─ TWAI（D6/D7，SN65HVD230，1 Mbps）─> MF5015-V2（ID 0x141）─> SMR
```

### 2.1 各層的分工（固定，不要混）

| 層 | 負責 | 不負責 |
|---|---|---|
| FARO SDK publisher + `faro_tcp_publisher.py` | 呼叫官方 API 取量測；轉成 `distance_mm / azimuth_deg / zenith_deg / timestamp_ns / valid / measurement_id` | 控制 |
| `mti630r_reader.py` | Xsens 姿態輸出，`--rate 100` | 位置積分 |
| `tracker_simulator.py` | 接收、顯示、轉送到 5010／5012；SSH 通道 | 控制、產生資料 |
| `faro_yaw_follow.py` | 啟動基準／搜尋；目標 = 方位角變化 − 底座 yaw 變化；前饋；監看（死區、反方向、卡住、45°） | CAN 細節 |
| `streaming_motor.py` | 送出節奏、最新目標覆蓋舊目標、讀取節奏、失敗記帳與停止 | 幾何計算 |
| `faro_yaw_follow.ino` | Wi-Fi／USB I/O、指令解析、Wi-Fi 輸出佇列 | CAN 編碼 |
| `async_motor_engine.h` | CAN 編碼、排程、內插、ACK／RX、恢復、停止 | 幾何計算 |

### 2.2 時間與節奏

| 項目 | 數值 |
|---|---|
| Python 送 `t` 目標 | 約每 50 ms 一筆（實測中位數約 53 ms），沒送出的舊目標由最新目標取代 |
| ESP 內插 | 收到新目標後每 10 ms 一筆 A4，50 ms 內從上一筆設定點走到新目標，只內插、不外插 |
| 位置讀取（0x92） | 約每 1 s 一次 |
| CAN 回覆等待 | 20 ms |
| 前饋 | 提前 0.07 s，速率視窗 0.10 s，限幅 ±4° |
| 停止條件 | Python：連續 5 筆 FAILED、任何 REJECTED、ESP 2 s 無回應、卡住 1 s、誤差超過 45°、連續 3 次反方向。ESP：Wi-Fi 寫不出去 1 s、指令過期 6 s |

## 3. 改用實際 IMU／FARO 驗證時要先確認的事

在模擬和實機之間，以下幾點**沒有驗證過**，會直接影響結果：

1. **FARO 量測頻率**：`faro_sdk.ini` 和 `faro_sdk.hardware.example.ini` 都是 `interval_s=0.1`，也就是約 10 Hz。模擬驗證用的是 100 Hz。
   - 前饋的速率視窗 0.10 s 在 10 Hz 下只有 1～2 筆資料，速率估計會變得不可靠。另外，最少要有 0.04 s 的資料跨度，前饋才會作用。
   - 目標會每 100 ms 才跳一次，轉角的落後會比模擬時大。
   - 建議第一次實測前確認硬體實際能達到的頻率。如果只有 10 Hz，先把 `FEEDFORWARD_LEAD_S` 設為 0（關閉前饋），量出基準後再調整。這需要使用者決定。
2. **時間戳**：`source_time_ns` 目前由 `tracker_simulator.py` 填入本機收到的時間（Windows 解析度約 15.6 ms），所以網路抖動會進入速率估計。實際 SDK 若有量測時間，可以考慮改用，這屬於另一個變因。
3. **座標與方向**：實際 Tracker 的方位角方向、零點和單位，要和專案 NDJSON 契約一致（文件開頭的說明）。第一次先在不轉動的情況下（不加 `--arm` 的 dry-run）確認目標方向正確。
4. **IMU 安裝**：Xsens 要固定在馬達底座，yaw 方向和馬達正轉方向的關係要先確認。
5. **之前觀察到的傳輸空檔**：以前用 SDK 模擬器測轉送時，最長封包間隔是 3.06 s（`python/README_faro_wifi_pipeline.md`）。實際的封包間隔要先單獨量測。
6. **驗收方式要重新定義**：沒有 harness 的真值可以比對。可用的指標如下：
   - Tracker 是否全程保持鎖定（`valid`、量測是否中斷）。
   - 控制程式 log 裡「幾何目標 − 編碼器」的誤差。
   - FARO 量到的 SMR 是否連續。
   - 斷光束的風險：SMR 接收角一般約 ±25°～±30°，請以實際型號為準。誤差超過接收角，Tracker 就會失鎖。`MAX_POSITION_TRACKING_ERROR_DEG = 45` 比接收角還大。
7. **已知限制（沿用）**：
   - 馬達偶爾不回覆（約 0.5～1% 的幀）。
   - 位置讀取漏掉時，回授間隔約 2 s。
   - 轉角入口超前約 3～6°。
   - 轉角時只要停頓 0.25～0.4 s，誤差就可能超出 SMR 接收角。

## 4. 實測的啟動順序（摘自 `python/README_faro_wifi_pipeline.md`）

1. 本機：`python -m python.tracker_simulator`（從 repo 根目錄執行，會詢問遠端 SSH 密碼）。
2. 本機：`python python/faro_yaw_follow.py --arm`。第一次建議先不加 `--arm`，用 dry-run 確認方向。
3. 遠端：`python python/faro_tcp_publisher.py`，再啟動 FARO SDK publisher（`faro_sdk.ini` 設 `source_mode=hardware`，填入 Tracker 位址）。
4. 遠端：`python python/xsens/mti630r_reader.py --rate 100 --tcp-client-host 127.0.0.1 --tcp-client-port 5021 --print-rate 1`。

實機規則照舊：燒錄前關主電源、每輪先開 USB 監看、運動指令不重送、異常立即停止並確認實際已停、每輪附 log 路徑。
