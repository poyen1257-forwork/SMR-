# SMR 程式閱讀與自行修改指南

版本快照：2026-12-14。本指南對照目前工作區程式，不代表所有內容已提交到 GitHub。

閱讀範圍是「FARO + Xsens → 本機計算 → Wi-Fi → 單馬達 ESP32」主流程。這次只建立文件，不變更控制程式、不啟動實機測試。最新韌體已編譯燒入，但本指南不宣稱它已通過長時間實機驗收。

## 1. 先看哪幾個檔案

第一次不用從每個檔案第一行讀到最後。依下列順序，先掌握資料如何走，再看細節。

| 順序 | 檔案 | 先找的函式 | 你要弄懂的事情 |
| --- | --- | --- | --- |
| 1 | [faro_yaw_follow.py](../python/faro_yaw_follow.py) | `run()` 內的 `process_pair()` | 如何從 Tracker 方位角與 IMU yaw 算出馬達目標 |
| 2 | 同上 | `desired_motor_angle_from_azimuth()`、`accumulate_heading_target()`、`bounded_position_correction()` | 方向、跨圈與修正上限 |
| 3 | [streaming_motor.py](../python/streaming_motor.py) | `publish_target()`、`_run()`、`_accept_line()` | 計算端如何不等待 CAN 結果，持續更新目標 |
| 4 | [wifi_faro_yaw_follow.ino](../esp32/wifi_faro_yaw_follow/wifi_faro_yaw_follow.ino) | `setup()`、`loop()`、`service_wifi()` | ESP32 如何接收一行指令與服務通訊 |
| 5 | [async_motor_engine.h](../esp32/wifi_faro_yaw_follow/async_motor_engine.h) | `handle_command()`、`schedule_can()`、`service_can()` | 指令如何變成 CAN，以及結果如何回來 |
| 6 | [tracker_simulator.py](../python/tracker_simulator.py) | `_source_loop()`、`_forward_loop()` | 上游資料的接收、轉換、顯示與轉送 |
| 7 | [mti630r_reader.py](../python/xsens/mti630r_reader.py) | `main()`、`packet_values()`、`PacketCallback` | Xsens 官方 SDK 資料如何變成 Python dict |

**目前 Wi-Fi 韌體不是只有一個 `.ino`。** `.ino` 管 Wi-Fi／USB／輸出，`async_motor_engine.h` 管命令與 CAN 狀態機；兩者要一起讀。

`mf5015v2_sample`、`dual_mf5015v2_sample`、`faro_yaw_follow_v2/v3` 是不同版本或用途，不能因名稱相似就視為同一條運行路徑。修改前先確認 VS Code 選定的 sketch 路徑。

## 2. 整體資料流

```mermaid
flowchart TD
    F[遠端 FARO SDK 與發布程式] -->|量測 JSON / TCP，經 SSH 反向通道| G[tracker_simulator.py]
    I[遠端 mti630r_reader.py] -->|IMU JSON / TCP，經 SSH 反向通道| G
    G -->|FARO NDJSON / TCP 5010| C[faro_yaw_follow.py]
    G -->|IMU NDJSON / TCP 5012| C
    C -->|發布最新絕對目標| T[streaming_motor.py 背景執行緒]
    T -->|文字指令 / Wi-Fi TCP 5007| E[faro_yaw_follow.ino + async_motor_engine.h]
    E -->|CAN 1 Mbps，標準 ID 0x141| M[WCMCU230 / 馬達]
    M -->|CAN ACK 與 RX| E
    E -->|RESULT / LAT / POS_CDEG| T
    T -->|快照與日誌| C
    C -->|yaw 與馬達方向 / TCP 5011| G
    E -->|並行日誌| U[USB 序列監視器]
```

JSON 是資料的表示方式，TCP 是傳遞位元組的通道，不是先把資料存成檔案再傳。

目前 `tracker_simulator.py` 的名稱雖有 simulator，但這條主流程用它**接收、可視化、轉送** SDK／IMU 資料，不是拖曳產生假座標。`faro_simulator.py` 只是呼叫它的 `main()` 的另一個入口。

### 每層實際處理什麼

| 層 | 輸入 | 處理 | 輸出 |
| --- | --- | --- | --- |
| Xsens reader | 官方 SDK 的 `XsDataPacket` | 取得姿態、慣性感測值與時間資訊 | Python dict，再編碼成一行 JSON |
| 可視化／轉接 | FARO 球座標、IMU JSON | 驗證欄位、換單位、計算畫面 XYZ、轉送最新資料 | 控制端使用的 FARO／IMU JSON |
| 角度控制 | Tracker azimuth、IMU yaw、馬達位置快照 | 反向補償底座旋轉、累積跨圈角度、限制修正量 | 最新馬達絕對角度目標 |
| Wi-Fi 傳輸 | 目標角度與序號 | 背景收送、合併尚未送出的舊目標、追蹤結果 | `t ...` 指令及回覆快照 |
| ESP32 | 一行文字指令 | 解析、排程、編碼、處理 CAN 事件 | CAN frame 與文字回報 |

**現在 FARO 跟隨路徑沒有用加速度二次積分求 XYZ。** 位置／方位來自 Tracker，IMU 主要提供底座 yaw。不要把舊版純 IMU 位移估算流程混進來。

## 3. 先理解角度計算

### 3.1 幾何關係

Tracker 的 azimuth 描述「Tracker 看向 SMR」的水平方向；SMR 要面向 Tracker，方向相差 180°。

```text
朝向 Tracker 的世界方向 = wrap(Tracker azimuth + 180°)
相對底座所需方向 = wrap(朝向 Tracker 的世界方向 - IMU yaw)
```

`wrap_degrees()` 將單次方向差限制在 `[-180°, 180°)`。`accumulate_heading_target()` 再把每次方向變化累積到馬達多圈座標，不能直接把多圈馬達角度限制到 ±180°。

假設 Tracker 方位不變、底座 yaw 增加 10°，馬達應相對底座反轉 10°。若啟動時馬達編碼器是 100°，則新目標約為 90°。

**前提**：Tracker 與 IMU 的軸向／正負方向相容，IMU 固定在底座，啟動姿態能作為對準基準。讀到有效 FARO 量測，不等於已證明 SMR 正面精確光學置中。

### 3.2 目標角度和實際角度不是同一件事

| 變數 | 意義 |
| --- | --- |
| `accepted_yaw` | 經每筆 yaw 變化門檻處理後的 yaw |
| `target_motor_position` | 根據感測資訊持續累積的理想多圈目標 |
| `latest_motor_position_deg` | 最近一次可用的實際編碼器角度；可能已過時 |
| `commanded_target` | 最近提交的目標，不保證馬達已接受或到達 |
| `next_target` | 根據已記錄目標與單筆修正上限計算出的下一個目標；實際角度每秒回讀校正 |
| `sequence` | 每筆目標的遞增識別碼，不是角度或完成次數 |

正常跟隨發布的是 `t <絕對角度> ...`，不是反覆重送 `n <增量>`。同一個絕對目標再次送出不會再加一次角度；增量命令重送則可能多轉，所以兩者不能任意互換。

## 4. Python 主控制器的呼叫關係

```text
__main__
  ├─ parse_args()
  ├─ run_motor_test()                  僅 --motor_test 的唯讀分支
  └─ run()                            正常 FARO／IMU 控制
      ├─ open_faro_listener() → open_tcp_listener()
      ├─ open_tcp_listener()           IMU 入口
      ├─ WifiMotorPort()               --arm 時連馬達
      ├─ 啟動階段：send_zero_speed() / read_motor_position()
      │   └─ StartupSearch.advance() → 必要時 send_position_step()
      ├─ StreamingMotorClient.adopt() → start()
      ├─ create_wifi_follow_selector()
      ├─ drain_latest_sample()
      │   ├─ parse_imu_line() → accept_imu_yaw() → filter_yaw_step()
      │   └─ parse_faro_line()
      ├─ process_pair()
      │   ├─ received_samples_are_pairable()
      │   ├─ desired_motor_angle_from_azimuth()
      │   ├─ accumulate_heading_target()
      │   ├─ motor_stream.snapshot()
      │   ├─ bounded_position_correction()
      │   ├─ motor_stream.publish_target()
      │   └─ motor_world_heading_from_position() / telemetry.update()
      └─ finally：關閉資料連線、telemetry、motor_stream
```

這是閱讀用的階段圖，不代表每個函式每輪都會執行。`accept_imu_yaw()` 和 `process_pair()` 定義在 `run()` 裡，是**內部函式**；它們透過 `nonlocal` 改變 `run()` 的狀態。

### 4.1 核心計算與輸入函式

下表皆位於 [faro_yaw_follow.py](../python/faro_yaw_follow.py)。

| 函式 | 輸入 → 回傳 | 功用／主要呼叫者 |
| --- | --- | --- |
| `wrap_degrees()` | 角度 → 包覆後角度 | 處理方向邊界；被角度計算與濾波使用 |
| `filter_yaw_step()` | 前一原始 yaw、已接受 yaw、新 yaw → 新原始基準與已接受 yaw | 每筆小於門檻的變化丟棄，不加入累積；由 `accept_imu_yaw()` 呼叫 |
| `desired_motor_angle_from_azimuth()` | azimuth、yaw → 所需局部方向角 | 計算朝向 Tracker 並扣除底座旋轉；由 `process_pair()` 呼叫 |
| `accumulate_heading_target()` | 多圈目標、前方向、新方向 → 新多圈目標與新方向 | 累加包覆後差值，維持跨圈連續性 |
| `bounded_position_correction()` | 理想目標、參考角度、上限 → 修正角度 | 四捨五入至 0.01°；正常跟隨以已記錄目標為參考，避免被舊回讀卡住 |
| `motor_world_heading_from_position()` | 啟動 azimuth／yaw／編碼器、現在 yaw／編碼器 → 世界方向 | 供畫面顯示，依賴啟動對準假設 |
| `received_samples_are_pairable()` | 現在時間、兩來源接收時間、容許值 → bool | 檢查本機接收新鮮度與到達時間差，不是精確硬體同步 |
| `parse_imu_line()` | 一行 bytes → 精簡 dict 或 `None` | 驗證版本、yaw、四元數與時間欄位；不合格丟棄 |
| `parse_faro_line()` | 一行 bytes → 球座標 dict 或 `None` | 驗證距離、角度、有效旗標與時間欄位 |
| `drain_latest_sample()` | socket、byte buffer、來源類型、可選 callback → 最新樣本與接收時間 | 逐行解析完整 JSON、保留半行；IMU callback 處理每筆解析樣本，不只最後一筆 |
| `accept_imu_yaw()` | 樣本 → 無直接回傳 | 更新 yaw 濾波狀態；不做馬達 I/O |
| `process_pair()` | 本機 monotonic 時間 → 無直接回傳 | 更新理想目標、讀取快照、檢查偏差、發布最新目標與顯示資訊 |

`filter_yaw_step()` 也會丟掉真實但每筆都低於門檻的慢速轉動。調高門檻不是沒有代價的「免費去雜訊」。若相鄰有效方向樣本間實際轉超過 180°，僅靠 wrapped 差值也無法可靠判斷圈數。

### 4.2 啟動、連線與收尾函式

| 函式／類別方法 | 輸入 → 回傳 | 功用 |
| --- | --- | --- |
| `parse_args()` | 命令列 → Namespace | 決定 arm／motor_test，整理設定並檢查數值範圍 |
| `run()` | Namespace → exit code | 管理整個控制生命週期 |
| `run_motor_test()` | Namespace → exit code | 不接感測器的 Wi-Fi `p/r` 唯讀測試，不代表運動驗收 |
| `open_tcp_listener()` | host、port → socket | 建立非阻塞 TCP server |
| `open_faro_listener()` | host → socket | FARO 接收入口的包裝 |
| `create_wifi_follow_selector()` | 兩個 listener → selector | 同時監看 FARO 與 IMU 的輸入 |
| `WifiMotorPort.__init__()` | host、port → 物件 | 啟動階段使用的 TCP 文字介面 |
| `WifiMotorPort.readline()` | 無 → bytes | 累積半行，取出一行回覆；會受讀取 timeout 影響 |
| `WifiMotorPort.write()` | bytes → 寫入數 | 傳送文字；啟動階段使用同步 socket 寫入 |
| `WifiMotorPort.flush()` | 無 → 無 | 相容方法，本身沒有額外送出動作 |
| `WifiMotorPort.detach_socket()` | 無 → socket、未解析 bytes | 把連線唯一所有權交給背景傳輸端；原物件不得再讀它 |
| `WifiMotorPort.close()` | 無 → 無 | 尚持有連線時才關閉 |
| `parse_motor_position_response()` | 回覆字串 → 角度或 `None` | 把 `POS_CDEG` 的百分之一度轉成度 |
| `read_motor_position()` | port、timeout → 角度或 `None`；也可能拋錯 | 送 `p` 並等待完整交易；目前用於啟動／搜尋／唯讀測試，不在正常跟隨每輪同步等待 |
| `send_position_step()` | port、增量、速度、序號、時間等 → `True/False/None` | 啟動搜尋的同步運動 helper；可選絕對目標；不確定結果不當作未執行 |
| `is_position_command_failure()` | 回覆 → bool | 辨認指令失敗訊息，供同步 helper 使用 |
| `PositionCommandNotSent` | 例外類別 | 表示同步 helper 判定位置命令未送出，不是函式 |
| `send_zero_speed()` | port、timeout → bool | 送 `m 0` 並等待 ACK／對應回覆，不等於已量到機械靜止 |
| `send_soft_stop()` | port → 無 | 寫入 `s`，不等待實體停止確認 |
| `YawTelemetryPublisher.start()` | 無 → 無 | 啟動畫面遙測背景執行緒 |
| `YawTelemetryPublisher.update()` | yaw、時間、馬達世界方向等 → 無 | 替換待送的最新顯示資料，不控制馬達 |
| `YawTelemetryPublisher._run()` | 無 → 無 | 自動重連 5011 並送出遙測 |
| `YawTelemetryPublisher.close()` | 無 → 無 | 停止顯示傳輸 |

**啟動仍有同步交易，正常跟隨才採背景傳輸。** 不要因看到 `read_motor_position()` 的等待，就誤以為它仍在正常控制每輪擋住馬達。

### 4.3 暫時不用改的相容／保留程式

同一檔案還有 `remote_powershell()`、`start_remote_reader()`、`stop_remote_reader()`、`_forward_reader_stream()`、`RemoteSensorSession.close()`、`open_remote_sensor_connection()`：這些是保留的舊 SSH reader 路徑，**不是目前 `run()` 的主路徑**。

`create_follow_selector()` 是舊直接感測器 socket 路徑；現行入口用 `create_wifi_follow_selector()`。`faro_source_is_fresh()`、`encoder_moved_opposite_command()` 也不是目前 `run()` 的直接判斷入口；現行反向運動檢查寫在 `process_pair()` 內。其他控制器／測試可能仍引用這些 helper，不能直接當死碼刪除。

## 5. 背景 Wi-Fi 傳輸：streaming_motor.py

### 呼叫圖

```text
主控制執行緒                         背景執行緒：唯一 socket 擁有者
publish_target() → _latest 最新槽      _run()
snapshot()      ← MotorSnapshot        ├─ 取最新目標 → Target.encode() → 非阻塞寫入
drain_messages()← 日誌佇列             ├─ 排入 p 位置輪詢
close()         → 關閉事件             ├─ 收回覆 → _accept_line() → 更新快照
                                     └─ _expire_results() → UNKNOWN 紀錄
```

| 函式／型別 | 輸入 → 回傳 | 功用 |
| --- | --- | --- |
| `MotorSnapshot` | dataclass | 儲存連線、實際角度與接收時間、ACK 序號、失敗數、錯誤、停止寫入狀態 |
| `Target` | dataclass | 保存百分之一度目標、速度、序號、IMU 時間 |
| `Target.encode()` | Target → bytes | 編成 `t <deg> <speed> <seq> <imu_ns> <host_ns>\n` |
| `StreamingMotorClient.__init__()` | host、port → 物件 | 建立鎖、狀態、最新槽、結果追蹤與背景執行緒 |
| `adopt()` | 啟動 port、初始角度 → client | 接收既有連線與半行資料，不另開第二條馬達連線 |
| `start()` | 無 → 無 | 啟動背景收送 |
| `publish_target()` | 目標、速度、遞增序號、IMU 時間 → 無 | 驗證後覆蓋尚未送出的舊目標，不等待網路／CAN |
| `snapshot()` | 無 → MotorSnapshot | 取得受鎖保護的狀態快照，不送 `p` |
| `drain_messages()` | 無 → 字串 list | 取走目前累積的日誌 |
| `_run()` | 無 → 無 | 用非阻塞 socket 收送、安排位置輪詢、管理部分寫入與關閉 |
| `_accept_line()` | 一行 bytes → 無 | 解碼位置與帶序號的結果；更新快照、釋放對應追蹤槽 |
| `_expire_results()` | monotonic 時間 → 無 | 逾期結果記為 UNKNOWN，不假定馬達沒執行 |
| `close()` | 是否送 stop → bool | 結束背景執行緒並嘗試寫 `s`；回傳寫入結果，不代表 CAN／機械已停止 |

### 「不等上一筆」的邊界

- 主控制器持續計算，`_latest` 只保留一筆尚未發送的最新目標，舊目標回報 `LOCAL_RESULT,...,SUPERSEDED`。
- 已完整寫入 TCP 的指令不能撤回；寫到一半的文字行也必須先完成，不能把兩筆混成一行。
- 最多追蹤 4 筆已寫出、尚無結果的目標；另有最多一筆位置輪詢。
- `FAILED/REJECTED/SUPERSEDED/OK` 的可關聯結果會釋放槽位，之後可送最新目標。
- 結果超過 2 秒變 UNKNOWN，**仍占槽**。4 個槽全部無結果時，暫不再向網路塞目標；主程式仍更新最新槽。這是背壓，不是「任何失聯都能無限發送」。
- 正常跟隨不因單次 CAN FAILED 直接退出；真正 socket／協定錯誤仍可能使控制程序結束，目前不是自動重連馬達控制連線的架構。

## 6. ESP32：入口與 CAN 狀態機

### 6.1 .ino 的呼叫圖

```text
setup() → Serial.begin() → start_can() → connect_wifi()

loop()
  ├─ service_can()          處理既有 TX／RX／timeout／恢復事件，不派送新命令
  ├─ service_wifi()         累積完整文字行 → handle_command()
  ├─ service_usb()          累積完整文字行 → handle_command()
  ├─ service_can()          再收一次已發生的 CAN 事件
  ├─ schedule_can()         看完本輪輸入後，才派送一筆 CAN
  └─ flush_wifi_output()    非阻塞送出已排好的回覆
```

| .ino 函式／類別 | 功用與呼叫關係 |
| --- | --- |
| `setup()` | 初始化 USB、CAN、Wi-Fi；不自動啟動馬達運動 |
| `loop()` | 反覆服務通訊與排程，不同步等待馬達到位 |
| `connect_wifi()` | STA 連線、設定固定 IP、關閉 Wi-Fi 省電；不是 CAN 初始化 |
| `service_wifi()` | 管新連線／控制租約、讀取指令；每輪最多 8 行或 768 bytes，呼叫 `handle_command()` |
| `service_usb()` | 獨立 USB 輸入 buffer，與 Wi-Fi 共用命令解析；有每輪處理量上限 |
| `motor_client_closed()` | 用 peek 判斷 TCP 對端關閉 |
| `reject_motor_client()` | 對額外控制連線回 BUSY，再關閉該新連線 |
| `disconnect_motor_client()`、`fail_motor_client()` | 清理控制連線／buffer，通知 `on_control_lost()` |
| `queue_wifi_output()` | 放入有容量上限的 Wi-Fi 輸出 buffer；滿了不是無限堆積 |
| `flush_wifi_output()` | 使用非阻塞寫入；連線故障／長時間無進展會清理連線 |
| `clear_wifi_output()` | 清空輸出 buffer 的索引 |
| `write_serial_if_ready()` | USB 有空間才輸出，避免監視器拖慢控制；可能捨棄日誌 |
| `SerialOutput::write()` | 只送 USB 的 Print 介面 |
| `MotorOutput::write()` | 排入 Wi-Fi 回覆，同時盡力送 USB |
| `print_frame()` | 格式化 CAN ID、DLC、8-byte 資料 |
| `print_status()` | 顯示 TWAI 計數與 GPIO 路由；是當下狀態，不是示波器波形證明 |

Wi-Fi 發出的命令，其交易結果同時可由 USB 觀察；USB 發出的交易結果會路由至 USB，避免被 Python 誤認為自己那筆的結果。部分一般狀態／非交易輸出仍可能共用，不要把所有文字都當作有序號的回覆。

### 6.2 async_motor_engine.h 的呼叫關係

```text
handle_command()
  ├─ make_request() / make_speed() / encode_position()
  ├─ queue_motion() → pending_motion 最新槽
  ├─ r / p → pending_read
  └─ s / m 0 → 優先停止流程

schedule_can() → submit_can() → twai_transmit(..., 0)
service_can()
  ├─ TX 成功／失敗 alert → finish_tx() → report_result()
  ├─ twai_receive(..., 0) → receive_motor_frame()
  │   ├─ 0x92 → 解碼 POS_CDEG
  │   ├─ n 首次建立基準 → current + 累積 delta → encode_position() → pending_motion
  │   └─ 每秒回讀 → 比較已記錄目標，必要時重送同一個 A4，不重複加 delta
  ├─ 逾時／bus-off → request_can_recovery() → service_can_recovery()
  └─ RX 到達或回覆時間窗到期 → 釋放回覆槽
```

| 函式 | 輸入／輸出與用途 |
| --- | --- |
| `handle_command()` | 文字行 → 更新命令槽／停止狀態；不在解析時同步做完整 CAN 交易 |
| `make_request()` | opcode → 含來源、epoch、時間等資訊的 `MotorRequest` |
| `same_increment_read()` | request → bool；識別同一筆初始 n 回讀，避免被取代後又重複回報終結結果 |
| `invalidate_position_target()` | 清除記錄目標／尚未建基準的累積量，更新 revision；m、停止、斷線使用 |
| `make_speed()` | 整數 dps → `0xA2` frame，速度乘 100 寫入 DATA[4..7] |
| `encode_position()` | request、百分之一度目標 → 修改為 `0xA4` frame；速度在 DATA[2..3]，位置在 DATA[4..7] |
| `queue_motion()` | request → 替換尚未送出的運動；不取消正在執行的實體 TX，也不取消明確停止 |
| `discard_queued_motion()` | 原因字串 → 清掉待送舊運動、更新 generation、回 SUPERSEDED |
| `schedule_can()` | 全域狀態 → 至多派送一筆；停止優先、讀取與運動交錯安排 |
| `submit_can()` | request → 零等待入列；建立不可隨意替換的 active TX 與回覆追蹤 |
| `service_can()` | 硬體 alert／RX／時間 → 更新狀態；不阻塞等待 ACK 或到位 |
| `finish_tx()` | 成功旗標／原因 → 結束該筆實體 TX、回報結果、更新速度／停止狀態 |
| `receive_motor_frame()` | CAN frame → 驗證 ID／格式、解碼、完成讀取或 n→A4 轉換 |
| `read_index()` | opcode → 讀取追蹤槽索引，否則 -1 |
| `report_read_failure()` | request、是否終結 → 讀取失敗訊息；供 Python 釋放輪詢狀態 |
| `request_output()` | request → Print 參照，依來源與 epoch 選擇回覆通道 |
| `report_result()` | request、狀態、原因 → `RESULT,...` 文字 |
| `is_motion()` | request → bool，辨認會要求運動的交易 |
| `start_can()` | 無 → bool；開機腳位電位檢查與 TWAI 初始化 |
| `request_can_recovery()` | 無 → 標記需要恢復與時限，不在原地無限重試 |
| `expedite_can_recovery()` | 無 → 必要時縮短恢復等待，不延長原期限 |
| `service_can_recovery()` | TWAI 狀態 → 非阻塞停止／恢復／重啟與舊交易收尾；不重播相對增量 |
| `begin_soft_stop()` | 無 → 取消待送運動、建立緩停；重複 s 不重置既有停止進度 |
| `stop_motor_immediately()` | 無 → 排入優先 `0x81`；回傳不是實體已停止的證明 |
| `on_control_lost()` | 無 → 控制 epoch 更新、取消舊控制命令，必要時排停止 |

`request_output()` 用來選擇該筆交易應回哪個通道。`start_can()` 會檢查開機腳位電位並初始化 TWAI；電位檢查通過不代表 CANH／CANL 或對端已正常工作。

### 6.3 命令對應

| 使用者文字 | 馬達 CAN／行為 | 說明 |
| --- | --- | --- |
| `r` | `0x9A` | 讀狀態 1，溫度／電壓／錯誤 |
| `p` | `0x92` | 讀多圈位置；DATA[1..7] 解為帶符號 56-bit 百分之一度 |
| `m 180` | `0xA2` | 持續速度控制；支援 -720..720 的整數 dps |
| `m 0` | `0xA2` 零速度 | 優先停止路徑，不是一般可覆蓋的非零運動 |
| `n -30 180` | 有基準時直接 `0xA4` | 初次先 `0x92` 建基準，之後相對「記錄目標」減 30°；不是每筆回讀，也不是直接 A8 |
| `t 90 180` | `0xA4` | 直接指定多圈絕對 90°，正常 Python 跟隨用此命令 |
| `s` | 緩降 A2，最後 `0x81` | 已知非零速度時每 100ms 減 30 dps；位置模式等情境可直接停止 |

`n/t` 可附加 `sequence imu_ns host_ns` 三個欄位，供結果關聯與時間記錄。速度必須是正的 1..720；反轉由角度或 m 的速度正負表示。

2026-12-14 更新：一般運動最多每 100ms 派送一筆，尚未送出的 `n` 會把增量累積在目標帳本，再送最新 A4。每 1 秒用 0x92 回讀，偏差至少 0.5° 時可重送保存的絕對目標，不把尚未到位的回讀直接當作新目標。Wi-Fi 控制時由 Python 負責輪詢；只有 USB 控制時由 ESP32 定期輪詢，避免重複讀取及控制端安靜時誤斷線。`m`、`s` 或斷線會使相對角度基準失效；下次 `n` 需重新建立。停止不受一般運動的 100ms 間隔限制。

**非阻塞不等於沒有排程限制。** 同一時間仍只送一個實體 CAN TX；目前還有回覆槽，在收到對應 RX 或最多 100ms 回覆窗結束前不派送下一筆。這是在主迴圈輪詢狀態，不是卡在 `while` 等待。CAN ACK 時限為 50ms；收到 ACK 不必等機械轉完才接受新目標。

## 7. 上游資料函式

### 7.1 tracker_simulator.py

```text
main() → TrackerSimulator.__init__()
  ├─ _build_ui()
  ├─ _start_services()
  │   ├─ _source_loop() → parse_faro_sdk_line() / parse_imu_sample()
  │   │   └─ faro_xyz_mm() / encode_faro_for_controller() → _queue_latest()
  │   ├─ _forward_loop() → 控制器 5010 / 5012
  │   └─ _yaw_loop() → 控制器回送的方向資訊
  ├─ remote_tunnel.start()
  └─ Tk after → _poll_updates() → redraw()
```

| 函式 | 輸入 → 輸出／用途 |
| --- | --- |
| `parse_faro_sdk_line()` | bytes → 球座標 dict 或 `None`；驗證轉接層 type/status/單位欄位 |
| `faro_xyz_mm()` | 球座標 dict → `(x,y,z)` mm；用 sin/cos 轉換，不估算 IMU 積分位移 |
| `encode_faro_for_controller()` | 球座標 dict → NDJSON bytes；m→mm、rad→deg |
| `parse_imu_sample()` | bytes → `(packet,yaw)` 或 `None`；驗證資料並保留 reader 時間、改用本機接收時間供轉送 |
| `_source_loop()` | 來源名、listener → 持續接收／解析／更新畫面／排入轉送 |
| `_queue_latest()` | 來源名、payload → 替換該來源待送資料，避免舊資料無限排隊 |
| `_forward_loop()` | 來源名 → 自動重連控制器並轉送最新資料 |
| `_yaw_loop()` | 遙測連線 → 接收 IMU yaw、馬達世界方向與資料來源標記 |
| `_ui_put()`、`_poll_updates()` | 背景事件 → UI queue → Tk 主執行緒更新 |
| `_build_ui()`、`redraw()`、`_draw_arrow()` | 建立／繪製座標、點、方向；不發馬達命令 |
| `_grid_step()`、`zoom_view()`、`fit_view()`、`apply_view_scale()`、`_zoom_wheel()` | 座標格線與視野縮放，不修改量測座標 |
| `close()` | 停止服務、socket 與 SSH tunnel，收尾 GUI |

轉接層輸入範例：`{"type":"faro_measurement","status":0,"distance_m":1.0,"azimuth_rad":0.2,"zenith_rad":1.57,"timestamp_ns":123}`。這是**專案包裝的 JSON**，不是官方 SDK 原生物件／二進位格式；正式 Tracker 也應先通過同一轉接契約。

### 7.2 mti630r_reader.py

| 函式 | 功用與資料處理 |
| --- | --- |
| `find_mti()` | 使用 SDK 掃描並選出 MTi／MTig 的 port 資訊，不是單靠此函式完成全部連線 |
| `configure_device()` | 進設定模式，設定資料種類／頻率，再進量測模式；預設 reader rate 為 100Hz |
| `PacketCallback.onLiveDataAvailable()` | SDK 收到封包時複製封包、記 host 時間，放入受鎖保護的 deque |
| `PacketCallback.get_packet()` | 從 deque 取出封包與時間，沒有資料回 None |
| `PacketCallback.dropped_packets()` | 取得因暫存上限造成的丟包計數 |
| `PacketCallback.clear_pending()` | 清除舊暫存與計數，避免新連線先收到一長串舊資料 |
| `packet_values()` | SDK 已解碼封包 → dict：Euler／quaternion／可用的 acc、gyro、mag、free acceleration、SDI 等 |
| `TcpJsonPublisher.publish()` | 放入最新 payload，不在 callback 等網路 |
| `TcpJsonPublisher._run()` | 背景自動重連並發布 NDJSON |
| `TcpJsonPublisher.close()` | 結束發布執行緒 |
| `tcp_client_disconnected()` | 檢查 server 模式的用戶端是否已斷線 |
| `parse_args()`、`main()` | 整理參數，建立 SDK 裝置／callback、讀 queue、編碼與輸出、結束時清理 |

這裡的 deque 是**軟體暫存佇列，不是硬體暫存器**。感測器原始 Xbus／MTData2 先由官方 SDK 解碼，`packet_values()` 再取出數值；不是把整包二進位直接轉成單一 float。一般欄位單位：Euler 為度、加速度 m/s²、角速度 rad/s；實際輸出欄位依配置及封包內容決定。

### 7.3 SSHReverseTunnel

位於 [ssh_reverse_tunnel.py](../python/ssh_reverse_tunnel.py)。由 GUI 建立，而不是現行控制器 `run()` 自行啟動遠端 reader。

| 方法 | 功用 |
| --- | --- |
| `__init__()` | 保存遠端主機、帳號、ports 與狀態 callback；建立背景執行緒 |
| `start()`、`stop()` | 啟動／結束 tunnel 與 channels |
| `_run()` | 連 SSH、在遠端 loopback 要求 port forwarding，失聯後重試 |
| `_dispatch_forward()` | 根據遠端轉送 port 分派新 channel |
| `_accept()` | 登記 channel，建立對應轉送執行緒 |
| `_bridge()` | 在 SSH channel 與本機同號 loopback port 間雙向搬運 bytes，不做角度計算 |

遠端 publisher 連遠端 `127.0.0.1:5020/5021`，經 tunnel 到本機相同 port。這避免遠端直接連本機防火牆進站；仍需要遠端 publisher／reader 已獨立啟動。主機金鑰採 RejectPolicy，未知 SSH 主機不是直接無條件信任。

### 7.4 StartupSearch

位於 [faro_startup_search.py](../python/faro_startup_search.py)，是**不自行做 I/O** 的狀態機。

| 方法／型別 | 功用 |
| --- | --- |
| `SearchAction` | 描述 stop／move 等待執行動作、角度與速度 |
| `StartupSearch.__init__()` | 初始化掃描範圍、步長、速度、停止與量測穩定判定 |
| `advance()` | 根據角度／新鮮度／量測 ID 推進狀態，回傳下一動作或 None |
| `acknowledge()` | 接收外部執行動作的結果，推進／失敗；不重播不確定的增量 |
| `confirm_initial_stop()` | 初始 m0 交易完成後進入停止驗證 |
| `feedback_unavailable()` | 沒角度時暫停依賴角度的搜尋預算／動作 |
| `_stop()` | 建立停止動作並重設停止／量測驗證 |
| `fail()` | 記錄搜尋失敗狀態與原因 |

預設 5° 步進、30 dps、360° 搜尋設定但保留 5° 停止裕量，因此不是無條件完整轉 360°。若已有穩定量測可能不需掃描。SDK 模擬量測不受實體反射面方向影響，不能據此證明自動光學對準。

## 8. 參數修改入口

| 想修改什麼 | 看哪裡 | 目前設定／注意事項 |
| --- | --- | --- |
| 跟隨運動速度 | 控制器 `SPEED_DPS` | 180 dps；是位置模式速度限制，不保證每次都加速到此速度 |
| 單筆最大修正 | `MAX_STEP_DEG` | 30°，正常跟隨以已記錄目標為基礎限幅 |
| yaw 去雜訊 | `IMU_YAW_NOISE_DEG`、`filter_yaw_step()` | 0.1°／每筆；低於門檻不累積 |
| 何時需要修正 | `ANGLE_DEADBAND_DEG` | 0.5°；與編碼 0.01° 解析度不同 |
| 控制檢查週期 | `POSITION_CORRECTION_PERIOD_S` | 0.1s；感測資料接收不必降為 10Hz |
| 不變目標刷新 | `TARGET_REFRESH_PERIOD_S` | 0.1s；背景 `TARGET_PERIOD_S` 也限制目標寫入間隔 |
| 背景位置輪詢 | `StreamingMotorClient.POLL_PERIOD_S` | 1s；Wi-Fi 由 Python 輪詢，USB-only 則由 ESP32 自動輪詢 |
| 可接受資料年齡／到達差 | `MAX_SAMPLE_AGE_MS`、`MAX_ARRIVAL_SKEW_MS` | 250ms／20ms；不合條件會暫停新跟隨目標，並非取得資料就一定執行 |
| 長時間無結果 | `RESULT_TIMEOUT_S`、`MAX_INFLIGHT_TARGETS` | 2s／4 槽；不要只放大容量掩蓋失聯 |
| 馬達 IP | Python `ESP32_HOST`、.ino 固定 IP | 兩端要相符，Python 可受 `SMR_ESP32_HOST` 環境變數覆寫 |
| CAN 腳位／速率／ID | .ino 常數、`start_can()` | D6/GPIO43 TX、D7/GPIO44 RX、1Mbps、0x141 |
| 停止方式 | `begin_soft_stop()`、`schedule_can()` | 每 100ms 減 30 dps；停止不應被新的運動取消 |

`MAX_MISSES` 等保留設定不能只看名稱就推論「正常跟隨連續 5 次 no ACK 必定退出」；要沿著 `run()` → `process_pair()` → `StreamingMotorClient` 的實際分支確認。

## 9. 看 log 怎麼定位

| 訊息 | 能確定什麼 | 接著看哪裡 |
| --- | --- | --- |
| `MOTOR>`／Position command | Python 準備或提交了目標 | `process_pair()`、`publish_target()`；不能據此判定已送 CAN |
| `LOCAL_RESULT,...,SUPERSEDED` | 本機尚未送出的舊目標被更新 | `_latest`；最新目標策略的正常現象 |
| `RESULT,...,SUPERSEDED` | 依 reason 表示覆蓋、忽略或失效結案，不代表 ACK／到位 | 例如 NEWER_MOTION、NO_MOVEMENT、STOP_ALREADY_PENDING、OLD_CONNECTION；看 `report_result()` 呼叫處 |
| `TX ACK: OK`／`RESULT,...,OK` | CAN TX 得到成功事件 | `finish_tx()`；不表示已到位，也不必然能辨認是哪個節點 ACK |
| `RX id=... data=...` | 收到 CAN frame | `receive_motor_frame()`；檢查 opcode／ID，不能任意歸給最新序號 |
| `POS_CDEG,-5304` | 位置讀取解碼為 -53.04° | 56-bit 解碼、`_accept_line()`、位置時間戳 |
| `TX failed` | 該筆傳輸未確認成功 | TWAI TEC／REC／狀態、`finish_tx()`；不是單靠此文字就能確定硬體或軟體根因 |
| `RX timeout` | 等不到預期應用層回覆 | 讀取槽／回覆窗；不等於已 ACK 的運動一定沒執行 |
| `UNKNOWN,RESULT_TIMEOUT` | Python 未收到可關聯終結結果 | 四槽背壓、ESP32 結果路由、Wi-Fi 完整文字行 |
| `samples are stale` | 本機新鮮度／配對不合格 | 上游來源、GUI 轉送、`received_samples_are_pairable()` |
| `Encoder ... stopping` | 反向運動／大偏差等判斷觸發 | `process_pair()`；目前仍有這些退出條件，不是任何錯誤都永久忽略 |

`LAT` 同時包含主機 ns 與 ESP32 us；兩台時鐘沒有共同基準時，不能直接相減當端到端延遲。ESP32 同一時鐘的接收到 TX 事件差可換算 ms，但也不是馬達機械開始運動時間。

## 10. 自己修改時的實用順序

1. **先畫出要改的輸入與輸出。** 例如「同一筆 yaw 要反向」，先驗證數學函式，不先碰 Wi-Fi／CAN 恢復。
2. **先確認真正被呼叫的路徑。** 在 VS Code 用「尋找所有參考」，或用下面的 `rg` 搜尋；不要只看到名稱相同就改舊 helper。
3. **一輪只改一層。** 計算、Python 傳輸、ESP32 命令格式、CAN 排程分開改。
4. **改協定要改兩端。** `Target.encode()` ↔ `handle_command()`；`report_result()`／位置輸出 ↔ `_accept_line()`；不要只改其中一端。
5. **先離線測試，再編譯，最後才實機。** ACK 成功與角度正確分開記錄；實機也要用編碼器確認目標與實際誤差。
6. **保留可運行版本與 diff。** 不用 reset／覆蓋不相關改動；這份工作區目前有很多尚未提交的歷史與開發內容。

在專案根目錄執行以下閱讀指令，不會控制馬達：

```powershell
rg -n "^def |^class |^    def " python/faro_yaw_follow.py python/streaming_motor.py
rg -n "publish_target|process_pair|read_motor_position|send_position_step" python/faro_yaw_follow.py
rg -n "handle_command|schedule_can|service_can|submit_can|finish_tx" esp32/faro_yaw_follow
git diff -- python/faro_yaw_follow.py python/streaming_motor.py esp32/faro_yaw_follow
```

核心離線回歸範例，工作目錄為專案根目錄：

```powershell
$env:PYTHONPATH = "$PWD\python;$PWD\python\tests"
python -m unittest test_streaming_motor test_faro_yaw_follow test_faro_startup_search test_startup_acquisition_integration
```

這些是離線單元測試，不等於完成馬達長時間驗收。診斷資料夾中的路線／交叉測試腳本可能真的驅動馬達，不能因檔名含 test 就直接全部執行。

### 修改前最後自問五題

- 我修改的是現行主路徑，還是未被這條流程呼叫的舊版？
- 這個角度是「度／百分之一度／弧度」哪一種，是世界方向還是關節多圈角？
- 這個旗標代表已排入、已寫出、CAN 已 ACK，還是編碼器證實已到位？
- 失敗後重送會不會重複累加角度？新目標會不會取消明確停止？
- 我有沒有分別驗證格式、結果關聯、連續目標更新和實際角度誤差？

目前仍需實機驗證長時間 CAN 穩定性及路線 ±5° 追蹤要求；不要把非阻塞重構或單元測試通過直接當作這兩項已解決。
