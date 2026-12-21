python 資料夾：PC 端程式
======================================================================

執行環境：Python 3.12（遠端 Xsens 讀取程式用遠端 PC 的 Python 與官方 XDA API）。
連接埠總表：
  遠端 5022  FARO SDK EXE -> faro_tcp_publisher.py
  遠端 5020  faro_tcp_publisher.py -> SSH -> 本機 5020（FARO）
  遠端 5021  mti630r_reader.py -> SSH -> 本機 5021（IMU）
  本機 5010  tracker_simulator.py -> faro_yaw_follow.py（FARO）
  本機 5012  tracker_simulator.py -> faro_yaw_follow.py（IMU）
  本機 5011  faro_yaw_follow.py -> tracker_simulator.py（yaw／馬達方向，只用來顯示）
  ESP32 5007 faro_yaw_follow.py -> 正式韌體 wifi_faro_yaw_follow（Wi-Fi TCP）
啟動步驟：見 repo 根目錄的 user_guide.md。

======================================================================
A. 正式流程（目前使用）
======================================================================

1. faro_yaw_follow.py   【正式】跟隨主程式（本機）
  主要功能：
    - 用「FARO 方位角變化 − 底座 IMU yaw 變化」算出馬達目標，加上前饋 0.07 s。
    - 啟動時建立基準；沒有量測時，做有限範圍的單向搜尋。
    - 監看跟隨狀態：死區、反方向、卡住、誤差超過 45°；有異常就停止。
  輸入：
    TCP 5010  FARO NDJSON（distance_mm、azimuth_deg、zenith_deg、timestamp_ns、valid）
    TCP 5012  IMU NDJSON（yaw_deg、source_time_ns 等）
    ESP32 回覆：RESULT／LAT／POS_CDEG
  輸出：
    Wi-Fi TCP 到 ESP32:5007   t 目標（約 50 ms 一筆）、p 讀位置（約 1 s 一次）、s 停止
    TCP 5011                  顯示用的遙測資料
    主控台                    目標、前饋量、命令角度、編碼器位置、結果
  執行方式：
    python python/faro_yaw_follow.py               不轉動的試跑（不送馬達指令）
    python python/faro_yaw_follow.py --arm         正式跟隨
    python python/faro_yaw_follow.py --motor_test  只讀馬達位置和狀態，不會轉動
  ESP32 位址：預設 10.127.162.235，也可以用環境變數 SMR_ESP32_HOST 改。

2. streaming_motor.py   馬達 Wi-Fi 傳輸（程式庫，由 faro_yaw_follow.py 使用）
  主要功能：
    - 在背景執行緒送最新目標，沒送出的舊目標直接被新目標取代。
    - 定期讀取位置；記錄每個 RESULT／LAT。
    - 失敗不重送。連續失敗、被拒絕或 ESP32 沒有回應時送停止。
  輸入：跟隨程式給的目標；ESP32 的回覆。
  輸出：送到 ESP32 的 t／p／s 指令；給跟隨程式的位置和故障狀態。

3. faro_startup_search.py   啟動搜尋（程式庫，由 faro_yaw_follow.py 使用）
  主要功能：還沒有有效的 FARO 量測時，在 360° 預算內單向小步搜尋，並保留 5° 停止餘量；
    找到量測、並確認三筆不同的量測 ID 後才進入跟隨。
  輸入：FARO 量測、編碼器位置。輸出：搜尋步進指令和狀態。

4. tracker_simulator.py   本機接收／顯示／轉送 GUI（名稱有 simulator，但處理的是實際資料）
  主要功能：
    - 建立 SSH 反向通道，接收遠端的 FARO 和 IMU 資料。
    - 把 FARO 轉成專案格式（度、mm），連同 IMU 轉送給跟隨程式。
    - 畫出 FARO 算出的 X/Y 位置、IMU yaw 和馬達方向。
  輸入：本機 5020（FARO）、5021（IMU）、5011（跟隨程式的遙測）；遠端 SSH 密碼
        （詢問輸入，或用環境變數 IMU_SSH_PASSWORD）。
  輸出：本機 5010（FARO）、5012（IMU）、GUI 畫面。
  執行方式：python -m python.tracker_simulator（在 repo 根目錄）
  遠端位址：檔案開頭的 REMOTE_HOST = 10.127.162.57、REMOTE_USER = pmc64。

5. ssh_reverse_tunnel.py   SSH 反向通道（程式庫，由 tracker_simulator.py 使用）
  主要功能：由本機發起 SSH，把遠端 loopback 的 5020／5021 轉到本機，
    本機防火牆不需要開放對外連入。
  輸入：遠端主機、帳號、密碼、要轉的埠。輸出：本機收到的 TCP 連線。

6. faro_tcp_publisher.py   遠端 FARO 網路轉接（在遠端 PC 執行）
  主要功能：接收同一台電腦上 FARO SDK EXE 的資料，檢查 status 後轉送出去；
    保留 SDK 原始單位（弧度、公尺），不會自己產生資料。
  輸入：TCP 127.0.0.1:5022（FaroSdkTcpPublisher.exe 連進來）。
  輸出：TCP 127.0.0.1:5020（經 SSH 轉到本機的 tracker_simulator.py）。
  執行方式：python python/faro_tcp_publisher.py

7. xsens/mti630r_reader.py   遠端 Xsens MTi-630R 讀取（在遠端 PC 執行）
  主要功能：用官方 XDA Python API 持續讀取姿態（四元數、yaw），以及加速度、角速度等。
  輸入：USB 連接的 MTi-630R。
  參數：--rate（Hz，預設 100）、--duration、--csv、--udp-host／--udp-port、
        --tcp-port（當伺服器）、--tcp-client-host／--tcp-client-port（當客戶端，自動重連）。
  輸出：NDJSON（TCP 或 UDP）、可選的 CSV、主控台的速率資訊。
  正式流程的用法：
    --rate 100 --tcp-client-host 127.0.0.1 --tcp-client-port 5021 --print-rate 1

======================================================================
B. 輔助程式庫
======================================================================

8. xsens/inertial_position.py
  主要功能：IMU 短時間慣性推算的輔助函式（加速度死區、速度重設等）。
  使用者：yaw_follow.py、esp32_motor_control.py。正式流程不使用。

======================================================================
C. 未來功能
======================================================================

9. faro_pitch_follow.py   pitch 軸（第二顆馬達 m2，MF4015-V2）跟隨
  主要功能：用 FARO 天頂角換算仰角，扣掉底座 pitch 後控制 m2。
  輸入：TCP 5010 FARO NDJSON；遠端 Xsens（由 SSH 啟動）。
  輸出：USB 序列（COM7）送到 ESP32，必須搭配 esp32/dual_mf5015v2_sample 韌體（m2 p／n／s）。
  依賴：faro_yaw_follow.py 的共用函式。

======================================================================
D. 早期版本（正式流程不使用；保留供參考）
======================================================================

10. yaw_follow.py
  主要功能：只用 Xsens 讓 MF5015-V2 指向固定原點，不使用 FARO。
  輸入：遠端 Xsens（SSH 啟動讀取程式，TCP 連到遠端 5007）。
  輸出：USB 序列送到 ESP32。

11. xsens2esp32.py
  主要功能：把 MTi-630R 的 yaw 變化轉成有保護的相對位置指令。
  輸入：Xsens 資料（UDP 或 TCP）。輸出：USB 序列送到 ESP32。

12. control_system.py
  主要功能：透過 SSH 操作遠端 MTi 讀取程式，配合本機慣性位置控制。
  輸入：遠端 MTi（SSH）。輸出：USB 序列送到 ESP32。

13. esp32_motor_control.py
  主要功能：透過 XIAO ESP32-S3 的 USB 序列控制 MF4015-V2，可配合 IMU 資料。
  輸入：IMU TCP 資料（--imu-ip／--imu-port）、使用者指令。
  輸出：USB 序列送到 ESP32。

======================================================================
其他
======================================================================
  tests/                        單元測試和手動測試工具，見 tests/README.txt。
  README.md                     舊版的詳細說明（英文／中文）。
  README_faro_wifi_pipeline.md  FARO／Xsens 資料路徑和連接埠的詳細說明。
