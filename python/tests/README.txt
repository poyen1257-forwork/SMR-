python/tests 資料夾：單元測試與手動測試工具
======================================================================

執行方式（兩個指令都要跑）：
  1) 在 python/ 資料夾：
       python -m unittest discover -s tests
     這個指令也會跑到下面 4 個檔案，但因為找不到 python 套件，會出現 4 個 import 錯誤，可以忽略，用 2) 的結果為準。
  2) 在 repo 根目錄，跑用 python. 套件路徑 import 的 4 個檔案：
       python -m unittest python.tests.test_faro_tcp_publisher python.tests.test_faro_startup_search python.tests.test_ssh_reverse_tunnel python.tests.test_tracker_simulator
  單元測試只用假連線、假馬達或本機 loopback TCP，不會連到真的 ESP32，也不會讓馬達轉動。
  （有些測試會印出 "Connected to ESP32 at 10.127.162.235"，那是假連線印出的預設位址。）

======================================================================
A. 正式流程的測試
======================================================================
  test_faro_yaw_follow.py                  跟隨主程式：目標計算、前饋、速率估計、死區、反方向、停止條件
  test_streaming_motor.py                  Wi-Fi 傳輸：最新目標覆蓋、讀取節奏、RESULT／LAT 記帳（只用離線 TCP）
  test_streaming_fault_review.py           傳輸的故障策略（腳本化的 socket 時序）
  test_streaming_stop_paths.py             故障或關閉時的停止路徑
  test_follow_soak_60s.py                  跟隨程式加傳輸，用假 ESP32 跑 60 秒的長時間測試
  test_startup_acquisition_integration.py  啟動搜尋和跟隨迴圈的整合測試（虛擬馬達、SDK 格式的資料）
  test_faro_startup_search.py              啟動搜尋引擎的安全規則（不用 socket、時鐘或硬體）
  test_tracker_simulator.py                接收／轉送 GUI 的資料流
  test_ssh_reverse_tunnel.py               SSH 反向通道
  test_faro_tcp_publisher.py               遠端 FARO 網路轉接
  test_mti_reader_rate.py                  Xsens 讀取程式的輸出速率設定

======================================================================
B. 其他程式的測試
======================================================================
  test_faro_pitch_follow.py     pitch 軸跟隨（未來功能）
  test_yaw_follow.py            早期只用 Xsens 的 yaw_follow.py
  test_imu_stream.py            yaw_follow.py 的 IMU 串流處理
  test_inertial_position.py     xsens/inertial_position.py
  test_esp32_motor_control.py   早期用 USB 序列控制的 esp32_motor_control.py
  test_wifi_test.py             tools/wifi_test.py
  test_motor_serial_regression_v3.py  tools/motor_serial_regression_v3.py

======================================================================
C. tools/   手動測試工具（會讓實際馬達轉動，照實機規則操作）
======================================================================

1. tools/wifi_test.py   Wi-Fi 單馬達手動測試
  主要功能：不用 IMU 和 FARO，直接經 Wi-Fi 對正式韌體下單筆指令，並量測轉了多少。
  輸入：命令列參數。ESP32 位址用 faro_yaw_follow.py 的設定（SMR_ESP32_HOST）。
  執行方式（在 repo 根目錄）：
    python python/tests/tools/wifi_test.py r|p|s            讀狀態／讀位置／停止
    python python/tests/tools/wifi_test.py n <度> <dps>     相對轉動，並量測實際變化
    python python/tests/tools/wifi_test.py m <dps>          連續轉動，按 Ctrl+C 停止
  輸出：主控台印出 ESP32 的回覆，以及要求的角度和實際量到的變化。

2. tools/motor_serial_regression_v3.py   USB 序列實機回歸測試（v3 時期）
  主要功能：經 USB 序列跑一組有人監看的實機動作（正反轉、停止、小角度增量），檢查回覆。
  注意：這是為舊版 v3 韌體寫的，v3 韌體已經刪除；用在正式韌體前要先確認指令相容。
  輸入：USB 序列埠（COM7）。輸出：主控台和 JSON 結果。執行這個檔案會讓馬達轉動。
