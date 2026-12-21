# SMR 跟隨系統 使用指南（正常啟動流程）

這份指南給操作的人：用實際的 FARO Tracker 和 Xsens IMU，讓裝在移動小車上的馬達轉動，使 SMR（反射球）持續朝向 Tracker。

- 正式方案：韌體 `esp32/wifi_faro_yaw_follow`、Python `python/faro_yaw_follow.py`（方案 2b，2026-12-18）。
- 系統架構和已知限制：`docs/OFFICIAL_SCHEME_20261218.md`。
- 各資料夾的程式說明：`esp32/README.txt`、`faro/README.txt`、`python/README.txt`、`python/tests/README.txt`。

---

## 0. 系統裡有哪些設備

| 設備 | 角色 | 預設位址 |
|---|---|---|
| 本機控制 PC | 執行 `tracker_simulator.py`（接收／顯示／轉送）和 `faro_yaw_follow.py`（跟隨控制） | — |
| 遠端量測 PC | 接 FARO Tracker 和 Xsens IMU，執行 FARO SDK 轉接程式和 IMU 讀取程式 | 10.127.162.57（SSH 帳號 `pmc64`） |
| ESP32（XIAO ESP32-S3） | 執行正式韌體，經 CAN 控制馬達 | 10.127.162.235:5007，USB 在 COM7 |
| MF5015-V2 馬達 | 帶動 SMR，CAN ID 0x141 | 12 V 主電源 |
| FARO Tracker | 量測 SMR 位置 | 設定在 `faro_sdk.ini` |
| Xsens MTi-630R | 量測底座姿態，必須固定在馬達底座 | 接在遠端 PC |

所有設備都要連在同一個 Wi-Fi 熱點。

---

## 1. 開始前的檢查（每次都做）

1. 確認馬達主電源**關閉**，USB 線接著 ESP32。
2. 確認 SMR 和馬達的機構沒有被卡住，周圍沒有人或物品會被打到。
3. 確認本機 PC 已連上熱點，並且 ping 得到 ESP32：
   ```powershell
   ping 10.127.162.235
   ```
4. 確認遠端 PC 已開機、可以 SSH 登入，FARO Tracker 已暖機並由官方工具完成初始化和鎖定，量測先保持停止。

## 2. 確認 ESP32 上是正式韌體（只有需要更新時才做）

> 燒錄前一定要先**關掉馬達主電源**，USB 保持連接。

1. 用 VS Code 開啟 repo，執行工作「Arduino: 上傳 FARO 單馬達韌體到 COM7」（`.vscode/tasks.json`），或用 Arduino IDE 開啟 `esp32/wifi_faro_yaw_follow/wifi_faro_yaw_follow.ino` 後上傳。
2. Wi-Fi 帳密：原始碼裡是佔位文字，這時 ESP32 會沿用先前存在板子上的熱點設定。**不要把真實密碼提交到 GitHub。**
3. 燒錄完成後，用序列監看（115200）確認板子重新開機，並且 ping 得到 10.127.162.235。

## 3. 打開馬達電源，確認通訊

1. 先開 USB 序列監看（115200），等 ESP32 穩定後，再**打開馬達主電源**。
2. 在本機執行唯讀檢查，不會讓馬達轉：
   ```powershell
   python python/faro_yaw_follow.py --motor_test
   ```
   要看到馬達位置和狀態（電壓約 12 V、`error=0x00`）都有回覆。讀不到的話，先排除 Wi-Fi 或 CAN 接線，不要繼續。

## 4. 啟動遠端量測 PC 上的程式

在遠端 PC 的 repo 根目錄，依序開三個視窗：

1. **FARO 網路轉接**（收 SDK 的資料，再轉送出去）：
   ```powershell
   python python/faro_tcp_publisher.py
   ```
2. **FARO SDK 轉接程式**（官方 SDK 讀取量測）：
   - EXE 由 `faro/FaroSdkTcpPublisher.cpp` 編譯而成。EXE 旁的 `faro_sdk.ini` 要設定：
     - `source_mode=hardware`
     - 填入 Tracker 的 IP
     - 範本：`faro/faro_sdk.hardware.example.ini`
   - 執行：
     ```powershell
     .\FaroSdkTcpPublisher.exe
     ```
   - 說明：`faro/README_SDK_BRIDGE.md`。
3. **Xsens IMU 讀取**：
   ```powershell
   python python/xsens/mti630r_reader.py --rate 100 --tcp-client-host 127.0.0.1 --tcp-client-port 5021 --print-rate 1
   ```

這三個程式斷線時都會自動重試。

## 5. 啟動本機的接收／顯示程式

在本機 repo 根目錄執行：
```powershell
python -m python.tracker_simulator
```
- 會詢問遠端 SSH 密碼。也可以先設定環境變數 `IMU_SSH_PASSWORD`。
- 程式會建立 SSH 反向通道：遠端的 5020（FARO）和 5021（IMU）會轉到本機，再轉送給跟隨程式（5010／5012）。
- 視窗裡要能看到 FARO 的 X/Y 位置和 IMU 的 yaw 持續更新，才繼續下一步。

## 6. 第一次（或換場地、換安裝方式後）先做不轉動的試跑

在本機另開一個視窗：
```powershell
python python/faro_yaw_follow.py
```
- **不加 `--arm` 時，馬達不會轉**，程式只用估算位置計算目標，輸出會標記 `estimate`。
- 移動 SMR 或轉動小車，檢查以下幾點：
  1. 目標角度的變化方向，和馬達應該轉的方向一致。
  2. FARO 方位角和 IMU yaw 的方向、零點、單位都正確。
  3. 資料持續更新，沒有長時間空檔。
- 確認後按 Ctrl+C 結束。

## 7. 正式跟隨

1. 讓 SMR 先大致朝向 Tracker，確認 Tracker 已經鎖定 SMR。
2. 在本機執行：
   ```powershell
   python python/faro_yaw_follow.py --arm
   ```
3. 啟動時，程式會先確認馬達靜止，再建立基準：
   - 有穩定的 FARO 量測時，直接建立基準。
   - 沒有量測時，會單向小步搜尋（360° 內）。找到量測後先停止，等確認過三筆不同的量測，才開始跟隨。
4. 開始跟隨後，小車就可以移動。畫面會持續顯示目標、前饋量（`lead=`）、命令角度和編碼器位置。
5. 發生以下情況時，程式會自己送停止指令並結束：
   - 連續 5 筆指令失敗，或有任何指令被拒絕
   - ESP32 2 秒沒有回應
   - 馬達卡住 1 秒
   - 誤差超過 45°
   - 連續 3 次往反方向轉

## 8. 停止

1. 在跟隨程式視窗按 **Ctrl+C**。程式會送出停止指令並關閉連線。
2. 畫面如果出現「Stop line written; ... physical stop are unconfirmed」或「STOP LINE NOT COMPLETED」，表示**還沒確認馬達實際停下**。請直接看馬達確認，必要時關閉馬達主電源。
3. 依序關閉 `tracker_simulator.py`，以及遠端的三個程式。
4. 不再使用時，關閉馬達主電源。

## 9. 異常時

| 狀況 | 處理 |
|---|---|
| 馬達轉向錯誤、亂轉、撞到東西 | 立刻關閉馬達主電源，再按 Ctrl+C |
| 程式結束了但馬達還在轉 | 關閉馬達主電源 |
| `--motor_test` 讀不到位置 | 檢查 ESP32 是否在線上（ping）、馬達主電源、CAN 接線；不要直接下運動指令 |
| `tracker_simulator` 沒有資料 | 檢查 SSH 密碼、遠端三個程式是否在執行、Tracker 是否鎖定 |
| 跟隨中 Tracker 失鎖 | 停止跟隨，重新讓 SMR 朝向 Tracker 並鎖定後再啟動 |

## 10. 安全規則（固定）

- 燒錄韌體前一定要先關閉馬達主電源，USB 保持連接。
- 每次實測前先開 USB 監看，等板子穩定再開馬達電源。
- 運動指令失敗時不重送；有異常立即停止，並確認馬達實際已經停下。
- 「CAN 已 ACK」不代表馬達已經到位。沒有實際跑過的項目，不能記成通過。
