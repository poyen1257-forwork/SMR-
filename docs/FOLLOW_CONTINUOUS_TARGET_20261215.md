# 連續角度目標與兩種正方形測試

日期：2026-12-15。

## 本次修改

- `faro_yaw_follow.py` 仍累積 Tracker 方位角變化減去底座 yaw 變化，形成未包回正負 180 度的多圈目標。只在送出目標時量化為 0.01 度，不量化累積狀態。
- 取消以最後一筆位置回讀作 ±30 度裁切，不再因舊位置把新目標卡在過期的中間點。
- Python `StreamingMotorClient.TARGET_PERIOD_S` 與 ESP32 `MOTION_COMMAND_PERIOD_MS` 分別為 0.05 秒與 50 毫秒；兩端設定一致。非硬即時保證，實際時序仍須由紀錄驗證。
- 位置輪詢維持 1 秒一次，跟隨速度仍為 180 度/秒，線路仍用 `t <absolute_degrees> <speed> <sequence> <imu_ns> <host_ns>`，由 CAN 0xA4 執行。
- 不更改手動 n/m/r/p/s 的輸入格式、pitch 控制的既有裁切、協定範圍檢查、停止及失聯處理。

## 圈數不能只看行車路線

Xsens 固定在底座；馬達關節角度是相對底座角度，不是相對地面的角度。已對齊的初始位置為基準：

`motor_target = motor_start + unwrap(tracker_azimuth_change - base_yaw_change)`

- 固定車體朝向、逆時針繞 Tracker：方位角 +360 度、底座 yaw 0 度，馬達相對底座淨轉 +360 度。
- 車體沿路線轉彎、逆時針繞 Tracker：方位角 +360 度、底座 yaw +360 度，馬達相對底座淨轉 0 度，途中可能正反擺動。
- 順時針情況方向反轉。這兩種測試不能使用相同的終點圈數標準。
- 方位角變化速度由幾何位置、移動方向和線速度共同決定；不能只因為「轉彎」就人為要求馬達加速。

## 測試入口

從 `C:\Users\e11512\Documents\smr學習` 執行：

```powershell
python diagnostics/faro_startup_search/rounded_square_100ms_1s_test.py --body_mode fixed
python diagnostics/faro_startup_search/rounded_square_100ms_1s_test.py --body_mode tangent
```

檔名沿用歷史入口，但目前實際運動派送設定已是 50 ms；記錄前綴包含姿態模式及 50ms。每次先完成一輪並確認停止，再執行下一輪。測試用合成感測器資料控制實體馬達，不代表真實 Tracker、IMU 或車體驗收。

兩種路線皆為 8 m × 8 m，圓角 0.5 m，直線 1 m/s、彎道 0.5 m/s；35.283 秒一圈加 2 秒保持。驗收仍為離散回讀最大偏差 ±5 度、終點 ±0.5 度、命令結果完整與停止確認，沒有放寬門檻。

## 建置與審查狀態

- yaw 88、stream 13、路線驗收 39、pitch 21 項相關測試通過，共 161 項。另跑既有 `wifi_test` 測試時有 3 項時間 mock 的 TypeError，本次未修改該工具或其測試，不能宣稱所有專案測試通過。
- 資深工程師 agent 審查接受連續目標與圈數模型修正；指出既有反向運動判定未對應完整派送歷史，延遲回讀可能產生反向樣本，尚未證明此保護不會誤停。
- `faro_yaw_follow.ino` 編譯成功，Flash 894808 bytes、RAM 48848 bytes；已燒入 COM7，esptool 完成 Flash 雜湊驗證。建置位於 `.build/faro_yaw_follow`。
- App binary SHA256：`253547217C02FB8DB15D01D21B9BE81F4E243CB4CF7751D9853ACEEC3EBE2E07`。
- 燒錄後已確認 10.127.162.235:5007 可連線；這一步未送轉動命令。新的兩種路線實機結果須另以測試紀錄確認，不以離線通過或燒錄成功替代。

## 50ms 實測與重啟對照

- 固定朝向實測前綴 `logs/rounded_square_8m_fixed_50ms_pos1s_20261210_1797316657839919500`。啟動讀取先有 17 次 0x92 TX 失敗，之後短暫取得位置並開始派送；594 筆 wire target 中僅 8 筆 ACK、546 FAILED、40 SUPERSEDED。結束零速未確認，沒有有效追蹤角度覆蓋，不通過。`trajectory_completed` 只表示合成資料路線播放完成，不代表實體馬達完成。使用者已切斷主電源，第二種路線未執行。
- 暫時恢復 100ms 的 A/B 原始碼只用於建置準備，並未燒入；使用者改要求重啟後停止該建置，原始碼已恢復 50ms。不可宣稱已完成 100/50/100 實機 A/B。
- 使用 esptool read-mac 與 hard-reset 重啟 ESP32，沒有寫 Flash，仍是已驗證的 50ms 映像。Wi-Fi TCP 恢復連線；使用者之後才重新開啟馬達電源。
- 重啟後靜止讀取 `r/p`，USB 與 Wi-Fi 各兩輪、共 8 次：3 次完整 ACK/RX，5 次 NO_ACK_OR_BUS_ERROR。成功讀到 26°C、12.18V、error=0、位置 75.81 度。沒有送轉動命令。
- 原始紀錄：`logs/restart_readonly_20261215_1797317123164974900.jsonl`。
- 失敗時 state=RUNNING、tx_queue=0，TEC 按失敗上升，最終為 37，bus_error=5。證據定位到 CAN 傳輸確認間歇失敗，沒有證明 TCP 或軟體佇列鎖死，也不是本輪運動頻率所造成的流量問題；仍不能據此判定硬體損壞或排除驅動／初始化／電氣時序因素。
- 資深 agent 獨立檢查確認 `p` 的靜止讀取路徑不引用 `MOTION_COMMAND_PERIOD_MS`；目前不足以認定 50ms 為根因。後續需同條件的最小 A/B 證據，不宜再新增重試狀態或盲送整圈命令。
