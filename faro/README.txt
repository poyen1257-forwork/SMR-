faro 資料夾：FARO Tracker SDK 轉接程式（C++，在遠端量測 PC 上執行）
======================================================================

整條資料流：
  FARO Tracker（實機或 SDK 模擬器）
    -> FaroSdkTcpPublisher.exe（本資料夾的 C++ 程式）
    -> TCP 127.0.0.1:5022
    -> python/faro_tcp_publisher.py
    -> TCP 5020
    -> SSH 反向通道
    -> 本機 tracker_simulator.py
  FARO SDK 本身不是網路服務，官方 API 只能在 C++ 程序裡呼叫，所以需要這個轉接程式。
  詳細說明：README_SDK_BRIDGE.md

----------------------------------------------------------------------
1. FaroSdkTcpPublisher.cpp   【正式】SDK 轉接程式
----------------------------------------------------------------------
  主要功能：
    - 用官方 FARO Tracker SDK 讀取 MeasurePointData，以 TCP 送出。
    - 不會自己產生資料。
    - 實機和模擬器共用同一份程式，由 EXE 旁的 faro_sdk.ini 選擇來源。
  編譯：要和官方 SDK 函式庫使用相同的架構（x86），並連結 Ws2_32.lib。
  輸入：
    - faro_sdk.ini（Tracker 位址、量測間隔、輸出埠）
    - FARO Tracker 的量測
    - 模擬模式時，需要 EXE 旁的 temp.dat
  輸出：TCP 127.0.0.1:5022，一行一筆 JSON，欄位是
    type、status、timestamp_ns、azimuth_rad、zenith_rad、distance_m
    （SDK 原始單位：弧度、公尺）。
  參數：--no-gui 可以覆蓋 ini 裡的 show_simulator_gui。

----------------------------------------------------------------------
2. FaroSdkConfig.h   設定檔解析
----------------------------------------------------------------------
  主要功能：讀取並檢查 faro_sdk.ini，供 FaroSdkTcpPublisher.cpp 使用。
  輸入：faro_sdk.ini 的內容。
  輸出：設定值；格式錯誤時回報錯誤，不會自動改用預設的模擬模式。

----------------------------------------------------------------------
3. faro_sdk.ini / faro_sdk.hardware.example.ini   設定檔
----------------------------------------------------------------------
  faro_sdk.ini                    模擬器設定（source_mode=simulator）。
  faro_sdk.hardware.example.ini   實機設定範本（source_mode=hardware）。
                                  複製後填入 Tracker 的 IP 或序號再使用。
  主要欄位：
    [tracker]      source_mode、tracker_address、username、password、
                   initialize_tracker、enable_tracking、show_simulator_gui
    [measurement]  interval_s（目前 0.1 s，約 10 Hz）、samples_per_observation
    [output]       tcp_host、tcp_port（5022）
  注意：
    - 真實密碼不要提交到 git（*.local.ini 已在 .gitignore 裡排除）。
    - 量測頻率會影響跟隨品質，見 docs/OFFICIAL_SCHEME_20261218.md §3。

----------------------------------------------------------------------
4. temp.dat   SDK 模擬器的場景模型
----------------------------------------------------------------------
  內容：模擬 Tracker（VantageSim）、SMR 目標和 Nest 的座標（單位：公尺）。
  只有模擬模式會用到，必須放在 EXE 旁邊。

----------------------------------------------------------------------
5. FaroSimulatorApiDemo.remote.cpp   SDK 模擬器 API 驗證程式
----------------------------------------------------------------------
  主要功能：在遠端 PC 上直接呼叫 SDK 模擬器，列出目標狀態和讀到的量測，
    用來確認 SDK 安裝正常。不是正式資料流的一部分。
  參數：--verify、--original-only。
  輸出：主控台文字，例如 TARGET ... present/valid、READ ... status az ze d xyz。

----------------------------------------------------------------------
6. tests/   離線測試（不需要 Tracker、SDK 或 SSH，只開本機 loopback TCP）
----------------------------------------------------------------------
  config_tests.cpp        faro_sdk.ini 解析的測試。
  fake_sdk/tracker.h      假的 SDK 標頭，用來編譯出測試用的 publisher。
  test_fake_publisher.py  執行假 publisher，檢查輸出的 JSON 和 TCP 行為。
  執行方式：見 tests/README.md（需要 x86 MSVC）。

----------------------------------------------------------------------
其他文件
----------------------------------------------------------------------
  README_SDK_BRIDGE.md      模擬模式和實機模式的設定步驟。
  SDK_SIMULATOR_REVIEW.md   SDK 模擬器的審查紀錄。
