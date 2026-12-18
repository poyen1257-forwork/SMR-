# CAN 間歇傳輸失敗調查

日期：2026-12-15。依使用者要求，固定硬體與接線，不以硬體損壞作結論。尚未確認根因。

## 已確認

- 重啟 ESP32 後，USB/Wi-Fi 靜止 `r/p` 共 8 次，3 次完整 ACK/RX、5 次失敗；沒有運動命令。記錄：`logs/restart_readonly_20261215_1797317123164974900.jsonl`。
- 成功時 26°C、12.18V、error=0、位置75.81度；失敗時驅動RUNNING、tx_queue=0，TEC最終37、bus_error=5。不是已證明的軟體佇列鎖死。
- 原始碼中運動週期只限制運動派送，靜止p不受該50ms常數控制。不能將本次靜止失敗歸因於20Hz流量。
- SDK設定未啟用CONFIG_PM_ENABLE，應用亦已WiFi.setSleep(false)；目前沒有支持省電降頻為根因的證據。
- 1Mbps、標準ID0x141、8bytes讀取訊息，在成功及失敗輪相同。同一份請求可成功回應，不能認定格式全面錯誤。
- 現有失敗文字NO_ACK_OR_BUS_ERROR並未區分ACK、BIT、FORM、STUFF等錯誤；不足以直接指認缺ACK或硬體故障。

## 診斷副本

- 路徑：`.build/faro_can_ecc_20261215/source/faro_yaw_follow.ino`；正式控制程式未改。
- engine副本與正式`async_motor_engine.h`雜湊一致；僅加入soc/twai_struct.h與print_status內CAN_ECC診斷輸出。
- 輸出ECC、type、direction、segment、BTR0/1、APB頻率、GPIO43 drive、mode快照。
- 已使用現有`diagnostics/faro_startup_search/build_async_incremental.py`及完成建置的core/library物件，只重編主程式、連結及生成映像。新增publish=False選項避免覆寫歷史成功映像。
- 診斷App SHA256：`13DBB59B16179B4802A92224283DE699D231D6A00249D17DFA5BBD90C664905C`。
- JTAG嘗試因LIBUSB_ERROR_NOT_FOUND不可用，未安裝或修改USB驅動。
- 建置完成時尚未燒入；使用者對關電問題回覆「已開」，已再確認，未將它當成關電同意。
- 使用者之後明確確認「馬達主電源已關，USB保留」，已以esptool只寫0x10000應用分區並完成雜湊驗證；沒有改bootloader、分割表或NVS。板上目前是此診斷副本，等待使用者再次開馬達主電源後取樣。

## 解讀限制與審查

資深agent核對本機SDK，type=0 BIT、1 FORM、2 STUFF、3 OTHER；dir=0 TX、1 RX；ACK slot segment=0x19。典型TX ACK-slot捕獲為0xD9。

ECC讀取會重新啟用錯誤捕獲，非完全無副作用狀態讀取；ISR本來亦會讀此捕獲器。task階段取得的值可能為保留值或較新錯誤，沒有逐筆ISR序號關聯，不可把快照當成對應請求的完整因果證據。僅適用低頻單筆讀取的初步診斷；若需嚴格取證，應在SDK既有ISR/HAL讀取位置保存同一次值，再回task輸出，不應在ISR列印。

參考：本機SDK `hal/esp32s3/include/hal/twai_ll.h`、`soc/esp32s3/register/soc/twai_struct.h`，及 Espressif [ESP-IDF v5.5.5 legacy driver](https://raw.githubusercontent.com/espressif/esp-idf/v5.5.5/components/driver/twai/twai.c)。網上新twai_node_*驅動的競態問題不能直接套用本專案的legacy twai_transmit API。

## 下一項可驗證動作

確認馬達關電後燒入診斷副本，ESP32穩定後再開馬達；只做少量r/p，不跑路線、不改接線。以實際時序設定與錯誤捕獲縮小原因；尚不新增重試、狀態機或宣稱已修復。

## 第一輪診斷與下一輪隔離

- `logs/can_ecc_readonly_20261215_1797318462252555900.jsonl`：8筆r/p皆失敗；ECC快照皆0x00，沒有有效逐筆錯誤歸因，不能稱為BIT error。其餘快照為BTR0=0x2004、BTR1=0x14、APB=80MHz、drive=0、mode=0x08。
- 本機SDK對APB目標的1Mbps宏使用quanta_resolution_hz=8MHz、tseg1=5、tseg2=2、sjw=1；不能誤拿支援XTAL目標的20MHz／20TQ宏作為本板唯一正確設定。
- 下一輪只在診斷engine副本增加`diag_drive0`、`diag_drive2`，精確匹配後只設GPIO43驅動等級並立即return；不改CAN時序、不重啟CAN、不送CAN frame。正式engine未改。
- 資深agent已審查此分支，無阻擋；切換須在無TX進行時，API result=0不等於CAN ACK。
- 新App SHA256：`5C9CCE8C8635D18CFAB1F4A385ACF82855C568ECC4C8BCBFE4780C4C4899EC52`。用戶關電後已只寫App分區、完成Flash雜湊驗證；板上目前是此副本。
- 計畫同次開機CAP0→CAP2→CAP0→CAP2，僅r/p、逐筆間隔、切換前靜置，記錄每筆ACK/RX/錯誤計數；最終還原CAP0，不因單次成功認定根因。目前等待用戶重新開啟馬達主電源，尚無此對照結果。
