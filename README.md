# ESP32-P4 實體層乙太網路雙通道容錯系統

CSC0027 Embedded System Design - Final Project

本專案使用 Waveshare ESP32-P4-ETH 開發板搭配 4 路繼電器模組，利用標準 8 芯網路線閒置的 4 芯，實作低成本的實體層容錯切換。系統持續監測網路品質，在線路劣化時切換主線與備用線，並量測故障偵測與恢復時間。

## 功能

- 每秒 ping 一次目標 PC（逾時 800 ms）
- 滑動視窗判斷：最近 5 次中有 3 次逾時或延遲超過 100 ms，即判定劣化
- 切換前以 ADC 預檢目標線路是否導通
- 在備用線正常運作時，偵測到主線重新插回會自動回切
- LED 顯示系統狀態
- 由序列埠輸出 CSV 格式的量測數據

## 檔案結構

```
Code/
├── README.md                   本說明檔
├── dependencies.lock           idf 設定檔案
├── firmware/                   ESP32-P4 韌體專案 (ESP-IDF v5.5.5)
│   ├── CMakeLists.txt
│   ├── sdkconfig
│   └── main/
│       ├── CMakeLists.txt
│       └── app_main.c          主程式（狀態機、ICMP 探測、ADC 預檢、LED 指示）
└── analysis/                   PC 端實驗收錄與統計工具
    ├── record_experiment.py    讀取序列埠 log，產出 CSV 與統計摘要
    └── data/                   五組實驗的原始事件紀錄與摘要檔
```

以上是繳交版的結構。GitHub repo 目前只包含韌體，且放在根目錄。

## 環境需求

硬體：

- Waveshare ESP32-P4-ETH-M
- 4 路 5V 光耦隔離繼電器（JD-VCC 需獨立外接 5V）
- RJ45 轉端子轉接板 x4
- 10kΩ 下拉電阻 x2
- 四色 LED 與 220Ω 電阻 x4

軟體：

- ESP-IDF v5.5.5
- Python 3.8 以上
- Clumsy（實驗二注入延遲用）

## 硬體腳位配置

| 功能 | GPIO | 說明 |
|---|---|---|
| 繼電器 | 4 | 低電位觸發：High = 主線 (NC)，Low = 備用線 (NO) |
| 綠燈 | 5 | 系統心跳，1 Hz 慢閃 |
| 藍燈 | 6 | 主線 (1,2,3,6)：運作時常亮，評估期 5 Hz 快閃 |
| 黃燈 | 2 | 備用線 (4,5,7,8)：運作時常亮，評估期 5 Hz 快閃 |
| 紅燈 | 3 | 劣化時亮起，全斷線時恆亮 |
| 主線偵測 | 16 | ADC1_CH0，伴隨迴路，並聯 10kΩ 下拉至 GND |
| 備用線偵測 | 17 | ADC1_CH1，伴隨迴路，並聯 10kΩ 下拉至 GND |

ADC 讀值大於 2500 視為導通（偵測電壓為 3.3V）。

板載乙太網路 (IP101)：MDC = 31、MDIO = 52、PHY Reset = 51、PHY 位址 = 1。

## PC 端網路設定

本系統採點對點靜態 IP 直連，ESP32-P4 固定為 192.168.10.2。測試前請在 Windows 設定有線網卡：

1. IPv4 設為靜態 IP 192.168.10.1，子網路遮罩 255.255.255.0，閘道留空。
2. 網卡進階設定的「速度與雙工」鎖定為「10 Mbps 全雙工」，避免麵包板分流造成 100 Mbps 高頻反射。韌體端同樣固定 10 Mbps，並關閉 auto-negotiation。
3. 確認 Windows 防火牆允許 ICMPv4 Ping 回應。

## 韌體編譯與燒錄

開啟 ESP-IDF v5.5.5 Terminal 後執行（COM3 請依實際連接埠修改）：

```bash
cd firmware
idf.py set-target esp32p4
idf.py build
idf.py -p COM3 flash monitor
```

若從 GitHub 下載，請在 repo 根目錄執行，不需要 `cd firmware`。

燒錄啟動後系統預設走主線。連通後藍燈常亮、綠燈慢閃，終端機每秒印出 Ping RTT、ADC 狀態與 CSV 紀錄。

## 狀態與燈號

| 狀態 | 說明 | 燈號 |
|---|---|---|
| `NORMAL` | 正常運作 | 綠燈慢閃、使用中線路燈恆亮 |
| `DEGRADED` | 判定劣化 | 綠燈慢閃、使用中線路燈與紅燈亮 |
| `SWITCHING` | 切換中（開機時的初始狀態） | 綠燈慢閃、目標線路燈快閃 |
| `EVALUATING` | 等待 ping 恢復，最多 20 秒 | 同上 |
| `ALL_DOWN` | 無可用線路 | 僅紅燈恆亮 |

在 `ALL_DOWN` 狀態下，若 ping 恢復或線路重新插回，系統會嘗試復原。

## 實驗數據擷取

1. 先關閉 `idf.py monitor` 以釋放序列埠。
2. 執行擷取腳本：
   ```bash
   cd analysis
   python record_experiment.py
   ```
3. 依提示輸入 COM Port 與實驗名稱，結束後會產出 `*_events_clean.csv` 與 `*_summary.txt`。
4. 執行實驗二（高延遲測試）時，Clumsy 的 Filtering 設為 `ip.DstAddr == 192.168.10.2`，勾選 Lag（150 / 250 / 500 ms）後按 Start。待系統切換並進入黃燈快閃評估時按 Stop。

### 輸出格式

```
CSV_TICK,Time_s,State,Active_Line,Ping_ms,ADC_Main,ADC_Backup
CSV_EVENT,Trial_ID,Target_Line,Detect_ms,Switch_ms,Total_ms
```

- `Ping_ms` 為 `-1` 代表逾時。
- `CSV_TICK` 可能與其他訊息印在同一行，擷取時請從 `CSV_TICK` 開始，到 `|` 之前為止。
- `Target_Line` 為 `ALLDOWN_RECOVER` 代表從全斷線恢復。

## 已知限制

- 時間量測以每秒執行一次的主迴圈為基礎，與實際故障時間可能有 1 秒以上的誤差。
- 若目標線路不通，即使目前線路只是延遲偏高，系統仍會進入 `DEGRADED`。