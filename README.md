# 遙控／自走吸塵機器人

台大生機系「機電整合（四）」期末專題。
這台吸塵機器人用 **Raspberry Pi 4（ROS2 Humble）** 搭配 **Arduino UNO**（之前用過 Arduino Nano、STM32 Nucleo-L432KC，程式還保留），要完成兩個任務：

- **期中（11/13）**：透過影像串流遠端遙控，在 3m × 3m 的場地內吸紙片後離場
- **期末（12/11）**：自走模式，並重考一次串流遙控。**不使用輪子編碼器**，只靠 IMU（MPU6050）、三顆超音波（HC-SR04：前、右前、右後）和攝影機完成定位、吸塵和影像辨識

## 系統概觀

```
筆電／手機 ──Wi-Fi（WebRTC 影像、網頁遙控）──▶ Raspberry Pi 4 ◀──USB── Logitech C310
                                              │  ROS2 Humble（Docker）：bridge、imu、teleop、vision、mission
                                              │  串流（MediaMTX + 硬體 H.264）
                                              ├──I²C──── MPU6050（陀螺儀 → 航向角）
                                    USB 序列埠 115200
                                              │
                                       Arduino UNO ──PWM──▶ L298N ──▶ 直流馬達 ×2
                                              ├──GPIO─── HC-SR04 ×3（前、右前、右後）
                                              ├──D5/D12── 吸塵風扇（MOSFET＋繼電器）
                                              └──D11──── 鏡頭俯仰伺服馬達
```

詳細設計請看 [docs/architecture.md](docs/architecture.md)。

## 目錄結構

| 路徑 | 內容 | 狀態 |
|---|---|---|
| [`stream/`](stream/) | 低延遲影像串流（WebRTC） | ✅ 可用 |
| [`ros2_ws/`](ros2_ws/) | ROS2 工作空間（Docker）：bridge、IMU、網頁遙控、紅圈辨識、14 步自走任務 | ✅ 期末版 |
| [`firmware/`](firmware/) | Arduino 韌體（馬達、3 顆超音波、前方急煞、風扇、伺服馬達；序列埠協定見 firmware/README.md） | ✅ 期末版 |
| [`docs/`](docs/) | 架構設計（architecture.md）、期末報告素材、v3 車體設計與測試紀錄（v3/）、Git 教學 | 📝 |
| [`prototypes/`](prototypes/) | 早期測試程式（不維護） | — |

## 快速開始

```bash
git clone <repo網址> vacuum && cd vacuum

./menu.sh                 # 服務選單：看哪些服務開著，按 1/2 開關串流和 ROS2（a 全開、x 全關）

# 影像串流（第一次要先下載 MediaMTX）
./stream/install_mediamtx.sh
./stream/start.sh -d      # 瀏覽器打開 http://<Pi的IP>:8889/cam
./stream/stop.sh          # 關閉串流

# Arduino 韌體（Docker 編譯 + avrdude 燒錄，接 USB 會出現 /dev/ttyUSB0；預設 UNO，Nano 用 ./firmware/flash.sh nano）
./firmware/flash.sh

# ROS2 + 網頁遙控（Docker），瀏覽器打開 http://<Pi的IP>:8080
./ros2_ws/run.sh
# 自走：./menu.sh 按 3（Enter 全程），執行中按空白鍵停；跑完 ./ros2_ws/check_trace.py 看紀錄
```

## 硬體

| 元件 | 型號 | 用途 |
|---|---|---|
| 主控電腦 | Raspberry Pi 4 Model B（Ubuntu 22.04） | ROS2、串流、影像辨識 |
| 微控制器 | Arduino UNO（ATmega328P） | 馬達 PWM、超音波、急煞、風扇 |
| 攝影機 | Logitech C310（USB） | 串流、辨識圓形標的 |
| IMU | MPU6050（接 Pi I2C） | 陀螺儀 z 軸 → 航向角 |
| 測距 | HC-SR04 × 3 | 前方到牆的距離；右前、右後兩顆量離牆距離和車頭相對牆的角度 |
| 馬達驅動 | L298N | 雙馬達差速驅動 |

## 時程

| 日期 | 項目 |
|---|---|
| 10/16 | 第一次報告：設計、時程、分工 |
| 10/30 | 第二次報告：模擬、方塊圖 |
| 11/06 | 期中預演 |
| 11/13 | **期中考**：串流遙控 |
| 11/27、12/04 | 期末預演 |
| 12/11 | **期末考**：自走＋影像辨識 |
| 12/18 | 期末口頭報告（書面報告 12/28 截止） |

## 協作方式

- `main` 分支永遠保持「可以執行」的狀態，**不要直接 push 到 main**
- 每個功能各開一個分支，例如 `feature/arduino-motor`，完成後在 GitHub 發 Pull Request
- 不熟 Git 的話，請看 [docs/github_tutorial/](docs/github_tutorial/)，裡面有一鍵操作的小工具 `git_helper.sh`
