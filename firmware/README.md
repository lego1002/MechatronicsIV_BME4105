# firmware：吸塵機器人韌體（Arduino Nano）

PlatformIO + Arduino 框架。Pi 上不用裝工具鏈，編譯在 Docker 裡進行（`docker/pio`）。
預設板子是 **Arduino Nano（ATmega328P，FT232R，Optiboot @115200）**；舊的 Nucleo-L432KC 還是能編譯（`-e nucleo_l432kc`）。

```bash
./build.sh             # 編譯 Nano（第一次要下載工具鏈）
./flash.sh             # 編譯 + 用 avrdude 經 USB 燒錄到 Nano（/dev/ttyUSB0）
./monitor.sh           # 互動看序列埠，可以直接打指令（Ctrl+] 離開）
./monitor.sh 5         # 只讀 5 秒
./test.sh              # 協定自動測試：開機訊息、50Hz 回報、ping、I2C 掃描、逾時停車、重開機
./imu_motor_test.sh    # 馬達對 IMU 的影響（輪子要懸空）：比較有／沒有加減速限制時的角速度雜訊、漂移、I2C 錯誤
                       # 可加速度參數 ./imu_motor_test.sh 200（0-255，預設 120）

./build.sh -e nucleo_l432kc   # 編譯 Nucleo
./flash.sh nucleo             # 燒錄 Nucleo（複製到 NODE_L432KC 隨身碟）
```

燒錄前要先 `docker stop vacuum-ros2`（序列埠同時只能一個程式用）。
接腳都在 [`src/config.h`](src/config.h)，改接線只要改這個檔案（Nano 和 Nucleo 各一段）。

## 功能

- **2026-12-05 起 MPU6050 接 Pi 的 I2C**（`IMU_ON_MCU 0`），由 Pi 上的 `imu_node` 讀；韌體裡的 IMU、直線航向保持（`G`）、`Z`、`I` 都不作用，`D` 的 yaw／角速度固定 0、狀態 0。
  `IMU_ON_MCU 1` 才是舊的做法：MPU6050 陀螺儀 z 軸 @200Hz 積分出航向角；開機靜止 2 秒估計偏移，靜止時持續追蹤偏移
- L298N 雙馬達差速驅動（v3 車：ENA = D9、ENB = D10，Timer1 硬體 PWM 490Hz；舊車用 TB6612，見 git 歷史）
- 安全機制：300ms 沒收到指令就停車
- 防當機（Nano）：看門狗 500ms，主迴圈卡住就自動重開，重開後馬達和吸塵器都是關閉的，開機回報 `L reset cause: watchdog` 或 `other`（`other` = 上電、壓降、reset 鍵或 DTR，bootloader 不提供細分）。bridge 超過 3 秒沒收到資料會再用 DTR 硬體重置；重開後 IMU 要重新校正
- 超音波 HC-SR04 ×3（前、右前、右後）：輪流觸發（每 30ms 一顆，前→右前→右後，每顆 90ms 更新一次），ECHO 用 pin-change 中斷量脈寬，不會卡住主迴圈；回報 cm 一位小數
- 前方急煞（`W`）：每量到一筆前方讀數就比，≤ 停車距離而且前一筆 ≤ 停車距離 + 8 cm 就短路煞車 200ms（L298N EN 全開、IN1 = IN2），回 `L guard stop 24.7`；之後不准往前，直到下一個 `W`
- 吸塵器：D5 PWM 控制 D4184 MOSFET 模組（高電位開），`F 1` 在 0.8 秒內把工作週期從 0 拉到 100%（軟啟動，`VACUUM_SOFTSTART_MS`），`F 0` 立刻關；開機預設關閉；2 秒沒收到任何指令會自動關閉（`S` 和馬達逾時不會關吸塵器）
- 梯形加減速（PWM 0→255：加速預設 800ms、減速 300ms，反轉時先減到 0 再加速；`A` 指令可調，網頁也能調加速）：避免突然全速／正反轉抽大電流拉垮電池、干擾 IMU
- IMU 偶發 I²C 錯誤直接跳過那一筆，連續 10 次失敗才當作斷線；重連後沿用原本的偏移和航向，不會在車子移動時重新校正
- I2C 有逾時（線鬆掉不會卡死），IMU 斷線會每秒自動重試

## 接線（v3 車，Arduino UNO）

2026-12-05 使用者的 `wiring.pdf`（和 [`docs/v3/腳位與接線.md`](../docs/v3/腳位與接線.md) 的規劃不同，以這裡為準）。
v2.2 洞洞板（TB6612、D5 MOSFET、D12 繼電器、伺服 D11）的接法見 git 歷史。

| 元件 | 腳位 | 備註 |
|---|---|---|
| MPU6050 SDA / SCL | **Pi 的 SDA / SCL**（GPIO2 / GPIO3） | 12-05 改接 Pi，`/dev/i2c-1` 位址 0x68（WHO_AM_I 讀到 0x70，相容晶片） |
| L298N ENA / ENB | **D9 / D10** | 右 / 左馬達（`MOTOR_SWAP_LR`）。Timer1 硬體 PWM，Arduino 預設 490Hz（L298N 開關慢，不用 31kHz）。L298N 的 ENA/ENB 跳線帽要拔掉 |
| L298N IN1 / IN2 / IN3 / IN4 | **A0 / A1 / A2 / A3** | IN1/IN2 = 右馬達（OUT1/OUT2）、IN3/IN4 = 左馬達。反轉就在 `config.h` 對調同一組的兩個 |
| 前超音波 ECHO / TRIG | **D6 / D8** | 裝在車頭右前角、朝前。wiring.pdf 寫 D2/D4，12-05 實測跟右後相反 |
| 右前超音波 ECHO / TRIG | **D3 / D7** | |
| 右後超音波 ECHO / TRIG | **D2 / D4** | 12-05：原本的左側搬到右前那顆後方 10 cm（線沒動）。三個 ECHO 都在 PCINT2 |
| 吸塵風扇 D4184 | **D5** | 2026-12-03 實測確認（Timer0 硬體 PWM，976Hz），**高電位 = 開**，0.8 秒軟啟動 |
| 相機搖臂伺服 訊號 | **D11** | wiring.pdf 確認。Timer2 中斷產生 50Hz 脈衝（Servo.h 會佔 Timer1，讓 D9/D10 馬達 PWM 失效）；因此 D3/D11 不能 analogWrite。電源接 XL4015 的 5.1V，不接 UNO 5V |
| 吸塵風扇繼電器 IN | **D12** | wiring.pdf，低電位觸發；`F` 同時切 D5 和 D12 |
| 板載 LED | D13 | 慢閃 = 韌體在跑（IMU 在 MCU 時：校正中快閃、IMU 錯誤恆亮） |
| 蜂鳴器 | Pi GPIO17 | 不經過 UNO，`B` 指令沒作用 |
| 電池電壓 | 無 | 不裝電壓感測模組，`D` 第 6 欄固定 -1 |
| 空著 | A7 | |

注意：Pi 每次打開序列埠（例如啟動 bridge）Nano 都會自動重開，約 1.5 秒後才開始送資料。

Nucleo-L432KC 的接線和已知問題（A4/A5 錫橋、A7 是 VCP TX）見 git 歷史或 `src/config.h` 的 Nucleo 段落。

## 序列埠協定（Nano：/dev/ttyUSB0，Nucleo：/dev/ttyACM0；115200 baud）

Pi → MCU：
```
V <線速度 -255~255> <角速度 -255~255>\n   移動（角速度正 = 左轉），要持續送，300ms 沒收到就停
S\n                                       停車（立刻放掉，不經過加減速）
A <加速ms> [減速ms]\n                    梯形加減速：PWM 0→255 至少花幾毫秒，0 = 不限制（預設 800 / 300）
                                          只給一個數 = 加減速都設成它；回 L ramp accel N decel M ms
Z\n                                       航向角歸零並重新估計偏移（車子要靜止 2 秒）
P <任意字串>\n                            原樣回傳，用來量延遲
I\n                                       掃描 I²C（除錯用）；另外回 SDA/SCL 取樣 1000 次的低電位次數（閒置時都該是 0；一直低 = 線被拉住）
R\n                                       重新開機（看開機訊息用）
H <0|1>\n                                 測試用，故意卡死：0 = 等看門狗重開，1 = 關掉看門狗，等 DTR 重置（僅 Nano）
F <0|1>\n                                 吸塵器關／開，回 `L vacuum on|off`（開是 0.8 秒軟啟動）；2 秒沒收到任何指令會自動關閉
C <角度 0~180 | -1>\n                      相機搖臂伺服：轉到該角度（限速 150°/s），-1 = 放鬆不送脈衝；回 `L cam N` / `L cam off`
                                          開機時不送脈衝，等 Pi 送 C（bridge 連線和收到 L boot 時會補送）
W <mm>\n                                   前方急煞距離（0 = 關），回 `L guard N mm`；觸發時回 `L guard stop <cm>`，之後 lin > 0 當 0 直到下一個 W
X\n                                       短路煞車 200ms 後放掉（Pi 自己看到前牆時用）
B <0|1>\n                                 蜂鳴器（還沒接）
```

MCU → Pi（約 50Hz）：
```
D <yaw 度> <角速度 度/秒> <前方 cm> <右前 cm> <狀態> <電池 mV> <右後 cm>\n
    yaw：-180~180，逆時針為正（IMU 在 Pi 上時固定 0）
    距離：cm 一位小數（12-05 前是整數）。HC-SR04，最近 3 次都有回波取中位數，否則用最新一筆有回波的；每顆約 11Hz 更新；
          -1 = 沒回波（超過 4m、沒接或太近）。第 7 欄 12-02 加的時候是左側，12-05 起是右後
    狀態：0 正常 / 1 IMU 校正中 / 2 IMU 錯誤（IMU 在 Pi 上時固定 0）
    電池 mV：A6 分壓讀數 × `VBAT_SCALE`，-1 = 沒接（2026-11-20 加的第 6 欄；v3 車沒有電壓感測，固定 -1）
L <訊息>\n                                debug 訊息（例如 `L imu read errors N` 每秒回報一次讀取失敗次數、`L imu lost` 斷線）
```

不用 ROS2 也可以直接看序列埠（需要 dialout 權限，或用 Docker）：
```bash
./monitor.sh
```
