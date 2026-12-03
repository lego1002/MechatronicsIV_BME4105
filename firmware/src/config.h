// 接腳與參數設定。改接線只需要改這個檔案。
#pragma once
#include <Arduino.h>

#if defined(ARDUINO_ARCH_AVR)
// ================= Arduino Nano（ATmega328P）=================
// ---- MPU6050 ----  I2C 固定在 A4 = SDA, A5 = SCL
#define IMU_ADDR      0x68
#define I2C_HZ        100000  // 杜邦線＋弱上拉，400kHz 不穩
#define IMU_YAW_SIGN  (+1)    // 晶片正面朝上：逆時針（左轉）為正。裝反了改成 -1

// ---- L298N ----（2026-12-02 使用者給的接線）
// ENA = D9、ENB = D10 是 Timer1 硬體 PWM（Arduino 預設 490Hz）；L298N 的跳線帽 ENA/ENB 要拔掉。
#define PIN_PWMA  9    // ENA：右馬達（A 通道）
#define PIN_PWMB  10   // ENB：左馬達（B 通道）
#define MOTOR_SWAP_LR  1  // 1 = A 通道接右馬達、B 通道接左馬達（還沒確認，用 imu_motor_test.sh 測）
#define MOTOR_PWM_31K  0  // L298N 開關速度慢，31kHz 會發熱、低速沒力，用預設 490Hz
#define PIN_AIN1  A0   // IN1   方向還沒確認：輪子反轉就把同一組的兩個對調（或對調馬達線）
#define PIN_AIN2  A1   // IN2
#define PIN_BIN1  A2   // IN3
#define PIN_BIN2  A3   // IN4
#define PIN_STBY  -1   // L298N 沒有 STBY
#define PIN_LED   LED_BUILTIN  // D13
// ---- 吸塵風扇（D4184 MOSFET 模組）----
// D5（2026-12-03 實測確認：F 1/F 0 風扇跟著開關）。Timer0 硬體 PWM 976Hz，可以軟啟動
// F 1 時工作週期在 VACUUM_SOFTSTART_MS 內從 0 拉到 100%，起動電流不會把電池電壓拉垮；F 0 立刻關
#define PIN_VACUUM          5
#define VACUUM_ON_LEVEL     HIGH
#define VACUUM_SOFTSTART_MS 800
#define PIN_VACUUM_RELAY       -1  // 不用繼電器
#define VACUUM_RELAY_ON_LEVEL  LOW
// ---- 相機搖臂伺服馬達（SG90／MG90S，180 度）----
// 用 Timer2 中斷產生 50Hz 脈衝（不用 Arduino 的 Servo.h：它佔 Timer1，會讓 D9/D10 的馬達 PWM 失效）。
// Timer2 只有 tone() 會用到，這個韌體沒用 tone()。因此 D3/D11 不能 analogWrite（D3 是右超音波 ECHO、D11 是伺服，都只當數位腳用，沒影響）
// 伺服電源接 XL4015 的 5.1V，不要接 UNO 的 5V
// ⚠ 腳位是暫定的：使用者還沒說伺服接哪，先放 D11（只當數位腳用）
#define PIN_CAM_SERVO     11
#define CAM_SERVO_MIN_US  500    // 0 度的脈寬
#define CAM_SERVO_MAX_US  2400   // 180 度的脈寬（MG90S 規格約 500~2400µs；SG90 若轉不到底可改 1000/2000）
#define CAM_SERVO_DPS     150    // 轉動速度上限（度/秒），慢一點畫面不會晃、也不會瞬間抽大電流
// ---- 超音波 HC-SR04 ×3（前、左、右）----
// ECHO 用 pin-change 中斷量脈寬（D2/D3/D6 都在 PCINT2），三顆輪流觸發，避免互相收到對方的回波
#define PIN_US_F_TRIG  8   // 12-03 使用者確認實際接線：前 D8/D6、左 D4/D2（原本前左寫反）
#define PIN_US_F_ECHO  6
#define PIN_US_L_TRIG  4
#define PIN_US_L_ECHO  2
#define PIN_US_R_TRIG  7
#define PIN_US_R_ECHO  3
#define US_PERIOD_MS   30    // 每 30ms 觸發下一顆（順序見 main.cpp usSeq：前 60ms、右 90ms、左 180ms）；也是等回波的上限（30ms ≈ 5m 來回）
#define US_MAX_CM      400   // 超過當作沒回波（-1）
// ---- 蜂鳴器：改接 Pi 的 GPIO17，不經過 UNO ----
// ---- 電池電壓：v3 不裝電壓感測模組 ----
#define PIN_VBAT     -1
#define VBAT_SCALE   1.0f
#define VBAT_VREF_MV 5000

#else
// ================= STM32 Nucleo-L432KC =================
// ---- MPU6050（I2C1）----
// D0 = PA10 = SDA, D1 = PA9 = SCL（I2C1 的另一組腳位）
// ⚠ D4/D5 經 SB16/SB18 和 A4/A5（BIN2/BIN1）短路，D4/D5 什麼都不要接
#define PIN_IMU_SDA   PA10
#define PIN_IMU_SCL   PA9
#define IMU_ADDR      0x68
#define I2C_HZ        100000  // 杜邦線＋弱上拉，400kHz 不穩
#define IMU_YAW_SIGN  (+1)    // 晶片正面朝上：逆時針（左轉）為正。裝反了改成 -1

// ---- TB6612FNG ----
#define PIN_PWMA  PB4   // D12  左馬達
#define PIN_PWMB  PB5   // D11  右馬達
#define MOTOR_SWAP_LR  0
#define PIN_AIN2  PA3   // A2
#define PIN_AIN1  PA4   // A3
#define PIN_BIN2  PA5   // A4  （經 SB16/SB18 和 D4 短路，D4 保持空接）
#define PIN_BIN1  PA6   // A5  （經 SB16/SB18 和 D5 短路，D5 保持空接）
// STBY 直接接 Nucleo 的 3.3V（常駐致能，停車靠 PWM=0）
#define PIN_STBY  -1   // -1 = 不使用

#define MOTOR_PWM_HZ     20000  // 20kHz，聽不到馬達嘯叫

#define PIN_VACUUM       -1     // Nucleo 沒接吸塵器
#define VACUUM_ON_LEVEL  HIGH
#define PIN_CAM_SERVO    -1     // Nucleo 沒接相機搖臂
#define CAM_SERVO_DPS    150
#define PIN_VBAT         -1
#define VBAT_SCALE       1.0f
#define VBAT_VREF_MV     3300
#define PIN_LED          LED_BUILTIN
#define PIN_US_F_TRIG    -1     // Nucleo 沒接超音波
#define VACUUM_SOFTSTART_MS 0
#endif

#define CMD_TIMEOUT_MS   300    // 超過這麼久沒收到指令就停車
#define VACUUM_TIMEOUT_MS 2000  // 超過這麼久沒收到任何指令就關吸塵器（Pi 當掉或 USB 斷線）
// 梯形加減速：PWM 從 0 到 255 至少花這麼久（ms），0 = 不限制。可用 A <加速> <減速> 即時調整（網頁也能調）
#define MOTOR_ACCEL_MS   800    // 加速（離開 0）：慢一點，起步電流小、電池電壓不會被拉垮
#define MOTOR_DECEL_MS   300    // 減速（往 0）／反轉時先減到 0：快一點，放開按鍵就停
#define IMU_MAX_ERRORS   10     // 連續讀取失敗這麼多次才當作 IMU 斷線（偶發的 I2C 雜訊直接跳過那一筆）

// ---- 直線航向保持（IMU 矯正左右輪速度差）----
// 直走（|角速度| <= HOLD_ANG_DEADBAND 且線速度不為 0）時鎖住當下航向，用 PID 修正角速度。
// 單位：輸出是 PWM（0~255），誤差是度。可用 G 指令即時調整（G <kp*100> <ki*100> <kd*100>，G 0 0 0 = 關閉）
#define HOLD_KP           5.0f   // PWM / 度
#define HOLD_KI           3.0f   // PWM / (度·秒)，消除兩顆馬達固定的速度差
#define HOLD_KD           0.5f   // PWM / (度/秒)，阻尼
#define HOLD_MAX_CORR     80     // 修正量上限（PWM）
#define HOLD_ANG_DEADBAND 10     // 角速度指令小於這個值當作直走（搖桿不會剛好回到 0）
#define HOLD_MAX_ERR_DEG  45     // 誤差超過這麼多度就放棄（被撞歪，或 IMU_YAW_SIGN 方向設反），直到停車再重來

// ---- 其他 ----
#define SERIAL_BAUD      115200
#define IMU_PERIOD_US    5000   // 200Hz 讀陀螺儀
#define REPORT_PERIOD_MS 20     // 50Hz 回報給 Pi
#define CALIB_MS         2000   // 開機／歸零時靜止估計偏移的時間
