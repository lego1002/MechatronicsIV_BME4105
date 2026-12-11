# CLAUDE.md — handoff notes for the next agent

Vacuum robot, final project for NTU BIME "Mechatronics IV". Raspberry Pi 4 (Ubuntu 22.04, ROS2 Humble in Docker)
plus a microcontroller that drives the motors and reads sensors. Details are in `README.md` and `docs/architecture.md`.

- **Midterm 11/13**: remote teleop over the video stream: vacuum paper scraps in a 3m×3m arena, then exit.
- **Final 12/11**: autonomous run plus a teleop retake. **No wheel encoders.** Only MPU6050 yaw, 2× HC-SR04 (front and right) and the camera.
  Speed score (65) > suction score (32). Route plan: `docs/architecture.md` §3 + `docs/route.svg` (from `docs/route_svg.py`).
  **2026-12-03 user decision: final run uses only front/left/right HC-SR04, no IMU, fan always on** (so the route
  never enters TR). Nozzle 3.5 cm wide, center 5 cm behind the front sensor (was 3.5, corrected 12-03) and 7.5 cm in from the right one;
  user wants the row nearest the wall → right setpoint 8 cm, corner stop front 7.5 cm. Turns = spin until the reference
  sensor hits its minimum. a=b=c=8 cm, front/right clearance 3 cm (user, 12-03).
  **`vacuum_mission` written 2026-12-03, only run in a simulator** (no test on the car, user's call): menu key 3
  start/stop, params in `ros2_ws/src/vacuum_mission/config/mission.yaml`. User said no speed estimation (exit is timed).
  **2026-12-04 car tests (stage 1 single wall, `docs/v3/循牆驗證.md`):** not passing yet. Car drifts left on its own
  (wheel asymmetry), so `ang_trim` −0.015 was added and `wall_kd` went 0.004 → 0.012; untested. After each run the user
  says "跑完了": read `ros2_ws/log/mission_trace.csv` + `./ros2_ws/check_trace.py` yourself and log it in `docs/v3/測試紀錄.md`.
  **2026-12-05 evening: new Pi, fresh clone at a70c56f; all 12-04/12-05 afternoon work (never pushed, incl. commit 9b5ac45)
  was lost. `Chatlog.txt` (untracked) is the user's copy of that afternoon session. Rebuilt from it + new user requests:**
  wiring per `wiring.pdf` except front/rear swapped (user saw it on the web page): front US ECHO D6/TRIG D8 (right-front corner, facing forward), right-front D3/D7,
  **right-rear ECHO D2/TRIG D4 (the old left sensor, 10 cm behind right-front)**, fan D5 + relay D12, servo D11, **MPU6050 on the Pi I2C**
  (`/dev/i2c-1` 0x68, WHO_AM_I 0x70; `IMU_ON_MCU 0` in firmware; `vacuum_bridge/imu_node.py` publishes /imu/yaw, /imu/yaw_rate,
  /imu/status, service /imu/zero; run.sh passes /dev/i2c-1). Firmware: `D` distances are cm with one decimal (field 7 = right-rear),
  `W <mm>` front guard (brake when reading ≤ guard and previous ≤ guard+80 mm, then block forward until next W), `X` = 200 ms short brake.
  Bridge: /range/{front,right,rear}, /motor/front_guard, /motor/brake, /motor/guard_stop; no /imu/* unless `imu_from_mcu`.
  Mission rewritten (14 steps, see docs/architecture.md §3): wall 15 cm, front stop 15 cm (user 12-05 evening), heading from IMU with
  wall direction corrected by the right pair (atan(diff/10)), `rear_offset` via `calib` (menu 3 → c), IMU turns with learned correction pulses.
  Offline sim only (scratchpad, lost on reboot). The vacuum-pio image had to be built on this Pi. First live check: right-front jumps 84 ↔ 4–8 cm.
  **2026-12-06 00:12 first full 14-step run** (logged in `docs/v3/測試紀錄.md`): all steps done, turns ±3°, corner stops 12–16 cm. Step 1 stopped after
  40 cm on false front readings (fixed: `go_spread`, `go_vmax`); wall-follow snaked ±12° (3-level want → continuous `wall_kp_deg` 1.5).
  **12-06 ~20:45 (user):** step 1 stops at front < 150 cm (**12-10 user: 135 cm**) (360° spin added then removed, `go_spin_deg` 0); corners 5/7/9/11 = right 90° then left 180°
  (`corner_turn`; plain left 90° when the red circle has the fan off); red trigger 75 cm. Untested.
  **00:20 2nd run**: both fixes work (steps 6/8/10 at 92–100% in band). Step 4 hit the west wall (started 48 cm out, far mode 15°, side
  readings jump to ~100 at steep angles, 3–4 cm real readings dropped as fake) → `approach_far_deg` 12, `diag_hold_s`, `close_agree`. Untested.
  **12-09 (user):** wall and front stop 15 cm (briefly 10, then back). Corners first `scrub` (slow back/fwd ×2 → left 90° → fwd/back ×2),
  then later 12-09 **`corner_style` wedge** (`corner_wedge`): back to front 30 → fwd to 20 → right 30° → fwd to 15 → back to 30 → fwd to 20 →
  left 120° (= wall dir + 90) → fwd/back 15 cm by front-reading delta; `corner_lin` 0.33 (user: 0.22 stalled, 0.5 overshot 6–18 cm, 0.4 ok-ish), `corner_spin` 0.28, stop lead = min(`corner_lead` 5, leg/2),
  no per-leg time cap (`corner_move_max_s` 0, user removed the 2 s; step_timeout_s 30 still applies), Arduino guard 12 cm on forward legs. Red-circle corner still plain left 90°. Stubbed sequence check only.
  **12-10 (user): `front_stop` 15 → 20 cm** (wall-follow stop; the wedge diagonal leg "fwd to 15" is `front_stop` too, so it is now 20); 19:51 run: step 4 stop 18.9 cm ok, corner overshot 10–12 cm because yaml `corner_lin` is still 0.40 (not 0.33). Then **`corner_fwd_to` 20 → 23** (both "fwd to 20" legs, all wedge corners). Then (user) **every back/forth pair is back first, then forward**:
  back 30 → fwd 23 → right 30° → back 30 → fwd to **30** (`corner_diag_fwd_to`; the diagonal "fwd to front_stop" leg removed) →
  left 120° → straight into the next wall-follow step (`corner_wiggle` 0 = no back/fwd after the left turn). Untested.
  Then step 1 stop `go_stop_front` 150 → **135**. **20:19 run:** step 1 ok (trigger 122.5, settled 115.7); step 2 reversed 10 s out of the
  entrance (front readings > 200 cm mostly fake-near, never 2 in a row > 242) → user: **step 2 time cap** = (255 − front at start) ÷ `back_cm_s` 20 (was 23; two 12-06 runs needed 6.5–6.7 s),
  ≤ `back_max_s` 8 (calibrated from the 12-06 runs: ~140 cm in 5.4–7.2 s). **20:29 run:** cap fine, but step 2 stopped at 3.0 s on fake far
  readings 254/328 (real ~190; backed only ~100 cm) → step 4 never found the west wall. Fix: step 2 ignores front readings > start + `back_plaus_cm_s` 35 × t + 20.
  User: the nozzle is bigger now, so the fix must be backing further, not driving/steering closer to the wall. Untested.
  Then (user) gap check after the step-3 right turn: `west_find` 50 → **60 cm** (right side > 60 = entrance gap → IMU straight). Then (user) step 2 time cap fixed at 8 s, then 5, then 4.2, then (12-11) **4.6 s** (`back_max_s`; `back_cm_s` 0 disables the computed cap). Then (user) wedge `corner_right_deg` 30 → **45°** (left turn becomes 135°; shared by all wedge corners 5/7/9/11). User says the nozzle is now ~10 cm behind the front sensor and bigger; asked for a new corner strategy that never hits the wall (proposal given, needs car dimensions). Untested.
  **12-11 14:43 run** (logged): stopped at step 12; every wall-follow drifted away from the wall (wall_ref ~15–20° off, pair correction
  blocked by raw /imu/yaw_rate noise > 10°/s and the 45 cm pair limit); fixes proposed, not made. Then (user) **step 4 gap check removed**:
  `west_gap` false = wall-follow right after the step-3 turn (true restores the `west_find` logic). Untested.
  **12-11 15:33–15:44 runs (steps 4–5 / 4–14, logged):** step 4 overshoots to 6–8 cm every time (starts 34–50 cm out); corner legs slid 10–14 cm
  (yaml `corner_lin` was still 0.40); 15:44 after the right 45° the front reading stuck at a fake 30.2 → back leg skipped, fwd leg drove to 7.5 cm.
  Then (user) step 2 cap `back_max_s` 4.2 → **4.6 s**; yaml **`corner_lin` 0.33**; wedge legs first wait for 2 distinct front readings within
  `corner_agree` 5 cm (≤ `corner_settle_s` 1 s, else uncertain: fwd leg skipped, back leg still runs), and the post-right-turn back leg always
  backs ≥ `corner_min_back_s` 0.4 s. Stub-tested in the container only. **15:52 run** (logged): corner slides halved; step 6 stopped after 3 s on a steady 79 → 27 cm front reading (unknown object?). Then (user) diagonal leg after the right 45° `corner_diag_fwd_to` 30 → 15 → **20 cm** (user 12-11; shared by all wedge corners; Arduino guard there = 12 cm). User says the fwd-to-23 leg still physically ends at 15–16 cm (reading said 19.5); asked where they measure from, no answer yet. Step 4 `approach_far_deg` 12 → 8 proposed, not made.

## Conventions

- All docs, code comments and log text for humans are **Traditional Chinese**. Match that style. Serial protocol tokens stay ASCII.
- Keep READMEs in sync when behavior changes (`firmware/README.md` documents the serial protocol, the single source of truth).
- `main` must stay runnable. Team workflow is feature branches + PRs (see README). Commit only when the user asks.
- Nothing is installed natively on the Pi. **Everything runs in Docker** (user `jamie` is in the `docker` group):
  - `vacuum-pio` (`docker/pio/Dockerfile`): PlatformIO, toolchains cached in `~/.platformio`. Also has python3 + pyserial.
  - `vacuum-ros2` (`docker/ros2/Dockerfile`): ROS2 Humble + pyserial + websockets 12.0.
- The host has no dialout access for scripts by default. Containers get `--device` + `--group-add dialout`.

## Final autonomous run (12/11): read `docs/期末自走計畫.md` first

Goal, scoring priorities, software architecture, milestones by date. It is software-only on purpose: hardware details
come from the user, not from this file or the hardware notes below.

## v3 car (2026-11-20 →): read `docs/v3/` first

The user designs hardware with another Claude in a claude.ai project; teammates have no accounts. `docs/v3/` is the
shared source of truth between that Claude, this agent and the teammates:
- `docs/v3/README.md`: decisions so far (modules + Wago instead of one big perfboard, 200 mm nozzle P9 with dust trap,
  new impeller P12 + sealed lid P11 because the old impeller was upside down and the lid was open, v2.2 P1/P6/P7 reused).
- `docs/v3/腳位與接線.md`: **v3 pin map** (each device's pins grouped on one connector; L298N on D8–D13, fan D6,
  servo D7, 4× HC-SR04 on D2/D3, D4/D5, A0/A1, A2/A3, buzzer moved to Pi GPIO17) and the `config.h` changes to make
  **once the v3 board exists**. **2026-12-02: the real wiring differs from that plan (user's numbers):** L298N ENA/ENB
  D9/D10 (490Hz), IN1–IN4 A0–A3, no STBY; 3× HC-SR04 front ECHO D6/TRIG D8, left ECHO D2/TRIG D4 (front/left swapped 12-03 per user), right ECHO D3/TRIG D7
  (implemented: round-robin 30ms, PCINT echo timing, median of 3; `D` now has 7 fields, left cm appended last; bridge
  publishes `sensor_msgs/Range` on `/range/{front,left,right}`; web page shows them in the stats panel). Fan D5 (confirmed 12-03: F toggles it) and servo
  D11 (still **the agent's guess**, unconfirmed). LED D13 back. No VBAT. Flashed 12-03 (CH340 UNO: avrdude verify often fails, just reflash until it passes);
  wheel direction: `motor_dir_test.sh` run once, result not reported yet. `firmware/README.md` is the source of truth for pins. The v2.2/TB6612 notes below are history.
- `docs/v3/測試紀錄.md`: append hardware test results here (newest first) so the claude.ai side sees them too.
- `docs/v3/組員任務.md`: task cards for teammates. `docs/v3/cad/`: plate DXFs and one STEP per printed part.
If something in `docs/v3/` contradicts the notes below, the newer date wins.

## Hardware status (as of 2026-10-16)

- **MCU switched from STM32 Nucleo-L432KC to Arduino Nano** (ATmega328P, FT232R USB-serial, Optiboot @115200,
  PlatformIO board `nanoatmega328new`). It shows up as `/dev/ttyUSB0`
  (`/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0`). The Nucleo code is kept and still builds.
- **2026-11-13: Nano died, replaced by an Arduino UNO clone** (CH340, `/dev/ttyUSB0`, by-id `usb-1a86_USB2.0-Serial-if00-port0`). Same chip and same pin numbers, so `config.h` is shared. PlatformIO env `uno` is now the default (`./flash.sh` = uno, `./flash.sh nano` for a Nano). `brltty` was removed (it grabbed the CH340). First boot on UNO: firmware OK, I²C lines pulled high, but the scan finds no device (check SDA/SCL swap, GND).
- **2026-11-20: new Pi + new Arduino UNO (FT232R, by-id `usb-FTDI_FT232R_USB_UART_A50285BI`), new wiring from the user:**
  PWMA=D9, PWMB=D10 (both Timer1 HW PWM, no soft PWM now), AIN1/AIN2=A3/A2, BIN1/BIN2=A1/A0, STBY=D8 (driven HIGH),
  vacuum switch D12. `MOTOR_SWAP_LR` 1 kept from the old board, unverified: run `motor_dir_test.sh` (wheels lifted).
  The older Nano/perfboard wiring notes below are history. avrdude once failed verify (mismatch at 0x0ee7); reflashing passed 3/3.
  Camera-tilt servo MG90S (metal gear, 180°) on **D4**, driven by
  Timer2 CTC ISR (not `Servo.h`: that takes Timer1, which drives D9/D10 motor PWM; so D3/D11 can't `analogWrite` now).
  Serial `C <0..180|-1>`, rate-limited 150°/s, no pulses until the first `C`. Bridge `/camera/tilt_cmd` → `C`,
  resent on connect and `L boot`; web page has presets 巡航/看紙片/看紅點 (keys 1/2/3, R/V ±5°, "存成模式" saves to
  `ros2_ws/camera_presets.json`, gitignored; defaults 90/60/120 are guesses, user must calibrate). Servo pin was
  chosen by the agent. Flashed; firmware answers `C` correctly; physical servo motion not yet confirmed by the user.
  Paper-mode guide overlay (web): red lines = nozzle sweep projected with a pinhole model (camera height `h` cm,
  down-tilt `tilt` at the paper preset, servo `sign`, HFOV `fov`, nozzle `w`/`off` mm; 640x480 stream assumed
  contain-fit in the iframe), shown only when the last chosen preset is 看紙片; params in the page's 吸嘴線設定,
  saved under `guide` in `camera_presets.json`. Initial values (20mm, 10cm, 15°) are the user's rough numbers; they will tune.
  Midterm venue Wi-Fi is bad, so the user will use a phone hotspot (saved NM connection `0.0.0.0.`; setting its psk/priority
  needs sudo, which the agent doesn't have).
  **Not installed yet: IMU and ultrasonics. The vacuum MOSFET is broken, so the fan is always on** (`F` does nothing).
  User said these don't matter for the 11/21 midterm; fix after. Expect `D` status 2 (IMU error) on the page.
- **2026-11-20 (later): v2.2 perfboard + UNO, ALL pins changed** (designed in the user's claude.ai project; motors
  confirmed spinning with a static test at PWMA=D9 AIN1=A3 AIN2=A2 PWMB=D10 BIN1=A1 BIN2=A0 STBY=D8). `config.h` AVR
  section now: PWMA/PWMB = **D9/D10** (Timer1 HW PWM, retimed to ~31kHz in setup via `MOTOR_PWM_31K`; soft-PWM path
  unused), A = right motor (`MOTOR_SWAP_LR 1`), STBY = **D8** (driven HIGH), vacuum = **D5** IRLZ44N low-side MOSFET,
  **active HIGH** (MOSFET currently damaged → fan stuck on), camera servo moved **D9 → D12** (D9 is now PWMA; still
  Timer2 ISR). Reserved/unimplemented on the board: front HC-SR04 TRIG/ECHO = D4/D2, right = D7/D3; battery divider
  10k/3.3k on A6 (Nano only, UNO has no A6). Wheel direction on the new board not yet verified. Everything below
  about D6/D7/D12-relay/STBY-3.3V describes the old v1 board.
- **2026-11-20 (later still): user moved to the v1 car, also on an UNO, wired with the SAME v2.2 pins** (D9/D10/D8/A0–A3),
  plus a fan **relay on D12** (JQC-3FF, active LOW, `PIN_VACUUM_RELAY`/`VACUUM_RELAY_ON_LEVEL`). `F` drives both the
  D5 MOSFET and the D12 relay, so one firmware fits both cars. **Camera servo moved D12 → D11** (still Timer2 ISR;
  D11 only used as a digital pin). Free: D6, D13 (LED). Not yet tested on hardware.
- Motor driver: TB6612FNG, 2 DC motors (differential drive). The old docs mention L298N/Uno: outdated.
- Camera: Logitech C310 on the Pi.
- **Nano wiring confirmed by the user (2026-10-17, soldered perfboard)**, see `firmware/src/config.h`:
  PWMA = D6 = right motor, PWMB = D7 = left motor (`MOTOR_SWAP_LR`, swapped 2026-11-05) (D6: Timer0 HW PWM, 976Hz; D7 **no HW PWM** → Timer1 ISR soft PWM, 976Hz; D9/D10 can't be PWM now),
  AIN1/AIN2 = A3/A2, BIN1/BIN2 = A0/A1 (swapped 2026-11-12, left wheel was reversed), STBY = 3.3V, MPU6050 SDA/SCL = A4/A5, vacuum relay (JQC-3FF-S-Z, on NO, `VACUUM_ON_LEVEL` LOW) = **D12** (moved from D8 on 2026-11-13: D8 was shorted to A5/SCL on the perfboard; D8 now unused, left as INPUT). 2026-11-06: closing the page turned the vacuum on, proving D8 LOW = running, so the level is now LOW and the label inversion in `showVacuum` is gone. Vacuum log lines from before this fix are inverted. Free: D2–D5, D10–D11.
- 2026-10-17: IMU still not detected: boot log `L i2c idle SDA=0 SCL=0 ext-pullup=NO` means the GY-521 isn't powered or
  isn't reaching A4/A5. Motors not yet observed spinning (needs the user watching, wheels lifted).
- 2026-10-17 `imu_motor_test.sh` (motors on the bench, not on the chassis): ramp off → gyro spikes up to 14°/s on abrupt
  reversal; ramp 300ms → max 0.85°/s, drift <0.1°. Either way ~6–7% of I²C reads fail while motors run (0 at rest):
  brushed-motor EMI, harmless now (samples skipped), fix in hardware (motor caps, twisted wires, separate MPU power/GND).
  Rerun once mounted on the chassis (vibration + higher load current).
- 2026-10-17 18:28: user soldered caps on the motors, then **the Pi hard-reset** (journal just stops, no shutdown; SSH
  dropped). Power: Pi from a USB-C charger, motors (TB6612 VM) from 18650s, so the supplies are separate. The only
  shared path is Pi USB → Nano → TB6612 GND. No container (= nothing sending `V`) was running after 17:38, so the motors
  probably weren't being driven. Suspects: spike when hot-plugging the battery while the Nano is on USB, a solder
  bridge feeding VM into 5V, soldering with USB connected, a marginal charger (<5.1V 3A). Before the next motor run:
  multimeter-check VM/5V/GND for shorts, plug in the battery before the USB, use tmux, and afterwards check
  `cat /sys/devices/platform/soc/soc:firmware/get_throttled` (0 = no undervoltage; `vcgencmd` isn't installed).
- 2026-10-17 ~18:50: **Pi + everything now on 18650s.** `imu_motor_test.sh` (speed 120, wheels lifted, user present):
  IMU detected, **0 I²C errors** (was 6–7%, motor caps helped), `get_throttled` = 0, Pi didn't reset.
  A 0: max 3.67°/s spike on forward start, drift −0.16°. A 300: max 0.17°/s, drift 0.02° (same as at rest). Keep A 300.
  Still to confirm with the user: did each wheel actually spin, and in the right direction?
- `imu_motor_test.sh [speed]` now defaults to **speed 120/255** (was full 255). Raise it only once the power is stable.
  Expected motion with wheels lifted (the sequence runs twice: `A 0` then `A 300`, ~30s total incl. calibration):
  2s still → 2s both wheels forward → 2s both backward (abrupt with `A 0`, smooth with `A 300`) → 2s left back +
  right forward (spin left) → 2s left forward + right back (spin right) → 1.5s stop. A wheel spinning the wrong
  way = swap that motor's wires (or its xIN1/xIN2 in `config.h`). A wheel not spinning = check VM, STBY, PWM pin.
- Gotcha: avrdude leaves the tty with `-hupcl`, so opening the port may NOT reset the Nano. `test_serial.py` pulses DTR itself.
- **2026-11-12: camera drops / Pi resets when motors spin = power.** Kernel log that evening: 5× `Undervoltage detected`,
  C310 `USB disconnect` + enumerate errors -71/-32 (camera gone ~5 min), and 4 boots ending abruptly (hard resets).
  The batteries were low (being charged). Software can't fix this. The Pi needs its own 5V ≥3A buck/supply that motor
  current surges can't pull down (or a separate power bank), with a big cap on VM. `cam.sh` now opens the camera by
  `/dev/v4l/by-id` so it recovers if it re-enumerates as another `/dev/videoN`. Read undervoltage via the
  `rpi_volt` hwmon `in0_lcrit_alarm`, not `get_throttled` (deprecated, dumps a WARNING trace into dmesg on this kernel).
- **2026-11-13: fan (vacuum relay) on → IMU lost, = wiring, not EMI.** With D8 LOW, SCL (A5) reads low 1000/1000
  (SDA stays high) even after `Wire.end()`, and SCL follows D8 within 0–500µs, before the relay contacts can close
  (~10ms). So A5 is electrically tied to the relay control side (bridge/wire between A5 and D8 / relay IN / coil
  driver). User to continuity-check A5↔D8/relay IN with power off. `I` now also prints SDA/SCL low-counts (idle and
  with the MCU's TWI released) to diagnose this kind of thing.
- IMU mounting: only gyro-z is used, and yaw rate is the same anywhere on a rigid body, so an off-center IMU is fine.
  It must be level and rigidly mounted.

## Components and status

| Area | Status | Notes |
|---|---|---|
| `stream/` | ✅ works | C310 → Pi HW H.264 (v4l2h264enc) → MediaMTX → WebRTC `:8889/cam`, RTSP `:8554/cam`. `./stream/start.sh -d` / `stop.sh`. **LAN only**: `webrtcIPsFromInterfacesExcludeList: [tailscale0, docker0]` (over Tailscale the video was throttled); menu/start.sh print the Wi-Fi IP from `stream/lanip.sh` |
| `firmware/` | 🚧 | IMU yaw ✅ (validated on Nucleo), serial protocol ✅ (tested on Nano), motors untested on Nano, vacuum relay `F 0|1` on D8 written but untested on hardware, ultrasonic/buzzer not implemented (`D` reports `-1 -1`; `B` cmd is a stub) |
| `ros2_ws/vacuum_bridge` | ✅ | serial ↔ ROS topics; `/cmd_vel` −1..1 scaled to ±255 `V` cmds at 20Hz; ping every 1s → `/mcu/rtt_ms`; `/vacuum/cmd` → `F`, firmware's `L vacuum on/off` → `/vacuum/state`; `/camera/tilt_cmd` → `C`, `L cam N` → `/camera/tilt` |
| `ros2_ws/vacuum_teleop` | ✅ | web page + WebSocket on `:8080` (camera background, yaw tape, joystick, `teleop_twist_keyboard` key layout held to move, Q/Z or +/− W/X E/C speed, K or space = stop, 0 = zero, button/F = vacuum relay, camera tilt panel: presets 1/2/3, R/V ±5°) |
| `ros2_ws/vacuum_bringup` | ✅ | `teleop.launch.py` |
| `ros2_ws/vacuum_mission` | 🚧 | autonomous route (ultrasonic only), idle until `start` on `/mission/cmd` or UDP 127.0.0.1:9911; teleop stops it on manual drive/stop and no longer publishes zero `/cmd_vel` while idle |
| `ros2_ws/vacuum_vision` | 🚧 | red circle (20 cm board): reads RTSP from MediaMTX (never the camera), algorithm copied from root `red_dot_switch.py` into `red_dot.py` (+`bbox`), pinhole distance (`hfov_deg` 50, `cam_offset_cm` unmeasured). Reading ≤ `trigger_cm` 75 (user, 12-06 evening; was 60) for 3/5 frames → `/vacuum/cmd false`; outside a mission restored 3 s after it leaves, during a mission the mission keeps it off until after the next 90° turn and front ≤ `red_fan_front` 240 cm (3 readings). Runs at ≤ `max_fps` 10 under `nice`. `/vision/red` JSON shown on the web page; snapshots in `ros2_ws/log/vision/`. Needs `python3-opencv` in vacuum-ros2 (added 12-06). Close up the circle overflows the frame (camera ≈21 cm away at 50° HFOV), then only a distance upper bound or `clip_near_area` decides |

## Commands

```bash
./menu.sh                      # service menu: shows stream/ROS2/camera/Nano/undervoltage status, 1/2 toggle, a/x all on/off
./menu.sh status               # print status once (non-interactive, fine for agents)
./health.sh report             # boots in last 24h: runtime, abrupt power loss?, undervoltage/camera-drop counts
tail logs/health.log           # health monitor events (menu.sh auto-starts `health.sh -d`). At session start, check
                               # logs/health.log for "突然斷電" and tell the user (they asked to be told about power loss)

# Firmware (in firmware/)
./build.sh                     # compile Nano (default env)
./build.sh -e nucleo_l432kc    # compile old Nucleo
./flash.sh                     # build + avrdude upload to Nano (refuses if vacuum-ros2 is running)
./flash.sh nucleo              # copy .bin to NODE_L432KC mass storage
./monitor.sh                   # interactive miniterm (needs a TTY; agents should use `./monitor.sh 5`)
./monitor.sh 5                 # read 5s of output and exit (good for agents)
./imu_motor_test.sh [speed]    # wheels LIFTED: gyro noise/drift/I2C errors with ramp off vs 300ms (speed default 120)
./test.sh [--no-motor]         # automated protocol test (test_serial.py; plain run spins motors, lift wheels): boot msg, 50Hz D, ping, I2C scan, 300ms timeout, unknown cmd, R reboot

# ROS2 (in ros2_ws/)
./run.sh [-d]                  # (-d = detached) colcon build + launch bridge + web teleop; maps Nano/Nucleo serial to /dev/ttyACM0 in container
./run.sh shell                 # shell in the (running) container
docker stop vacuum-ros2
```

The agent can build, flash and test the firmware on its own via these scripts. Last run: Nano build has 0 warnings
(~11.8KB flash, ~1KB RAM), both envs build, `./test.sh` passes 8/8.

## Firmware design notes (`firmware/src/main.cpp`, `config.h`)

- One source file for both boards, platform bits under `#if defined(ARDUINO_ARCH_AVR)`:
  - AVR: D6 analogWrite (Timer0); D7 soft PWM via Timer1 OVF/COMPx ISRs (8-bit fast PWM, /64); `Wire.setWireTimeout(3000,true)`
    (otherwise a loose I²C wire hangs the loop); `R` reset via watchdog (`wdt_enable(WDTO_15MS)`; MCUSR/wdt cleared in setup).
  - STM32: solder-bridge short check (SB16/SB18 tie A4/A5 to D4/D5), TIM2 soft-PWM for pins without timers, `NVIC_SystemReset`.
- IMU: MPU6050 gyro z @200Hz, ±500dps, DLPF 42Hz; 2s still calibration at boot / on `Z`; slow bias tracking when motors
  idle >1s; auto re-init every 1s if IMU lost.
- Motor ramp (trapezoid): `V` sets a target; output slews away from 0 at 255/`MOTOR_ACCEL_MS` (800ms) and toward 0 at 255/`MOTOR_DECEL_MS` (300ms); reversal decels to 0 first. Output is 1/256-PWM fixed point so slow ramps aren't lost. Runtime `A <accel> [decel]` (one arg = both, 0 = off) → `L ramp accel N decel M ms`. Bridge param `accel_ms`/`decel_ms`, `/motor/accel_ms` sets accel (web page −/+), resent after Nano reboot; `/motor/accel_state` latched. `S`/timeout stop instantly (coast).
- IMU errors: single I²C read failures are skipped (`L imu read errors N` per second); lost only after 10 in a row; re-init keeps bias/yaw (calibrates only once, or on `Z`).
- Safety: 300ms with no `V` cmd → stop. Nano watchdog 500ms (`H 0|1` = test hang, boot reports `L reset cause:`); bridge pulses DTR after 3s of silence. Mixing: left = lin − ang, right = lin + ang (ang + = turn left).
- Serial protocol (115200): Pi→MCU `V lin ang`, `S`, `A ms`, `Z`, `P text`, `I`, `R`, `B/F 0|1`, `C deg`;
  MCU→Pi `D yaw rate front right status` @50Hz (status 0 ok / 1 calibrating / 2 IMU error) and `L msg` logs.
- **Gotcha:** opening the Nano's serial port toggles DTR and **resets the board**. Output starts ~1.5–2s later.
  The bridge tolerates this. Any test script must wait for `L boot vacuum-fw`.
- 2KB RAM on the Nano: if adding many strings, consider `F("...")` to keep literals in flash.

## Git state

All work is on `main` (pushed). The user pushes straight to `main` (no PRs) despite the README's branch workflow.
Devlogs go in `docs/devlog/YYYY-MM-DD.md` (Traditional Chinese).

## Next steps / open items

- **After the 11/21 midterm:** replace the vacuum MOSFET (fan stuck on), install IMU + 2× HC-SR04, calibrate the
  camera-tilt presets on the real arm.
- **Battery voltage (on hold, user's call):** user wired it to **A6** (this UNO clone is TQFP, has A6). Firmware reads it and
  appends mV as the 6th `D` field (`VBAT_SCALE` 3.0 is a guess). First reading was ADC 1023 (≥5V, saturated): either
  no divider (battery straight into A6, which is dangerous) or the ratio is too small. Ask the user for the resistor values +
  cell count, then: fix `VBAT_SCALE`, bridge `/battery/voltage` + a file for `menu.sh`, show on the web page with a low warning.

0. **In progress (2026-11-13):** user is soldering the vacuum relay off the perfboard: IN → Nano **D12** header, VCC/GND
   straight to Nano 5V/GND headers. Then set `PIN_VACUUM 12` in `config.h` (keep D8 as INPUT), flash, rerun the fan
   test (fan on → `I` must show SCL 0/1000, no `imu lost`). Battery: user to measure per-cell voltages (suspect 3S BMS
   cutting out on overcurrent/unbalanced cell). See `docs/devlog/2026-11-13.md`.
1. Confirm Nano wiring with the user, wire the MPU6050, check `L imu ok` + yaw via `./monitor.sh 5`.
2. Test motors on the Nano (direction per side, PWM deadband, STBY on A0), then the full teleop path (`./ros2_ws/run.sh` + browser).
3. Update top-level `README.md` (still says Nucleo/ACM0; the user had in-progress edits there, so ask before rewriting) and
   `docs/architecture.md` (still says Arduino Uno + L298N/UART).
4. Firmware: HC-SR04 ×2 (alternate triggers, median filter, fill `D` front/right), buzzer (`B`), maybe heading PID.
5. ROS2: localization (yaw + ultrasonic wall distances), mission state machine (route in architecture.md §3), red-circle vision.
6. Deadlines: midterm teleop 11/13 (rehearsal 11/06), final autonomous 12/11.
