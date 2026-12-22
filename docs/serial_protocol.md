# Serial protocol: Pi ↔ ESP32 motor board

One ASCII message per line, `\n` at the end, 115200 baud 8N1. The ESP32 firmware is in
`caretta_firmware/`, the ROS side in `caretta_hardware/` (ros2_control `CarettaSystem`).

Wheel 0 is the left wheel, wheel 1 the right. Forward is `+` for both, on the commands and on
the counts; each motor's `forward` sign in the firmware takes care of how it is mounted.

## Pi → ESP32

| Message | Meaning |
|---|---|
| `v <left> <right>` | Wheel speed targets in rad/s, closed loop (feedforward + PI on the board). Sent every ros2_control cycle (100 Hz); no reply. Clamped to ±36 rad/s |
| `o <left> <right>` | Open-loop duty in %, −100…100. Bench tests only |
| `s` | Stop: both motors braked |
| `z` | Zero both encoder counts |
| `p` | Print the raw encoder pin levels (wiring check) |
| `d` | Toggle a 10 Hz debug line per wheel: target RPM, measured RPM, duty %, stuck flag |

No `v` or `o` for 500 ms: the board brakes and prints `timeout: braking`.
At power-up the motors coast until the first command.

## ESP32 → Pi

| Message | Meaning |
|---|---|
| `e <left> <right>` | Encoder counts since boot or `z`, forward = +, every 20 ms (50 Hz). About 2540 counts per wheel turn |
| `b <volts> <mA>` | Battery voltage (V, at the battery side of the shunt) and current drawn by the whole robot (mA, + = discharging), from the INA219, every 100 ms (10 Hz). Missing while the INA219 does not answer |
| `ready ...`, `ok ...`, `err ...`, `timeout ...`, `pins ...`, `d ...` | Information for a human; `caretta_hardware` ignores every line that is not `e` |

Opening the port resets the ESP32 (auto-reset circuit on the NodeMCU board), so the counts
start again from 0 and the boot text comes first. `caretta_hardware` takes the first `e` line
after activation as position zero.

## INA219

CJMCU-219 on the ESP32 I2C bus: SDA = GPIO26, SCL = GPIO27, VCC = 3V3, address 0x40, 400 kHz.
0.1 Ω shunt, so ±3.2 A at most. It sits between the main switch and the power module, so it
measures everything: motors, Pi and the ESP32. If it does not answer at boot the board prints
`err: ina219 not found ...` once, keeps driving the motors and looks again every 2 s;
`ok ina219` when it is found.
