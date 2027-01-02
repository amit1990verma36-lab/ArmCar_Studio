# ArmCar Studio (`ArmCar_Studio`)

Single-file luxury PWA controller for an **ESP32-C3 SuperMini** 4WD Robot Car + 5/6-DOF Arm (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/ArmCar_Studio/

## Final Architecture (Agora RTC + BLE + ESP32-C3 SuperMini)
```text
Controller Phone (PWA) ⇄ Agora RTC (Video + Control, UID 1) ⇄ Car Phone (PWA, UID 2) ⇄ BLE ⇄ ESP32-C3 SuperMini
```

- **Firmware:** [`firmware/ArmCar_BLE_Only.ino`](firmware/ArmCar_BLE_Only.ino) — Board: `ESP32C3 Dev Module`, **USB CDC On Boot: Enabled**, Library: `Adafruit PWM Servo Driver Library`.
- **Wiring Diagram:** [`wiring/ArmCar_Wiring_Diagram.png`](wiring/ArmCar_Wiring_Diagram.png)

## ESP32-C3 SuperMini Pinout
| C3 SuperMini Pin | Connected To | Notes |
| --- | --- | --- |
| `5V (VBUS)` | Buck OUT+ (5.0–5.5V via 1000µF cap) | Never connect USB-C & external 5V together! |
| `3.3V` | PCA9685 VCC & IR VCC | All C3 GPIOs are 3.3V only |
| `G (GND)` | Common GND | All boards |
| `GPIO 0 / 1` | L298N `IN1 / IN2` (Left) | Clean outputs |
| `GPIO 3 / 10` | L298N `IN3 / IN4` (Right) | Clean outputs |
| `GPIO 6 / 7` | L298N `ENA / ENB` (PWM) | Remove ENA/ENB jumpers |
| `GPIO 4 / 5` | PCA9685 `SDA / SCL` (I2C `0x40`) | Off strapping pins! (`CH0–CH4`: 5× MG90S, `CH5`: Aux*) |
| `GPIO 20 / 21` | IR Left / IR Right OUT | Active LOW (UART0 pins, free w/ USB-CDC) |
| `GPIO 2*` | IR Front OUT | Strapping: keep clear on boot |
| `GPIO 8*` | Dock Switch (optional) | `INPUT_PULLUP` + onboard blue LED |
| `GPIO 9` | FREE | BOOT button untouched |

## Agora RTC Setup (Both Phones)
- Enter same **App ID** and **Channel** (default `armcar-1`).
- Use **separate numeric RTC UIDs (`1–9999`)**:
  - **Controller Phone:** UID **`1`** (+ Temp Token generated for Channel `armcar-1`, UID `1`)
  - **Car Phone (Cam + BLE):** UID **`2`** (+ Temp Token generated for Channel `armcar-1`, UID `2`)
- **Safety Watchdog:** Car Phone automatically sends `D:S` (STOP) to ESP32-C3 if controller leaves or no drive packet arrives for 700ms.
- Credentials are stored only in browser `localStorage` (use **Clear** on shared devices).
