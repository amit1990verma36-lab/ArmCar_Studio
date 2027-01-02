# ArmCar Studio (`ArmCar_Studio`)

Single-file luxury PWA controller for an ESP32 4WD Robot Car + 6-DOF Arm (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/ArmCar_Studio/

## Final Architecture (Agora RTC + BLE)
```text
Controller Phone (PWA) ⇄ Agora RTC (Live Phone Cam Video + Control Data Stream) ⇄ Car Phone (PWA) ⇄ BLE (Nordic UART) ⇄ ESP32
```

- **Firmware:** [`firmware/ArmCar_BLE_Only.ino`](firmware/ArmCar_BLE_Only.ino) — BLE-only ESP32 firmware (no WiFi needed on ESP32).
- **Car Phone (`Car Phone (Cam + BLE)` mode):**
  1. Click **Connect BLE** to connect to `ArmCar-ESP32` (`6e400001-b5a3-f393-e0a9-e50e24dcca9e`).
  2. Enter your **Agora App ID**, **Channel** (e.g. `armcar-1`), and optional **Temp Token** (leave blank if Testing mode is enabled in Agora Console).
  3. Click **Start Agora Camera + Bridge** — streams back/front phone camera via Agora RTC SDK v4 (`AgoraRTC_N-4.25.0.js`), relays validated remote commands (`D:`, `V:`, `A:`, `M:`, `Q:`, `GO`, `GC`, `H`, `P`, `X`, `?`) to ESP32 over BLE, and forwards IR telemetry (`S:FLR`) back to the Controller Phone.
  4. **Safety Watchdog:** If the Controller leaves, Agora disconnects, or no drive heartbeat arrives within **700ms**, the Car Phone automatically sends `D:S` (STOP) to the ESP32.
- **Controller Phone (`Controller` mode):**
  - Open **Vision & Cam** tab → enter the same **Agora App ID** & **Channel** → click **Connect Agora**.
  - Remote video feeds directly into `#remoteVideo`, so **Vision Auto-Pilot (COCO-SSD / Gemini Vision)** works seamlessly on the remote Car Phone camera stream.
  - All controls (D-Pad, Keyboard, 6-DOF Arm, Pick/Drop/Home, TF Brain, Voice, Gesture, Tilt) automatically route over Agora RTC when connected remotely, or direct BLE when connected locally.
  - Credentials are stored only in your browser's `localStorage` (use **Clear** on shared devices).

## ESP32 Protocol Reference
**Outgoing (App → ESP32):**
| Command | Description |
| --- | --- |
| `D:F` / `D:B` / `D:L` / `D:R` / `D:S` | Drive forward, back, left, right, stop |
| `V:<80-255>` | Drive speed PWM |
| `A:<0-5>:<0-180>` | Arm servo angle (`0=Base .. 5=Aux`) |
| `GO` / `GC` / `H` / `P` / `X` | Grip open, close, Home, Pick, Drop |
| `M:0` / `M:1` / `M:2` | Mode: Manual, Auto, Robot RL AI |
| `Q:<a0,...,a7>` | Upload 8-state RL policy (`0=F, 1=L, 2=R`) |
| `?` | Request sensor status |

**Incoming (ESP32 → App):**
| Message | Description |
| --- | --- |
| `S:<f><l><r>` | IR sensor bits (`0` or `1`) |
