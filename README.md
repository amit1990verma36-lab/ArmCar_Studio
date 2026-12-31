# ArmCar Studio (`ArmCar_Studio`)

Single-file luxury PWA controller for an ESP32 4WD Robot Car + 6-DOF Arm (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/ArmCar_Studio/

## Modes & Features
- **BLE Mode (HTTPS / GitHub Pages + Android Chrome):** Connects via Nordic UART Service (`6e400001-b5a3-f393-e0a9-e50e24dcca9e`) with auto-reconnect and bounded command queue (Stop flushes queued drive commands).
- **WiFi Mode (ESP32 AP HTTP):** Connect phone to `ArmCar-ESP32` WiFi and open `http://192.168.4.1` (connects to `ws://<host>:81/`).
- **2-Phone WebRTC Live Camera (WiFi mode):** Put one phone in **Robot cam phone** mode (`Start Camera Stream`) and the other in **Controller** mode (`Connect Video Stream`).
- **Gemini AI Assistant:** Uses `gemini-3.5-flash-lite` by default (switchable to `gemini-3.8-flash` or `gemini-3.6-flash`). Your API key is saved only in the browser's `localStorage`; use **Clear** on shared devices.
- **TF Brain (TensorFlow.js):** Collects IR + manual D-pad samples (`>= 30`), persists them in `localStorage`, trains a 3→12→4 classifier in-browser, and drives autonomously.
- **Simulation + RL (Q-learning):** Train an 8-state × 3-action Q-table in simulation and send the learned policy (`Q:...`) to the ESP32.
- **Voice (`hi-IN`), Hand Gesture (MediaPipe), Tilt (Gyro), and Face Greet (`face-api.js`).**
- **Desktop Keyboard Controls:** Arrow keys / `WASD` to drive, `Space` for emergency stop.

## ESP32 Protocol Reference
**Outgoing (App → ESP32):**
| Command | Description |
| --- | --- |
| `D:F` / `D:B` / `D:L` / `D:R` / `D:S` | Drive forward, back, left, right, stop |
| `V:<80-255>` | Drive speed PWM |
| `A:<0-5>:<0-180>` | Arm servo angle (`0=Base .. 5=Aux`) |
| `GO` / `GC` / `H` / `P` / `X` | Grip open, close, Home, Pick, Drop |
| `M:0` / `M:1` / `M:2` | Mode: Manual, Auto, Robot RL AI |
| `W:0` / `W:1` | ESP32 WiFi AP off / on |
| `Q:<a0,...,a7>` | Upload 8-state RL policy (`0=F, 1=L, 2=R`) |
| `?` | Request sensor/AP status |
| `RTC:{...}` | WebSocket signaling payload for WebRTC |

**Incoming (ESP32 → App):**
| Message | Description |
| --- | --- |
| `S:<f><l><r>` | IR sensor bits (`0` or `1`) |
| `W:<0\|1>` | WiFi AP state |
| `RTC:{...}` | WebRTC signaling message |
