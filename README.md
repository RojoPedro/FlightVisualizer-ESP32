# ✈️ Flight Visualizer ESP32

An embedded **ESP32-S3** digital cockpit flight visualizer developed upon request from **Alpi Aviation** for light / ultralight aircraft dashboards.

Built with **C/C++ (Arduino / FreeRTOS)** and **[LVGL](https://lvgl.io/)** on a circular 2.1" 480×480 RGB touch + rotary display, the unit ingests real-time telemetry from the aircraft's onboard control unit over serial CSV and renders high-contrast flight instruments across dedicated screens.

---

## Architecture

```mermaid
flowchart LR
    ECU["Onboard Flight Control Unit"] -->|"USB Serial CSV<br/>(time, speed, oil, water)"| Core1["ESP32-S3 Core 1<br/>loop() · CSV Parser & Validation"]
    Core1 -->|"Thread-Safe Update<br/>(Recursive FreeRTOS Mutex)"| LVGL["LVGL 9.1 UI Engine<br/>4 Instrument Screens"]
    Core0["ESP32-S3 Core 0<br/>Task_TFT · lv_timer_handler()"] --> LVGL
    Encoder["Rotary Encoder ISR (IRAM_ATTR)<br/>& Debounced Push Button"] --> LVGL
    Touch["Capacitive Touch (I2C 0x15)"] --> LVGL
    LVGL -->|"Partial RGB Framebuffer"| TFT["ST7701 480×480<br/>2.1&quot; Round Cockpit Display"]
```

---

## Main Features

- **Real-Time Telemetry Visualization:** Displays critical flight metrics across 4 switchable cockpit screens — water & oil temperatures, left/right fuel & fuel pressure, flap inclination, landing gear state (`UP` / `DOWN`), airspeed, altitude, and QNH.
- **Dual-Core FreeRTOS + LVGL Rendering:** Dedicated LVGL render task pinned to Core 0 synchronized with Core 1 serial ingestion via a recursive FreeRTOS mutex.
- **Cockpit Input Handling:** Capacitive touch over I2C plus interrupt-driven rotary encoder (`IRAM_ATTR`) and debounced physical push-button screen cycling (for glove/cockpit ergonomics and voice-assistant activation).
- **Industrial Delivery:** Successfully delivered to **Alpi Aviation** for integration into their ultralight aircraft cockpit systems.

---

## Hardware & Software Stack

| Component | Details |
| :--- | :--- |
| **Target Board** | Makerfabs MaTouch MTE21R0 — **ESP32-S3** (16 MB Flash, OPI PSRAM) |
| **Display** | 2.1" Circular **480×480** RGB TFT (`ST7701` driver via `Arduino_GFX_Library` v1.3.1) |
| **Firmware** | Arduino C/C++ (`esp32` BSP v2.0.17) + FreeRTOS |
| **Graphics** | **LVGL 9.1** + SquareLine Studio 1.4 generated screens |
| **Inputs** | Capacitive touch (I2C `0x15`), rotary encoder (`GPIO 13/10`), physical push button (`GPIO 14`) |

---

## Build & Flash (Arduino IDE)

1. Install **Arduino IDE** (tested on v1.8.19 and v2.x) and install the `esp32` board support package **v2.0.17** via *Boards Manager* *(v3.x drops the `Arduino_ESP32RGBPanel` API used by the ST7701 display)*.
2. Set *File → Preferences → Sketchbook location* to the [`Tesi2/`](./Tesi2) folder so the bundled `Arduino_GFX_Library` (v1.3.1), `lvgl`, and `ui` libraries resolve automatically.
3. Open [`Tesi2/ui/ui.ino`](./Tesi2/ui/ui.ino) and select **ESP32S3 Dev Module** with:
   - **Flash Mode:** `QIO 80MHz`
   - **Flash Size:** `16MB`
   - **PSRAM:** `OPI PSRAM`
   - **Partition Scheme:** `Huge App` (or the bundled [`Tesi2/ui/partitions.csv`](./Tesi2/ui/partitions.csv))
4. Build and upload to the board via USB-C (or flash with `esptool.py write_flash 0x10000 ui.ino.bin`).

### Serial Telemetry Protocol

Send newline-terminated CSV frames at `115200` baud over `USBSerial`:

```text
<time_s>,<speed_kmh>,<oil_temp>,<water_temp>
```

---

## Team

Developed for **Alpi Aviation** by **Pedro Rojo, David Tesserin, Alberto Botter, Raffaella Reccini, Raffaele Petito**.

---

## License

Released under the **MIT License** — see [`LICENSE`](./LICENSE) for details.
