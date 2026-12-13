# Smart Environmental Data Logger (ESP32-C3 + ESP RainMaker)

EGB 4143 Real-Time Embedded Systems, Universiti Teknologi PETRONAS, September 2026 semester.

**Student:** Ziyat Zubaidi Bin Hasbullah (Student ID 22005634)  
**Firmware version:** 2 (see `PROJECT_VER` in `CMakeLists.txt`)
**Link to demonstration video: https://youtu.be/5J-SsXC53Xk

An IoT environment monitor built on an ESP32-C3. It measures temperature and humidity with a DHT11, shows them on an OLED, raises local and cloud alerts when limits are exceeded, and is monitored and controlled through ESP RainMaker. The firmware is written in ESP-IDF (no Arduino) and structured as FreeRTOS tasks that communicate through queues, an event group and a mutex, with no polling delays.

## Features

| Requirement | How it is met |
|---|---|
| Real-time monitoring and control with the RainMaker app | `Environment Monitor` (temperature sensor device) and `Buzzer` (switch device). Alert limits and a temperature calibration offset are writable sliders. |
| Espressif Insights dashboard | `rmaker_app_insights` over MQTT: heap, Wi-Fi RSSI, reboots, logs, crash dumps (`coredump` partition). |
| FreeRTOS multitasking | Five tasks plus a software timer and a GPIO ISR. See [Architecture](#architecture). |
| Push notifications | `esp_rmaker_raise_alert()`, e.g. `Warning! High Temperature Detected: 40°C`. |
| Voice assistant | Google Assistant / Gemini via Google Home "Works with Google" (ESP RainMaker). Example: "Hey Google, turn off the buzzer". |
| OTA updates | RainMaker OTA with rollback enabled, two 1920K app slots. Tested v1 to v2 from the RainMaker dashboard. |
| Wi-Fi reset / re-handshake button | Hold 3 s and release: Wi-Fi reset and re-provisioning. Hold 10 s: factory reset. |
| Automatic recovery after power or Wi-Fi loss | Event-driven: Wi-Fi and MQTT events set or clear bits in an event group. Sensing, LEDs, buzzer and OLED keep working offline. |

## Hardware

ESP32-C3 development board (4 MB flash, native USB), DHT11, 128x32 SSD1306 I2C OLED, 2 LEDs, active buzzer, push button.

| Function | GPIO | Notes |
|---|---|---|
| OLED SDA | 6 | I2C |
| OLED SCL | 7 | I2C |
| DHT11 data | 20 | Needs the console on USB-Serial-JTAG (UART0 RX pin) |
| Green LED | 4 | Normal state |
| Red LED | 5 | Alert state |
| Buzzer | 10 | GPIO8 is a strapping pin, so it is not used |
| Button | 21 | Between the pin and GND, internal pull-up. Needs the console on USB-Serial-JTAG (UART0 TX pin) |

Set `BUTTON_ACTIVE_LEVEL` to `1` in `main/main.c` if the button is wired to 3V3 instead.

## Architecture

```mermaid
flowchart LR
    T[sensor timer 2 s] -->|task notify| S[sensor_task<br/>DHT11 read]
    S -->|sensor_q| C[control_task<br/>thresholds, LEDs, buzzer]
    C -->|cloud_q| CL[cloud_task<br/>RainMaker params + push alerts]
    C -->|event bit| O[oled_task]
    B[button ISR] -->|button_q| BT[button_task<br/>page / Wi-Fi reset / factory reset]
    N[Wi-Fi and MQTT events] -->|event group| O
    N -->|event group| CL
    CL --> R[(RainMaker cloud)]
    R -->|write callback| C
```

| Task | Priority | Blocks on | Responsibility |
|---|---|---|---|
| `sensor_task` | 5 | task notification from a periodic timer | Reads the DHT11, applies the calibration offset, sends a reading to `sensor_q` |
| `control_task` | 5 | `sensor_q` (250 ms timeout sets the buzzer pattern) | Alert logic with hysteresis, LEDs, beeping buzzer, shared display state |
| `cloud_task` | 4 | `cloud_q` and the cloud-connected event bit | Reports changed values (plus a 30 s refresh), raises rate-limited push alerts |
| `oled_task` | 3 | event bit, 1 s timeout | Redraws two pages; shows real Wi-Fi and cloud state |
| `button_task` | 6 | `button_q` fed by a GPIO ISR | Short press: change OLED page. Long press: Wi-Fi reset. Very long: factory reset |

Shared state is protected by a mutex. Wi-Fi and cloud state are published through one event group. Recovery after a power cut or Wi-Fi loss needs no blocking code: the network stack reconnects, the event handler sets the event bits, and `cloud_task` resumes.

RainMaker traffic is kept low on purpose: values are only reported when they change by a set amount, alerts are spaced at least 60 s apart, and RainMaker's MQTT message budget is respected. An early version reported too often and the budget ran out, which dropped alerts.

## RainMaker data model

- `Environment Monitor` (`esp.device.temperature-sensor`): `Temperature` and `Humidity` (simple time series), `Alert` (read-only), and writable `Temp Limit`, `Humidity Limit`, `Temp Offset`.
- `Buzzer` (`esp.device.switch`): `Power` arms or silences the buzzer. It was named `Alarm` during development and renamed so it does not collide with Google's built-in alarm clock.
- Services: OTA, time/timezone, schedules, local control.

## Build and flash

Requirements: ESP-IDF 6.1 (tested), a 4 MB ESP32-C3 board, and the `ssd1306` driver in `components/ssd1306`.

```
idf.py set-target esp32c3
idf.py build
idf.py -p COM5 flash monitor
```

Delete `sdkconfig` and re-run `set-target` whenever `sdkconfig.defaults` changes. Managed components (RainMaker, Insights, DHT driver) download automatically from `main/idf_component.yml`.

### Provisioning and claiming

The firmware uses **assisted claiming**, so no certificates are flashed by hand. On first boot (or after a Wi-Fi reset) the serial log prints a QR code and a `PROV_xxxxxx` BLE name. In the **ESP RainMaker** phone app choose Add Device, scan the code and enter a 2.4 GHz Wi-Fi network. Assisted claiming gives the node the admin access that ESP Insights needs.

Push alerts reached the phone through the **ESP RainMaker** app. They did not show up in the separate ESP RainMaker Home app.

## Using it

- **Phone app:** live temperature, humidity and alert state. Change `Temp Limit`, `Humidity Limit` and `Temp Offset` with the sliders. Toggle the buzzer.
- **Button:** short press toggles the OLED page. Hold 3 s and release for a Wi-Fi reset. Hold 10 s for a factory reset (only acts if the button is still held, so noise cannot trigger it).
- **Voice:** in Google Home choose Add, Set up device, Works with Google, ESP RainMaker, then sign in with your RainMaker account. Then say "Hey Google, turn off the buzzer".
- **OTA:** raise `PROJECT_VER`, run `idf.py build`, upload `build/assignement3.bin` in the RainMaker dashboard (Firmware images, give it a new name, set version and model by hand), then start an OTA job with force push for the node. The board downloads the image, reboots into the other slot and reports the new version.
- **Insights:** sign in at `dashboard.insights.espressif.com` with the RainMaker account and open the node.

## Project layout

```
CMakeLists.txt          project definition and firmware version
partitions.csv          4 MB layout: 2 x 1920K OTA slots, fctry, coredump
sdkconfig.defaults      build configuration (explained inline)
main/
  main.c                tasks, RainMaker devices, button, OLED
  idf_component.yml     managed component dependencies
  CMakeLists.txt
components/ssd1306/     OLED driver
```

## Verified results

| Test | Result |
|---|---|
| DHT11 readings on OLED and cloud | Works |
| Limit exceeded: red LED, beeping buzzer, push notification | Works (notification seen in the ESP RainMaker app) |
| Buzzer on/off from the app and by voice | Works |
| Wi-Fi loss and return (weak signal reached -83 dBm) | Reconnects by itself, queued data delivered |
| Power cycle | Reconnects and resumes without interaction |
| Wi-Fi reset and factory reset by button | Works, returns to provisioning |
| OTA v1 to v2 | Booted from the second slot, reports `App version: 2` |
| Insights metrics, logs, reboots | Visible on the Insights dashboard |
| Simple time series for temperature and humidity | Plotted in the RainMaker dashboard |

## Known limitations

- The DHT11 has 1 degree C and 1 % RH resolution, so charts look stepped.
- The Google Assistant temperature query ("what is the temperature") was not verified. Switch control was.
- The Insights firmware package upload (for crash backtrace decoding) was not completed.
- Some of this firmware's log lines were occasionally missing from the serial console while behaviour was correct.

## Credits

ESP-IDF, ESP RainMaker, ESP Insights (Espressif), `esp-idf-lib` DHT driver, SSD1306 OLED driver (see `components/ssd1306`).
