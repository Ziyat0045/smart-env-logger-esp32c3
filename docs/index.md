# Project Report: Smart Environmental Data Logger

**Course:** EGB 4143 Real-Time Embedded Systems, Universiti Teknologi PETRONAS, September 2026  
**Student:** [Your name] ([Student ID])  
**Source code:** [GitHub repository]({{ site.github.repository_url }})  
**Video demonstration:** [Watch on YouTube](https://www.youtube.com/watch?v=VIDEO_ID)

## Contents

1. [Overview](#1-overview)
2. [Hardware design](#2-hardware-design)
3. [Firmware and software development](#3-firmware-and-software-development)
4. [Project outcomes and accomplishments](#4-project-outcomes-and-accomplishments)
5. [Video demonstration](#5-video-demonstration)
6. [References](#6-references)

---

## 1. Overview

This project is a **Smart Environmental Data Logger** built on an ESP32-C3. It measures temperature and humidity, shows them on an OLED, signals out-of-range conditions locally with LEDs and a buzzer, and reports to **ESP RainMaker** so the user can monitor and control it from a phone. It is the "Smart Environmental Data Logger" theme from the assignment brief.

| Mandatory feature | Status | Where |
|---|---|---|
| Real-time monitoring and control with the RainMaker app | Done | [3.4](#34-rainmaker-device-model) |
| Espressif Insights dashboard | Done | [3.8](#38-espressif-insights) |
| FreeRTOS multitasking (no blocking delays) | Done | [3.2](#32-rtos-design) |
| Push notifications on critical events | Done | [3.5](#35-push-notifications) |
| Voice assistant control | Done (Google Assistant / Gemini) | [3.6](#36-voice-assistant) |
| OTA firmware update | Done | [3.7](#37-ota-updates) |
| Wi-Fi reset / re-handshake button | Done | [3.3](#33-button-and-wi-fi-reset) |
| Automatic recovery after power or Wi-Fi loss | Done | [3.9](#39-connectivity-recovery) |

The firmware is written in **ESP-IDF 6.1** (no Arduino). The full source, build instructions and a README are in the [GitHub repository]({{ site.github.repository_url }}).

---

## 2. Hardware design

### 2.1 Components

| Component | Purpose | Interface |
|---|---|---|
| ESP32-C3 development board (4 MB flash, native USB) | Microcontroller, Wi-Fi and BLE | USB-Serial/JTAG |
| DHT11 temperature and humidity sensor | Environmental sensing | Single-wire, GPIO20 |
| SSD1306 OLED, 128x32 | Local display | I2C, GPIO6 (SDA) and GPIO7 (SCL) |
| Green LED | Normal state | GPIO4 |
| Red LED | Alert state | GPIO5 |
| Active buzzer | Audible alert | GPIO10 |
| Push button | OLED page, Wi-Fi reset, factory reset | GPIO21 to GND, internal pull-up |

> **To confirm before submitting:** the LED series resistor value (for example 330 ohm) and whether the buzzer is driven directly from GPIO10 or through a transistor. Edit this table to match what you built.

### 2.2 Block diagram

![System block diagram](images/block_diagram.svg)

The ESP32-C3 reads the DHT11 and the button, and drives the OLED, LEDs and buzzer. It talks to the RainMaker cloud over Wi-Fi using MQTT with TLS. The phone app, Espressif Insights, Google Home and the RainMaker dashboard all reach the device through the cloud.

### 2.3 Wiring schematic

![Wiring schematic](images/schematic.svg)

| Signal | GPIO | Notes |
|---|---|---|
| OLED SDA / SCL | 6 / 7 | I2C |
| DHT11 data | 20 | The module has an on-board pull-up |
| Green LED | 4 | Through a series resistor |
| Red LED | 5 | Through a series resistor |
| Buzzer | 10 | Moved off GPIO8, which is a strapping pin |
| Button | 21 | To GND, internal pull-up enabled |

### 2.4 Hardware design decisions

- **Native USB console.** GPIO20 and GPIO21 are the default UART0 pins. The board is connected through the chip's USB-Serial/JTAG port, so the console was moved there (`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`). That frees both pins for the DHT11 and the button.
- **Strapping pin avoided.** The buzzer was moved from GPIO8, a boot strapping pin, to GPIO10 so it cannot affect boot.
- **Internal pull-up on the button**, with the button wired to ground, so no external resistor is needed.

*Photo of the assembled prototype:*

![Assembled prototype](images/prototype.jpg)

---

## 3. Firmware and software development

### 3.1 Code structure

```
CMakeLists.txt          project definition and firmware version
partitions.csv          4 MB layout: 2 x 1920K OTA slots, fctry, coredump
sdkconfig.defaults      build configuration
main/main.c             tasks, RainMaker devices, button handling, OLED
main/idf_component.yml  managed components (RainMaker, Insights, DHT driver)
components/ssd1306/     OLED driver
```



### 3.2 RTOS design

![FreeRTOS task and data flow](images/rtos_dataflow.svg)

The firmware is built from five tasks, one software timer and one GPIO interrupt. Nothing polls with a delay: every task blocks on a queue, a task notification or an event group.

| Task | Priority | Blocks on | Responsibility |
|---|---|---|---|
| `sensor_task` | 5 | Notification from a 2 s software timer | Reads the DHT11, applies the calibration offset, sends a reading to `sensor_q` |
| `control_task` | 5 | `sensor_q` (250 ms timeout) | Threshold logic with hysteresis, LEDs, buzzer beep pattern, updates shared display state |
| `cloud_task` | 4 | `cloud_q`, then the cloud-connected event bit | Reports changed values to RainMaker and raises push alerts |
| `oled_task` | 3 | Display event bit (1 s timeout) | Draws two pages, including real Wi-Fi and cloud state |
| `button_task` | 6 | `button_q`, fed by a GPIO interrupt | Page toggle, Wi-Fi reset, factory reset |

**Inter-task communication.** Queues carry readings (`sensor_q`) and cloud messages (`cloud_q`). A mutex protects the settings (limits, offset, alarm state) and the display state, because RainMaker write callbacks run in another task. One event group holds `WIFI_UP`, `CLOUD_UP` and `DISPLAY_REFRESH`. The button interrupt does nothing but push a timestamped event into a queue.

**Design choices.**
- A software timer plus task notification replaces a delay loop, so the sensor task sleeps until it is woken.
- When `cloud_q` is full, the oldest message is dropped so the newest reading always gets through.
- The buzzer beep pattern comes from the 250 ms timeout of `control_task`'s queue wait, not from a separate delay.

### 3.3 Button and Wi-Fi reset

The button handler measures press duration from interrupt timestamps:

| Action | Result |
|---|---|
| Short press | Toggle OLED page |
| Hold 3 s, then release | `esp_rmaker_wifi_reset()`: clears Wi-Fi credentials and returns to provisioning |
| Hold 10 s | `esp_rmaker_factory_reset()` |

The factory-reset path re-reads the pin level before acting, so a noise glitch or a missed release edge cannot wipe the device. This meets the brief's requirement for a physical reset / re-handshake button, including initial setup and recovery.

### 3.4 RainMaker device model

| Device | Parameters |
|---|---|
| `Environment Monitor` (temperature sensor) | `Temperature` and `Humidity` (simple time series), `Alert` (read-only), writable `Temp Limit`, `Humidity Limit` and `Temp Offset` |
| `Buzzer` (switch) | `Power`: arms or silences the buzzer |

The standard device and parameter types matter: they are what lets the phone app render proper controls and lets voice assistants recognise the devices. The writable limits are sliders with bounds. The temperature offset is the calibration control that an OTA update could later complement.

*The node's parameters on the RainMaker dashboard:*

![Node parameters](images/dashboard_params.png)

*The phone app showing live readings and controls:*

![Phone app](images/phone_app.png)

### 3.5 Push notifications

`cloud_task` raises an alert with `esp_rmaker_raise_alert()` when a limit is first exceeded. Example text: `Warning! High Temperature Detected: 32°C`. Alerts are sent on the rising edge only, spaced at least 60 s apart, and repeated every 5 minutes if the condition persists. The notification appeared on the phone in the **ESP RainMaker** app. It was not delivered through the separate ESP RainMaker Home app.

*Notification on the phone:*

![Push notification](images/push_notification.png)

### 3.6 Voice assistant

The device is linked to Google Assistant (now Gemini) through Google Home: Add, Set up device, Works with Google, ESP RainMaker, then sign in with the RainMaker account. The switch device was renamed **Buzzer** because "Alarm" collides with Google's built-in alarm clock. Saying "Hey Google, turn off the buzzer" silences the buzzer: the serial log shows `Alarm disarmed`, the app switch changes, and the buzzer stops. A spoken temperature query was not verified.

### 3.7 OTA updates

OTA uses RainMaker's built-in service (`esp_rmaker_ota_enable_default()`). The partition table has two 1920K app slots, and bootloader rollback is enabled so an image that never validates itself is reverted.

Procedure demonstrated:
1. Raise `PROJECT_VER` in `CMakeLists.txt` and change a visible string (the OLED title).
2. `idf.py build`, then upload `build/assignement3.bin` as a new image in the RainMaker dashboard, with version 2 and model `assignement3`.
3. Create an OTA job for the node with force push.
4. The board downloads the image, writes it to the other slot, reboots and reports `App version: 2`. The boot log shows the app loaded from `0x200000` (`ota_1`) instead of `0x20000` (`ota_0`).

*OTA job and node version in the dashboard:*

![OTA job](images/ota_job.png)

### 3.8 Espressif Insights

Insights runs over MQTT (`rmaker_app_insights`). It reports heap usage, Wi-Fi RSSI, reboots and logs, and the `coredump` partition is reserved for crash dumps. Insights needs admin access to the node, which is why the project uses **assisted claiming**: the phone app claims the node during BLE provisioning, so no certificates are flashed by hand.

*Wi-Fi RSSI and heap charts on the Insights dashboard:*

![Insights Wi-Fi](images/insights_wifi.png)

![Insights heap](images/insights_heap.png)

*Reboot log:*

![Insights reboots](images/insights_reboots.png)

### 3.9 Connectivity recovery

Recovery is event driven and never blocks a task. Wi-Fi and MQTT events set or clear bits in one event group. The network helper reconnects Wi-Fi automatically and RainMaker reconnects MQTT. While the link is down, `cloud_task` waits on the `CLOUD_UP` bit, and sensing, LEDs, buzzer and OLED keep running. When the cloud returns, queued messages are sent. The OLED shows the real state (`WiFi:OK Cld:OK`).

### 3.10 Cloud traffic control

RainMaker limits MQTT traffic with a message budget (100 messages, refilled at one per 5 s). An early version reported three values every 10 s, which drained the budget and caused `Out of MQTT Budget` errors that dropped alerts. The final firmware reports only values that changed by a set amount (0.5 degrees C, 2 % RH), refreshes every 30 s, and spaces alerts by at least 60 s.

---

## 4. Project outcomes and accomplishments

### 4.1 Results

| Test | Result |
|---|---|
| Temperature and humidity on OLED and in the cloud | Works |
| Limit exceeded: red LED, beeping buzzer, push notification | Works |
| Buzzer on/off from the app | Works |
| Buzzer on/off by voice (Google Assistant / Gemini) | Works |
| Wi-Fi loss and return | Reconnects automatically |
| Power cycle | Reconnects and resumes without interaction |
| Wi-Fi reset and factory reset by button | Works, returns to provisioning |
| OTA update from v1 to v2 | Booted the new image, reports version 2 |
| Insights metrics, logs and reboot history | Visible on the dashboard |
| Time series for temperature and humidity | Plotted on the dashboard |

*Time series on the RainMaker dashboard:*

![Time series](images/timeseries.png)

### 4.2 Performance analysis

Figures below come from the serial logs and the Insights charts.

| Measure | Value |
|---|---|
| Firmware size | About 1.6 MB in a 1.9 MB slot (about 14 % free) |
| Free heap in steady state | About 81 KB |
| Lowest free heap seen | About 57 KB |
| Boot to cloud connected | About 7 to 11 s |
| Limit change to push alert sent | About 1 s |
| Limit change to LED and buzzer reaction | Within one sensor period (2 s) |
| Cloud reconnect after a Wi-Fi drop to -83 dBm | About 34 s |
| Insights reporting interval | About 60 s |

The weak Wi-Fi signal (down to -83 dBm) in the recovery test shows the reconnect logic under poor conditions. The DHT11 resolves only 1 degree C and 1 % RH, so charts look stepped.

### 4.3 Challenges and how they were solved

| Challenge | Cause | Solution |
|---|---|---|
| Crash about 5 s after the cloud connected | The RainMaker OTA check runs in the FreeRTOS timer task, whose default stack was too small for TLS | `CONFIG_FREERTOS_TIMER_TASK_STACK_DEPTH=4096` |
| Firmware did not fit its partition | 1600K slots, binary about 1.7 MB | Optimise for size and use two 1920K slots |
| Host-driven claiming failed (`MAC Address is invalid`) | The CLI could not claim this board with the installed esptool | Assisted claiming through the phone app, which also gives the admin access Insights needs |
| Push alerts dropped | MQTT message budget exhausted by frequent reports | Report on change, 30 s refresh, rate-limited alerts |
| No notification on the phone | Alerts only reached the ESP RainMaker app | Installed and used the ESP RainMaker app |
| Empty time-series chart | Full time series was not available | Switched to simple time series |
| Risk of accidental factory reset | A missed release edge could trigger the 10 s timeout | Check the pin level again before resetting |
| Pin conflicts | UART0 console shared GPIO20/21; GPIO8 is a strapping pin | Console on USB-Serial/JTAG, buzzer on GPIO10 |
| Voice command hit the wrong target | "Alarm" clashes with Google's alarm clock | Renamed the device to "Buzzer" |

### 4.4 Limitations and future work

- The DHT11 is coarse. A DHT22 or BME280 would give better resolution, and an MQ-135 would add the air-quality reading from the original theme.
- The Insights firmware package upload (for crash backtrace decoding) was not completed.
- The spoken temperature query was not verified, only switch control.
- The firmware is a single source file. Splitting it into sensor, display, button and cloud modules would improve maintainability.
- Calibration data could be pushed by OTA or by the `Temp Offset` parameter.

---

## 5. Video demonstration

<iframe width="100%" height="420" src="https://www.youtube.com/embed/VIDEO_ID" title="Smart Environmental Data Logger demo" frameborder="0" allowfullscreen></iframe>

Direct link: [https://www.youtube.com/watch?v=VIDEO_ID](https://www.youtube.com/watch?v=VIDEO_ID)

The video shows the prototype, the OLED, local alerts, the phone app, a push notification, voice control, the Wi-Fi reset button, recovery after a power cycle, an OTA update, and the Insights dashboard.

---

## 6. References

1. Espressif Systems, *ESP32-C3 Wireless Adventure: A Comprehensive Guide to IoT*.
2. Espressif Systems, ESP-IDF Programming Guide, https://docs.espressif.com/projects/esp-idf/
3. Espressif Systems, ESP RainMaker documentation, https://docs.rainmaker.espressif.com/
4. Espressif Systems, ESP Insights, https://insights.espressif.com/
5. FreeRTOS Kernel documentation, https://www.freertos.org/
6. `esp-idf-lib` DHT driver and SSD1306 driver (see `components/ssd1306` for its license).
