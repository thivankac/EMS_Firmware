# EMS Firmware Guide (`EMS_t1`)

Firmware for the **EV Charging Hub Energy Management System (EMS)** running on the **ESP32-S3-WROOM-1U-N16R8** (16 MB Flash, 8 MB PSRAM) using **ESP-IDF v6.1.1**.
---

## 1. What the Firmware Does Today

1. **Measures 3-Phase AC Grid Power & Energy:** Reads phase voltages (`Va`, `Vb`, `Vc`), currents (`Ia`, `Ib`, `Ic`), frequency (`Hz`), total active power (`W`), power factor (`PF`), and cumulative energy (`kWh`) from the onboard `JSY-MK-333G` meter module.
2. **Monitors 18650 Backup Battery:** Reads battery voltage via ADC and charger status pins (`TP5400`) to calculate State of Charge (`SoC %`) and charging state (`Charging`, `Full`, `Discharging`).
3. **Drives the Local OLED Display:** Shows 3 pages on a portrait `64x128` SSD1306 OLED screen; pressing button **K1** cycles through pages with a short buzzer beep.
4. **Connects to Wi-Fi & Clavda:** Loads Wi-Fi credentials from NVS (with automatic fallback to `WIFI_DEFAULT_SSID` and a built-in `http://192.168.4.1` SoftAP setup portal), provides live Clavda dashboard telemetry/controls, remote Serial Monitor CLI commands, and Over-The-Air (OTA) firmware updates.
5. **Logs Readings to Flash (SPIFFS):** Saves 3-phase meter readings every 5 seconds to `/spiffs/meter.csv` for graphing/export (`log dump`).
6. **RS-485 & 4G LTE Modem Ready:** Shares `UART_NUM_2` between RS-485 (`rs485 <text>` CLI) and the Mini PCIe 4G LTE modem (`EMS_ENABLE_4G_MODEM` in `modem_4g.h`).
7. **CAN Bus Telemetry & Smart Charging (`can_bus.c`):** Runs ESP-IDF v6.1 TWAI at `500 kbps` (`GPIO 11`/`10`), broadcasting EMS & battery telemetry (`0x300`–`0x303`) and OCPP Smart Charging limits (`0x304`) every 2 s with live RX monitoring (`can mon on`).
8. **OCPP 1.6J CSMS Client (`ocpp_client.cpp`):** Connects to a Central System over `ws://` / `wss://` (`ocpp1.6`), sending `BootNotification`, `Heartbeat`, `StatusNotification` (with automatic fault mapping), and `MeterValues`, while handling `SetChargingProfile`, `RemoteStartTransaction`/`RemoteStopTransaction`, `GetConfiguration`/`ChangeConfiguration`, `TriggerMessage`, and `Reset`.

---

## 2. Project File Structure

```text
EMS_t1/
├── CMakeLists.txt              # Top-level ESP-IDF project file
├── EMS_t1_architecture.drawio  # Draw.io system architecture & OCPP 1.6J flow diagrams
├── partitions.csv              # 16 MB flash layout (NVS, OTA slots, coredump, SPIFFS)
├── sdkconfig                   # ESP-IDF configuration (16 MB flash, custom partition table)
├── components/
│   └── jsy_mk333g/             # Reusable Modbus RTU driver for the JSY-MK-333G 3-phase meter
│       ├── jsy_mk333g.h        # Register addresses, status codes, jsy_measurements_t struct
│       └── jsy_mk333g.c        # CRC16, Modbus frame builder/parser, measurement decoder
└── main/
    ├── CMakeLists.txt          # Lists source files and ESP-IDF component dependencies
    ├── main.c                  # Entry point (app_main), FreeRTOS tasks, OLED UI, Clavda CLI
    ├── board.h / board.c       # GPIO pin definitions, relays, buzzer, LED, switched power rails
    ├── app_config.h / .c       # Persistent NVS settings (EMS thresholds & OCPP 1.6J config)
    ├── energy_meter.h / .c     # Background task polling the JSY-MK-333G meter safely
    ├── em_port.h / .c          # UART1 low-level send/receive used by energy_meter
    ├── battery.h / .c          # ADC1 voltage divider reading, SoC table, TP5400 charger pins
    ├── ssd1306.h / .c          # I2C OLED driver with 90-degree portrait rotation & drawing API
    ├── wifi_app.h / .c         # NVS Wi-Fi storage, default fallback, and http://192.168.4.1 Setup AP portal
    ├── rs485_port.h / .c       # UART2 RS-485 driver (auto hardware direction via SN65HVD11HD)
    ├── modem_4g.h / .c         # Mini PCIe 4G LTE modem AT driver (shares UART_NUM_2 when enabled)
    ├── can_bus.h / .c          # TWAI CAN 2.0B driver (500 kbps), RX monitor, 0x300-0x304 broadcaster
    ├── ocpp_client.h / .cpp    # OCPP 1.6J WebSocket (ws/wss) client
    ├── ocpp_profiles.h / .c    # OCPP charging-profile store and limit calculation (PC-testable, see test/host)
    ├── wifi_secrets.h          # Optional local fallback Wi-Fi credentials (ignored by Git)
    ├── meter_log.h / .c        # SPIFFS CSV logger (/spiffs/meter.csv) and 400-day daily energy totals
    ├── log_manager.h / .c      # 30-day event logger, IDF error log, and HTTP Web UI on port 8080
    ├── ems_dash.h / .c         # Clavda Dashboard widgets & relay/buzzer control callbacks
    └── clavda_EMS-ESP32-01.h   # Device credentials & CA certificates for Clavda (keep secret)
```

---

## 3. Hardware Pin Map (`main/board.h`)

| Subsystem | Pin Macro | ESP32-S3 GPIO | Notes |
|---|---|---|---|
| Status LED | `PIN_LED` | GPIO 1 | Blinks every 1 s (`heartbeat_task`) |
| Buzzer | `PIN_BUZZER` | GPIO 16 | Short beep on K1 press or `beep` command |
| Relays | `PIN_RELAY1`, `PIN_RELAY2` | GPIO 38, GPIO 39 | 5 V relays (`RLY1`, `RLY2`) |
| Power Rails | `PIN_EN_EM_3V3`, `PIN_EN_CAN485_5V`, `PIN_EN_PCIE_3V3` | GPIO 17, GPIO 13, GPIO 12 | Load switches for Meter, CAN/RS485, Mini PCIe |
| Energy Meter UART | `PIN_EM_TX`, `PIN_EM_RX` | GPIO 15, GPIO 7 | `UART_NUM_1`, 9600 baud |
| RS-485 UART | `PIN_RS485_TX`, `PIN_RS485_RX` | GPIO 8, GPIO 9 | `UART_NUM_2`, hardware auto-DE/RE (when `EMS_ENABLE_4G_MODEM` = 0) |
| 4G LTE Modem | `PIN_PCI_TX`, `PIN_PCI_RX`, `PIN_MODEM_RESET`, `PIN_MODEM_WDISABLE` | GPIO 21, 14, 47, 48 | Mini PCIe socket (`UART_NUM_2`, rail `PCIE_3V3`) |
| CAN Bus | `PIN_CAN_TX`, `PIN_CAN_RX` | GPIO 11, GPIO 10 | `TCAN1044` transceiver (`TWAI @ 500 kbps`, rail `CAN485_5V`) |
| OLED I2C | `PIN_I2C_SDA`, `PIN_I2C_SCL` | GPIO 42, GPIO 2 | SSD1306 display (`0x3C` or `0x3D`) |
| Battery & Charger | `PIN_BAT_ADC`, `PIN_CHRG_N`, `PIN_STDBY_N` | GPIO 4, GPIO 5, GPIO 6 | ADC1_CH3 + TP5400 active-low status |
| Buttons | `PIN_K1`, `PIN_K4`, `PIN_BOOT_BUTTON` | GPIO 40, GPIO 41, GPIO 0 | `K1` cycles OLED pages; `K4` triggers TPS3422 >7.5 s hardware reset |
| Hard Power Reset | `PIN_PWR_RST` | GPIO 18 | **Caution:** driving HIGH power-cycles the whole board |

---

## 4. How the Firmware Runs (FreeRTOS Tasks)

ESP-IDF runs **FreeRTOS**, which lets multiple loops ("tasks") run concurrently:

1. **`app_main()` (`main.c`):**
   * Initializes board GPIOs (`board_init`), NVS settings (`app_config_init`), battery ADC (`battery_init`), RS-485 (`rs485_port_init(9600)` when 4G is disabled), CAN (`can_bus_init(500)`), SPIFFS CSV logger (`meter_log_init`), and 30-day event log manager (`log_manager_init`).
   * Registers Clavda dashboard widgets (`ems_dash_init`), starts Wi-Fi (`wifi_app_init`), OCPP 1.6J (`ocpp_client_init`), 4G modem (`modem_4g_init`), launches the local Web UI on port `8080` (`log_manager_start_web`), and connects to Clavda (`clavda_begin`).
   * Spawns the background tasks below, then loops every **20 ms** calling `clavda_loop()`, updating the yellow Clavda Serial Monitor header every **5 seconds** when a monitor is open, pushing Clavda dashboard + CAN (`0x300`–`0x304`) updates every **2 seconds**, appending a CSV row at the configured interval (`5 s` default), and checking fault thresholds & 2-stage outage low-power mode every **5 seconds**.
2. **`energy_meter_task` (`energy_meter.c`):**
   * Powers on `BOARD_RAIL_EM_3V3`, waits for the `JSY-MK-333G` meter ID (`0x0333`), then continuously reads registers `0x0100`–`0x0121`.
   * Stores the latest reading behind a mutex (`s_lock`) so other tasks can safely read it anytime via `energy_meter_get(&s)`.
3. **`display_task` (`main.c`):**
   * Polls **K1** every 50 ms: short press switches OLED pages; **hold ≥ 3 seconds** opens the `EMS-XXXX` Wi-Fi Setup AP (`http://192.168.4.1`) with a double-beep. Refreshes the OLED every 1 second across 3 pages:
     * **Page 1 (`EMS 3-PHASE`):** Grid/Wi-Fi status, frequency, `Va/Ia`, `Vb/Ib`, `Vc/Ic`, total power (`W`), and alternating `E (kWh)` / `PF`.
     * **Page 2 (`BATTERY 18650`):** SoC %, bar gauge, voltage, state, and `CHRG`/`STDBY` pins.
     * **Page 3 (`SYS NETWORK`):** Shows `Setup AP: EMS-XXXX` + `192.168.4.1` when the portal is active, or Wi-Fi status, RSSI, IP address, uptime, and meter poll counters.
4. **`heartbeat_task` (`main.c`):** Blinks the status LED (100 ms ON, 900 ms OFF).
5. **`portal_watchdog_task` (`wifi_app.c`):** Scans available 2.4 GHz networks on boot and when disconnected, automatically connecting to whichever known network (up to 5 saved in NVS + `WIFI_DEFAULT_SSID`) has the strongest RSSI (`dBm`). Starts the `EMS-XXXX` Setup AP after 120 s disconnected and stops it 180 s after STA connects.
6. **`can_rx_task` (`can_bus.c`):** Handles TWAI RX queue printing (`can mon on`) and automatic bus-off recovery when `CAN485_5V` is ON.
7. **`ocpp_task` (`ocpp_client.cpp`):** Maintains the `ws://` / `wss://` OCPP 1.6J WebSocket connection, sends `BootNotification`/`Heartbeat`/`MeterValues`/`StatusNotification`, and processes CSMS Smart Charging & remote commands.

---

## 5. Remote Commands (Clavda Serial Monitor)

Open the device's Serial Monitor in Clavda and type any of these commands:

| Command | Description |
|---|---|
| `help` | List all available commands |
| `status` | Firmware version, uptime (`Xd XXh XXm XXs`), free heap, reset reason, Wi-Fi SSID/IP/RSSI, OLED page |
| `report` | Print full EMS report (meter, battery, Wi-Fi) once on demand |
| `meter` | 3-phase voltages, currents, power (`W`), energy (`kWh`), frequency, PF, poll stats |
| `log` | Show CSV logging status (`ON`/`OFF`), row count, and `/spiffs/meter.csv` size |
| `log start` / `log stop` | Start or pause CSV recording |
| `log clear` | Erase `/spiffs/meter.csv` and write a fresh header |
| `logpipe [on\|off]` | Toggle continuous 5 s EMS report + ESP-IDF log streaming (OFF by default) |
| `events [list\|YYYY-MM-DD\|err\|warn\|idf\|clear]` | View 30-day EMS event logs, list dates, or view/clear IDF debug logs |
| `energy` | Print Today / Week / Month / Year `kWh` and last 7 days with Peak `W` |
| `config` / `set <key> <val>` | View or remotely update NVS thresholds, `loc`, `phase`, `tariff`, sleep settings |
| `bat` | Battery voltage, SoC %, charging state, `CHRG`/`STDBY` pins |
| `relays` | Show `RLY1` and `RLY2` states |
| `relay <1\|2> <on\|off>` | Turn `RLY1` or `RLY2` ON or OFF (e.g. `relay 1 on`) |
| `rails` | Show `EM_3V3`, `CAN485_5V`, and `PCIE_3V3` states |
| `rail <em\|can485\|pcie> <on\|off>` | Switch a power rail ON or OFF |
| `rs485 <text>` | Transmit `<text>` over the RS-485 bus (`CN2`) |
| `can` / `can send <id> [bytes...]` | Show CAN (TWAI) status or transmit a standard 11-bit CAN frame (hex) |
| `can mon <on\|off>` / `can tx <on\|off>` | Toggle live CAN RX frame monitor or 2 s EMS telemetry broadcast |
| `can speed <125\|250\|500\|1000>` | Change CAN bitrate in kbps (default `500` kbps) |
| `ocpp` / `ocpp <start\|stop\|reconnect>` | Show OCPP 1.6J status or enable/disable/reconnect CSMS |
| `ocpp mv` / `ocpp hb` / `ocpp tx start [tag]\|stop` | Queue OCPP `MeterValues`, `Heartbeat`, or a test session (`tx start` needs `ocpp sim on`) |
| `ocpp sim <on\|off>` | Allow test charging sessions without a charger (always OFF after boot) |
| `time` / `time sync` / `time set <YYYY-MM-DD HH:MM:SS>` | Show local RTC clock & NTP sync status, force NTP resync, or set time manually |
| `page <1\|2\|3>` | Remotely switch the OLED display page |
| `wifi <ssid> <pass>` | Save Wi-Fi credentials to the NVS known-network list (up to 5) and connect |
| `wifi scan` / `wifi list` / `wifi del <ssid>` | Scan & connect to strongest known RSSI, list saved networks, or remove one |
| `wifi portal` | Start the `EMS-XXXX` Setup AP at `http://192.168.4.1` |
| `clear` / `cls` | Clear the serial monitor and redraw the yellow status header |
| `beep` | Sound the buzzer for 100 ms |
| `reboot` | Perform a clean software restart |

### Remote Threshold & Settings Keys (`set <key> <value>`)

Run `config` to view current values, or `set <key> <value>` to save changes immediately to NVS (no reboot required):

| Key | Example | Description |
|---|---|---|
| `ov` | `set ov 250` | Over-Voltage threshold in `V` (default `253.0`, clears at `-5 V`) |
| `uv` | `set uv 195` | Under-Voltage threshold in `V` (default `195.0`, clears at `+7 V`) |
| `oc` | `set oc 32` | Over-Current threshold in `A` (default `32.0`, clears at `-2 A`) |
| `bat_low` | `set bat_low 20` | Low Battery warning `%` (default `20`) |
| `bat_crit` | `set bat_crit 10` | Critical Battery error `%` (default `10`) |
| `beep` | `set beep 1` | 3-beep alert on critical faults (`1` = ON, `0` = OFF) |
| `eco_delay` | `set eco_delay 60` | Seconds without mains before Eco Mode (default `60`) |
| `sleep_soc` | `set sleep_soc 25` | Battery `%` to enter Deep Sleep during outage (default `25`) |
| `sleep_wake` | `set sleep_wake 300` | Deep Sleep backup timer wakeup in seconds (default `300`) |
| `csv_int` | `set csv_int 5` | Meter CSV logging interval in seconds (default `5`) |
| `phase` | `set phase 1` | Phase mode (`1` = 1-Phase, `3` = 3-Phase) |
| `tariff` | `set tariff 30.00` | Energy cost per kWh (`0` to disable) |
| `loc` | `set loc Main Panel` | Device location label (up to 31 chars) |
| `tz` | `set tz IST-5:30` | POSIX timezone string for NTP clock |
| `ocpp_en` | `set ocpp_en 1` | Enable (`1`) or disable (`0`) OCPP 1.6J client |
| `ocpp_url` | `set ocpp_url ws://192.168.1.10:8080/steve/websocket/CentralSystemService` | CSMS `ws://` or `wss://` endpoint |
| `ocpp_id` | `set ocpp_id EMS-ESP32-01` | Charge Point ID (default `EMS-ESP32-01`) |
| `ocpp_key` | `set ocpp_key secret` | Optional Basic Auth password |
| `ocpp_hb` / `ocpp_mv` | `set ocpp_mv 15` | OCPP Heartbeat / MeterValues interval in seconds |

### CAN Bus Telemetry Frames (`500 kbps` default, Little-Endian)

When `can tx on` is enabled (default), the ESP32 broadcasts EMS telemetry every 2 seconds on standard 11-bit IDs:

| CAN ID | DLC | Payload (Little-Endian) |
|---|---|---|
| `0x300` | 8 | `Va` (0.1 V, u16), `Vb` (0.1 V, u16), `Vc` (0.1 V, u16), `Freq` (0.01 Hz, u16) |
| `0x301` | 8 | `Ia` (0.01 A, u16), `Ib` (0.01 A, u16), `Ic` (0.01 A, u16), `PF` (0.01, u16) |
| `0x302` | 8 | `Total Active Power` (W, u32), `Total Energy` (0.01 kWh, u32) |
| `0x303` | 8 | `Bat mV` (u16), `SoC %` (u8), `BatState` (u8), `MainsOK` (u8), `RelayMask` (u8), `EcoMode` (u8), `Phases` (u8) |
| `0x304` | 8 | OCPP Smart Charging: `Flags` (bit0=LimitActive, bit1=TxActive), `Phases` (u8), `Limit` (0.1 A, u16), `Limit` (W, u32) |

### OCPP 1.6J Quick Start

Configure and enable the OCPP 1.6J CSMS connection from the CLI (saved in NVS under `ocpp_v1`):

```text
set ocpp_url ws://192.168.1.10:8080/steve/websocket/CentralSystemService
set ocpp_id EMS-ESP32-01
set ocpp_en 1
ocpp
```

Behaviour to know about:

* **The EMS does not control a charger yet.** Limits are calculated and shown (CLI, CAN `0x304`) but not enforced, and `RemoteStartTransaction` is rejected unless `ocpp sim on` is active.
* `ChargePointMaxProfile`, `TxDefaultProfile` and `TxProfile` are supported with periods, `duration`, validity dates and daily/weekly recurrence. A profile inside `RemoteStartTransaction` is ignored.
* Transaction messages are kept and retried across reconnects, but the queue and charging profiles are lost on reboot.
* Meter readings older than 10 s count as invalid: they are not sent over OCPP or CAN, and OCPP reports `PowerMeterFailure`.

---

## 6. Clavda Dashboard Widgets (`main/ems_dash.c`)

Create widgets in the Clavda web console with these exact IDs (exit **Edit** mode to press toggles/buttons):

| Widget ID | Type | Description |
|---|---|---|
| `device_location` | Status | Configurable site/location label from NVS (`Site-01` by default) |
| `power_mode` | Status | `"Normal"` / `"Eco Mode"` |
| `last_event` | Status | Most recent EMS fault or system event (color-coded) |
| `grid_status` | Status | `"Mains OK"` / `"Mains LOST"` / `"Waiting Meter"` |
| `total_power` | Value / Gauge | Total active power (`W`) |
| `power_history` | Line chart | Total active power (`W`) sampled every 2 s |
| `total_energy` | Value | Cumulative energy (`kWh`) |
| `energy_today`, `energy_week`, `energy_month`, `energy_year` | Value | Daily, weekly, monthly, and annual energy (`kWh`) |
| `energy_daily_chart` | Bar chart | Last 14 days of daily energy consumption (`kWh`) |
| `frequency` | Value | Grid frequency (`Hz`) |
| `power_factor` | Value | Total power factor |
| `voltage_a`, `voltage_b`, `voltage_c` | Value | Phase A, B, C voltages (`V`) |
| `current_a`, `current_b`, `current_c` | Value | Phase A, B, C currents (`A`) |
| `bat_soc` | Gauge / Value | 18650 battery SoC (`%`) |
| `bat_voltage` | Value | Battery voltage (`V`) |
| `bat_state` | Status | `Charging` / `Full` / `Discharging` / `Not Connected` |
| `relay_1`, `relay_2` | Toggle | Switch `RLY1` / `RLY2` remotely |
| `beep_btn` | Toggle / Button | Triggers a 100 ms buzzer beep |

---

## 7. Flash Partition Table (`partitions.csv`)

The 16 MB flash is divided as follows:

* **`nvs` (24 KB):** Stores Wi-Fi calibration and Clavda device identity.
* **`otadata` (8 KB):** Tracks which OTA app slot (`ota_0` or `ota_1`) to boot.
* **`coredump` (64 KB):** Saves crash diagnostics if the firmware panics.
* **`ota_0` & `ota_1` (4 MB each):** Dual app slots enabling safe Clavda OTA updates with automatic rollback.
* **`storage` (7 MB):** SPIFFS partition storing 30-day daily event logs (`/spiffs/d_YYYY-MM-DD.log`), rotating meter CSV (`/spiffs/meter.csv` + `meter_prev.csv`, 1.5 MB each), 400-day daily energy totals (`/spiffs/energy_daily.csv`), and ESP-IDF error logs (`/spiffs/idf_err.log`).

---

## 7b. Local Web UI (`http://<device-ip>:8080`) & Outage Power Manager

Open `http://<device-ip>:8080` on the same LAN to access:
* **Live Readings Bar:** Real-time Power (`W`), Voltages (`Va` or `Va/Vb/Vc`), Frequency/PF, Battery `%`, and Power Mode (`Normal` / `Eco`), updated in-place via **Auto-refresh (5s)**.
* **EMS Events & Faults:** 30-day date-indexed log of Grid, Over/Under-Voltage, Over-Current, Battery, Meter Comm, Wi-Fi, Relay, Rail, and Buzzer events with severity filters and per-day downloads.
* **Meter Readings (CSV):** Date-filterable table with full or per-date CSV export and Clear CSV.
* **Energy & Charts:** Daily / Weekly / Monthly / Annual `kWh` + Peak `W` + optional Tariff cost, plus an interactive **Live Power & Phase Voltages** chart with hover/touch value markers.
* **Settings (NVS):** Configure `1-Phase`/`3-Phase` mode, fault thresholds (with hysteresis: Over-V clears at `-5 V`, Under-V at `+7 V`, Over-I at `-2 A`), 3-beep critical fault alert, Eco Mode delay, Deep Sleep SoC/timer, Tariff, Timezone, Device Location, and optional **Admin PIN**.
* **2-Stage Outage Low-Power Mode:** When mains is lost (`eco_delay_s`, default 60 s), unused rails & OLED turn off and Wi-Fi enters modem sleep; if battery drops below `sleep_soc` (default 25%), the ESP32-S3 enters **Deep Sleep** and wakes **immediately** via `PIN_CHRG_N`/`PIN_STDBY_N` when mains/charger power returns (or every `sleep_wake_s` seconds to poll).

---

## 8. End-User Wi-Fi Setup (No Code Changes)

1. Hold **K1** for **3 seconds** (or wait 20 s if Wi-Fi is unreachable) to start the `EMS-XXXX` hotspot (shown on OLED Page 3).
2. Connect a phone or laptop to `EMS-XXXX` and open `http://192.168.4.1`.
3. Select the site's 2.4 GHz Wi-Fi network, enter the password, and click **Save & Connect**. Credentials are saved permanently in NVS.

---

## 9. Building & Flashing

1. **Set a fallback Wi-Fi (optional):** Create `main/wifi_secrets.h` containing `#define WIFI_DEFAULT_SSID "..."` and `#define WIFI_DEFAULT_PASSWORD "..."`. Git ignores this file. Without it, unprovisioned units boot straight into Setup AP mode.
2. **Bump firmware version before OTA uploads:** Update `#define CLAVDA_FIRMWARE_VERSION` at the top of `main/main.c`. After building, the OTA binary is at **`build/EMS_t1.bin`**.
3. **Build & Flash over USB** (from an ESP-IDF Command Prompt / PowerShell):
   ```cmd
   cd /d E:\Thivanka\EMS\Firmware\ESP32\EMS_t1
   idf.py build
   idf.py flash monitor
   ```
   *(Press `Ctrl+]` to exit the serial monitor.)*
