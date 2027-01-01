# Garage Heater Thermostat
Built for an ESP32

## Hardware
- 2 DS18B20 temperature sensors (room sensors - on board and below toolbox)
- 1 MAX6675 thermocouple (exhaust temperature monitoring)
- 3 relays: gas valve, exhaust fan (DiversiTech 625-AF6, see [Exhaust Design](#exhaust-design)), and blower fan
- OLED display (128x64 SSD1306)
- Rotary encoder for physical controls

## Features
- **WiFi Web Interface** - Control from phone/computer
- **OTA Updates** - Flash firmware over WiFi
- **Adjustable Cycle Times** - Tune gas on/off cycles via web UI
- **Temperature-Based Safety** - Exhaust temp monitoring with automatic cooldown
- **Sensor Validation** - Detects failed/stuck sensors and shuts down heater
- **Watchdog Timer** - Auto-recovery from hangs

## Exhaust Design
The exhaust doesn't go through the roof. An inline duct fan pulls it down and out a window. Exhaust gas that is too hot ruins that fan, so a thermocouple measures the exhaust ("lower vent") and the gas cycles on and off to protect the fan. Reaching the limit during a long run is normal.

**Exhaust fan:** [DiversiTech 625-AF6](https://www.supplyhouse.com/DiversiTech-625-AF6-6-Dia-Duct-Fan-240-CFM-37W), 6" metal duct fan, 240 CFM, 120 V, 37 W, 0.64 A ([data sheet](https://images.thdstatic.com/catalog/pdfImages/4a/4a459644-0ae8-473b-8da4-5a8ae6bff9a5.pdf)).
- It has a **one-use thermal fuse** at 257°F (125°C). Once that opens, the fan is dead and needs replacing.
- The data sheet gives no maximum air temperature. The fuse reacts to the fan's own temperature, which can be higher than the exhaust reading, so 257°F is not a safe exhaust limit. The 150°F limit comes from experience with this heater.

## Safety Limits
The rules are in `lib/core/src/heater_control.*` and run on every pass of the main loop.

- **Blower**: whenever the gas is on, the blower is on, after a 5-second start delay so it doesn't blow cold air
- **Gas time**: limited on every cycle (5 minutes by default, never more than 15)
- **Exhaust (lower vent)**: 150°F max. The gas stays off until it is below 128°F, with the fans running
- **Room sensors**: 145°F max (the DS18B20 sensors are rated to 150°F)
- **Sensor range**: -20°F to 150°F (DS18B20), -40°F to 300°F (thermocouple)
- **Missing readings**: gas off after about 5 bad readings in a row, or 10 seconds without a complete set
- **Exhaust not warming**: gas off if the exhaust hasn't warmed 10°F after 2 minutes of gas, which can mean the exhaust fan has failed. Restart to clear it
- **Stopping**: the gas closes at once. Both fans run 30 seconds longer, also in Full Off
- **Stuck readings**: restarts if no reading changes for 1 hour
- **Restart while hot**: the gas closes, the fans come back on at once for at least 30 seconds, and the gas rest time applies. A power loss clears this, so the fans stay off after one

Each fault has its own status message, starting with `SAFETY STOP`. Reaching the exhaust limit is normal cycling, so its message doesn't.

## WiFi Setup
If no WiFi credentials are stored, the ESP32 boots in AP mode:
- **SSID**: `garage_heater`
- **Password**: None
- **IP Address**: `192.168.4.1`

Open the web page to enter your WiFi. The heater then joins it without restarting.

Open work and the steps for the next install are in [TODO.md](TODO.md).

## OTA Updates
Copy `include/secrets.example.h` to `include/secrets.h` and choose a password. Git ignores that file, and the build needs it.

**Network OTA (PlatformIO):** set `upload_port` in `platformio.ini` if the address changes, then:
```bash
pio run --target upload
```
When you change the password, upload once through the web page with the old one (or over USB), because the heater still has the old password until then.

**Web UI Upload:**
1. Navigate to Settings page
2. Upload `.bin` file
3. System reboots automatically

**Build firmware:**
```bash
pio run
# Binary: .pio/build/nodemcu-32s/firmware.bin
```

**Logic tests on a PC** (needs gcc on the PATH):
```bash
pio test -e native
```

## Web Interface
- **Main Page**: Temperature display, mode controls, setpoint adjustments
- **Settings Page**: Cycle timing, firmware upload, WiFi configuration

## Default Settings
- **Gas On Time**: 5 minutes
- **Gas Rest Time**: 1.5 minutes
- **High Temp (Occupied)**: 68°F
- **Low Temp (Unoccupied)**: 38°F
