# Photoreactor Mk4 Rev.M Controller

The ESP32-S3-DevKitC-1 N16R8 reads temperature and O? concentration and runs
the Peltier temperature PID every 50 ms. The rotary encoder sets the target
temperature and toggles the experiment status.

## Rev.M wiring

The GPIO numbers follow pages 12?16 of the Rev.M assembly guide.

| Connection | ESP32-S3 GPIO |
| --- | --- |
| I?C SDA / SCL (O?, PCA9685, optional SHT3x) | 4 / 5 |
| MAX31855 SCK / SO / CS | 15 / 16 / 17 |
| Encoder CLK / DT / SW | 6 / 7 / 18 |
| TFT DC / RST / MOSI / SCK | 8 / 9 / 11 / 12 |
| Peltier RPWM / EN | 1 / 2 |
| Fan PWM via Q1 / TACH | 14 / 10 |
| PCA9685 OE | 13 |

The GMT020-02-8T uses the ST7789 driver at 240 × 320 pixels and is displayed
in landscape orientation. The Rev.M TFT connector carries DC, RST, MOSI and
SCK. Connect the module's separate CS pin to GND at the module. BL shares the
3.3 V supply with VCC. The firmware starts the TFT in SPI mode 3 at 4 MHz.
The top row shows current temperature, O₂, air temperature and humidity. The
bottom row contains the encoder-selectable settings, with target temperature
directly below current temperature.
The duct PWM starts at 50% by default.
The O₂ sensor can use `0x71` through `0x73`. Rev.M reserves `0x70` for
the PCA9685 power-up All Call address.

## Setup

1. In `src/main.cpp`, set `STATION_SSID` and `STATION_PASSWORD` to the WPA2
   network that can reach the broker. The local controller runs with these
   settings empty.
2. Check `MQTT_BROKER`, `MQTT_PORT`, and `MQTT_TOPIC_PREFIX` in `src/main.cpp`.
   The defaults are `192.168.10.2:1883` and `labauto/pp/photoreactor/`.
3. Use the board's native USB port and run `pio run -e rev-m -t upload`, or use
   PlatformIO's Upload task for `rev-m`.

## Reactor names

Open each board's serial monitor at 115200 baud and note its 12-digit Chip ID
derived from the ESP32-S3 eFuse MAC. Edit
`data/reactors.ini` with one `CHIP_ID=reactor_name` entry per board. Names can
contain up to 32 letters, digits, underscores or hyphens.

Upload the filesystem image with `pio run -e rev-m -t uploadfs`
or PlatformIO's Upload Filesystem Image task. This replaces the LittleFS image
and can be done independently of the firmware upload. Reboot to apply the map.

At startup, the firmware looks up the board ID in `reactors.ini`. A registered
board uses its reactor name as the final topic segment, such as
`labauto/pp/photoreactor/reactor2`. If the file is unavailable or there is no
valid entry, the board uses its Chip ID as the final segment. The serial monitor
shows the Chip ID and selected topic.

## Control and MQTT

On ESP32-S3 core 1, the control task reads the thermocouple, handles the
encoder, and updates PID and Peltier PWM. The Arduino loop on the same core
handles I?C sensors, LED and duct PWM, and TFT updates. Core 0 handles Wi-Fi
events, the MQTT connection and publish acknowledgments. The network task
reads sensor and control snapshots so network delays leave local measurement
and control running. A thermocouple fault disables the Peltier output until
it gets a valid temperature.

Turn the encoder to select `TARGET C` or `EXPERIMENT`. Press on `TARGET C` to
start editing, turn to adjust the blinking setpoint, and press again to apply
it. Press on `EXPERIMENT` to toggle `ON EXP` or `OFF EXP`. This status is sent in
MQTT while the PID continues to regulate the configured temperature.
With a valid thermocouple reading and a successful PCA9685 initialization,
`ON EXP` enables the LEDs using the channel map and duties in
`data/led_config.json`. The supplied 24-channel map requires PCA9685 boards at
`0x40` and `0x41`. LED output starts disabled on every boot.
Rev.M uses GPIO 4 and 5 for I²C. The `sda` and `scl` fields in
`led_config.json` are optional. If the settings are valid but the hardware
initialization fails, the firmware retries every two seconds. Send `l` over
serial to see the result of the latest initialization attempt for each expander.

Turn the encoder to select `LED PWM` or `DUCT PWM` in the bottom row.
Press to edit, turn to change the setting by one percentage point, and press
again to apply. Both accept 0–100% and start at 50%. Set their startup values
with `DEFAULT_LED_PWM_PERCENT` and `DEFAULT_DUCT_FAN_PWM_PERCENT` near the top
of `src/main.cpp`. `LED PWM` scales the configured duty of every LED.
LED output still requires `ON EXP` and a valid
thermocouple reading. `DUCT PWM` sets the fan input duty at 25 kHz. The fan's
behavior at low duty depends on the fan model.
The firmware starts in `OFF EXP` with a target of 15 °C. The encoder adjusts
the target from 5 °C to 30 °C in steps of 0.5 °C. The startup defaults and
range are configured at the top of `src/main.cpp`.

The serial monitor prints telemetry JSON as `[DATA]` every five seconds,
including while Wi-Fi or the broker is unavailable. MQTT acknowledgments
and failures appear on separate `[MQTT]` lines.

The controller publishes one JSON message every five seconds while connected, using
QoS 1 with retain disabled. A reconnect resumes with current readings.

| Field | Value |
| --- | --- |
| `is_running` | Experiment status selected with the encoder, initially `false` |
| `temp_pv` | Measured temperature in ?C, or `null` on sensor error |
| `temp_sp` | Confirmed setpoint in ?C |
| `o2_conc` | O? concentration in percent, or `null` on sensor error |
| `peltier_pwm` | Peltier PWM in percent, or `null` if the control snapshot is stale |
| `humidity` | SHT3x relative humidity in %RH, or `null` if unavailable |
| `temp_air` | Air temperature from the same SHT3x sensor in degrees Celsius, or `null` if unavailable |

The SHT3x shares SDA/SCL with the other I2C devices. If it is missing or a
read fails, MQTT continues publishing with `null` for both SHT3x fields.
`make_log.py` records those values as empty CSV cells.

## Sensor diagnostics

The `sensor-debug` environment reports I?C device addresses, thermocouple
readings and faults, O? and SHT3x readings, and fan tach pulses per second.
The TFT shows red, green and blue bars and live sensor readings. Send `0` or `3`
in the serial monitor to reset the panel and redraw the bars in that SPI mode.
Use `pio run -e sensor-debug -t upload` to load it over USB and send `s` in the
serial monitor at 115200 baud to repeat the I?C scan. Peltier and LED outputs
are disabled in this environment.
