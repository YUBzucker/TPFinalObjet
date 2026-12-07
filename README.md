# 2D Rocket Landing Simulator

This project runs a landing simulator on an ESP32. A Raspberry Pi connects to the ESP32 over Wi-Fi and opens its web dashboard. During a flight, use the MPU6050 tilt controller, the physical thruster button, the LCD and the altitude display. The dashboard returns to the full mission view after the flight ends.

## Project files

- `arduino_rocket_ship.cpp` — ESP32 firmware source.
- `rocket_dashboard.h` — web page embedded in the ESP32 firmware. It must be beside the Arduino sketch when compiling.
- `pi_rocket_dashboard.py` — Raspberry Pi Wi-Fi scanner and dashboard launcher.

The Pi script opens the dashboard served by the ESP32. It does not load a separate local copy of `rocket_dashboard.h`.

## 1. Prepare and upload the ESP32 sketch

### Install the Arduino dependencies

1. Install the Arduino IDE and the ESP32 board support package.
2. In Library Manager, install **LiquidCrystal I2C** by Frank de Brabander.
3. Select **ESP32 Dev Module** and the serial port for your ESP32.

`Wire`, `WiFi`, `WebServer`, and `esp_system` are provided by the ESP32 Arduino core; do not install separate libraries for them.

### Put the files in the sketch folder

Arduino IDE expects a sketch folder containing a same-named `.ino` file. From this project folder, create it with:

```bash
mkdir -p ~/Arduino/RocketLander
cp arduino_rocket_ship.cpp ~/Arduino/RocketLander/RocketLander.ino
cp rocket_dashboard.h ~/Arduino/RocketLander/rocket_dashboard.h
```

The resulting layout must be:

```text
~/Arduino/RocketLander/
├── RocketLander.ino
└── rocket_dashboard.h
```

Open `RocketLander.ino` in Arduino IDE, compile, then upload it to the ESP32. Keep the `#include "rocket_dashboard.h"` line. If you edit the dashboard, copy the updated header into this sketch folder and upload the firmware again.


## 2. Start the ESP32

1. Power the ESP32 over USB and open Arduino IDE's Serial Monitor at **115200 baud**.
2. Wait for the ESP32 to report that the MPU6050 is ready and the LCD is detected. Keep the MPU6050 still during startup calibration.
3. The ESP32 creates a Wi-Fi access point:
   - Network: `ESP32-Rocket`
   - Password: `rocket1234`
   - Dashboard: `http://192.168.4.1`

You can test the dashboard from a phone or computer by joining that Wi-Fi network and opening the dashboard URL.

## 3. Set up and run the Raspberry Pi launcher

Use a Raspberry Pi with Raspberry Pi OS, NetworkManager (`nmcli`), Wi-Fi on `wlan0`, and a graphical desktop session. Copy `pi_rocket_dashboard.py` to the Pi, for example into `~/rocket_lander_project/`.

The script uses Python 3 standard-library modules; no `pip` packages are needed. It expects a saved NetworkManager profile named `ESP32-Rocket` with WPA-PSK security. Create it once if needed:

```bash
sudo nmcli connection add type wifi ifname wlan0 con-name ESP32-Rocket ssid ESP32-Rocket wifi-sec.key-mgmt wpa-psk wifi-sec.psk rocket1234
```

If that profile already exists, check or repair its security settings with:

```bash
sudo nmcli connection modify ESP32-Rocket 802-11-wireless.ssid ESP32-Rocket 802-11-wireless-security.key-mgmt wpa-psk 802-11-wireless-security.psk rocket1234
```

Run the launcher from the Pi's desktop terminal:

```bash
cd ~/rocket_lander_project
python3 pi_rocket_dashboard.py
```

The script periodically scans for `ESP32-Rocket`, activates the saved Wi-Fi profile, checks that the ESP32 dashboard responds, and opens Chromium in kiosk mode (or the default browser if Chromium is unavailable). If NetworkManager asks for authorization, enter the Raspberry Pi user's password.