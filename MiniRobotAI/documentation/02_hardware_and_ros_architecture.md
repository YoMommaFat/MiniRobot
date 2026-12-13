# MiniRobot – ROS 2 Híd és Web UI Specifikáció

Ez a dokumentum a Raspberry Pi-n futó ROS 2 híd (`arduino_bridge.py`) és a Webes Műszerfal (`web_ui`) adatkapcsolatát részletezi. A mikrovezérlő (firmware, JSON API, elektronika) leírása a [`MiniRobot/README.md`](../../MiniRobot/README.md) fájlban van.

![MiniRobot Hardver Metszet](images/minirobot_hardware_cross_section.png)

---

# I. RÉSZ: Mikrovezérlő (Arduino / FreeRTOS)

A mikrovezérlő (ATmega2560, FreeRTOS) a Raspberry Pi-vel a **Serial2 (`USART2`)** porton, **115200 baud** sebességgel, soronként (`\n`) lezárt JSON csomagokkal kommunikál. A Pi oldalon ez a `/dev/ttyAMA0` (GPIO 14/15).

A mikrovezérlő teljes leírása – lábkiosztás, tápellátás, FreeRTOS taskok, **JSON parancsok és telemetria**, ADC → fizikai érték képletek, Motor Assist, Arduino IDE beállítások és az ESP-01 WiFi programozó – itt található: **[`MiniRobot/README.md`](../../MiniRobot/README.md)**

---

# II. RÉSZ: ROS 2 – Mikrovezérlő Híd (`minirobot_bringup`) és Web UI Kapcsolat

A Raspberry Pi-n futó [`arduino_bridge.py`](../minirobot_bringup/minirobot_bringup/arduino_bridge.py) csomópont egy kétirányú tolmács, amely a ROS 2 standard topikjait köti össze a mikrovezérlő soros JSON csomagjaival (`/dev/ttyAMA0`, 115200 baud).

## 1. Kimenő Adatok (ROS 2 → Soros JSON)

| ROS 2 Topik | Üzenettípus | Transzformáció | JSON Parancs |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Differenciálhajtás kinematikai modellje alapján a lineáris (`linear.x`) és szögsebességből (`angular.z`) bal/jobb kerék PWM számítás. | `{"cmd":"mot", "val":[L, R]}` |

### Kinematikai Paraméterek (`arduino_bridge.py`)
* **Keréksugár (`wheel_radius`):** `0.020 m` (20 mm, átmérő: 40 mm)
* **Nyomtáv (`wheel_separation`):** `0.092 m` (92 mm)
* **Enkóder felbontás (`ticks_per_rev`):** `692.0` impulzus / fordulat
* **PWM skálázás (`max_speed_at_100_pwm`):** `0.35 m/s`

---

## 2. Beérkező Adatok (Soros JSON → ROS 2 Topikok)

| JSON Telemetria | Forrás Adat | ROS 2 Topik | Üzenettípus | Felhasználó / Cél |
| :--- | :--- | :--- | :--- | :--- |
| `"pwr"` | `val[0]` (`U_BAT`) | `/battery_state` | `sensor_msgs/msg/BatteryState` | ROS 2 szabványos akkumulátorfeszültség (`voltage` mező Voltban). |
| `"pwr"` | `[U_BAT, RS_OP, I_ARD, I_RPI, ML_VP, MR_VP]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI telemetria (`AKKU fesz`, `RPI áram`, `ARD áram`). |
| `"bump"` | `[BM_L, BM_R]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI ütközésjelző ikonok és diagnosztika. |
| `"cliff"` | `[6× infra érték]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI szakadékjelzők és diagnosztika. |
| `"dist"` | `[4× távolság érték]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI távolságmérő sávok. |
| `"enc"` | `[encL, encR]` | `/odom` | `nav_msgs/msg/Odometry` | Odometria számítás (X, Y pozíció és Theta orientáció). |

---

## 3. Webes Kezelőfelület (`web_ui`) Kétcsatornás WebSocket Architektúrája

A [`web_ui/`](../web_ui/) mappában található böngészős felület ([`index.html`](../web_ui/index.html), [`app.js`](../web_ui/app.js), [`style.css`](../web_ui/style.css)) egyszerre két WebSocket szerverhez csatlakozik:

1. **Arc és Beszédszinkron (`ws://<robot_ip>:8765` – [`face_node.py`](../face_node.py)):**
   * A `/cmd_face` topikra érkező kognitív állapotokat (`READY`, `THINKING`, `SUCCESS`, `CONFUSED`, stb.) és a `/robot_speaking` beszédállapotot továbbítja a böngészőnek, amely valós időben animálja a robot szemeit és száját.
2. **Hardveres Műszerfal és Távirányítás (`ws://<robot_ip>:9090` – `rosbridge_websocket`):**
   * Feliratkozik az `/arduino_sensors`, `/battery_state`, `/from_human` és `/say` topikokra a szenzorok, az akkumulátor állapotjelző csík és a párbeszédablak frissítéséhez.
   * Mozgásvezérlési parancsokat publikál a `/cmd_vel` topikra a virtuális joystick / iránygombok megnyomásakor.
