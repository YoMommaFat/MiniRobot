# MiniRobot – ROS 2 Híd és Web UI Specifikáció

Ez a dokumentum a Raspberry Pi-n futó ROS 2 híd (`arduino_bridge.py`) és a Webes Műszerfal (`web_ui`) adatkapcsolatát részletezi. A mikrovezérlő (firmware, JSON API, elektronika) leírása a [`MiniRobot/README.md`](../../MiniRobot/README.md) fájlban van.

![MiniRobot Hardver Metszet](images/minirobot_hardware_cross_section.png)

---

A Raspberry Pi-n futó [`arduino_bridge.py`](../minirobot_bringup/minirobot_bringup/arduino_bridge.py) csomópont egy kétirányú tolmács, amely a ROS 2 standard topikjait köti össze a mikrovezérlő soros JSON csomagjaival (`/dev/ttyAMA0`, GPIO 14/15, 115200 baud, soronként `\n`-nel lezárva).

---

## 1. Kimenő Adatok (ROS 2 → Soros JSON)

| ROS 2 Topik | Üzenettípus | Transzformáció | JSON Parancs |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Differenciálhajtás kinematikai modellje alapján a lineáris (`linear.x`) és szögsebességből (`angular.z`) bal/jobb kerék PWM számítás. | `{"cmd":"mot", "val":[L, R]}` |
| `/led_left`, `/led_right` | `std_msgs/msg/ColorRGBA` | A 0–1 közötti színkomponensekből 24 bites `0xRRGGBB` szín; az alfát nem használja. | `{"cmd":"ledL", "val":C}`, `{"cmd":"ledR", "val":C}` |

A LED-szalag frissítése (`strip.show()`) a mikrovezérlőn rövid időre letiltja a megszakításokat, ilyenkor a soros porton érkező bájtok elvesznek. A híd ezért egy LED-parancs után 50 ms-ot vár a következő üzenet küldésével.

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
   * A `/cmd_face` topikra érkező érzelmeket (`READY`, `THINKING`, `SUCCESS`, `CONFUSED` stb.) és a `/robot_mouth` beszédjelet továbbítja a böngészőnek, amely valós időben animálja a robot szemeit és száját.
   * Elküldi a robot aktuális állapotát (4. fejezet) és a felhasználó átírt kérdését, amely a kijelző alján jelenik meg.
   * Fogadja az Ébredj gomb megnyomását.
2. **Hardveres Műszerfal és Távirányítás (`ws://<robot_ip>:9090` – `rosbridge_websocket`):**
   * Feliratkozik az `/arduino_sensors`, `/battery_state` és `/odom` topikokra a szenzorok, az akkumulátor állapotjelző csík és a kerékjeladók kijelzéséhez.
   * Mozgásparancsokat publikál a `/cmd_vel` topikra a virtuális joystick használatakor, és színt a `/led_left`, `/led_right` topikokra a LED-vezérlőkkel.

---

## 4. A Robot Állapotai

A robot éppen aktuális állapota az arc fölött felirattal jelenik meg. Az állapotgép a [`face_node.py`](../face_node.py)-ban fut, és a többi csomópont meglévő jeleiből rakja össze az állapotot; csak változáskor küld a böngészőnek.

| Állapot | Felirat | Mikor kezdődik | Kiváltó jel |
| :--- | :--- | :--- | :--- |
| `BOOTING` | Ébredezek | indításkor, és ha a böngésző elveszti a kapcsolatot | – |
| `LISTENING` | Figyelek | ha az ASR, az agent és a TTS is felállt; a beszéd végén; ha az átírás üres | csomópontok megjelenése, `/robot_mouth` = false, üres `/from_human` |
| `HEARING` | Hallgatlak | az ASR beszédet érzékel | `/voice_commands` = `pause` |
| `TRANSCRIBING` | Leírom | vége a felvételnek, indul az átírás | `/voice_commands` = `stop` |
| `THINKING` | Gondolkodom | a kérdés a Geminihez megy | nem üres `/from_human` |
| `SPEAKING` | Beszélek | megszólal az első hang | `/robot_mouth` = true |
| `ERROR` | Gondom van | a Gemini nem válaszol; a hibaüzenet végéig tart | `/robot_state` = `ERROR` (agent) |
| `SLEEPING` | Alszom | a felhasználó kérésére a Gemini meghívja a `go_to_sleep` eszközt | `/robot_state` = `SLEEPING` (agent) |

A `/voice_commands` jeleit a RAI beszédfelismerő ügynöke küldi. Az `/robot_state` (`std_msgs/msg/String`) a kifejezett állapotjelek topikja: az agent küldi az `ERROR` és a `SLEEPING` jelet, a `face_node` pedig az `AWAKE` jelet, amikor valaki megnyomja a kijelzőn az Ébredj gombot.

A TTS két jelet küld. A `/robot_speaking` a mikrofont némítja: már a hang előállítása előtt bekapcsol, és csak az utolsó hang után 0,3 másodperccel kapcsol ki, így a robot nem hallja vissza magát. A `/robot_mouth` a száj mozgását és a „Beszélek” feliratot indítja, akkor, amikor az első hang ténylegesen megszólal.

Alvás közben a mikrofon néma: az [`asr_node.py`](../asr_node.py) akkor engedi a hangérzékelést, ha a robot nem beszél és nem alszik. Az arc kék, csukott szemű, alatta az Ébredj gomb látszik. Az `AWAKE` jelre a mikrofon visszakapcsol, és az állapot `LISTENING` lesz. Ébredéskor (`BOOTING`) az arc szívszemes, figyeléskor (`LISTENING`) alaparcra vált, így a válasz érzelme nem marad az arcon.
