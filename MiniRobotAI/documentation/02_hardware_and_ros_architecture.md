# MiniRobot – ROS 2 Híd és Web UI Specifikáció

Ez a dokumentum a Raspberry Pi-n futó ROS 2 híd (`arduino_bridge.py`) és a Webes Műszerfal (`web_ui`) adatkapcsolatát részletezi. A mikrovezérlő (firmware, JSON API, elektronika) leírása a [`MiniRobot/README.md`](../../MiniRobot/README.md) fájlban van.

![MiniRobot Hardver Metszet](images/minirobot_hardware_cross_section.png)

---

A Raspberry Pi-n futó [`arduino_bridge.py`](../minirobot_bringup/minirobot_bringup/arduino_bridge.py) csomópont egy kétirányú tolmács, amely a ROS 2 standard topikjait köti össze a mikrovezérlő soros JSON csomagjaival (`/dev/ttyAMA0`, GPIO 14/15, 115200 baud, soronként `\n`-nel lezárva).

---

## 1. Kimenő Adatok (ROS 2 → Soros JSON)

| ROS 2 Topik | Üzenettípus | Transzformáció | JSON Parancs |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Differenciálhajtás kinematikai modellje alapján a lineáris (`linear.x`) és szögsebességből (`angular.z`) bal/jobb kerék sebességének számítása mm/s-ban, ±250 mm/s-ra korlátozva (a sebességet az Arduino szabályozza az enkóderek alapján). Az utolsó parancsot 200 ms-onként újraküldi; ha 500 ms-ig nem jön `/cmd_vel`, 0-t küld. | `{"cmd":"mot", "val":[L, R]}` |
| `/led_left`, `/led_right` | `std_msgs/msg/ColorRGBA` | A 0–1 közötti színkomponensekből 24 bites `0xRRGGBB` szín; az alfát nem használja. | `{"cmd":"ledL", "val":C}`, `{"cmd":"ledR", "val":C}` |
| `/motor_assist` | `std_msgs/msg/UInt8` | Motor Assist mód: 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL. | `{"cmd":"assist", "val":M}` |

Az Arduino a 64 bájtos soros vevőpufferét 16 ms-onként üríti, a LED-szalag frissítése (`strip.show()`) pedig rövid időre letiltja a megszakításokat. A híd ezért két üzenet között legalább 50 ms-ot vár, és a `/cmd_vel` üzenetek közül mindig csak a legutolsót küldi tovább. Az üzenetek szóközök nélküli JSON-ként mennek.

### Kinematikai Paraméterek (`arduino_bridge.py`)
* **Keréksugár (`wheel_radius`):** `0.020 m` (20 mm, átmérő: 40 mm)
* **Nyomtáv (`wheel_separation`):** `0.092 m` (92 mm)
* **Enkóder felbontás (`ticks_per_rev`):** `2772` impulzus / kerékfordulat (4x dekódolás; egyszeres feldolgozásnál 693: 7 PPR × 99,002 áttétel)
* **Kereksebesség-korlát (`max_wheel_mms`):** `250 mm/s` (terheletlen maximum 6 V-on kb. 315 mm/s)

---

## 2. Beérkező Adatok (Soros JSON → ROS 2 Topikok)

| JSON Telemetria | Forrás Adat | ROS 2 Topik | Üzenettípus | Felhasználó / Cél |
| :--- | :--- | :--- | :--- | :--- |
| `"pwr"` | `val[0]` (`U_BAT`) | `/battery_state` | `sensor_msgs/msg/BatteryState` | ROS 2 szabványos akkumulátorfeszültség (`voltage` mező Voltban). |
| `"pwr"` | `[U_BAT, RS_OP, I_ARD, I_RPI, ML_VP, MR_VP]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI telemetria (`AKKU fesz`, `RPI áram`, `ARD áram`, `Bal motor`, `Jobb motor`). |
| `"bump"` | `[BM_L, BM_R]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI ütközésjelző ikonok és diagnosztika. |
| `"cliff"` | `[6× infra érték]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI szakadékjelzők és diagnosztika. |
| `"dist"` | `[4× távolság érték]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI távolságmérő sávok. |
| `"stat"` | `[assist, fault]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI: az érvényes Motor Assist mód (aktív gomb) és a motorhiba (0. bit bal, 1. bit jobb). |
| `"enc"` | `[encL, encR]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI kerékjeladó-számlálók (`Enc L`, `Enc R`). |
| `"enc"` | `[encL, encR]` | `/odom` | `nav_msgs/msg/Odometry` | Odometria a bridge indulása óta: helyzet (`x` előre, `y` balra, m), irány (θ, balra pozitív, kvaternióként) és sebesség (`linear.x`, `angular.z`), `frame_id` = `odom`, `child_frame_id` = `base_link`. A két számláló változásából számol (kerék Ø40 mm, nyomtáv 92 mm, 2772 impulzus/fordulat); 2000 impulzusnál nagyobb ugrást (Arduino-reset) kihagy. Web UI: `Pos X`, `Pos Y` mm-ben, `Pos θ` fokban. |
| `"enc"` | `[encL, encR]` | `/tf` | `tf2_msgs/msg/TFMessage` | Az `odom` → `base_link` transzformáció, ugyanazzal a helyzettel és időbélyeggel, mint az `/odom` (RViz, navigáció). |

---

## 3. Webes Kezelőfelület (`web_ui`) Kétcsatornás WebSocket Architektúrája

A [`web_ui/`](../web_ui/) mappában található böngészős felület ([`index.html`](../web_ui/index.html), [`style.css`](../web_ui/style.css), az arcot vezérlő [`face.js`](../web_ui/face.js) és a műszerfalat vezérlő [`dashboard.js`](../web_ui/dashboard.js); a nipple.js és roslib.js könyvtárak helyben, a [`lib/`](../web_ui/lib/) mappában vannak, így internet nélkül is működik) egyszerre két WebSocket szerverhez csatlakozik:

1. **Arc és Beszédszinkron (`ws://<robot_ip>:8765` – [`face_node.py`](../face_node.py)):**
   * A `/cmd_face` topikra érkező érzelmeket (`READY`, `THINKING`, `SUCCESS`, `CONFUSED` stb.) és a `/robot_mouth` beszédjelet továbbítja a böngészőnek, amely valós időben animálja a robot szemeit és száját.
   * Elküldi a robot aktuális állapotát (4. fejezet) és a felhasználó átírt kérdését, amely a kijelző alján jelenik meg.
   * Fogadja az Ébredj gomb megnyomását.
2. **Hardveres Műszerfal és Távirányítás (`ws://<robot_ip>:9090` – `rosbridge_websocket`):**
   * Feliratkozik az `/arduino_sensors` és `/battery_state` topikokra a szenzorok, a kerékjeladók és az akkumulátor állapotjelző csík kijelzéséhez.
   * Mozgásparancsokat publikál a `/cmd_vel` topikra a virtuális joystick használatakor (mozgatás közben legfeljebb 50 ms-onként, változatlan állásban 200 ms-onként), színt a `/led_left`, `/led_right` topikokra a LED-vezérlőkkel, és Motor Assist módot a `/motor_assist` topikra.

---

## 4. A Robot Állapotai

A robot éppen aktuális állapota az arc fölött felirattal jelenik meg. Az állapotgép a [`face_node.py`](../face_node.py)-ban fut, és a többi csomópont meglévő jeleiből rakja össze az állapotot; csak változáskor küld a böngészőnek.

| Állapot | Felirat | Mikor kezdődik | Kiváltó jel |
| :--- | :--- | :--- | :--- |
| `BOOTING` | Ébredezek | indításkor, és ha a böngésző elveszti a kapcsolatot | – |
| `LISTENING` | Figyelek | a mikrofon kinyílik (indulás után akkor, ha az ASR, az agent és a TTS is felállt) | `/mic_open` = true |
| `HEARING` | Hallgatlak | az ASR beszédet érzékel | `/voice_commands` = `pause` |
| `TRANSCRIBING` | Leírom | vége a felvételnek, indul az átírás | `/voice_commands` = `stop` |
| `THINKING` | Gondolkodom | a kérdés a Geminihez megy | nem üres `/from_human` |
| `SPEAKING` | Beszélek | megszólal az első hang | `/robot_mouth` = true |
| `IDLE` | (üres) | a robot befejezte a beszédet, a mikrofon még néma | `/robot_mouth` = false |
| `ERROR` | Gondom van | a Groq leiratozó vagy a Gemini hibát ad (például elfogyott a keret); a kimondott hibaüzenet végéig tart | `/robot_state` = `ERROR` (asr_node, agent) |
| `SLEEPING` | Alszom | a felhasználó kérésére a Gemini meghívja a `go_to_sleep` eszközt | `/robot_state` = `SLEEPING` (agent) |

A `/voice_commands` jeleit a RAI beszédfelismerő ügynöke küldi. Az `/robot_state` (`std_msgs/msg/String`) a kifejezett állapotjelek topikja: az asr_node és az agent az `ERROR`, az agent a `SLEEPING` jelet küldi, a `face_node` pedig az `AWAKE` jelet, amikor valaki megnyomja a kijelzőn az Ébredj gombot.

A robot váltott beszéddel működik: amíg a kérdésen dolgozik és válaszol, nem figyel. Az [`asr_node.py`](../asr_node.py) a mikrofont (a hangérzékelést) akkor némítja, ha az alábbiak közül legalább egy igaz:

* **A felvétel lezárult:** a RAI `stop` jelétől. Visszakapcsol, ha a robot befejezte a beszédet (`/robot_speaking` = false), ha az átírás üres (üres `/from_human`), vagy 30 másodperc után biztonsági időkorlátként. Ha a leiratozás hibát ad, a robot kimondja a hibát, és a mikrofon ennek végén kapcsol vissza.
* **A robot beszél:** a TTS `/robot_speaking` jele már a hang előállítása előtt bekapcsol, és csak az utolsó hang után 0,5 másodperccel kapcsol ki. Ez hosszabb az ASR 0,4 másodperces előpufferénél, így a következő felvételbe nem kerül a robot hangja.
* **A robot alszik:** a `SLEEPING` jeltől az `AWAKE` jelig.

A mikrofon állapotát az ASR a `/mic_open` topikon teszi közzé (a később induló csomópontok is megkapják az utolsó értéket). A „Figyelek” felirat kizárólag ebből jön, így pontosan akkor jelenik meg, amikor a robot ténylegesen figyel. A `/robot_mouth` a száj mozgását és a „Beszélek” feliratot indítja, akkor, amikor az első hang ténylegesen megszólal; a beszéd végén a felirat eltűnik, és a mikrofon kinyílásakor jön a „Figyelek”.

Alvás közben az arc kék, csukott szemű, alatta az Ébredj gomb látszik. Ébredéskor (`BOOTING`) az arc szívszemes, figyeléskor (`LISTENING`) alaparcra vált, így a válasz érzelme nem marad az arcon.
