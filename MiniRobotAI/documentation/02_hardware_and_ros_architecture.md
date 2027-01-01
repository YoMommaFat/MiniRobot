# MiniRobot – ROS 2 Híd és Web UI Specifikáció

Ez a dokumentum a Raspberry Pi-n futó ROS 2 híd (`arduino_bridge.py`) és a Webes Műszerfal (`web_ui`) adatkapcsolatát részletezi. A mikrovezérlő (firmware, JSON API, elektronika) leírása a [`MiniRobot/README.md`](../../MiniRobot/README.md) fájlban van.

![MiniRobot Hardver Metszet](images/minirobot_hardware_cross_section.png)

---

A Raspberry Pi-n futó [`arduino_bridge.py`](../minirobot_bringup/minirobot_bringup/arduino_bridge.py) csomópont egy kétirányú tolmács, amely a ROS 2 standard topikjait köti össze a mikrovezérlő soros JSON csomagjaival (`/dev/ttyAMA0`, GPIO 14/15, 115200 baud, soronként `\n`-nel lezárva).

---

## 1. Kimenő Adatok (ROS 2 → Soros JSON)

| ROS 2 Topik | Üzenettípus | Transzformáció | JSON Parancs |
| :--- | :--- | :--- | :--- |
| `/cmd_vel`, `/cmd_vel_manual` | `geometry_msgs/msg/Twist` | Differenciálhajtás kinematikai modellje alapján a lineáris (`linear.x`) és szögsebességből (`angular.z`) bal/jobb kerék sebességének számítása mm/s-ban, ±250 mm/s-ra korlátozva (a sebességet az Arduino szabályozza az enkóderek alapján). Az utolsó parancsot 200 ms-onként újraküldi; ha 500 ms-ig nem jön `/cmd_vel`, 0-t küld. | `{"cmd":"mot", "val":[L, R]}` |
| `/led`, `/led_manual` | `std_msgs/msg/ColorRGBA` | Mindkét LED egy színre, egy üzenettel. A színkomponensek 0–1 között; az alfát nem használja. | `{"cmd":"led", "val":C}` |
| `/led_left`, `/led_right`, `/led_left_manual`, `/led_right_manual` | `std_msgs/msg/ColorRGBA` | A 0–1 közötti színkomponensekből 24 bites `0xRRGGBB` szín; az alfát nem használja. | `{"cmd":"ledL", "val":C}`, `{"cmd":"ledR", "val":C}` |
| `/motor_assist` | `std_msgs/msg/UInt8` | Motor Assist mód: 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL. | `{"cmd":"assist", "val":M}` |
| `/system_shutdown` | `std_msgs/msg/Empty` | Leállítás a Pi felől (AI eszköz, webes gomb), lásd a 6. fejezetet. | `{"cmd":"pdn", "val":30000}` |
| `/estop` | `std_msgs/msg/Bool` | E-STOP a webes felületről: `true` = aktív, `false` = feloldás. A firmware a feloldásig tiltja a motorokat; amíg a `stat` mást jelez, a híd újraküldi. | `{"cmd":"estop", "val":1}` |

A `_manual` végű topikokra a webes felület kézi parancsai érkeznek. A kézi vezérlés nyer: az utolsó kézi parancs után 5 másodpercig a híd a `/cmd_vel`, `/led`, `/led_left` és `/led_right` automatikus parancsait (a `behavior_node`-tól) eldobja.

Az Arduino a 64 bájtos soros vevőpufferét 16 ms-onként üríti, a LED-szalag frissítése (`strip.show()`) pedig rövid időre letiltja a megszakításokat. A híd ezért két üzenet között legalább 50 ms-ot vár. A `/cmd_vel` forrásai (a `behavior_node` és a webes joystick) eleve legfeljebb 50 ms-onként küldenek, így a híd minden parancsot azonnal továbbít. Az üzenetek szóközök nélküli JSON-ként mennek.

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
| `"stat"` | `[assist, fault, estop]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI: az érvényes Motor Assist mód (aktív gomb), a motorhiba (0. bit bal, 1. bit jobb) és az E-STOP (0/1). |
| `"enc"` | `[encL, encR]` | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | Web UI kerékjeladó-számlálók (`Enc L`, `Enc R`). |
| `"enc"` | `[encL, encR]` | `/odom` | `nav_msgs/msg/Odometry` | Odometria a bridge indulása óta: helyzet (`x` előre, `y` balra, m), irány (θ, balra pozitív, kvaternióként) és sebesség (`linear.x`, `angular.z`), `frame_id` = `odom`, `child_frame_id` = `base_link`. A két számláló változásából számol (kerék Ø40 mm, nyomtáv 92 mm, 2772 impulzus/fordulat); 2000 impulzusnál nagyobb ugrást (Arduino-reset) kihagy. Web UI: `Pos X`, `Pos Y` mm-ben, `Pos θ` fokban. |
| `"pdn"` | `ms` (a firmware ennyi idő múlva kikapcsolja a tápot) | `/robot_state` = `SHUTDOWN` | `std_msgs/msg/String` | A főkapcsoló gombbal indított leállítás: a híd leállítja a Pi-t (6. fejezet). |
| `"enc"` | `[encL, encR]` | `/tf` | `tf2_msgs/msg/TFMessage` | Az `odom` → `base_link` transzformáció, ugyanazzal a helyzettel és időbélyeggel, mint az `/odom` (RViz, navigáció). Csak ha a `robot_config.json` `bridge.publish_tf` értéke `true`; alapból ki van kapcsolva, mert a RAI minden kapcsolata feliratkozik a `/tf`-re, és üzenetenként felébred. |

Az `/arduino_sensors` telemetria-ciklusonként egyetlen JSON objektum a hat sor értékeivel: `{"enc":[…], "cliff":[…], "bump":[…], "dist":[…], "pwr":[…], "stat":[…]}`. A híd a ciklus utolsó sorára (`stat`) küldi ki, így a fogadók ciklusonként egyszer ébrednek.

---

## 3. Webes Kezelőfelület (`web_ui`) Kétcsatornás WebSocket Architektúrája

A [`web_ui/`](../web_ui/) mappában található böngészős felület ([`index.html`](../web_ui/index.html), [`style.css`](../web_ui/style.css), az arcot vezérlő [`face.js`](../web_ui/face.js) és a műszerfalat vezérlő [`dashboard.js`](../web_ui/dashboard.js); a nipple.js és roslib.js könyvtárak helyben, a [`lib/`](../web_ui/lib/) mappában vannak, így internet nélkül is működik) egyszerre két WebSocket szerverhez csatlakozik:

1. **Arc és Beszédszinkron (`ws://<robot_ip>:8765` – [`face_node.py`](../face_node.py)):**
   * A `/cmd_face` topikra érkező érzelmeket (`READY`, `THINKING`, `SUCCESS`, `CONFUSED` stb.) és a `/robot_mouth` beszédjelet továbbítja a böngészőnek, amely valós időben animálja a robot szemeit és száját.
   * Elküldi a robot aktuális állapotát (4. fejezet) és a felhasználó átírt kérdését, amely a kijelző alján jelenik meg.
   * Fogadja az Ébredj gomb és a műszerfal ALTATÁS/ÉBRESZTÉS gombjának megnyomását.
   * A 🎭 érzelem-tesztpanel **MOVE** kapcsolójával a panel gombjai a `face_node`-on át a `/cmd_face` topikra küldenek, mintha az ágens küldené: a robot lejátssza a gesztust, a LED-ek és az arc váltanak. Kikapcsolva (újratöltés után mindig) csak az arcot váltják. A **TALK** kapcsoló a száj mozgását kapcsolja be és ki.
   * Nyitott műszerfalnál a böngésző 2 másodpercenként lekéri a CPU-terhelést, a SoC hőmérsékletét és a ventilátor PWM-értékét (`/proc/stat`, `thermal_zone0`, `cooling_fan`); a `face_node` csak a kérdező böngészőnek válaszol. Zárt műszerfalnál nincs lekérdezés. Az értékek a műszerfal fölötti sorban jelennek meg.
2. **Hardveres Műszerfal és Távirányítás (`ws://<robot_ip>:9090` – `rosbridge_websocket`):**
   * Feliratkozik az `/arduino_sensors` és `/battery_state` topikokra a szenzorok, a kerékjeladók és az akkumulátor állapotjelző csík kijelzéséhez.
   * Mozgásparancsokat publikál a `/cmd_vel_manual` topikra a virtuális joystick használatakor (mozgatás közben legfeljebb 50 ms-onként, változatlan állásban 200 ms-onként), színt a `/led_left_manual`, `/led_right_manual` topikokra a csúszkákkal és a `/led_manual` topikra a színgombokkal, és Motor Assist módot a `/motor_assist` topikra. A kézi parancsok 5 másodpercre elsőbbséget kapnak az automatikus mozgással és színezéssel szemben (5.3). Az **E-STOP** gomb (a középső oszlop alján) azonnal az `/estop` topikra küld; aktív állapotban pirosan világít, és újabb megnyomásra feloldja a tiltást. Az **ALTATÁS** gomb a `face_node`-on keresztül elaltatja a robotot; alvás közben a felirata **ÉBRESZTÉS**, és az Ébredj gombbal egyezik. A felirat a robot állapotát követi, akkor is, ha az AI altatta el. A **KIKAPCSOLÁS** gomb megerősítés után a `/system_shutdown` topikra küld (6. fejezet).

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
| `SHUTDOWN` | Leállok | leállítás a gombbal, a webes felületről vagy a `shutdown_robot` eszközzel (6. fejezet); utána más állapot nem jelenik meg | `/robot_state` = `SHUTDOWN` (arduino_bridge) |

A `/voice_commands` jeleit a RAI beszédfelismerő ügynöke küldi. Az `/robot_state` (`std_msgs/msg/String`) a kifejezett állapotjelek topikja: az asr_node és az agent az `ERROR`, az agent a `SLEEPING` jelet küldi, a `face_node` pedig az `AWAKE` jelet, amikor valaki megnyomja a kijelzőn az Ébredj gombot, és a `SLEEPING` jelet a műszerfal ALTATÁS gombjára.

A robot váltott beszéddel működik: amíg a kérdésen dolgozik és válaszol, nem figyel. Az [`asr_node.py`](../asr_node.py) a mikrofont (a hangérzékelést) akkor némítja, ha az alábbiak közül legalább egy igaz:

* **A felvétel lezárult:** a RAI `stop` jelétől. Visszakapcsol, ha a robot befejezte a beszédet (`/robot_speaking` = false), ha az átírás üres (üres `/from_human`), vagy 30 másodperc után biztonsági időkorlátként. Ha a leiratozás hibát ad, a robot kimondja a hibát, és a mikrofon ennek végén kapcsol vissza.
* **A robot beszél:** a TTS `/robot_speaking` jele már a hang előállítása előtt bekapcsol, és csak az utolsó hang után 0,5 másodperccel kapcsol ki. Ez hosszabb az ASR 0,4 másodperces előpufferénél, így a következő felvételbe nem kerül a robot hangja.
* **A robot alszik:** a `SLEEPING` jeltől az `AWAKE` jelig, illetve a `SHUTDOWN` jeltől végleg.

A mikrofon állapotát az ASR a `/mic_open` topikon teszi közzé (a később induló csomópontok is megkapják az utolsó értéket). A „Figyelek” felirat kizárólag ebből jön, így pontosan akkor jelenik meg, amikor a robot ténylegesen figyel. A `/robot_mouth` a száj mozgását és a „Beszélek” feliratot indítja, akkor, amikor az első hang ténylegesen megszólal; a beszéd végén a felirat eltűnik, és a mikrofon kinyílásakor jön a „Figyelek”.

A Whisper zajra (köhögés, motor, csend) is ad szöveget, jellemzően „Köszönöm” vagy „Köszönöm, hogy megnézted!”. Ezért az asr_node a leirat minden szakaszánál megnézi a nincs-beszéd valószínűséget (`no_speech_prob`) és az átlagos bizonyosságot (`avg_logprob`), és elhagyja azt a szakaszt, amelyiknél az előbbi nagyobb a `robot_config.json` `asr.no_speech_max` értékénél (0,2), vagy az utóbbi kisebb az `asr.logprob_min` értékénél (−0,6). Ha minden szakasz kiesik, a leirat üres, és a mikrofon visszakapcsol. A kiszűrt szakaszokat a terminál és a `debug.asr_log` napló is jelöli.

Alvás közben az arc kék, csukott szemű, alatta az Ébredj gomb látszik. Ébredéskor (`BOOTING`) az arc szívszemes, figyeléskor (`LISTENING`) alaparcra vált, így a válasz érzelme nem marad az arcon.

---

## 5. Testbeszéd és Mozgás (`behavior_node`)

A Gemini válaszideje 1–3 másodperc, ezért az ágens nem vezérli közvetlenül a kerekeket: csak eldönti, mit tegyen a robot. A mozdulatokat a [`behavior_node.py`](../behavior_node.py) hajtja végre helyben, zárt hurokban, az `/odom` alapján, és a `/cmd_vel`-re publikál. A szakadék és az ütközés elleni védelmet továbbra is a firmware Motor Assist funkciója adja.

| Irány | ROS 2 Topik | Üzenettípus | Szerep |
| :--- | :--- | :--- | :--- |
| be | `/cmd_face` | `std_msgs/msg/String` | Az állapotkód (amelyet a `tts_node` a válasz elejéről levág) egy rövid mikromozdulatot és LED-színt indít. |
| be | `/cmd_motion` | `std_msgs/msg/String` (JSON) | Az ágens eszközeinek parancsai, például `{"turn":90}`, `{"move":-20}`, `{"stop":true}`. |
| be | `/cmd_led` | `std_msgs/msg/String` (JSON) | Az ágens LED-parancsai: kézi szín, például `{"left":"red","right":"red"}`, vagy vissza automatára: `{"auto":true}`. |
| be | `/odom` | `nav_msgs/msg/Odometry` | A mozdulatok zárt hurkú végrehajtása (elfordulás szöge, megtett út). |
| be | `/robot_state` | `std_msgs/msg/String` | `SLEEPING` esetén megáll, és az `AWAKE` jelig nem mozog; `SHUTDOWN` esetén megáll, többet nem mozog, és a LED-ek halvány narancsra váltanak. |
| be | `/cmd_vel_manual`, `/led_manual`, `/led_left_manual`, `/led_right_manual` | mint a kézi parancsoké | A webes felület kézi parancsai: megszakítják a futó mozdulatot (5.3). |
| be | `/arduino_sensors` | `std_msgs/msg/String` (JSON) | A `stat` érték E-STOP jele: aktív állapotban megáll, és a feloldásig nem indít mozgást. |
| ki | `/cmd_vel` | `geometry_msgs/msg/Twist` | Sebességparancs a hídnak; csak mozdulat közben publikál, a végén 0-t küld. |
| ki | `/led` | `std_msgs/msg/ColorRGBA` | A fedélzeti LED-ek közös színe, az arc színével együtt változik (5.1). |
| ki | `/led_left`, `/led_right` | `std_msgs/msg/ColorRGBA` | Az AI külön bal és jobb LED-színe (`/cmd_led`). |

### 5.1 Mikromozdulatok és LED-színek az állapotkódokhoz

A mozdulat a válasz elején, az arccal együtt indul, nem igényel külön Gemini-kört, és mindig visszatér az alaphelyzetbe. Az értékek kiindulási javaslatok, a valódi roboton hangolandók.

| Állapotkód | Mozdulat | Szín (arc és LED) |
| :--- | :--- | :--- |
| `READY` | nincs | cián |
| `THINKING` | nincs | cián az arcon, sárga a LED-en |
| `SUCCESS` | örömtánc: kétszer ±10° gyors fordulás, majd vissza középre | zöld |
| `CONFUSED` | lassú, egyszeri ±5° ingás, majd vissza középre | cián |
| `CURIOSITY` | 2 cm előre, majd vissza | cián |
| `OBSERVING` | lassú körbenézés ±15°-ban, majd vissza középre | cián |
| `AFFECTION` | 3 cm-es odagurulás, majd lassú visszagurulás | rózsaszín |
| `WINK` | egyszeri gyors ±8° rándulás, majd vissza középre | cián |
| `SORRY` | 2 cm hátrálás, majd lassan vissza | cián |
| `ALERT` | azonnali megállás | piros |

Alvás közben (`SLEEPING`) a LED-ek halvány kéken világítanak, ahogy az arc is kék. A színek a [`face.js`](../web_ui/face.js) értékeit követik.

A LED-eknek két üzemmódja van. Automata módban (alapértelmezett, újraindításkor mindig ez) a szín az állapotkódot követi. Kézi módban a felhasználó kérésére az ágens állítja a színt (5.2), és a `behavior_node` nem színez, amíg az ágens vissza nem kapcsolja automatára.

### 5.2 Az ágens eszközei

Az eszközök a `go_to_sleep`-hez hasonló LangChain-eszközök (`@tool`) az [`agent.py`](../agent.py)-ban, és a `/cmd_motion`, illetve a `/cmd_led` topikra küldenek parancsot. Akkor használja őket, ha a felhasználó kéri, vagy a helyzet megkívánja.

| Eszköz | Hatás |
| :--- | :--- |
| `turn(fok)` | Elfordulás helyben, balra pozitív, legfeljebb ±180°. |
| `move(cm)` | Egyenes mozgás, előre pozitív, legfeljebb ±50 cm. |
| `stop()` | A futó mozdulat megszakítása. |
| `set_led(bal, jobb)` | A LED-ek kézi színe a felhasználó kérésére; kézi módba kapcsol. |
| `led_auto()` | Vissza automata LED-módba. |
| `shutdown_robot()` | A robot leállítása és kikapcsolása, csak kifejezett kérésre (6. fejezet). |
| `look_at_speaker()` | Odafordulás a beszélő felé a sztereó mikrofon iránybecslése alapján (később, a mikrofonos iránymérés után). |

### 5.3 Szabályok

* Új parancs vagy állapotkód érkezésekor a futó mozdulat megszakad, és az új indul; sor nincs, a régi elvész.
* Nyugalomban a csomópont megjegyzi az alaphelyzetet (helyzet és irány az `/odom`-ból). A mikromozdulatok ehhez képest mozognak, és ide térnek vissza; ha egy másik mikromozdulat szakítja meg őket, az új is ide tér vissza, így a robot nem vándorol el.
* Az ágens eszközei (`turn`, `move`, `stop`) után ott lesz az új alaphelyzet, ahol a mozdulat véget ért.
* A sebesség korlátozott: egyenesen legfeljebb 100 mm/s, forgásban legfeljebb 90°/s.
* Alvás közben nincs mozgás.
* A kézi vezérlés nyer. A webes joystick a `/cmd_vel_manual`, a LED-vezérlő a `/led_manual`, `/led_left_manual`, `/led_right_manual` topikra küld. A híd ezekre is feliratkozik, és ha az utolsó kézi parancs óta 5 másodpercnél kevesebb telt el, csak a kézi parancsot követi. A `behavior_node` kézi parancsra megszakítja a futó mozdulatot, és 5 másodpercig nem mozgat és nem színez.

### 5.4 Állapotsor az ágensnek

Az ágens a test állapotát egy rövid állapotsorból ismeri, amelyet az [`agent.py`](../agent.py) az `/arduino_sensors` és az `/odom` utolsó értékeiből állít össze, és minden kérdés elé ír. Ehhez nem kell külön Gemini-kör. Az állapotsor csak az aktuális kérésbe kerül, a beszélgetés emlékezetébe a sima kérdés megy, így nem halmozódik.

Példa: `[akku 7,4 V | ütköző: – | szakadék: BE 12, KE 410, JE 398, BH 402, KH 415, JH 390 | Assist: ALL | hiba: – | x 0,12 m, y 0,03 m, θ 15°]`

| Mező | Forrás | Jelentés |
| :--- | :--- | :--- |
| akku | `pwr` | Akkufeszültség V-ban. |
| ütköző | `bump` | A jelző ütköző oldala (bal, jobb), vagy `–`. |
| szakadék | `cliff` | Mind a 6 érzékelő nyers értéke (0–1023): BE, KE, JE = bal, középső, jobb első; BH, KH, JH = bal, középső, jobb hátsó. 32 alatt az érzékelő alatt nincs talaj. |
| Assist | `stat` | Motor Assist mód: OFF, BUMP, CLIFF, ALL. |
| hiba | `stat` | Motorhiba oldala, vagy `–`. |
| E-STOP aktív | `stat` | Csak aktív vészleállításnál jelenik meg. |
| x, y, θ | `/odom` | Helyzet a bridge indulása óta: x előre, y balra, θ balra pozitív. |

A mezők magyarázata a rendszerpromptba ([`robot_prompt.json`](../robot_prompt.json)) kerül; hogy mit kezd az adatokkal, azt az ágens dönti el. Becsült többlet kérésenként kb. 250 token (magyarázat kb. 150–200, állapotsor kb. 50–70).

---

## 6. Leállítás

A robotot négyféleképpen lehet leállítani; mindegyik ugyanabba a folyamatba fut, hogy a Pi rendben leálljon, mielőtt a firmware lekapcsolja a tápot.

| Indítás | Útvonal |
| :--- | :--- |
| A főkapcsoló gomb 2,3 s-os nyomva tartása | firmware → `{"cmd":"pdn","val":30000}` → arduino_bridge |
| A webes felület **KIKAPCSOLÁS** gombja (megerősítéssel) | `/system_shutdown` → arduino_bridge → `{"cmd":"pdn","val":30000}` a firmware-nek |
| Az ágens `shutdown_robot` eszköze (csak kifejezett kérésre) | mint a webes gomb |
| Alacsony akkufeszültség (tervezett, firmware TODO) | mint a főkapcsoló gomb |

Az [`arduino_bridge.py`](../minirobot_bringup/minirobot_bringup/arduino_bridge.py) mindkét irányból egyszer reagál: `SHUTDOWN` állapotot küld a `/robot_state` topikra, majd 8 másodperc múlva kiadja a `systemctl poweroff` parancsot. A 8 másodperc alatt a robot elköszön: az ágens eszköze után a saját válaszában, a gomb és a webes felület esetén az ágens egy véletlenszerűen választott búcsúmondatával (`SHUTDOWN_PHRASES` az [`agent.py`](../agent.py)-ban). A `SHUTDOWN` jelre az arc „Leállok” feliratot mutat csukott szemmel, a mikrofon elnémul, a `behavior_node` megáll.

A firmware a `pdn` után 30 másodpercig vár (a gyűrűn egy narancs LED körbejár, a motorok alszanak, a gomb hatástalan), majd kikapcsolja a tápot. A Pi a `SHUTDOWN` jeltől számítva általában 10–12 másodperc alatt áll le (a 8 másodperces várakozással együtt), de néha tovább tart, ezért nagy a tartalék. Az érték a firmware-ben és a bridge-ben is `SHUTDOWN_MS`.
