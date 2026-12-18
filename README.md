# MiniRobot

Kompakt, differenciálhajtású oktató-, telekonferencia- és kutatórobot platform **ROS 2**, **RobotecAI (RAI)** multimodális nagy nyelvi modell (LLM) integrációval és **FreeRTOS** alapú beágyazott mikrokontroller vezérléssel.

![MiniRobot](MiniRobotAI/documentation/images/minirobot_exterior_render.png)

---

## Mappastruktúra

* **[`MiniRobot/`](MiniRobot/)** – **Arduino Mega (ATmega2560-16AU) Firmware:**
  FreeRTOS alapú valós idejű motorvezérlés, enkóder olvasás, hardveres szakadék- és ütközésvédelem (*Motor Assist*), ADC tápellátás-felügyelet és kétirányú JSON soros kommunikáció.
  Részletes leírás (elektronika, firmware, Arduino IDE beállítások, ESP-01 WiFi programozó): [`MiniRobot/README.md`](MiniRobot/README.md)
* **[`MiniRobotAI/`](MiniRobotAI/)** – **Raspberry Pi 5 / ROS 2 & RAI Ágens Rendszer:**
  * [`agent.py`](MiniRobotAI/agent.py) – RAI + LangChain ReAct központi LLM ágens kognitív állapotvezérléssel
  * [`robot_prompt.json`](MiniRobotAI/robot_prompt.json) – A robot személyiségét és kognitív állapotkódjait meghatározó rendszer-prompt
  * [`robot_config.json`](MiniRobotAI/robot_config.json) – A beszédfelismerő (ASR), beszédszintetizátor (TTS) és WebSocket kijelző paraméterei
  * [`asr_node.py`](MiniRobotAI/asr_node.py) – Beszédfelismerés (Silero VAD + Whisper ASR) automatikus némítással beszéd közben
  * [`tts_node.py`](MiniRobotAI/tts_node.py) – Alacsony késleltetésű, memóriában futó lokális magyar beszédszintézis (Piper ONNX)
  * [`face_node.py`](MiniRobotAI/face_node.py) – WebSocket szerver a robot érzelmi/kognitív állapotainak megjelenítéséhez
  * [`minirobot_bringup/`](MiniRobotAI/minirobot_bringup/) – ROS 2 hardveres híd (`arduino_bridge.py`) a soros JSON protokoll és a ROS 2 topikok között
  * [`web_ui/`](MiniRobotAI/web_ui/) – Kombinált interaktív robotarc, valós idejű szenzor-diagnosztikai műszerfal és távirányító felület
* **[`MiniRobotNR/`](MiniRobotNR/)** – Korábbi Node-RED alapú vezérlési flow-k mentése.

---

## Dokumentáció

A részletes műszaki leírások és útmutatók a [`MiniRobotAI/documentation/`](MiniRobotAI/documentation/) mappában találhatók:

1. **[`01_installation_guide.md`](MiniRobotAI/documentation/01_installation_guide.md) – Teljes Telepítési Útmutató**
   * **I. Rész:** Általános szoftverkörnyezet (Ubuntu 24.04, ROS 2, RAI keretrendszer, `.env` API kulcsok, Piper TTS) – bármely PC-n és Raspberry Pi-n használható.
   * **II. Rész:** MiniRobot-specifikus Raspberry Pi 5 hardverbeállítások (Waveshare WM8960 Audio HAT overlay javítás, 800×480 HDMI kijelző SPI-os érintővel, GPIO UART, RDP/Samba).
2. **[`02_hardware_and_ros_architecture.md`](MiniRobotAI/documentation/02_hardware_and_ros_architecture.md) – ROS 2 Híd és Web UI Specifikáció**
   * Az `arduino_bridge.py` (ROS 2 topikok ↔ soros JSON), a kinematikai paraméterek és a Web UI kétcsatornás WebSocket architektúrája.
   * A mikrovezérlő (elektronika, firmware, JSON API, Arduino IDE, WiFi programozó) leírása: [`MiniRobot/README.md`](MiniRobot/README.md)
3. **[`03_ai_hri_and_research_background.md`](MiniRobotAI/documentation/03_ai_hri_and_research_background.md) – Elméleti Háttér, HRI Kognitív Állapotok és Kutatási Koncepció**
   * ROS 2 Embodied AI keretrendszerek összehasonlítása (RAI, ROSA, ROS-LLM, ROSGPT, TCC-IRoNL), Ekman alapérzelmek vs. HRI kognitív állapotok, valamint a VLSB (*Vision-Language-Social Behavior*) kutatási keretrendszer.
4. **[`04_daily_run_guide.md`](MiniRobotAI/documentation/04_daily_run_guide.md) – Napi Indítási és Használati Útmutató**
   * A 6 alappillér manuális indítása, illetve az egyparancsos `start_tmux.sh` háttérfolyamat-kezelés és kiosk kijelző indítása.

---

## Teendők

* **Halk háttérbeszéd és Whisper-hallucinációk** („Köszönöm, hogy megnézted”, „namaste”): hangerő-kapu a `MuteableVAD`-ban (a Silero csak a beszédszerűséget nézi, a hangerőt nem) és bizonyosság-szűrő a Groq `verbose_json` válaszának szakaszértékeivel (`no_speech_prob`, `avg_logprob`, `compression_ratio`). A küszöbökhöz előbb naplózni kell a hangerőt és a három értéket valódi kérdéseknél és háttérzajnál.
* **Válaszidő:** a `latency_log` mérés kiértékelése, utána a leglassabb lépés gyorsítása (Gemini gondolkodási szintje vagy `flash-lite`, a Piper első mondata, korai leiratozás).
* **Emléktömörítés:** a beszélgetés-előzmény rövidítése (gyorsabb és olcsóbb Gemini-kérés).
* **Odometria:** az `arduino_bridge.py` `process_odometry` függvénye üres, az `/odom` topik nincs megírva.
* **Szenzorok:** az első szakadékérzékelők 0-t mérnek (táp vagy bekötés); az ütközésérzékelő aktív szintjét (0 = lenyomva?) ellenőrizni.
* **Vészleállítás:** a műszerfal gombját a firmware `pdn` parancsára kötni (most csak egy felugró ablak).
* **Érintő kalibrálása:** grafikus kalibráló oldal a kijelzőhöz.
* **Saját szerver (később):** helyi Whisper és Gemma 4 egy 4080-as vagy DGX Spark gépen.
