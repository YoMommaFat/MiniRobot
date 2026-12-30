# MiniRobot – Teljes Telepítési Útmutató (Szoftverkörnyezet és Raspberry Pi Hardver)

Ez a dokumentum a MiniRobot telepítését írja le, két részben. Az I. rész a szoftverkörnyezet (ROS 2 Jazzy, RAI keretrendszer, Python virtuális környezet, API kulcsok, Piper TTS), ez minden gépen kell. PC-n vagy laptopon (Ubuntu 24.04) az AI ágens és a Web UI fejlesztéséhez ennyi elég. A II. rész csak a robot Raspberry Pi 5-jén kell: hangkártya (Waveshare WM8960), kijelzők és érintőképernyő, az Arduinóhoz vezető UART soros port, valamint a távoli elérés (RDP, Samba).

---

# I. RÉSZ: Általános Szoftverkörnyezet (PC, Laptop és Raspberry Pi)

**Célkörnyezet:** Ubuntu 24.04 LTS (Noble Numbat, 64-bit) és **ROS 2 Jazzy Jalisco**.

---

## 1. ROS 2 Jazzy és Függőségek Telepítése

Ha még nincs fent a gépen a ROS 2 Jazzy, telepítsd az alábbi parancsokkal:

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
echo $ROS_APT_SOURCE_VERSION
```
Az `echo` sor egy verziószámot ír ki. Utána ugyanabban a terminálban:
```bash
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-jazzy-rosbridge-suite
```
A `ros2-apt-source` csomag állítja be a ROS tárolót és az aláíró kulcsot, és egy kulcscsere esetén az `apt upgrade` frissíti.

Ellenőrzés: `source /opt/ros/jazzy/setup.bash && ros2 topic list` (kimenet: `/parameter_events` és `/rosout`).

### Python és multimédia rendszercsomagok telepítése
Az arc, a képfeldolgozás és a hangkezelés futtatásához szükséges rendszercsomagok:
```bash
sudo apt update
sudo apt install python3-venv python3-pygame python3-numpy python3-opencv ffmpeg libportaudio2 tmux chromium-browser -y
```

### Gyakori hibák teszteléskor
* **"event not found":** Ha a `/say` topikba küldesz üzenetet terminálból és felkiáltójelet használsz, tegyél elé egy visszaperjelet: `data: 'Szia\!'`.
* **Késleltetés:** A `ros2 topic pub --once` parancs 1-2 másodpercig tart, amíg felépíti a kapcsolatot. A végleges kódban (folyamatos kapcsolatnál) ez ezredmásodpercekre csökken.

---

## 2. RAI (Robot Agent Interface) Keretrendszer Telepítése

Ez a fejezet a RobotecAI által fejlesztett RAI keretrendszer telepítését írja le ROS 2 Jazzy környezethez optimalizálva, a hivatalos telepítő buktatóit (Poetry és `venv` izolációs problémák) kikerülve.

### 2.1 A Telepítési Koncepció (Miért így csináljuk?)

* **A `venv` és az Ubuntu 24.04 problémája:** A modern Ubuntu verziók biztonsági okokból tiltják a globális `pip install` használatát. Bár ezt meg lehetne kerülni a `--break-system-packages` kapcsolóval, a legtisztább megoldás egy virtuális környezet (`venv`) használata. Azonban a ROS 2 beépített Python csomagjait (pl. `rclpy`) a `venv` alapból nem látja. Ezt a `venv` létrehozásakor a `--system-site-packages` kapcsolóval kell orvosolnunk.
* **A Poetry probléma (Miért térünk el a hivatalos doksitól?):** A RAI hivatalos dokumentációja a "Developer Environment" telepítéséhez a **Poetry** nevű csomagkezelőt javasolja. Azonban a Poetry agresszíven létrehoz egy saját, 100%-ig szigetelt virtuális környezetet, amely elvágja a ROS 2 kapcsolatot. Ehelyett mi **letöltjük a forráskódot (`git clone`), de a telepítéshez a beépített `pip`-et használjuk (`pip install -e`)** a saját, jól beállított ROS-kompatibilis `venv`-ünkön belül.

### 2.2 Lépésről Lépésre Telepítés

#### 1. A virtuális környezet (`rai_venv`) létrehozása
A home könyvtárban hozzuk létre, így független marad a kód mappájától. Előtte be kell tölteni a ROS 2-t.
```bash
cd ~
source /opt/ros/jazzy/setup.bash
python3 -m venv rai_venv --system-site-packages
```

#### 2. A `venv` aktiválása
Ezt minden alkalommal ki kell adni, ha új terminált nyitsz (hacsak nem tetted be a `.bashrc`-be a 6. fejezet alapján):
```bash
source ~/rai_venv/bin/activate
```
*(Ha sikerült, a parancssor elején megjelenik a `(rai_venv)` felirat.)*

#### 3. A forráskód letöltése és telepítése (`rai-core`)
Töltsük le a RAI fejlesztői kódját és telepítsük szerkeszthető módban:
```bash
sudo apt install -y git
cd ~
git clone https://github.com/RobotecAI/rai.git
pip install -e ~/rai/src/rai_core
```

#### 4. Konfiguráció generálása
Generáljuk le a RAI alapértelmezett beállítási fájljait:
```bash
rai-config-init
```

#### 5. ROS 2 RAI interfészek telepítése
Ahhoz, hogy a RAI hivatalos üzenettípusait (`HRIMessage`) a rendszer felismerje a ROS hálózaton:
```bash
sudo apt install ros-jazzy-rai-interfaces -y
```

---

## 3. Beszédértés (ASR) – `rai_s2s` modul és függőségi hibák javítása

A mikrofonkezelés, a Whisper ASR és a VAD (hangérzékelés) a `rai_s2s` modulban található, amit külön kell telepíteni a forráskódból, továbbá a WebSocket alapú kijelzőhöz és a soros kommunikációhoz szükséges csomagokat is felrakjuk:
```bash
source ~/rai_venv/bin/activate
pip install -e "$HOME/rai/src/rai_s2s[all]"
pip install websockets pyserial faster-whisper
pip install -U brotli
```
Az `[all]` kell: a `rai_s2s` betöltéskor az összes beszédmodellt importálja (ElevenLabs, Whisper, OpenWakeWord), ezek csomagjai pedig opcionálisak. A `brotli` frissítése azért kell, mert a `venv` különben a rendszer régebbi `brotli` csomagját használja, és a Groq tömörített válaszát nem tudja kicsomagolni.

Ellenőrzés (a `rai_s2s` és a ROS üzenettípusok a `venv`-ből):
```bash
python3 -c "from rai_s2s.asr.agents.asr_agent import SpeechRecognitionAgent; from rai_s2s.asr.models import SileroVAD; from rai_s2s.asr.models.open_ai_whisper import OpenAIWhisper; from rai_s2s.sound_device import SoundDeviceConfig; print('S2S-OK')"
python3 -c "import rclpy; from nav_msgs.msg import Odometry; Odometry(); from rai_interfaces.msg import HRIMessage; HRIMessage(); print('ROS-OK')"
```

---

## 4. API Kulcsok (`.env`) és a `config.toml` beállítása

A `config.toml` fájlban **TILOS** az `api_key` paraméter megadása, mert az sémavalidációs hibát (`Pydantic ValidationError`) okoz. Ehelyett a kulcsokat környezeti változóként, a `.env` fájlból töltjük be.

1. Lépj be a projekt `MiniRobotAI` (a Pi-n `~/minirobot`) mappájába, és másold le a minta `.env.example` fájlt:
   ```bash
   cd ~/minirobot
   cp .env.example .env
   nano .env
   ```
2. Írd be a saját Google Gemini (LLM) és Groq (felhős Whisper ASR) kulcsaidat:
   ```env
   GOOGLE_API_KEY="AIzaSy..."
   OPENAI_API_KEY="gsk_..."
   OPENAI_BASE_URL="https://api.groq.com/openai/v1"
   ```
3. A `config.toml`-ben a modellt ingyenes Google AI Studio fiók esetén érdemes a gyors Flash modellre állítani:
   ```toml
   [google]
   simple_model = "gemini-3.5-flash-lite"
   complex_model = "gemini-3.8-flash"
   embeddings_model = "gemini-embedding-2"
   ```

---

## 5. Lokális TTS (Piper) Telepítése

Mivel a RAI beépített TTS-e fizetős felhőt (ElevenLabs) használ, egy saját, késleltetésmentes lokális Python csomóponttal (`tts_node.py`) váltjuk ki, amely a memóriában (RAM) tartja a magyar neurális hangmodellt.

1. Telepítsd a neurális TTS motort a `rai_venv`-be:
   ```bash
   source ~/rai_venv/bin/activate
   pip install piper-tts
   ```
2. Töltsd le a magyar nyelvi modellt (`berta` vagy `anna`) a futtatási mappába (`~/minirobot`):
   ```bash
   cd ~/minirobot
   wget https://huggingface.co/rhasspy/piper-voices/resolve/main/hu/hu_HU/berta/medium/hu_HU-berta-medium.onnx
   wget https://huggingface.co/rhasspy/piper-voices/resolve/main/hu/hu_HU/berta/medium/hu_HU-berta-medium.onnx.json
   ```
3. Teszt (a hang a 9. fejezetben beállított alapértelmezett kimeneten szól):
   ```bash
   echo "Szia, én vagyok a MiniRobot." | piper --model hu_HU-berta-medium.onnx --output_raw | aplay -D default -r 22050 -f S16_LE -t raw -c 1
   ```

---

## 6. Automatikus környezetbetöltés (`~/.bashrc`)

Ahhoz, hogy minden terminál megnyitásakor automatikusan betöltődjön a ROS 2 Jazzy és a RAI virtuális környezete (`rai_venv`), add hozzá az alábbi sorokat a `~/.bashrc` fájl legvégéhez:

```bash
# ROS 2 Jazzy és a RAI venv betöltése
source /opt/ros/jazzy/setup.bash
source ~/rai_venv/bin/activate
```
Parancssorból:
```bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'source ~/rai_venv/bin/activate' >> ~/.bashrc
```
Ellenőrzés egy új terminálban: `echo $ROS_DISTRO; which python3` (kimenet: `jazzy` és `/home/robot/rai_venv/bin/python3`).

---

# II. RÉSZ: MiniRobot Hardver-specifikus Beállítások (Raspberry Pi 5)

---

## 7. Operációs Rendszer, Távoli Elérés (RDP), Auto-login és Samba

### 7.1 Operációs Rendszer Telepítése a Pi-re
1. Használd a **Raspberry Pi Imager** szoftvert.
2. Válaszd ki az `Other general-purpose OS` -> `Ubuntu` -> `Ubuntu 24.04 LTS (64-bit)` opciót.
3. A **Beállításoknál** (fogaskerék): Gépnév: `robot`, Felhasználó: `robot`.

### 7.2 Távoli Asztal (RDP), Auto-login és Kulcstartó
Cél: a robot bekapcsolás után monitor és billentyűzet nélkül, Távoli Asztallal (RDP) azonnal elérhető legyen, működő vágólappal.

#### A. Távoli asztal bekapcsolása a Pi-n
1. A Pi grafikus felületén nyisd meg: **Settings > System > Remote Desktop > Desktop Sharing**.
2. Kapcsold be a **Desktop Sharing** és a **Remote Control** kapcsolót.
3. Ugyanitt add meg az RDP-hez használt felhasználónevet és jelszót.
4. A Pi IP-címe ezen az oldalon látszik, vagy terminálban: `hostname -I`.

#### B. Csatlakozás Windowsról
1. Indítsd el a **Remote Desktop Connection** (`mstsc`) programot, és a **Computer** mezőbe írd a Pi IP-címét.
2. **Show Options > Local Resources** fülön pipáld be a **Clipboard** mezőt. Enélkül a vágólap nem megy át, és a Pi-n szürke marad a Paste.
3. **Connect**, majd az A. pontban megadott felhasználónév és jelszó.

#### C. Auto-login bekapcsolása
Hogy újraindítás után bejelentkezés nélkül is elinduljon a grafikus felület (és vele az RDP):
1. Nyisd meg: `sudo nano /etc/gdm3/custom.conf`
2. A `[daemon]` szekcióban:
   ```ini
   AutomaticLoginEnable = true
   AutomaticLogin = robot
   ```

#### D. Kulcstartó (Keyring) felszabadítása
Az Auto-login miatt a kulcstartó lezárva marad, ami minden újraindítás után megváltoztatja/blokkolja az RDP jelszót.
1. Nyisd meg a Pi grafikus felületén: **Passwords and Keys** (Seahorse).
2. Jobb klikk a **Login** kulcstartóra -> **Change Password**.
3. Add meg a régi jelszót, az **újat pedig hagyd üresen**. Hagyd jóvá a figyelmeztetést.
4. Ezután a **Settings > System > Remote Desktop** menüben a lakat eltűnik, és a távoli elérés újraindítás után is stabil marad.

#### E. Képernyő-elsötétítés, felfüggesztés és zárolás kikapcsolása
Enélkül a Pi egy idő után elsötétíti a képernyőt vagy elalszik, és az RDP kapcsolat megszakad.
```bash
gsettings set org.gnome.desktop.session idle-delay 0
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'
gsettings set org.gnome.desktop.screensaver lock-enabled false
```
Grafikusan: **Settings > Power > Screen Blank: Never**, és ugyanott **Automatic Suspend: Off**.

### 7.3 Fájlmegosztás és Szinkronizáció (Samba)
Hogy a fejlesztői Windows PC és a Pi között ne kelljen kézzel fájlokat másolgatni, csatoljuk fel a Pi-t hálózati meghajtóként.

#### Beállítás a Pi-n:
1. Telepítés: `sudo apt update && sudo apt install samba -y`
2. Jelszó beállítása a hálózathoz: `sudo smbpasswd -a robot`
3. Tűzfal engedélyezése (ha aktív az `ufw`): `sudo ufw allow samba`
4. Konfiguráció: `sudo nano /etc/samba/smb.conf` – add hozzá a legvégéhez:
   ```ini
   [robot]
      path = /home/robot
      read only = no
      writable = yes
      force user = robot
   ```
5. Újraindítás: `sudo systemctl restart smbd`

#### Beállítás Windowson:
1. **Ez a gép** -> Jobb klikk -> **Hálózati meghajtó csatlakoztatása**.
2. Mappa: `\\Pi_IP_címe\robot` (pl. `\\192.168.1.9\robot`)
3. Felhasználó: `robot`, Jelszó: amit az `smbpasswd` parancsnál megadtál.

### 7.4 Táp és processzor-órajel
A robotban a Pi a NYÁK 5 V-os szabályzójáról (TPS54331, 3 A) kap tápot, USB PD egyeztetés nélkül. Ilyenkor a Pi induláskor figyelmeztet, hogy a táp nem tud 5 A-t, és az USB-portok együttes áramát 600 mA-re korlátozza; ez a robotnál rendben van, mert nincs rajta USB-eszköz.

A teljes rendszer indulásakor a processzor csúcsárama a 3 A-es határt is meghaladhatja, és a Pi kikapcsol. Ezért a processzor órajelét 2,4 helyett legfeljebb 1,8 GHz-re korlátozzuk; a robot feladatainál ez nem lassít érezhetően:
```bash
echo "" | sudo tee -a /boot/firmware/config.txt
echo "# CPU max. 1,8 GHz: kisebb áramcsúcsok a robot 3 A-es tápján" | sudo tee -a /boot/firmware/config.txt
echo "arm_freq=1800" | sudo tee -a /boot/firmware/config.txt
```
Újraindítás után a `cat /sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq` kimenete `1800000`.

---

## 8. Kijelzők és Érintőképernyő (800×480 HDMI + XPT2046 SPI, külső Full HD monitor)

A Pi 5 két HDMI portján két kijelző lehet:
* **Robot kijelző:** 800×480, HDMI-n; az érintés XPT2046 vezérlővel, SPI-n.
* **Külső monitor:** 1920×1080, fejlesztéshez. Az RDP mindig ennek a képét mutatja, akkor is, ha nincs bedugva.

### 8.1 Portok azonosítása
Mindkét kijelzőt bedugva:
```bash
for f in /sys/class/drm/card*-HDMI-A-*; do echo $f $(cat $f/status) $(head -1 $f/modes); done
```
A MiniRoboton:
```
/sys/class/drm/card1-HDMI-A-1 connected 800x480
/sys/class/drm/card1-HDMI-A-2 connected 1920x1080
```
Ha nálad fordítva van, a 8.2 pontban a `HDMI-A-2` helyére `HDMI-A-1` kerül.

### 8.2 Full HD kép monitor nélkül is (RDP-hez)
Az RDP a fő képernyőt (primary) mutatja. Ha a Full HD monitort kihúzod, a fő képernyő a 800×480-as kijelző lesz. Ennek elkerülésére a Full HD portot a kernel indítási paraméterében fixen bekapcsoltra és 1920×1080-ra állítjuk:
```bash
sudo cp /boot/firmware/cmdline.txt /boot/firmware/cmdline.txt.bak
sudo sed -i '1 s/$/ video=HDMI-A-2:1920x1080@60D/' /boot/firmware/cmdline.txt
cat /boot/firmware/cmdline.txt
```
A `cmdline.txt` egyetlen sor, a beállítás a sor végére kerül. Visszaállítás: `sudo cp /boot/firmware/cmdline.txt.bak /boot/firmware/cmdline.txt`

### 8.3 Fő képernyő és a robot kijelző elforgatása
1. **Settings > Displays > Primary Display:** a Full HD monitor.
2. **Apply**, majd **Keep Changes**.
3. Ha az RDP ablak nem vált át, bontsd a kapcsolatot és csatlakozz újra.
4. A kis kijelzőt kiválasztva: **Orientation: Portrait Left**, majd **Apply** és **Keep Changes**.
5. Az elrendezési képen a kis kijelző a nagy **bal** oldalán legyen, különben a kioszk a Full HD képernyőn nyílik meg.

A GNOME a beállítást a `~/.config/monitors.xml` fájlba menti, a bedugott kijelzők kombinációja szerint. Monitor nélkül a Full HD port gyártóadat nélküli **Unknown Display**, ezért ezt a kombinációt külön kell beállítani: húzd ki a Full HD monitort, csatlakozz RDP-vel, és ismételd meg a fenti lépéseket (a Primary Display ekkor az Unknown Display).

Ellenőrzés: újraindítás után húzd ki a Full HD monitort, és csatlakozz RDP-vel. A Full HD képet kell látnod, a kioszk pedig a kis kijelzőn, álló helyzetben jelenik meg.

### 8.4 Érintővezérlő
Az érintővezérlőt (XPT2046) a Linux `ads7846` drivere kezeli. Az Ubuntu `ads7846` overlay-ében az érintésjelző láb (PENIRQ) polaritása fordítva van megadva, ezért az érintések nem jutnak át. A hangkártyához hasonlóan (9. fejezet) javított overlay-t készítünk `ads7846-fixed` néven:
```bash
sudo apt install -y device-tree-compiler
cd ~
dtc -I dtb -O dts -o ads7846-fixed.dts /boot/firmware/overlays/ads7846.dtbo 2>/dev/null
sed -i 's/pendown-gpio = <0xffffffff 0xff 0x00>;/pendown-gpio = <0xffffffff 0xff 0x01>;/' ads7846-fixed.dts
grep pendown-gpio ads7846-fixed.dts
dtc -I dts -O dtb -o ads7846-fixed.dtbo ads7846-fixed.dts 2>/dev/null
sudo cp ads7846-fixed.dtbo /boot/firmware/overlays/
```
A `grep` kimenete `0x01>;`-re kell, hogy végződjön.

A `/boot/firmware/config.txt` végére (`sudo nano /boot/firmware/config.txt`):
```ini
# Érintőképernyő (XPT2046 az SPI buszon)
dtparam=spi=on
dtoverlay=ads7846-fixed,cs=1,penirq=25,penirq_pull=2,speed=50000,xohms=100
dtparam=xmin=200,xmax=3900,ymin=200,ymax=3900
```
A `config.txt` egy sora legfeljebb 100 karakter lehet, ezért vannak a tartományértékek külön `dtparam` sorban. Újraindítás után érintés nélkül a megszakításszámláló nem nő:
```bash
grep -i ads7846 /proc/interrupts; sleep 5; grep -i ads7846 /proc/interrupts
```
Érintéskor a `sudo evtest` (az `ADS7846 Touchscreen` eszközt választva) folyamatos `ABS_X`/`ABS_Y` mintákat mutat.

### 8.5 Az érintés hozzárendelése a robot kijelzőhöz
Két monitornál a GNOME nem tudja, melyikhez tartozik az érintő, ezt meg kell adni. A kijelzők azonosítói (csatlakozó, gyártó, típus, sorozatszám):
```bash
gdbus call --session --dest org.gnome.Mutter.DisplayConfig --object-path /org/gnome/Mutter/DisplayConfig --method org.gnome.Mutter.DisplayConfig.GetCurrentState | grep -o "('HDMI-[0-9]', '[^']*', '[^']*', '[^']*')"
```
A `HDMI-1` sor a robot kijelzője. Az érintő (azonosítója `0000:1ea6`) hozzárendelése, a sor három utolsó értékével:
```bash
gsettings set org.gnome.desktop.peripherals.touchscreen:/org/gnome/desktop/peripherals/touchscreens/0000:1ea6/ output "['<gyártó>', '<típus>', '<sorozatszám>']"
```
Ellenőrzés: a válasz a robot kijelzőjének helye és mérete, pl. `((1920, 0, 480, 800),)`.
```bash
gdbus call --session --dest org.gnome.Mutter.InputMapping --object-path /org/gnome/Mutter/InputMapping --method org.gnome.Mutter.InputMapping.GetDeviceMapping /dev/input/event5
```
Kijelzőcsere után a beállítást az új kijelző azonosítóival meg kell ismételni. Az elforgatást (8.3) a GNOME az érintésre is alkalmazza.

### 8.6 Felcserélt érintéstengelyek
Ha az érintés a bal felső és a jobb alsó sarokban jó, máshol viszont az átlóra tükrözve jelenik meg, az érintés tengelyei fel vannak cserélve. Ezt a libinput javítja, még a GNOME elforgatása előtt:
```bash
echo 'ENV{ID_INPUT_TOUCHSCREEN}=="1", ENV{LIBINPUT_CALIBRATION_MATRIX}="0 -1 1 -1 0 1"' | sudo tee /etc/udev/rules.d/99-touchscreen.rules
sudo reboot
```
Ellenőrzés: a `sudo libinput list-devices | grep -A14 ADS7846 | grep Calibration` a fenti számokat mutatja. Ha a tengelyek rendben vannak, a szabály nem kell (`sudo rm /etc/udev/rules.d/99-touchscreen.rules`).

### 8.7 Kipróbált kijelzők
| Azonosító (gyártó, típus, sorozatszám) | Tengelycsere (8.6) |
| :--- | :--- |
| `DWE`, `HDMI`, `0` | kell |
| `MPI`, `MPI5008`, `B3432845` | nem kell |

---

## 9. Waveshare WM8960 Audio HAT Hangkártya

Az Ubuntu saját WM8960 driverét használjuk. A gyári `wm8960-soundcard` overlay-ben az MCLK órajel nem a kodek csomópontján van megadva, ezért javított overlay-t készítünk `wm8960-fixed` néven (így egy Ubuntu-frissítés nem írja felül).

### 9.0 Bekötés
A HAT nem ül közvetlenül a Pi-n, mert a tüskesort a kijelző foglalja; kb. 18 cm-es vezetékeken csatlakozik. A HAT oldalán egy szalagkábel csatlakozója van, amelyből csak a szükséges erek maradnak meg (2, 3, 4, 5, 9, 12, 14, 20, 25, 30, 34, 35, 38, 39, 40), a Pi oldalán az erek a tüskékre vannak forrasztva. Minden jelvezeték egy saját, vele együtt sodort GND-érrel fut, így a jel visszatérő árama mellette folyik, a két lap földje pedig sok párhuzamos éren kapcsolódik. Az ereket egy kötegben kell tartani. A soros port vezetékei (sárga) nem a HAT-hez mennek, lásd a [10. fejezetet](#10-soros-port-uart-az-arduinóhoz).

![WM8960 Audio HAT bekötése](images/minirobot_audio_hat_wiring.png)

| Jel | Pi tüske | Sodrott GND |
|---|---|---|
| SDA | 3 | 9 |
| SCL | 5 | 14 |
| BCLK | 12 | 20 |
| LRCLK | 35 | 30 |
| ADCDAT | 38 | 34 |
| DACDAT | 40 | 39 |
| 5V | 2 (a HAT 2-es és 4-es ere) | – |
| GND | 25 | – |

A HAT és a Pi tüskeszáma minden érnél azonos, kivéve a HAT 4-es erét, amely a Pi 2-es tüskéjére megy. A 3,3 V-ot a HAT a saját stabilizátorával állítja elő, ezt nem kell bekötni.

Ha a hang elnémul vagy a mikrofon nem működik, áramtalanítás előtt mentsd el az `i2cdetect -y 1` és a `dmesg | grep -i -e wm8960 -e i2c` kimenetét.

### 9.1 Javított overlay készítése
```bash
sudo apt install -y device-tree-compiler
dtc -I dtb -O dts /boot/firmware/overlays/wm8960-soundcard.dtbo -o ~/wm8960.dts 2>/dev/null
python3 - <<'EOF'
import os
h=os.path.expanduser('~')
s=open(h+'/wm8960.dts').read()
i=s.find(';',s.find('DVDD-supply'))+1
s=s[:i]+' clocks = <0x02>; clock-names = "mclk";'+s[i:]
j=s.find('{',s.find('__local_fixups__'))+1
s=s[:j]+' fragment@2 { __overlay__ { wm8960 { clocks = <0x00>; }; }; };'+s[j:]
open(h+'/wm8960-fixed.dts','w').write(s)
print('OK')
EOF
dtc -I dts -O dtb -o ~/wm8960-fixed.dtbo ~/wm8960-fixed.dts 2>/dev/null && echo DTBO-OK
sudo cp ~/wm8960-fixed.dtbo /boot/firmware/overlays/
```
A kimenetben `OK` és `DTBO-OK` kell, hogy legyen.

### 9.2 Boot konfiguráció
A `/boot/firmware/config.txt` végére (`sudo nano /boot/firmware/config.txt`):
```ini
dtparam=i2c_arm=on
dtparam=i2s=on
dtoverlay=wm8960-fixed
dtparam=audio=off
```
Utána: `sudo reboot`

Ellenőrzés:
```bash
aplay -l
sudo dmesg | grep -c "No MCLK"
```
Az `aplay -l` listájában szerepel a `wm8960soundcard`, a második parancs eredménye `0`.

### 9.3 Alapértelmezett hangkimenet
```bash
wpctl status
```
Az **Audio > Sinks** listában a WM8960 a nem HDMI-s **Built-in Audio Stereo**. A sor elején lévő számmal (a MiniRoboton `87`):
```bash
wpctl inspect 87 | grep -i node.name
wpctl set-default 87
wpctl set-volume 87 1.0
```
Az első parancs kimenetében szerepelnie kell a `wm8960` szónak.

### 9.4 Keverő és hangerő
```bash
amixer -c wm8960soundcard sset 'Left Output Mixer PCM' on
amixer -c wm8960soundcard sset 'Right Output Mixer PCM' on
amixer -c wm8960soundcard sset 'Playback' 100%
amixer -c wm8960soundcard sset 'Speaker' 80%
amixer -c wm8960soundcard sset 'Headphone' 80%
speaker-test -c 2 -t wav -l 1
```
Ha halk, a hangszóró-erősítő fokozatosan emelhető: `amixer -c wm8960soundcard sset 'Speaker' 100%`, `'Speaker AC' 3`, `'Speaker DC' 3`.

A mikrofon erősítésének nagyobb része a lánc elején, a bemeneti boostban van: boost +20 dB, analóg PGA (`Capture`) +12,75 dB, digitális (`ADC PCM`) +12,5 dB, összesen kb. +45 dB. Így kisebb az alapzaj, mint a PGA maximumán, és hangos, közeli beszédnél sem torzít. A szinteket a [`mic_test.py`](../mic_test.py) szkript méri.
```bash
amixer -c wm8960soundcard cset name='Left Input Boost Mixer LINPUT1 Volume' 2
amixer -c wm8960soundcard cset name='Right Input Boost Mixer RINPUT1 Volume' 2
amixer -c wm8960soundcard cset name='Capture Volume' 40,40
amixer -c wm8960soundcard cset name='ADC PCM Capture Volume' 220,220
```
A PipeWire a `Capture` értékét a rendszer hangbeállításainak mikrofoncsúszkájából is visszaállíthatja; újraindítás után az `amixer -c wm8960soundcard sget Capture` kimenetében 40-nek kell lennie.

Mentés, hogy újraindítás után is megmaradjon:
```bash
sudo alsactl store
```

---

## 10. Soros Port (UART) az Arduinóhoz

A mikrovezérlő `USART2` portja a Raspberry Pi **GPIO 14 (TXD, 8-as tüske)** és **GPIO 15 (RXD, 10-es tüske)** lábaira van kötve (GND: 6-os, 5V: 4-es tüske), Linux alatt ez a `/dev/ttyAMA0`. Ezen megy a JSON kommunikáció: a Pi parancsokat küld (motor, LED), az Arduino folyamatosan küldi a szenzoradatokat.

1. **UART bekapcsolása.** A port alapból ki van kapcsolva. A `/boot/firmware/config.txt` végére (`sudo nano /boot/firmware/config.txt`) írd be:
   ```ini
   enable_uart=1
   ```
2. **Jogosultság.** A `/dev/ttyAMA0`-t csak a `root` és a `dialout` csoport használhatja. Add hozzá a `robot` felhasználót, majd indítsd újra a gépet (ez az 1. lépést is érvényesíti):
   ```bash
   sudo usermod -aG dialout $USER
   sudo reboot
   ```
3. **Teszt.** Pi → Arduino: a robot bal fedélzeti LED-je pirosra vált.
   ```bash
   stty -F /dev/ttyAMA0 115200 raw -echo
   echo '{"cmd":"ledL","val":16711680}' > /dev/ttyAMA0
   ```
   Arduino → Pi: 100 ms-onként jönnek az `enc`, `cliff`, `bump` és `pwr` sorok.
   ```bash
   timeout 3 cat /dev/ttyAMA0
   ```

---

## 11. Asztali ikonok (Start, Stop, Update, Display)

Négy ikon a robot indításához, leállításához, a kód frissítéséhez és a kijelző megnyitásához a nagy monitoron. Másold be egyben:
```bash
mkdir -p ~/.local/share/applications
cat > ~/minirobot-update.sh <<'EOF'
cd ~/MiniRobot && git checkout -- . && git pull
read -p "Press Enter to close..."
EOF
cat > ~/.local/share/applications/minirobot-start.desktop <<'EOF'
[Desktop Entry]
Type=Application
Name=MiniRobot Start
Exec=bash /home/robot/minirobot/start_tmux.sh
Icon=media-playback-start
Terminal=true
EOF
cat > ~/.local/share/applications/minirobot-stop.desktop <<'EOF'
[Desktop Entry]
Type=Application
Name=MiniRobot Stop
Exec=sh -c "tmux kill-session -t minirobot; pkill -f minirobot-face"
Icon=media-playback-stop
Terminal=false
EOF
cat > ~/.local/share/applications/minirobot-update.desktop <<'EOF'
[Desktop Entry]
Type=Application
Name=MiniRobot Update
Exec=bash /home/robot/minirobot-update.sh
Icon=media-record
Terminal=true
EOF
cat > ~/.local/share/applications/minirobot-display.desktop <<'EOF'
[Desktop Entry]
Type=Application
Name=MiniRobot Display
Exec=chromium-browser --user-data-dir=/home/robot/snap/chromium/common/minirobot-face-window --app=file:///home/robot/minirobot/web_ui/index.html --window-position=100,100 --window-size=568,911
Icon=video-display
Terminal=false
EOF
```
A **Display** ikon a robot kijelzőjének oldalát a Full HD monitoron, 480×800-as ablakban nyitja meg, a robot kijelzőjével egy időben is. A `--window-size` a címsort, a keretet és az árnyékot is tartalmazza, ezért nagyobb 480×800-nál. Külön Chromium-profilt használ, különben egy már futó kioszk elnyelné a kapcsolókat. A profil neve `minirobot-face`-szel kezdődik, így a **Stop** ezt az ablakot is bezárja.
Kitűzés a bal oldali sávra: **Show Apps**, keresés: `MiniRobot`, az ikonon jobb gomb, **Pin to Dash**. Frissítés után a robotot a **Stop**, majd a **Start** ikonnal kell újraindítani.
