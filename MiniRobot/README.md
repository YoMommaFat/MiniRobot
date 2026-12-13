# MiniRobot – Elektronika, firmware és WiFi programozó

Ez a mappa a MiniRobot alsó szintű vezérlőjének firmware-jét tartalmazza:

| Fájl | Tartalom |
| :--- | :--- |
| [`MiniRobot.ino`](MiniRobot.ino) | FreeRTOS taskok, JSON kommunikáció, LED- és tápvezérlés |
| [`VisiBot_lib.h`](VisiBot_lib.h) / [`VisiBot_lib.cpp`](VisiBot_lib.cpp) | Lábkiosztás, LED és enkóder osztályok, `pause()`, tápvezérlés |
| [`Motor_lib.h`](Motor_lib.h) / [`Motor_lib.cpp`](Motor_lib.cpp) | DRV8801 motorvezérlők kezelése, Motor Assist |

---

## 1. Áttekintés

* **Mikrovezérlő:** ATmega2560-16AU (TQFP100), 16 MHz külső kvarc, Urboot bootloader (MegaCore).
* **Operációs rendszer:** FreeRTOS (feilipu Arduino_FreeRTOS), tick = 16 ms (watchdog).
* **Soros vonalak:**

| Port | Kódban | Sebesség | Kapcsolat | Szerep |
| :--- | :--- | :--- | :--- | :--- |
| UART0 | `Serial` | 115200 | P22 csatlakozó → USB–soros átalakító / ESP-01 (esp-link) | Programozás, debug konzol |
| USART2 | `USART` / `Serial2` | 115200 | Raspberry Pi GPIO UART (`/dev/ttyAMA0`) | JSON parancsok és telemetria |

---

## 2. Elektronika

### 2.1 Lábkiosztás (MegaCore **AVR pinout**)

**LED-ek, gomb, táp**

| Jel | Port | Arduino láb | Funkció |
| :--- | :--- | :---: | :--- |
| `L_DAT` (`RGB_LED`) | PE3 | 3 | WS2812B adatvonal (2 fedélzeti + gyűrű) |
| `LED1` | PJ5 | 57 | Sárga LED 1 (1 kΩ → GND) |
| `LED2` | PJ6 | 58 | Sárga LED 2 (1 kΩ → GND) |
| `PAR_BTN` | PC6 | 50 | Bekapcsoló gomb bemenet (a gyűrű paneljén) |
| `PAR_HLD` | PC7 | 51 | Saját táp tartása (kimenet, HIGH = bekapcsolva) |
| `P_RPI` | PL0 | 26 | Raspberry Pi táp (kimenet, HIGH = bekapcsolva) |

**Enkóderek** (külső megszakítás, INT4–INT7)

| Jel | Port | Arduino láb |
| :--- | :--- | :---: |
| `EL_A` | PE6 | 6 |
| `EL_B` | PE7 | 7 |
| `ER_A` | PE5 | 5 |
| `ER_B` | PE4 | 4 |

**Motorok** (DRV8801)

| Jel | Bal | Arduino láb | Jobb | Arduino láb | Funkció |
| :--- | :--- | :---: | :--- | :---: | :--- |
| PH | PB4 | 19 | PH4 | 12 | Irány |
| EN | PH6 | 14 | PH5 | 13 | Sebesség (PWM) |
| M1 | PB7 | 22 | PA1 | 66 | Decay mód |
| M2 | PB5 | 20 | PA3 | 64 | Decay mód |
| SL | PB6 | 21 | PA2 | 65 | Alvás (HIGH = működik) |
| FT | PH7 | 23 | PA0 | 67 | Hibajelzés (bemenet) |

**Szenzorok tápja** (FET, LOW = bekapcsolva)

| Jel | Port | Arduino láb | Szenzorok |
| :--- | :--- | :---: | :--- |
| `CF_PW` | PA6 | 61 | Első cliff |
| `CR_PW` | PL1 | 27 | Hátsó cliff |
| `BP_PW` | PA5 | 62 | Ütközők |
| `D_PW` | PA4 | 63 | Távolságmérők |

**Analóg bemenetek** (referencia: belső 2,56 V)

| Jel | Port | Arduino láb | Mérés |
| :--- | :--- | :---: | :--- |
| `CF_L` | PF1 | 70 | Cliff, bal első |
| `CF_M` | PK0 | 77 | Cliff, középső első |
| `CF_R` | PK3 | 80 | Cliff, jobb első |
| `CR_L` | PK6 | 83 | Cliff, bal hátsó |
| `CR_M` | PK7 | 84 | Cliff, középső hátsó |
| `CR_R` | PK5 | 82 | Cliff, jobb hátsó |
| `DF_L` | PK1 | 78 | Távolság, bal első |
| `DF_M` | PK2 | 79 | Távolság, középső első |
| `DF_R` | PF2 | 71 | Távolság, jobb első |
| `DB_M` | PF3 | 72 | Távolság, hátsó |
| `ML_VP` | PF0 | 69 | Bal motor áram |
| `MR_VP` | PK4 | 81 | Jobb motor áram |
| `U_BAT` | PF7 | 76 | Akkumulátor feszültség |
| `RS_OP` | PF4 | 73 | Külső tápfeszültség |
| `I_ARD` | PF6 | 75 | Arduino áram |
| `I_RPI` | PF5 | 74 | Raspberry Pi áram |

**Ütközők** (digitális)

| Jel | Port | Arduino láb |
| :--- | :--- | :---: |
| `BP_L` | PE2 | 2 |
| `BP_R` | PG5 | 85 |

### 2.2 Tápellátás

* **JP1 jumper:** a +5 V-ot az R103 (1 kΩ) és a BAS40-05 diódán keresztül a tápot tartó Q1 tranzisztorra köti. Felhelyezve a robot folyamatosan be van kapcsolva.
* **`PAR_HLD`:** a firmware induláskor HIGH-ra állítja (`mainPowerOn()`), így JP1 nélkül is tartja a tápot. LOW-ra állítva (`mainPowerOff()`) a robot kikapcsol.
* **`P_RPI`:** a Raspberry Pi tápját kapcsolja (`auxPowerOn()` / `auxPowerOff()`).
* **JP3:** a +3V3 kivezetése, innen kapja a tápot az ESP-01 programozó.

### 2.3 RGB LED-ek

* Lánc: `L_DAT` → fedélzeti LED 0 (jobb, `LED_RIGHT`) → fedélzeti LED 1 (bal, `LED_LEFT`) → P21 csatlakozó → 12 LED-es gyűrű (pixel 2–13).
* Típus: WS2812B, `NEO_GRB + NEO_KHZ800`, összesen 14 pixel (`LED_COUNT`).

### 2.4 P21 – gyűrű csatlakozó

| Láb | Jel |
| :---: | :--- |
| 1 | +5V |
| 2 | T3V3 |
| 3 | GND |
| 4 | `PAR_BTN` |
| 5 | RGB adat a gyűrű felé (DO) |
| 6 | PG4 |

**10 kΩ lehúzó ellenállás a P21 3-as (GND) és 4-es (`PAR_BTN`) lába között.** Ez tartja LOW-on a gomb bemenetét, amikor a gyűrű nincs csatlakoztatva.

### 2.5 P22 – programozó csatlakozó (UART0)

| Láb | Jel |
| :---: | :--- |
| 1 | GND |
| 2 | RX0 |
| 3 | TX0 |
| 4 | RST (közvetlenül a RESET lábra; 10 kΩ felhúzás +5 V-ra, 22 pF GND-re) |

---

## 3. Szoftver

### 3.1 Szükséges könyvtárak

| Könyvtár | Szerző | Megjegyzés |
| :--- | :--- | :--- |
| FreeRTOS | Richard Barry (karbantartó: Phillip Stevens) | `Arduino_FreeRTOS.h` |
| ArduinoJson | Benoit Blanchon | **v6.x** (a kód `StaticJsonDocument`-et használ) |
| Adafruit NeoPixel | Adafruit | `Adafruit_NeoPixel.h` |

### 3.2 Indulás (`setup()`)

1. Táp tartása (`mainPowerOn()`) és a Raspberry Pi tápja (`auxPowerOn()`).
2. ADC referencia: belső 2,56 V.
3. `Serial2` és `Serial` indítása, 115200 baud.
4. Motorlábak beállítása, motorok alvó állapotban, „slow decay low” mód.
5. A két fedélzeti RGB LED fehérben kb. 1 s alatt felfut teljes fényerőre, majd kb. 0,5 s alatt negyed fényerőre áll.
6. A taskok létrehozása, majd az ütemező indítása (`vTaskStartScheduler()`).

A `setup()`-ban csak 15 ms-nál rövidebb `delay()` használható, mert az ütemező még nem fut.

### 3.3 Taskok

| Task | Prioritás | Ütem | Feladat |
| :--- | :---: | :---: | :--- |
| `TaskBlink1` | 8 | 2 × 500 ms | A sárga LED1 villogtatása |
| `TaskReceive` | 8 | 20 ms | JSON parancsok fogadása a `Serial2`-n |
| `TaskMotor` | 6 | 100 ms | Motorok ébresztése, enkóderek jelentése (`enc`) |
| `TaskCliff` | 4 | 100 ms | 6 cliff szenzor, Motor Assist, motor PWM kiadása (`cliff`) |
| `TaskBump` | 4 | 100 ms | 2 ütköző (`bump`) |
| `TaskDist` | 4 | 500 ms | 4 távolságmérő (`dist`) |
| `TaskPwr` | 4 | 100 ms | Feszültség és áramok (`pwr`) |
| `TaskLED` | 2 | 200 ms | Gyűrű indító effekt, bekapcsoló gomb figyelése, kikapcsolás |

Késleltetés a taskokban: `pause(ms)` (`vTaskDelay`, legalább 1 tick).

### 3.4 Parancsok (Raspberry Pi → mikrovezérlő, `Serial2`)

| Parancs | Érték | Hatás |
| :--- | :--- | :--- |
| `{"cmd":"mot","val":[L,R]}` | −90 … +90 | Bal és jobb motor célsebessége |
| `{"cmd":"ledL","val":szín}` | 24 bites RGB szám | Bal fedélzeti LED színe |
| `{"cmd":"ledR","val":szín}` | 24 bites RGB szám | Jobb fedélzeti LED színe |
| `{"cmd":"pdn","val":ms}` | ms | Motorok leállítása, várakozás, majd kikapcsolás |

### 3.5 Telemetria (mikrovezérlő → Raspberry Pi, `Serial2`)

A telemetria lekérdezés nélkül, a bekapcsolástól folyamatosan megy. Minden task a saját ütemében küldi a saját üzenetét; az ütemet a `MiniRobot.ino` elején lévő `PAUSE_…` konstansok adják (ms).

| Üzenet | Érték | Ütem |
| :--- | :--- | :---: |
| `{"cmd":"enc","val":[L,R]}` | Enkóder számlálók | 100 ms |
| `{"cmd":"cliff","val":[CF_L,CF_M,CF_R,CR_L,CR_M,CR_R]}` | ADC (0–1023) | 100 ms |
| `{"cmd":"bump","val":[BP_L,BP_R]}` | 0 / 1 | 100 ms |
| `{"cmd":"dist","val":[DF_L,DF_M,DF_R,DB_M]}` | ADC (0–1023) | 500 ms |
| `{"cmd":"pwr","val":[U_BAT,RS_OP,I_ARD,I_RPI,ML_VP,MR_VP]}` | ADC (0–1023) | 100 ms |

### 3.6 Fizikai értékek számítása (ADC → mértékegység)

Analóg referencia: belső 2,56 V, 10 bites ADC (0–1023): `1 lépés = 2,56 V / 1023 ≈ 2,502 mV`.

| Mérés | `pwr` index | Kialakítás | Képlet |
| :--- | :---: | :--- | :--- |
| `U_BAT` – akkumulátor (2S LiPo) | 0 | 10 kΩ / 2 kΩ osztó (1/6) | `V = ADC × 2,56 / 1023 × 6` (max. 15,36 V) |
| `I_ARD` – Arduino áram | 2 | 0,1 Ω sönt → 1 kΩ / 1 kΩ osztó → erősítő (×10) | `A = ADC × 2,56 / 1023` (max. 2,56 A) |
| `I_RPI` – Raspberry Pi áram | 3 | mint az `I_ARD` | `A = ADC × 2,56 / 1023` |
| `ML_VP`, `MR_VP` – motoráramok | 4, 5 | 0,2 Ω sönt → DRV8801 belső erősítés (×5) | `A = ADC × 2,56 / 1023` (max. 2,56 A) |

Mindkét áramméréskor 1 A áram 1 V-ot ad az ADC bemenetén. A 2S LiPo tartománya: 6,6 V (0%) – 8,4 V (100%).

### 3.7 Debug kiírások (`Serial`, UART0)

* Induláskor minden task kiírja, hogy elindult (pl. `Motor task: running.`), a `TaskMotor` a tick hosszát is (`Time constant: 16.`).
* A `TaskReceive` minden fogadott parancsot visszaír (`cmd = mot, val = 50, 50`), hibás JSON esetén a hibát.
* Kikapcsoláskor: `Powering down now.`

### 3.8 Motor Assist

A `TaskCliff` minden ciklusban megállítja azt a motort, amelyik a szakadék felé haladna:
* előre (`> 0`): ha az első cliff szenzor értéke `CLIFF_THR` (32) alatt van,
* hátra (`< 0`): ha a hátsó cliff szenzor értéke `CLIFF_THR` alatt van.

Alapértelmezetten bekapcsolva (`setMotorAssist(true)`).

### 3.9 Kikapcsolás

Ha a `PAR_BTN` folyamatosan HIGH, vagy `pdn` parancs érkezett, a `TaskLED` 200 ms-onként egy-egy gyűrű-LED-et pirosra kapcsol. A 12. után kiírja, hogy `Powering down now.`, kb. 1 s alatt elhalványítja a LED-eket, és a `mainPowerOff()` hívással kikapcsolja a tápot. Ha a gombot közben elengedik, a folyamat megszakad.

---

## 4. Arduino IDE beállítások

### 4.1 MegaCore telepítése

*File → Preferences → Additional boards manager URLs:*
```
https://mcudude.github.io/MegaCore/package_MCUdude_MegaCore_index.json
```
Utána *Tools → Board → Boards Manager* → **MegaCore** telepítése.

### 4.2 Tools menü

| Beállítás | Érték |
| :--- | :--- |
| Board | ATmega2560 (MegaCore) |
| Baud rate | Default |
| BOD | BOD 2.7V |
| Bootloader | Yes (UART0) |
| Clock | External 16 MHz |
| EEPROM | EEPROM retained |
| JTAG pins | JTAG disabled |
| Compiler LTO | LTO enabled |
| **Pinout** | **AVR pinout** |
| Programmer | esp-link WiFi (192.168.1.10) |

### 4.3 Útvonalak szóköz nélkül (`arduino-cli.yaml`)

Ha a Windows felhasználónévben szóköz van, a MegaCore fordítása csak szóköz nélküli útvonalakkal működik. Fájl: `C:\Users\<felhasználó>\.arduinoIDE\arduino-cli.yaml`

```yaml
board_manager:
    additional_urls:
        - https://mcudude.github.io/MegaCore/package_MCUdude_MegaCore_index.json
directories:
    builtin:
        libraries: D:\GitHub\Arduino15\libraries
    data: D:\GitHub\Arduino15
    user: c:\Users\<felhasználó>\Documents\Arduino
locale: en
build_cache:
    path: D:\GitHub\arduino-build
```

---

## 5. WiFi programozó (ESP-01 + esp-link)

Az ESP-01 modul az esp-link firmware-rel a P22 soros portot teszi elérhetővé WiFi-n. Az Arduino IDE ezen keresztül tölti fel a programot, a robot debug kimenete pedig az esp-link webes konzolján olvasható.

### 5.1 Alkatrészek

| Jel | Érték | Funkció |
| :--- | :--- | :--- |
| U1 | 2×4 foglalat | ESP-01 (nem 01S) |
| J2 | 1×5 tüskesor | Csatlakozás a robothoz |
| R1 | 10 kΩ | CH_PD felhúzás |
| R2 | 10 kΩ | RST felhúzás |
| R3 | 10 kΩ | GPIO0 felhúzás |
| R4 | 470 Ω | Soros védőellenállás, ESP TX → robot RX0 |
| R5 | 1 kΩ | Feszültségosztó felső tag, robot TX0 → ESP RX |
| R6 | 1,8 kΩ | Feszültségosztó alsó tag |
| R7 | 1 kΩ | LED előtét |
| C1 | 100 nF | GPIO0 → robot RST (reset impulzus) |
| C2 | 47 µF | 3V3 pufferelés |
| D1 | LED | Kapcsolat állapotjelző (GPIO2) |

### 5.2 Bekötés

| ESP-01 láb | Kapcsolat |
| :--- | :--- |
| VCC | J2-5 → robot JP3 +3V3; C2 (47 µF) → GND |
| GND | J2-1 → P22-1 GND |
| CH_PD | R1 (10 kΩ) → +3V3 |
| RST | R2 (10 kΩ) → +3V3 |
| TX | R4 (470 Ω) → J2-2 → P22-2 RX0 |
| RX | R5 (1 kΩ) ← J2-3 ← P22-3 TX0; R6 (1,8 kΩ) → GND |
| GPIO0 | R3 (10 kΩ) → +3V3; C1 (100 nF) → J2-4 → P22-4 RST |
| GPIO2 | R7 (1 kΩ) → D1 katód; D1 anód → +3V3 |

**J2 kiosztás:** 1 GND, 2 RX0, 3 TX0, 4 RST, 5 3V3.

### 5.3 Lyukacsos lap

Felülnézet (alkatrészoldal) és tükrözött alulnézet (forrasztási oldal). Szürke: ón / csupasz huzal, színes: szigetelt huzal. Az ellenállások lábtávolsága 3 osztás (7,62 mm), a kondenzátoroké 1 osztás.

![ESP-01 programozó, lyukacsos lap](images/esp01_programozo.png)

### 5.4 Az esp-link feltöltése az ESP-01-re

* **Firmware:** esp-link v3.0.14 (jeelabs).
* **Eszköz:** Espressif `flash_download_tool` v3.8.5, *ESP8266 DownloadTool*.
* **Bekötés feltöltéshez:** USB–soros átalakító 3,3 V-on, TX ↔ RX keresztben, GPIO0 → GND (flash mód), CH_PD és RST felhúzva.

| Fájl | Cím |
| :--- | :--- |
| `boot_v1.6.bin` | `0x00000` |
| `user1.bin` | `0x01000` |
| `esp_init_data_default.bin` | `0xFC000` |
| `blank.bin` | `0xFE000` |

| Beállítás | Érték |
| :--- | :--- |
| SPI speed | 40 MHz |
| SPI mode | DIO |
| Flash size | 8 Mbit |
| Baud | 115200 |

### 5.5 Az esp-link beállítása

1. Az első indításkor az ESP saját hozzáférési pontot nyit; ehhez csatlakozva a webes felületen (`http://192.168.4.1`) kell kiválasztani a saját WiFi hálózatot.
2. **WiFi Station:** statikus IP: `192.168.1.10`.
3. **µC Console / Pin assignment:** *ESP-01* preset.

| Beállítás | Érték |
| :--- | :--- |
| Reset | gpio0 |
| ISP | disabled |
| Conn LED | gpio2 |
| Serial LED | disabled |
| Baud rate | 115200 |

Webes felület: `http://192.168.1.10/home.html`

A Conn LED folyamatosan világít, 3 másodpercenként röviden kialszik: az ESP csatlakozott a hálózathoz és IP-címet kapott.

### 5.6 A programozó felvétele az Arduino IDE-be

Fájl: `D:\GitHub\Arduino15\packages\MegaCore\hardware\avr\3.1.0\programmers.txt` – a végére:

```
esplink.name=esp-link WiFi (192.168.1.10)
esplink.protocol=urclock
esplink.program.protocol=urclock
esplink.program.tool=avrdude
esplink.program.extra_params=-Pnet:192.168.1.10:23 -b115200 -D -xstrict -xnometadata
```

Mentés után: *Tools → Reload Board Data*. A MegaCore frissítésekor a bejegyzést újra be kell írni.

### 5.7 Használat

* **Feltöltés:** *Tools → Programmer → esp-link WiFi (192.168.1.10)*, majd **Sketch → Upload Using Programmer** (**Ctrl+Shift+U**). Az esp-link a 23-as porton felismeri a programozást, és reseteli a robotot.
* Feltöltés közben az esp-link weboldala és a Serial Monitor legyen zárva.
* Sikertelen feltöltés esetén elég újra elindítani; a bootloader és a meglévő program megmarad.
* **Debug konzol:** `http://192.168.1.10/home.html` → **µC Console**, 115200 baud. A **Reset µC** gomb újraindítja a robotot.
