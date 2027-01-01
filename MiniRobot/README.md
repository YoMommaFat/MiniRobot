# MiniRobot – Elektronika, firmware és WiFi programozó

Ez a mappa a MiniRobot alsó szintű vezérlőjének firmware-jét tartalmazza:

| Fájl | Tartalom |
| :--- | :--- |
| [`MiniRobot.ino`](MiniRobot.ino) | FreeRTOS taskok, JSON kommunikáció, LED- és tápvezérlés |
| [`hal.h`](hal.h) / [`hal.cpp`](hal.cpp) | Lábkiosztás, LED osztály, `pause()`, tápvezérlés, FreeRTOS hibakezelők |
| [`motor.h`](motor.h) / [`motor.cpp`](motor.cpp) | Hajtás: DRV8801 motorvezérlők (irány, PWM, decay mód, alvás) és kerékenkóderek |
| [`upload.bat`](upload.bat) | Feltöltés az esp-linken, sikertelen kísérletnél újrapróbálva |

---

## 1. Áttekintés

* **Mikrovezérlő:** ATmega2560-16AU (TQFP100), 16 MHz külső kvarc, Urboot bootloader (MegaCore).
* **Operációs rendszer:** FreeRTOS (feilipu Arduino_FreeRTOS), tick = 16 ms (watchdog).
* **Soros vonalak:**

| Port | Kódban | Sebesség | Kapcsolat | Szerep |
| :--- | :--- | :--- | :--- | :--- |
| UART0 | `Serial` | 115200 | P22 csatlakozó → USB–soros átalakító / ESP-01 (esp-link) | Programozás, debug konzol |
| USART2 | `PI_SERIAL` / `Serial2` | 115200 | Raspberry Pi GPIO UART (`/dev/ttyAMA0`) | JSON parancsok és telemetria |

---

## 2. Elektronika

### 2.1 Lábkiosztás (MegaCore **AVR pinout**)

**LED-ek, gomb, táp**

| Jel | Port | Pin | Funkció |
| :--- | :--- | :---: | :--- |
| `L_DAT` | PE3 | 3 | WS2812B adatvonal (2 fedélzeti + gyűrű) |
| `LED1` | PJ5 | 57 | Sárga LED 1 (1 kΩ → GND) |
| `LED2` | PJ6 | 58 | Sárga LED 2 (1 kΩ → GND) |
| `PAR_BTN` | PC6 | 50 | Bekapcsoló gomb bemenet (a gyűrű paneljén) |
| `PAR_HLD` | PC7 | 51 | Saját táp tartása (kimenet, HIGH = bekapcsolva) |
| `P_RPI` | PL0 | 26 | Raspberry Pi táp (kimenet, HIGH = bekapcsolva) |

**Motorok és enkóderek** (DRV8801)

| Jel | Bal | Pin | Jobb | Pin | Funkció |
| :--- | :--- | :---: | :--- | :---: | :--- |
| PH | PB4 | 19 | PH4 | 12 | Irány |
| EN | PH6 | 14 | PH5 | 13 | Sebesség (PWM) |
| M1 | PB7 | 22 | PA1 | 66 | Decay mód |
| M2 | PB5 | 20 | PA3 | 64 | Decay mód |
| SL | PB6 | 21 | PA2 | 65 | Alvás (HIGH = működik) |
| FT | PH7 | 23 | PA0 | 67 | Hibajelzés (nyitott drain, belső felhúzás; LOW = hiba) |
| EA | PE6 | 6 | PE5 | 5 | Enkóder A (`EL_A`, `ER_A`; INT6, INT5) |
| EB | PE7 | 7 | PE4 | 4 | Enkóder B (`EL_B`, `ER_B`; INT7, INT4); mindkét csatorna mindkét éle megszakítást kér (4x dekódolás) |

**Szenzorok tápja** (FET, LOW = bekapcsolva)

| Jel | Port | Pin | Szenzorok |
| :--- | :--- | :---: | :--- |
| `CF_PW` | PA6 | 61 | Első cliff |
| `CR_PW` | PL1 | 27 | Hátsó cliff |
| `BP_PW` | PA5 | 62 | Ütközők |
| `D_PW` | PA4 | 63 | Távolságmérők |

**Analóg bemenetek** (referencia: belső 2,56 V)

| Jel | Port | Pin | Mérés |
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
| `RS_OP` | PF4 | 73 | Külső feszültség |
| `I_ARD` | PF6 | 75 | Arduino áram |
| `I_RPI` | PF5 | 74 | Raspberry Pi áram |

**Ütközők** (digitális)

| Jel | Port | Pin |
| :--- | :--- | :---: |
| `BP_L` | PE2 | 2 |
| `BP_R` | PG5 | 85 |

### 2.2 Tápellátás

* **JP1 jumper:** a +5 V-ot az R103 (1 kΩ) és a BAS40-05 diódán keresztül a tápot tartó Q1 tranzisztorra köti. Felhelyezve a robot folyamatosan be van kapcsolva.
* **`PAR_HLD`:** a firmware induláskor HIGH-ra állítja (`mainPowerOn()`), így JP1 nélkül is tartja a tápot. LOW-ra állítva (`mainPowerOff()`) a robot kikapcsol.
* **`P_RPI`:** a Raspberry Pi tápját kapcsolja (`auxPowerOn()` / `auxPowerOff()`).
* **JP3:** a +3V3 kivezetése, innen kapja a tápot az ESP-01 programozó.

### 2.3 RGB LED-ek

* Lánc: `L_DAT` → fedélzeti LED 0 (jobb, `LED_RIGHT`) → fedélzeti LED 1 (bal, `LED_LEFT`) → P21 csatlakozó → 12 LED-es gyűrű (pixel 2–13, `LED_RING_FIRST`, `LED_RING`).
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
| FreeRTOS | Richard Barry (karbantartó: Phillip Stevens) | `Arduino_FreeRTOS.h`, jelenleg a 11.3.3-0 verzió van használatban |
| ArduinoJson | Benoit Blanchon | **v6.x** (a kód `StaticJsonDocument`-et használ) |
| Adafruit NeoPixel | Adafruit | `Adafruit_NeoPixel.h` |

### 3.2 Indulás (`setup()`)

1. `halBegin()`: táp tartása (`mainPowerOn()`), a Raspberry Pi tápja (`auxPowerOn()`), ADC referencia (belső 2,56 V), a szenzorcsoportok tápja (cliff, ütköző, távolság).
2. `Serial2` és `Serial` indítása, 115200 baud.
3. Motorlábak beállítása, motorok alvó állapotban, „slow decay low” mód; a LED-ek és az enkóderek indítása (`begin()`).
4. A két fedélzeti RGB LED fehérben kb. 1 s alatt felfut teljes fényerőre, majd kb. 0,5 s alatt negyed fényerőre áll.
5. A taskok létrehozása, majd az ütemező indítása (`vTaskStartScheduler()`).

A `setup()`-ban csak 15 ms-nál rövidebb `delay()` használható, mert az ütemező még nem fut.

### 3.3 Taskok

| Task | Prioritás | Ütem | Stack | Feladat |
| :--- | :---: | :---: | :---: | :--- |
| `TaskSensors` | 2 | 96 ms | 512 | Az összes szenzor (16 ADC-csatorna, 2 ütköző, motorhiba-jelek); egyedül ez használja az ADC-t, a soros portra nem ír. A prioritása a `TaskMotor` alatt van, hogy a kb. 1,7 ms-os ADC-olvasás ne késleltesse az enkóderek kiolvasását |
| `TaskMotor` | 3 | 16 ms | 512 | Motorok ébresztése; a Pi parancsa Motor Assisttal (3.8) és az akkuhoz igazított kitöltéssel; rámpa a célsebességen (`RAMP_STEP` = 24 mm/s tickenként, 0 → 250 mm/s kb. 190 ms alatt), 0 parancsnál (megállás, cliff, időtúllépés) rámpa nélkül fékez, gurulás közbeni új parancsnál a rámpa a mért sebességről indul; kerékenkénti sebességszabályozás motorfeszültségben (mV), kitöltéssé az akkufeszültség alapján alakítva: előrecsatolás (200 mV holtsáv + 6 V / 315 mm/s) + közös PI, az integrál csak a rámpa végén számol; a sebesség az utolsó 4 periódus enkóderimpulzusaiból, a valódi eltelt idővel (`micros()`), mert a FreeRTOS tick a watchdog oszcillátoráról jár, és nálunk kb. 18,3 ms, nem 16; motor PWM kiadása |
| `TaskReceive` | 3 | 16 ms | 512 | JSON parancsok fogadása a `Serial2`-n, csak a gyűrű indító effektje után (a LED-frissítés közben érkező bájtok elvesznének; az addig jött adatot eldobja); minden hibátlan parancsnál 48 ms-ra felvillantja a LED2-t |
| `TaskTelemetry` | 2 | 96 ms | 512 | Az összes telemetria küldése (`enc`, `cliff`, `bump`, `dist`, `pwr`); egyedül ez ír a `Serial2`-re |
| `TaskPower` | 1 | 96 ms | 512 | Gyűrű indító effekt, bekapcsoló gomb figyelése, leállítás és kikapcsolás (3.9), az E-STOP piros gyűrűje (3.11) |
| `TaskBlink` | 1 | 496 ms | 192 | A sárga LED1 váltogatása (debug: ha villog, az ütemező fut) |

A prioritás 1–3 lehet: a feilipu FreeRTOS-ban `configMAX_PRIORITIES` = 4 (a 0 az üresjárati task-é), és a 3-nál nagyobb értéket a FreeRTOS hibaüzenet nélkül 3-ra vágja. A biztonsági funkció és a parancsfogadás a legfelső szinten fut, a telemetria alattuk, a kikapcsolás és a villogó a legalsón. Az ütemek a 16 ms-os tick többszörösei. A stackméretek becsültek, bő tartalékkal; a taskváltás és az interruptok is a futó task stackjét használják.

Késleltetés a taskokban: `pause(ms)` (`vTaskDelay`, lefelé kerekítve tickre, legalább 1 tick).

A taskok közös adatai védettek: a motorparancsot a `setMotorCmd()` / `getMotorCmd()` együtt írja és olvassa, a `sensorVal` tömböt a `TaskSensors` egyben írja, a `TaskMotor` és a telemetria egyben másolja ki, mindezt `ATOMIC_BLOCK`-ban; az enkóder-számlálót a `getCnt()` interrupt nélkül olvassa ki; az ADC-t csak a `TaskSensors` használja.

### 3.4 Parancsok (Raspberry Pi → mikrovezérlő, `Serial2`)

| Parancs | Érték | Hatás |
| :--- | :--- | :--- |
| `{"cmd":"mot","val":[L,R]}` | −250 … +250 mm/s | Bal és jobb kerék célsebessége; a `TaskMotor` szabályozza az enkóderek alapján. A kitöltés felső korlátja `MOTOR_MV` (6 V) a motoron, a mért akkufeszültséghez igazítva (teli akkun kb. 71%); ha a mérés 6 V alatti (érzékelőhiba), a motorok állnak. PWM: 31,4 kHz (a `motorInit()` állítja a Timer2 és Timer4 előosztóját 1-re) |
| `{"cmd":"led","val":szín}` | 24 bites RGB szám | Mindkét fedélzeti LED színe, egy frissítéssel |
| `{"cmd":"ledL","val":szín}` | 24 bites RGB szám | Bal fedélzeti LED színe |
| `{"cmd":"ledR","val":szín}` | 24 bites RGB szám | Jobb fedélzeti LED színe |
| `{"cmd":"assist","val":mód}` | 0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL | Motor Assist mód (3.8) |
| `{"cmd":"estop","val":0/1}` | 1 = aktív, 0 = feloldás | E-STOP: a motorok állnak, és a gyűrű piros, amíg fel nem oldják (3.11) |
| `{"cmd":"pdn","val":ms}` | ms (másodpercre kerekítve, 1–255 s) | A Pi leáll: a motorok alszanak, és ms múlva kikapcsolás (3.9) |

Ha 500 ms-ig (`MOT_TIMEOUT`) nem érkezik `mot` parancs, a motorok megállnak; a bridge ezért 200 ms-onként újraküldi az utolsót. Új `mot` parancsra a motorok azonnal újra mennek.

Minden parancs egy sor, `\n`-nel lezárva. A `TaskReceive` várakozás nélkül gyűjti a beérkezett bájtokat, és csak a teljes sort értelmezi; a hibás vagy 80 karakternél hosszabb sort eldobja.

### 3.5 Telemetria (mikrovezérlő → Raspberry Pi, `Serial2`)

A telemetria lekérdezés nélkül, a bekapcsolástól folyamatosan megy. Minden üzenetet a `TaskTelemetry` küld, `PAUSE_TELEMETRY` (96 ms) ütemben; a szenzorértékeket a `TaskSensors` legutóbbi méréséből veszi.

| Üzenet | Érték | Ütem |
| :--- | :--- | :---: |
| `{"cmd":"enc","val":[L,R]}` | Enkóder számlálók (4x dekódolás: 2772 impulzus / kerékfordulat, előre pozitív) | 96 ms |
| `{"cmd":"cliff","val":[CF_L,CF_M,CF_R,CR_L,CR_M,CR_R]}` | ADC (0–1023) | 96 ms |
| `{"cmd":"bump","val":[BP_L,BP_R]}` | 0 / 1 | 96 ms |
| `{"cmd":"dist","val":[DF_L,DF_M,DF_R,DB_M]}` | ADC (0–1023) | 96 ms |
| `{"cmd":"pwr","val":[U_BAT,RS_OP,I_ARD,I_RPI,ML_VP,MR_VP]}` | ADC (0–1023) | 96 ms |
| `{"cmd":"stat","val":[assist,fault,estop]}` | Motor Assist mód (0–3); motorhiba: 0. bit bal, 1. bit jobb (`ML_FT`, `MR_FT` LOW); E-STOP (0/1) | 96 ms |
| `{"cmd":"pdn","val":ms}` | A gombbal indított leállítás: a Pi álljon le, a firmware ms múlva kikapcsol (3.9) | 96 ms, a kikapcsolásig |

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

* Induláskor minden task kiírja, hogy elindult (pl. `Telemetry task: running.`), a gyűrű indító effektje után pedig `System ready.` jelzi, hogy a robot parancsot fogad.
* A `TaskReceive` a fogadott parancsokat visszaírja (pl. `cmd = ledL, val = 16711680`), a `mot` kivételével, mert az másodpercenként akár 20-szor jön; hibás JSON esetén a hibát.
* Kikapcsoláskor: `Powering down now.`
* Végzetes hibánál: `FATAL: stack overflow in task <név>` vagy `FATAL: out of memory` (lásd 3.10).

**Hangolási tesztek.** Az esp-link konzolján (**Console entry**) egy betűvel indíthatók, a sebességszabályozó beállításához. Teszt közben a Pi motorparancsa és a Motor Assist nem érvényes, a cliff sem állítja meg a robotot, ezért felemelt kerekekkel vagy szabad helyen kell futtatni. Bármely más billentyű leállítja a tesztet.
* `o` – nyílt hurok, szabályozó nélkül (kb. 30 s): mindkét motorra 0,3, 0,5, 0,7, 1, 1,5, 2, 3, 4, 5, 6 V-nak megfelelő kitöltés egyenként 1 s-ig, utána 0,5 s fékezés, előbb előre, majd hátra. Kiírja 16 ms-onként: `ms,duty,ticksL,ticksR` (a két kerék enkóderimpulzusai az adott 16 ms alatt). Ebből jön az előrecsatolás (kitöltés–sebesség), a holtsáv és az időállandó.
* `c` – zárt hurok, a valódi rámpával és szabályozóval (kb. 11 s): célsebességek egyenként 1 s-ig: 20, 50, 100, 250, 0, 100, −100, 0, −250, 250, 0 mm/s. Kiírja 16 ms-onként: `ms,targetL,targetR,speedL,speedR,dutyL,dutyR`. Ebből látszik a túllövés és a beállási idő.
* Az `ms` oszlop mindkét tesztnél a `millis()` szerinti idő a teszt indulásától (kristályról jár, a FreeRTOS tick a watchdog pontatlanabb oszcillátoráról).

A teszt elején a fejléc megadja a 6 V-hoz tartozó kitöltést (ebből az akkufeszültség), a végén `TUNE end` áll.

### 3.8 Motor Assist

A `TaskMotor` minden ciklusban (16 ms) a Pi utolsó motorparancsából (`L`, `R`) és a `TaskSensors` legutóbbi méréséből kiszámolja, mit adjon ki a motorokra. A tárolt parancsot nem írja át: ha az akadály vagy a szakadék eltűnik, a Pi utolsó parancsa újra érvényes.

1. **Ütköző** (bármelyik jelez, `BUMP_ACTIVE`): a robot nem haladhat előre, de helyben foroghat, mert kerek. Ha `L + R > 0`, mindkét kerékből levonja az átlagukat; a különbségük, vagyis a forgás megmarad. Például 30, 70 (előre-balra ív) helyett −20, 20 (helyben balra fordul).
2. **Cliff**, kerekenként (`CLIFF_THR` = 32 alatt szakadék): a kerék messzebb van a középponttól, mint az érzékelő, ezért a perem oldalán lévő kerék forgás közben sem mozdulhat a perem felé.
   * a bal kerék nem mehet előre, ha a bal vagy a középső első érzékelő szakadékot lát; a jobb ugyanígy a jobb vagy a középső első érzékelővel,
   * hátra ugyanígy a hátsó érzékelőkkel.

A mód az `assist` paranccsal állítható: 0 = OFF, 1 = BUMP (csak ütköző), 2 = CLIFF (csak cliff), 3 = ALL. Bekapcsoláskor OFF. Az érvényes módot a `stat` üzenet jelenti.

### 3.9 Kikapcsolás

Amíg a `PAR_BTN` HIGH, a `TaskPower` minden második periódusában (192 ms-onként) egy-egy gyűrű-LED-et pirosra kapcsol; ha a gombot a 12. előtt elengedik, a folyamat megszakad. A 12. után (2,3 s) indul a leállítás, és a `TaskTelemetry` a kikapcsolásig `{"cmd":"pdn","val":30000}` üzenetet küld, amelyre a bridge leállítja a Pi-t. A Pi felől indított leállításnál (AI eszköz, webes gomb) a bridge küld `pdn` parancsot, és a firmware ugyanígy jár el.

Leállítás közben a motorok alszanak, a gyűrűn egy narancs LED 96 ms-onként lép körbe, a gomb hatástalan. A határidő (`SHUTDOWN_MS` = 30 s a gombnál, a `pdn` értéke a Pi felől) lejártakor a firmware kiírja, hogy `Powering down now.`, kikapcsolja az összes LED-et, és a `mainPowerOff()` hívással kikapcsolja a tápot. A teljes folyamat a Pi oldalán: [MiniRobotAI hardver és ROS architektúra, 6. fejezet](../MiniRobotAI/documentation/02_hardware_and_ros_architecture.md).

### 3.10 Hibakezelés

A FreeRTOS stack-túlcsordulásnál és sikertelen memóriafoglalásnál hibakezelőt hív. A könyvtár alapértelmezett kezelője az Arduino Mega LED-jét (PB7) villogtatná, ami ezen a nyákon a bal motor `M1` lába, miközben a motorok tovább mennének. A `hal.cpp` saját kezelői ezért először leállítják a motorokat (PWM 0, alvás), kiírják a hibát a debug konzolra, majd a LED1 villog: stack-túlcsordulásnál gyorsan (100 ms), memóriahiánynál lassan (1 s). Ezután a program áll, újraindítani a táp ki- és bekapcsolásával vagy az esp-link **Reset µC** gombjával lehet.

---

### 3.11 E-STOP

Az `estop` parancs (1) után a `TaskMotor` minden periódusban 0 célsebességet ad mindkét keréknek, rámpa nélkül fékez, és egy futó hangolási tesztet is leállít; a Pi `mot` parancsai és a 500 ms-os időtúllépés nem számítanak. A `TaskPower` az egész gyűrűt pirosra kapcsolja (a gomb visszaszámlálása és a leállítás animációja ideiglenesen felülírja). A tiltás a `{"cmd":"estop","val":0}` parancsig marad, bekapcsoláskor nincs. Az állapotot a `stat` üzenet harmadik eleme jelenti, így a Pi újraindulás után is látja. A Pi oldala: [MiniRobotAI hardver és ROS architektúra, 1. fejezet](../MiniRobotAI/documentation/02_hardware_and_ros_architecture.md).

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
* **`upload.bat`:** ugyanazzal az `avrdude`-paranccsal tölt fel, mint az IDE, de sikertelen kísérletnél legfeljebb tízszer újrapróbálja. A legutóbb fordított `.hex`-et tölti fel, ezért előtte **Sketch → Verify/Compile** kell. A build mappa útvonala a fájlban van; ha a sketch mappája változik, át kell írni.
* **Debug konzol:** `http://192.168.1.10/home.html` → **µC Console**, 115200 baud. A **Reset µC** gomb újraindítja a robotot.

---

## 6. TODO

* **Akku alulfeszültség-védelem:** `U_BAT` néhány másodperces átlaga alapján két szint: figyelmeztetés 3,4 V/cella alatt (a Pi és a műszerfal felé), lekapcsolás 3,2 V/cella alatt 5 s után. A határok az akku típusától függnek (LiPo vagy Li-ion, ellenőrizendő).
* **Leállítás alacsony akkufeszültségnél:** a tartósan alacsony `U_BAT` ugyanazt a leállítást indítsa, mint a gomb (3.9).
* **Földi hangolási tesztek:** az összeszerelt roboton, a földön újra `o` és `c` (3.7). Terhelve más a motor időállandója, ezért a `MOTOR_FREE_MMS`, a `MOTOR_DEAD_MV`, a PI és a `RAMP_STEP` értékét ellenőrizni kell.
* **Odometria pontossági teszt:** 1 m egyenesen és 90°-os fordulás a földön, a `/odom` értékét összevetni a valódi elmozdulással; eltérésnél a `wheel_radius` és a `wheel_separation` korrekciója a bridge-ben.
* **A szabályzók küszöbe (HW):** az U1 (Arduino 5 V) és az U4 (Raspberry Pi) TPS54331 EN-osztója (felső R6/R16, alsó R5/R15) állítja be, milyen bemenő feszültségen kapcsol be és ki a szabályzó.
  * **A sémán lévő értékek (v0.84):** a TPS54331 adatlapjának képleteiből, VSTART ≈ 7,53 V és VSTOP ≈ 7,45 V célra (cellánként a névleges 3,7 V körül): Rfelső = (VSTART − VSTOP) / 3 µA ≈ 26,7 kΩ, Ralsó = 1,25 V / ((VSTOP − 1,25 V) / Rfelső + 4 µA) ≈ 5,3 kΩ. A NYÁK-on párhuzamos párokkal valósultak meg: 100 kΩ ∥ 36 kΩ = 26,5 kΩ és 8,2 kΩ ∥ 15 kΩ = 5,30 kΩ. Mérve 7,3 V-on kapcsolt be és 7,1 V-on ki (az IC EN-küszöbe kb. 1,22 V, a tipikus 1,25 V helyett, és kb. 20 mV saját hiszterézise is van). A küszöb a 2S akku működési tartományának közepén volt: félig töltött akkunál lekapcsolt volna, és a Pi bekapcsolási áramlökése resetelte az Arduinót (JP1 nélkül a robot kikapcsolt).
  * **Most beültetve:** R6 = R16 = 200 kΩ ∥ 390 kΩ = 132,2 kΩ, R5 = R15 = 33 kΩ. Mérve az Arduino 5,8 V-on kapcsol be, 8,0 V-nál az EN láb 1,71 V (egyezik a számolttal); a számolt kikapcsolás kb. 5,5 V. Csökkenő feszültségnél azonban ennél jóval feljebb ki-be kapcsolgatnak: a Pi tápja 6,2 V-nál, az Arduinóé 5,7 V-nál. A Pi-é aggasztó, mert közel van a firmware 6,4 V-os leállításához, és egy valódi akku terhelés alatt jobban esik.
  * **Ideális:** a kikapcsolás kb. 5,8 V (2,9 V/cella, a cella 2,75 V-os alsó határa fölött és a firmware 6,4 V-os leállítása alatt), a bekapcsolás kb. 6,4 V, 0,5 V fölötti hiszterézissel: felső 147 kΩ, alsó 34,0 kΩ (E96; a mért EN-küszöbbel 6,36 / 5,81 V, az adatlap tipikus értékeivel 6,51 / 6,07 V). Mellé 100 nF az EN láb és a GND közé mindkét szabályzón: a ki-be kapcsolgatás jóval a számolt küszöb fölött kezdődik, ezt a terhelési áramlökések és a nagy impedanciájú EN csomópont zaja okozza, ezt az ellenállások önmagukban nem szüntetik meg.
  * **Akku:** 2 × MOTOMA LCR18650, 2600 mAh, 4,2 V töltés, 2,75 V/cella alsó határ, legfeljebb 3C folyamatos kisütés.
* **Árammérés (`I_ARD`, `I_RPI`):** a mostani mérőerősítő telítődik (mindig 1023), hardveres javítás kell (pl. INA180 / INA219); utána a 3.6 képlete is.
* **Watchdog:** ha a firmware lefagy, a hardveres PWM tovább hajtja a motorokat. A watchdog-reset ezt megállítaná, de most a Pi-t is áramtalanítja: reset alatt a `P_RPI` lebeg, az R13 lehúzza, és a Pi tápja lekapcsol. Előfeltétel: a Pi tápja egy MCU-reset alatt ne kapcsoljon le, de hidegindításkor továbbra is az Arduino kapcsolja be a tápok és a rendszer ellenőrzése után (ötlet, ellenőrizendő: kondenzátor a Q3 gate-jén, amely az R13-mal együtt átsegít a reseten, és a firmware watchdog-reset után azonnal visszakapcsolja a `P_RPI`-t); ugyanez kell a `PAR_HLD` öntartásra is. Mivel a FreeRTOS tickje is a watchdogról jár, a megoldás a „megszakítás + reset” mód, amelyben a `TaskMotor` minden periódusban újraengedélyezi a megszakítást.
