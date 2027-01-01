// MiniRobot mérnöki műszerfal és érzelemteszt-panel.
// A műszerfal a rosbridge-en (ws://<robot>:9090) keresztül olvassa a szenzorokat és küld parancsokat.
// Az arc (face.js) ettől független; innen csak a followVisor() hívódik a panelváltáskor.

let debugActive = false;
let emotionsActive = false;
let rosbridge = null;
let rosTopics = {};     // a rosbridge-kapcsolathoz tartozó topikok; új kapcsolatnál újak kellenek
let joyManager = null;
let joyTwist = null;    // a lenyomott joystick aktuális [lineáris, szög] sebessége
let joySent = null;     // a legutóbb elküldött [lineáris, szög] sebesség
let joySentAt = 0;      // a legutóbbi küldés ideje, ms
let joyTimer = null;    // küldés, amíg a joystick le van nyomva

const CLIFF_THR = 32;                   // a firmware CLIFF_THR értéke: ez alatt szakadék van
const CURRENT_FACTOR = 2.56 / 1023.0;   // ADC lépés -> amper (2,56 V referencia, 10 bit, 1 A = 1 V)
const BATT_MIN = 6.6, BATT_MAX = 8.4;   // 2 cellás Li-ion akku, V
const MAX_SPEED = 0.25;                 // joystick: m/s (a firmware kereksebesség-korlátja)
const MAX_TURN = 1.0;                   // joystick: rad/s
const JOY_SEND_MS = 50;                 // joystick: legfeljebb 50 ms-onként egy /cmd_vel_manual (a bridge is ennyit küld tovább)
const JOY_KEEPALIVE_MS = 200;           // változatlan állás: ismétlés, a bridge 500 ms parancs nélkül megállítja a robotot

// --- PANELEK (🎭 és ⚙️) ---

function toggleEmotions() {
    emotionsActive = !emotionsActive;
    if (emotionsActive && debugActive) toggleDebug();  // egyszerre csak egy panel lehet nyitva
    document.getElementById('controls').style.display = emotionsActive ? 'flex' : 'none';
    document.body.classList.toggle('emotions-active', emotionsActive);
}

function toggleDebug() {
    debugActive = !debugActive;
    if (debugActive && emotionsActive) toggleEmotions();
    document.body.classList.toggle('debug-active', debugActive);
    if (debugActive) initRosBridge();
    clearInterval(statsTimer);  // the stats are requested only while the console is open
    if (debugActive) {
        requestStats();
        statsTimer = setInterval(requestStats, STATS_MS);
    }
    followVisor();
}

// --- ALTATÁS / ÉBRESZTÉS (face_node WebSocket) ---

function toggleSleep() {
    if (!faceSocket || faceSocket.readyState !== WebSocket.OPEN) return;
    faceSocket.send(JSON.stringify({ type: document.body.classList.contains('sleeping') ? 'wake' : 'sleep' }));
}

// --- RENDSZERADATOK (face_node WebSocket): CPU, hőmérséklet, ventilátor, csak nyitott konzolnál ---

const STATS_MS = 2000;
let statsTimer = null;

function requestStats() {
    if (faceSocket && faceSocket.readyState === WebSocket.OPEN) faceSocket.send(JSON.stringify({ type: 'stats' }));
}

function showStats(s) {
    const v = x => (x === null || x === undefined) ? '--' : x;
    document.getElementById('sys-stats').innerText = `CPU ${v(s.cpu)}%   ${v(s.temp)} °C   FAN ${v(s.fan)}%`;
}

// --- ROSBRIDGE ---

function initRosBridge() {
    setupJoystick();  // a joystick kapcsolat nélkül is látszik, csak nem küld
    if (rosbridge) return;

    // file:/// megnyitáskor a hostname üres; ilyenkor a saját gépet próbáljuk
    const host = window.location.hostname || 'localhost';
    try {
        rosbridge = new ROSLIB.Ros({ url: 'ws://' + host + ':9090' });
    } catch (e) {
        console.error("Cannot create rosbridge connection:", e);
        rosbridge = null;
        return;
    }
    rosbridge.on('connection', () => {
        console.log('Connected to rosbridge.');
        setupRosSubscribers();
    });
    rosbridge.on('error', (error) => console.warn('rosbridge_server not running?', error));
    rosbridge.on('close', () => {
        rosbridge = null;
        rosTopics = {};
    });
}

function rosConnected() {
    return rosbridge !== null && rosbridge.isConnected;
}

function rosTopic(name, messageType) {
    if (!rosTopics[name]) {
        rosTopics[name] = new ROSLIB.Topic({ ros: rosbridge, name: name, messageType: messageType });
    }
    return rosTopics[name];
}

// --- SZENZOROK ---

function setupRosSubscribers() {
    rosTopic('/battery_state', 'sensor_msgs/BatteryState').subscribe(showBattery);
    rosTopic('/arduino_sensors', 'std_msgs/String').subscribe((msg) => {
        try {
            showSensor(JSON.parse(msg.data));
        } catch (e) {
            console.warn("Invalid sensor JSON:", e);
        }
    });
    rosTopic('/odom', 'nav_msgs/Odometry').subscribe(showOdom);
}

// Helyzet a bridge indulása óta: x előre, y balra, θ balra pozitív
function showOdom(msg) {
    const p = msg.pose.pose;
    const th = 2 * Math.atan2(p.orientation.z, p.orientation.w);  // kvaternióból szög (csak z körüli forgás)
    document.getElementById('odom-x').innerText = Math.round(p.position.x * 1000);
    document.getElementById('odom-y').innerText = Math.round(p.position.y * 1000);
    document.getElementById('odom-th').innerText = Math.round(th * 180 / Math.PI);
}

function showBattery(msg) {
    const v = msg.voltage;
    document.getElementById('batt-val').innerText = v.toFixed(1) + ' V';
    let percent, hue;
    if (v < BATT_MIN) {
        percent = 5; hue = 0;        // lemerült: rövid piros csík
    } else if (v > BATT_MAX) {
        percent = 100; hue = 0;      // túltöltés: piros
    } else {
        percent = (v - BATT_MIN) / (BATT_MAX - BATT_MIN) * 100;
        hue = percent * 1.2;         // 0% piros (0) ... 50% sárga (60) ... 100% zöld (120)
    }
    const bar = document.getElementById('battery-fill');
    bar.style.width = percent + '%';
    bar.style.backgroundColor = `hsl(${hue}, 100%, 50%)`;
}

function showSensor(data) {  // one telemetry cycle: {enc, cliff, bump, dist, pwr, stat}
    let v;
    if ((v = data.cliff)) {  // [CFL, CFM, CFR, CRL, CRM, CRR]
        ['cfl', 'cfm', 'cfr', 'crl', 'crm', 'crr'].forEach((id, i) => {
            document.getElementById('sens-' + id).classList.toggle('active', v[i] < CLIFF_THR);
        });
    }
    if ((v = data.bump)) {  // [BPL, BPR]; 0 = lenyomva
        document.getElementById('sens-bpl').classList.toggle('active', v[0] === 0);
        document.getElementById('sens-bpr').classList.toggle('active', v[1] === 0);
    }
    if ((v = data.pwr)) {  // [U_BAT, RS_OP, I_ARD, I_RPI, ML_VP, MR_VP]
        document.getElementById('cur-ard').innerText = (v[2] * CURRENT_FACTOR).toFixed(2) + ' A';
        document.getElementById('cur-rpi').innerText = (v[3] * CURRENT_FACTOR).toFixed(2) + ' A';
        document.getElementById('cur-ml').innerText = (v[4] * CURRENT_FACTOR).toFixed(2) + ' A';
        document.getElementById('cur-mr').innerText = (v[5] * CURRENT_FACTOR).toFixed(2) + ' A';
    }
    if ((v = data.stat)) {  // [assist mód 0..3, motorhiba: 0. bit bal, 1. bit jobb]
        document.querySelectorAll('.assist-btn').forEach((btn, i) => btn.classList.toggle('active', i === v[0]));
        const fault = ['nincs', 'BAL', 'JOBB', 'B+J'][v[1] & 3];
        const el = document.getElementById('motor-fault');
        el.innerText = fault;
        el.style.color = v[1] ? '#f44' : '#fff';
        showEstop(v.length > 2 && v[2] === 1);  // 3rd element: E-STOP state from the firmware
    }
    if ((v = data.enc)) {  // [bal, jobb] kerékjeladó-számláló
        document.getElementById('enc-l').innerText = v[0];
        document.getElementById('enc-r').innerText = v[1];
    }
}

// --- JOYSTICK (/cmd_vel_manual: a kézi vezérlés nyer, 5 s-ig az automatikus mozgás szünetel) ---

function setupJoystick() {
    if (joyManager) {
        joyManager.destroy();
        joyManager = null;
    }
    joyStop();
    // A műszerfal kinyílása (CSS-átmenet) után rajzoljuk, hogy a nipple.js a végleges méretekkel számoljon
    setTimeout(() => {
        const zone = document.getElementById('joystick-zone');
        joyManager = nipplejs.create({
            zone: zone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#0f0', size: 100
        });
        joyManager.on('move', (evt, data) => {
            const force = data.distance / 50;
            // kerekítve (1 mm/s, 0,01 rad/s), hogy az apró elmozdulás ne számítson változásnak
            joyTwist = [Math.round(Math.sin(data.angle.radian) * force * MAX_SPEED * 1000) / 1000,
                        Math.round(-Math.cos(data.angle.radian) * force * MAX_TURN * 100) / 100];
            if (!joyTimer) {  // az első mozdulat azonnal megy, utána az időzítő küld
                joyTick();
                joyTimer = setInterval(joyTick, JOY_SEND_MS);
            }
        });
        joyManager.on('end', () => {
            joyStop();
            sendTwist(0, 0);
        });
    }, 550);
}

// A move esemény (képfrissítésenként) csak eltárolja az állást; innen megy ki, ha változott, vagy ismétlésként
function joyTick() {
    if (!joyTwist) return;
    const now = performance.now();
    const changed = !joySent || joyTwist[0] !== joySent[0] || joyTwist[1] !== joySent[1];
    if (changed || now - joySentAt >= JOY_KEEPALIVE_MS) {
        sendTwist(...joyTwist);
        joySent = joyTwist;
        joySentAt = now;
    }
}

function joyStop() {
    clearInterval(joyTimer);
    joyTimer = null;
    joyTwist = null;
    joySent = null;
}

function sendTwist(linear, angular) {
    if (!rosConnected()) return;
    rosTopic('/cmd_vel_manual', 'geometry_msgs/Twist').publish(new ROSLIB.Message({
        linear: { x: linear, y: 0.0, z: 0.0 },
        angular: { x: 0.0, y: 0.0, z: angular }
    }));
}

// --- RGB LED-ek (a csúszka húzás közben legfeljebb 10-szer küld másodpercenként) ---

const LED_INTERVAL_MS = 100;
const ledState = { left: { last: 0, timer: null }, right: { last: 0, timer: null } };

function sendLed(topic, hex) {
    if (!rosConnected()) return;
    const n = parseInt(hex.slice(1), 16);
    rosTopic(topic, 'std_msgs/ColorRGBA').publish(new ROSLIB.Message({
        r: ((n >> 16) & 255) / 255, g: ((n >> 8) & 255) / 255, b: (n & 255) / 255, a: 1.0
    }));
}

function ledPicked(side, hex) {
    const st = ledState[side];
    clearTimeout(st.timer);
    const wait = st.last + LED_INTERVAL_MS - Date.now();
    if (wait <= 0) {
        st.last = Date.now();
        sendLed('/led_' + side + '_manual', hex);
    } else {
        st.timer = setTimeout(() => { st.last = Date.now(); sendLed('/led_' + side + '_manual', hex); }, wait);  // az utolsó szín mindig kimegy
    }
}

// Színárnyalat (0..359) -> telített szín #rrggbb alakban
function hueToHex(h) {
    const f = n => {
        const k = (n + h / 60) % 6;
        return Math.round(255 * (1 - Math.max(0, Math.min(k, 4 - k, 1))));
    };
    return '#' + [f(5), f(3), f(1)].map(v => v.toString(16).padStart(2, '0')).join('');
}

function ledPreset(hex) {
    sendLed('/led_manual', hex);  // both LEDs in one message
}

// --- MOTOR ASSIST (0 = OFF, 1 = BUMP, 2 = CLIFF, 3 = ALL); az aktív gombot a firmware stat üzenete jelöli ---

function sendAssist(mode) {
    if (!rosConnected()) return;
    rosTopic('/motor_assist', 'std_msgs/UInt8').publish(new ROSLIB.Message({ data: mode }));
}

// --- KIKAPCSOLÁS (/system_shutdown: a bridge leállítja a Pi-t, a firmware utána kikapcsolja a tápot) ---

function sendShutdown() {
    if (!rosConnected()) return;
    if (!confirm("Biztosan kikapcsolod a robotot?")) return;
    rosTopic('/system_shutdown', 'std_msgs/Empty').publish(new ROSLIB.Message({}));
}

// --- E-STOP (/estop: a firmware tiltja a motorokat a feloldásig; az állapotot a stat üzenet jelzi vissza) ---

let estopActive = false;

function sendPanic() {
    if (!rosConnected()) return;
    rosTopic('/estop', 'std_msgs/Bool').publish(new ROSLIB.Message({ data: !estopActive }));
}

function showEstop(active) {
    estopActive = active;
    const btn = document.querySelector('.panic-btn');
    btn.classList.toggle('active', active);  // lit red while active; the label stays E-STOP
}
