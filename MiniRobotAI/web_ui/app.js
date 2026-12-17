const root = document.documentElement;
const eyeL = document.getElementById('eye-l');
const eyeR = document.getElementById('eye-r');
const mouth = document.getElementById('mouth');
const browL = document.getElementById('brow-l');
const browR = document.getElementById('brow-r');

let isSpeaking = false;

const emotions = {
    "READY": { color: "cyan", eyes: "normal", mouth: "slight", brow: "hidden" },
    "WINK": { color: "cyan", eyes: ["closed", "normal"], mouth: "normal", brow: "hidden" },
    "CONFUSED": { color: "cyan", eyes: ["squint", "normal"], mouth: "normal", brow: "visible confused" },
    "ALERT": { color: "red", eyes: "normal", mouth: "normal", brow: "visible alert" },
    "OBSERVING": { color: "cyan", eyes: "squint", mouth: "hidden", brow: "hidden" },
    "AFFECTION": { color: "hotpink", eyes: "heart", mouth: "smile", brow: "hidden" },
    "CURIOSITY": { color: "cyan", eyes: "normal", mouth: "circle", brow: "hidden" },
    "THINKING": { color: "cyan", eyes: "closed", mouth: "normal", brow: "hidden" },
    "SUCCESS": { color: "lime", eyes: "happy", mouth: "smile", brow: "hidden" },
    "SORRY": { color: "cyan", eyes: "normal", mouth: "sad", brow: "visible sad" },
    "SLEEPING": { color: "dodgerblue", eyes: "closed", mouth: "slight", brow: "hidden" }
};

function setEmotion(name) {
    if (!emotions[name]) return;
    const e = emotions[name];
    
    root.style.setProperty('--face-color', e.color);
    
    eyeL.className = `eye left ${Array.isArray(e.eyes) ? e.eyes[0] : e.eyes}`;
    eyeR.className = `eye right ${Array.isArray(e.eyes) ? e.eyes[1] : e.eyes}`;
    mouth.className = `mouth ${e.mouth}`;
    
    if (isSpeaking && e.mouth !== 'hidden') {
        mouth.classList.add('speaking');
    }

    browL.className = `brow left ${e.brow}`;
    browR.className = `brow right ${e.brow}`;
}

// Speaking animation state (movement is handled by CSS hardware acceleration)
function setSpeaking(speaking) {
    isSpeaking = speaking;
    if (speaking) {
        if (!mouth.classList.contains('hidden')) {
            mouth.classList.add('speaking');
        }
    } else {
        mouth.classList.remove('speaking');
    }
}

// --- ÁLLAPOTFELIRAT ---
// Váltáskor 0,5 mp elhalványul, 0,5 mp előtűnik. Ha közben új állapot jön, mindig a legfrissebb jelenik meg.
const STATUS_TEXT = {
    BOOTING: "Ébredezek",
    LISTENING: "Figyelek",
    HEARING: "Hallgatlak",
    TRANSCRIBING: "Leírom",
    THINKING: "Gondolkodom",
    SPEAKING: "Beszélek",
    ERROR: "Gondom van",
    SLEEPING: "Alszom"
};
const FADE_MS = 500;
const statusEl = document.getElementById('status');
let targetText = statusEl.textContent;
let fading = false;

// Állapothoz kötött arc: ébredéskor szívszem, figyeléskor alaparc (így a válasz érzelme nem ragad be)
const STATE_EMOTION = { BOOTING: "AFFECTION", LISTENING: "READY", SLEEPING: "SLEEPING" };

function setStatus(state) {
    if (!STATUS_TEXT[state]) return;
    if (STATE_EMOTION[state]) setEmotion(STATE_EMOTION[state]);
    document.body.classList.toggle('sleeping', state === 'SLEEPING');
    targetText = STATUS_TEXT[state];
    if (!fading && statusEl.textContent !== targetText) fadeToTarget();
}

// A felirat a kijelző teteje és az arc teteje között, az Ébredj gomb az arc alja és a kijelző alja között áll középen
const visorEl = document.getElementById('visor');
const wakeBtnEl = document.getElementById('wake-btn');

function positionStatus() {
    const rect = visorEl.getBoundingClientRect();
    statusEl.style.top = (rect.top / 2) + 'px';
    wakeBtnEl.style.top = ((rect.bottom + window.innerHeight) / 2) + 'px';
}

// Panelváltáskor az arc elcsúszik: az átmenet alatt (kb. 0,6 mp) képkockánként igazítjuk
function followVisor(durationMs = 700) {
    const end = performance.now() + durationMs;
    (function step() {
        positionStatus();
        if (performance.now() < end) requestAnimationFrame(step);
    })();
}

window.addEventListener('resize', positionStatus);
positionStatus();
setEmotion('AFFECTION');  // betöltéskor "Ébredezek" látszik

function fadeToTarget() {
    fading = true;
    statusEl.classList.add('faded');
    setTimeout(() => {
        statusEl.textContent = targetText;
        statusEl.classList.remove('faded');
        setTimeout(() => {
            fading = false;
            if (statusEl.textContent !== targetText) fadeToTarget();
        }, FADE_MS);
    }, FADE_MS);
}

// --- A FELHASZNÁLÓ SZÖVEGE: csak a legutóbbi kérdés; a régi 0,5 mp alatt eltűnik, az új 0,5 mp alatt megjelenik ---
const transcriptEl = document.getElementById('transcript');
let transcriptTimer = null;

function showUserText(text) {
    clearTimeout(transcriptTimer);
    transcriptEl.classList.add('faded');
    transcriptTimer = setTimeout(() => {
        transcriptEl.textContent = '> ' + text;
        transcriptEl.classList.remove('faded');
    }, transcriptEl.textContent ? FADE_MS : 0);
}

// --- ÉBRESZTÉS (az Ébredj gomb a face_node-nak szól) ---
let faceSocket = null;

function wakeUp() {
    if (faceSocket && faceSocket.readyState === WebSocket.OPEN) {
        faceSocket.send(JSON.stringify({ type: 'wake' }));
    }
}

// --- ÉRINTÉSJELZŐ: minden érintés/kattintás helyén egy rövid, kitáguló kör ---
document.addEventListener('pointerdown', (e) => {
    const ripple = document.createElement('div');
    ripple.className = 'touch-ripple';
    ripple.style.left = e.clientX + 'px';
    ripple.style.top = e.clientY + 'px';
    document.body.appendChild(ripple);
    ripple.addEventListener('animationend', () => ripple.remove());
});

window.setEmotion = setEmotion;
window.setSpeaking = setSpeaking;
// --- WEBSOCKET LOGIC (Bridge to ROS 2 Python Node) ---
function connectWebSocket() {
    const host = window.location.hostname || 'localhost';
    const ws = new WebSocket('ws://' + host + ':8765');
    faceSocket = ws;

    ws.onopen = () => {
        console.log("Successfully connected to ROS 2 Face Node!");
    };

    ws.onmessage = (event) => {
        try {
            const data = JSON.parse(event.data);
            console.log("Command received from robot:", data);
            
            if (data.type === 'emotion') {
                setEmotion(data.value);
            } else if (data.type === 'speaking') {
                setSpeaking(data.value === true || data.value === 'true');
            } else if (data.type === 'state') {
                setStatus(data.value);
            } else if (data.type === 'user_text') {
                showUserText(data.value);
            }
        } catch (e) {
            console.error("Error parsing WebSocket message:", e);
        }
    };

    ws.onclose = () => {
        console.log("Connection lost. Reconnecting in 2 seconds...");
        setStatus('BOOTING');
        // Reconnect automatically if connection is lost
        setTimeout(connectWebSocket, 2000);
    };

    ws.onerror = (error) => {
        console.error("WebSocket error:", error);
    };
}

// Start WebSocket connection attempt on load
connectWebSocket();

// ==========================================
// MÜSZERFAL & ROSBRIDGE (DEBUG UI LOGIKA)
// ==========================================

let debugActive = false;
let emotionsActive = false;
let rosbridge = null;
let joyManager = null;

// Érzelmek panel ki/be kapcsolása (a 🎭 gomb hívja meg)
function toggleEmotions() {
    emotionsActive = !emotionsActive;
    
    // Ha megnyitjuk az érzelmeket, zárjuk be a műszerfalat!
    if (emotionsActive && debugActive) {
        toggleDebug();
    }
    
    document.getElementById('controls').style.display = emotionsActive ? 'flex' : 'none';
    document.body.classList.toggle('emotions-active', emotionsActive);
}

// Műszerfal ki/be kapcsolása (a ⚙️ gomb hívja meg)
function toggleDebug() {
    debugActive = !debugActive;
    
    // Ha megnyitjuk a műszerfalat, zárjuk be az érzelmeket!
    if (debugActive && emotionsActive) {
        toggleEmotions();
    }
    
    document.body.classList.toggle('debug-active', debugActive);
    if (debugActive) initRosBridge();
    followVisor();
}

function initRosBridge() {
    if (rosbridge) {
        setupJoystick(); // Ha már megvan, csak rajzoljuk újra, ha kell
        return; 
    }

    // Windows alatt (file:/// megnyitás) a hostname üres string, ami miatt a websocket URL hibás lesz (ws://:9090),
    // és a ROSLIB azonnal, fatális hibával leállítja a JavaScript futását, mielőtt a joystickot elérné!
    const host = window.location.hostname || 'localhost';
    const rosUrl = 'ws://' + host + ':9090';
    
    try {
        rosbridge = new ROSLIB.Ros({ url: rosUrl });
    } catch (e) {
        console.error("Hiba a ROS hálózat indításakor:", e);
        // Ne álljon le a futás, menjünk tovább!
    }
    
    // FONTOS: A Joystickot mindenképp megrajzoljuk, még akkor is, ha magát a hálózati kapcsolatot esetleg nem tudja felépíteni!
    setupJoystick();

    if (rosbridge) {
        rosbridge.on('connection', () => {
            console.log('Sikeres csatlakozás a ROS 2 rosbridge-hez!');
            setupRosSubscribers();
        });

        rosbridge.on('error', (error) => {
            console.warn('Nem fut a rosbridge_server? Error: ', error);
        });

        rosbridge.on('close', () => {
            rosbridge = null;
        });
    }
}

function setupRosSubscribers() {
    // AKKUMULÁTOR FIGYELÉS
    const battSub = new ROSLIB.Topic({
        ros: rosbridge, name: '/battery_state', messageType: 'sensor_msgs/BatteryState'
    });
    
    battSub.subscribe((msg) => {
        const v = msg.voltage;
        document.getElementById('batt-val').innerText = v.toFixed(1) + ' V';
        
        let percent = ((v - 6.6) / (8.4 - 6.6)) * 100;
        let hue;
        
        if (v < 6.6) {
            hue = 0; // Piros
            percent = 5; // Hogy látszódjon a piros csík
        } else if (v > 8.4) {
            hue = 0; // Piros (túltöltés)
            percent = 100;
        } else {
            // 0-100% között a hue 0 (piros) és 120 (zöld) között változik, középen (60) sárga
            hue = (percent / 100) * 120;
        }
        
        const bar = document.getElementById('battery-fill');
        if (bar) {
            bar.style.width = percent + '%';
            bar.style.backgroundColor = `hsl(${hue}, 100%, 50%)`;
        }
    });

    // ODOMETRIA
    const odomSub = new ROSLIB.Topic({ 
        ros: rosbridge, name: '/odom', messageType: 'nav_msgs/Odometry' 
    });
    
    odomSub.subscribe((msg) => {
        document.getElementById('enc-l').innerText = msg.pose.pose.position.x.toFixed(2);
        document.getElementById('enc-r').innerText = msg.pose.pose.position.y.toFixed(2);
    });

    // ARDUINO NYERS SZENZOROK (Cliff, Bump, Dist)
    const sensorSub = new ROSLIB.Topic({ 
        ros: rosbridge, name: '/arduino_sensors', messageType: 'std_msgs/String' 
    });
    
    sensorSub.subscribe((msg) => {
        try {
            const data = JSON.parse(msg.data);
            if (data.type === 'cliff') {
                const [CFL, CFM, CFR, CRL, CRM, CRR] = data.val;
                // Arduino kód alapján: CLIFF_THR = 32. Ha alatta van, akkor szakadék van (true).
                document.getElementById('sens-cfl').classList.toggle('active', CFL < 32);
                document.getElementById('sens-cfm').classList.toggle('active', CFM < 32);
                document.getElementById('sens-cfr').classList.toggle('active', CFR < 32);
                document.getElementById('sens-crl').classList.toggle('active', CRL < 32);
                document.getElementById('sens-crm').classList.toggle('active', CRM < 32);
                document.getElementById('sens-crr').classList.toggle('active', CRR < 32);
            } 
            else if (data.type === 'bump') {
                const [BPL, BPR] = data.val;
                // Feltételezzük, hogy 0 (LOW) jelenti a lenyomott állapotot.
                document.getElementById('sens-bpl').classList.toggle('active', BPL === 0);
                document.getElementById('sens-bpr').classList.toggle('active', BPR === 0);
            }
            else if (data.type === 'pwr') {
                const [aU_BAT, aRS_OP, aI_ARD, aI_RPI, aML_VP, aMR_VP] = data.val;
                
                // Konverzió: 2.56V referencia, 10-bit ADC (1023)
                // 1A = 1V ADC feszültség mindkét áramnál
                // Szorzó (Amperhez): 2.56 / 1023 = 0.002502 A / ADC lépés
                const current_factor = (2.56 / 1023.0);
                
                document.getElementById('cur-rpi').innerText = (aI_RPI * current_factor).toFixed(2) + " A";
                document.getElementById('cur-ard').innerText = (aI_ARD * current_factor).toFixed(2) + " A";
            }
        } catch (e) {
            console.warn("Hibás szenzor JSON:", e);
        }
    });
}

function setupJoystick() {
    // Ha már létezik egy joystick példány (de eltűnt a display: none miatt), töröljük!
    if (joyManager) {
        joyManager.destroy();
        joyManager = null;
    }
    
    // Adunk egy pillanatot (150ms) a böngészőnek, hogy a "display: none" biztosan eltűnjön 
    // és a DOM méretei frissüljenek, mielőtt a nipple.js kiszámolja a pozíciókat.
    setTimeout(() => {
        const zone = document.getElementById('joystick-zone');
        if (!zone) return;

        // Joystick vizuális generálása
        joyManager = nipplejs.create({ 
            zone: zone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#0f0', size: 100
        });
        
        let cmdVel = null;
        
        joyManager.on('move', (evt, data) => {
            // Ha nincs hálózat, a joystick vizuálisan mozog, de nem küldünk semmit
            if (!rosbridge || !rosbridge.isConnected) return;
            
            // Csak akkor hozzuk létre a topicot, ha már van élő kapcsolat
            if (!cmdVel) {
                cmdVel = new ROSLIB.Topic({ 
                    ros: rosbridge, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' 
                });
            }
            
            const max_speed = 0.35; // Max sebesség m/s
            const max_turn = 1.0;   // Max fordulás rad/s
            
            let lin = Math.sin(data.angle.radian) * (data.distance/50) * max_speed;
            let ang = -Math.cos(data.angle.radian) * (data.distance/50) * max_turn;
            
            const twist = new ROSLIB.Message({
                linear: { x: lin, y: 0.0, z: 0.0 },
                angular: { x: 0.0, y: 0.0, z: ang }
            });
            cmdVel.publish(twist);
        });
        
        joyManager.on('end', () => {
            if (!rosbridge || !rosbridge.isConnected || !cmdVel) return;
            cmdVel.publish(new ROSLIB.Message({
                linear: { x: 0.0, y: 0.0, z: 0.0 },
                angular: { x: 0.0, y: 0.0, z: 0.0 }
            }));
        });
    }, 550);
}

// --- RGB LED-ek (a színválasztó húzás közben legfeljebb 10-szer küld másodpercenként) ---
const LED_INTERVAL_MS = 100;
const ledTopics = {};
const ledState = { left: { last: 0, timer: null }, right: { last: 0, timer: null } };

function sendLed(side, hex) {
    if (!rosbridge || !rosbridge.isConnected) return;
    if (!ledTopics[side]) {
        ledTopics[side] = new ROSLIB.Topic({ ros: rosbridge, name: '/led_' + side, messageType: 'std_msgs/ColorRGBA' });
    }
    const n = parseInt(hex.slice(1), 16);
    ledTopics[side].publish(new ROSLIB.Message({
        r: ((n >> 16) & 255) / 255, g: ((n >> 8) & 255) / 255, b: (n & 255) / 255, a: 1.0
    }));
}

function ledPicked(side, hex) {
    const st = ledState[side];
    clearTimeout(st.timer);
    const wait = st.last + LED_INTERVAL_MS - Date.now();
    if (wait <= 0) {
        st.last = Date.now();
        sendLed(side, hex);
    } else {
        st.timer = setTimeout(() => { st.last = Date.now(); sendLed(side, hex); }, wait);  // az utolsó szín mindig kimegy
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
    sendLed('left', hex);
    sendLed('right', hex);
}

function sendPanic() {
    alert("VÉSZLEÁLLÍTÁS (PDN) parancs generálva! (Később ráköthetjük a ROS topicra)");
}
