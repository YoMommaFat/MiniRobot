// MiniRobot arc: érzelmek, száj, állapotfelirat, a felhasználó szövege, Ébredj gomb, érintésjelző
// és a WebSocket-kapcsolat a face_node-dal. (A mérnöki műszerfal a dashboard.js-ben van.)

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

// Beszéd: a száj mozgását a CSS animálja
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
    SLEEPING: "Alszom",
    SHUTDOWN: "Leállok",
    IDLE: ""
};
const FADE_MS = 500;
const statusEl = document.getElementById('status');
let targetText = statusEl.textContent;
let fading = false;

// Állapothoz kötött arc: ébredéskor szívszem, figyeléskor alaparc (így a válasz érzelme nem ragad be)
const STATE_EMOTION = { BOOTING: "AFFECTION", LISTENING: "READY", SLEEPING: "SLEEPING", SHUTDOWN: "SLEEPING" };

function setStatus(state) {
    if (!(state in STATUS_TEXT)) return;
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
    if (statusEl.textContent === '') {  // üres feliratot nem kell elhalványítani
        showTarget();
        return;
    }
    fading = true;
    statusEl.classList.add('faded');
    setTimeout(showTarget, FADE_MS);
}

function showTarget() {
    statusEl.textContent = targetText;
    if (targetText === '') {  // üres feliratot nem kell előtűntetni
        fading = false;
        return;
    }
    fading = true;
    statusEl.classList.remove('faded');
    setTimeout(() => {
        fading = false;
        if (statusEl.textContent !== targetText) fadeToTarget();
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

// --- ÉRZELEM TESZT PANEL: TALK mozgatja a szájat, MOVE bekapcsolva a gombok a robotot is mozgatják ---

let moveOn = false;  // off after every reload: the robot never moves by accident

function pickEmotion(name) {
    if (moveOn && faceSocket && faceSocket.readyState === WebSocket.OPEN) {
        faceSocket.send(JSON.stringify({ type: 'emotion', value: name }));  // face_node -> /cmd_face: gesture, LEDs, and the face comes back
    } else {
        setEmotion(name);
    }
}

function toggleTalk() {
    setSpeaking(document.getElementById('talk-btn').classList.toggle('on'));
}

function toggleMove() {
    moveOn = document.getElementById('move-btn').classList.toggle('on');
}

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

// --- WEBSOCKET: kapcsolat a face_node-dal (ROS 2), megszakadáskor 2 mp múlva újrapróbálja ---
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
            if (data.type === 'emotion') {
                setEmotion(data.value);
            } else if (data.type === 'speaking') {
                setSpeaking(data.value === true);
            } else if (data.type === 'state') {
                setStatus(data.value);
            } else if (data.type === 'user_text') {
                showUserText(data.value);
            } else if (data.type === 'stats') {
                showStats(data);  // dashboard.js: the line above the console
            }
        } catch (e) {
            console.error("Error parsing WebSocket message:", e);
        }
    };

    ws.onclose = () => {
        console.log("Connection lost. Reconnecting in 2 seconds...");
        setStatus('BOOTING');
        setTimeout(connectWebSocket, 2000);
    };

    ws.onerror = (error) => {
        console.error("WebSocket error:", error);
    };
}

connectWebSocket();
