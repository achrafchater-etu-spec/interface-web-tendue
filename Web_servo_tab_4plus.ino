#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESP32Servo.h>
#include <iostream>
#include <sstream>

// ═══════════════════════════════════════════════════════════════════════════
//  ADC FILTRÉ (moyennage glissant N=20)
// ═══════════════════════════════════════════════════════════════════════════
const int   adcPin = 34;
const int   N_ADC  = 20;
const float Vcc    = 3.3f;

int   adcBuffer[N_ADC];
int   adcIndex  = 0;
long  adcSomme  = 0;
int   adcFiltre = 0;
float adcVadc   = 0.0f;

// ═══════════════════════════════════════════════════════════════════════════
//  SERVOS
// ═══════════════════════════════════════════════════════════════════════════
struct ServoPins {
  Servo servo;
  int servoPin;
  String servoName;
  int initialPosition;
};

std::vector<ServoPins> servoPins = {
  { Servo(), 18, "Base",    90 },
  { Servo(), 21, "Epaule",  90 },
  { Servo(), 19, "Coude",   90 },
  { Servo(), 22, "Gripper",  0 },
};

struct RecordedStep {
  int servoIndex;
  int value;
  int delayInStep;
};
std::vector<RecordedStep> recordedSteps;

bool recordSteps       = false;
bool playRecordedSteps = false;
unsigned long previousTimeInMilli = 0;

// ═══════════════════════════════════════════════════════════════════════════
//  WIFI & SERVEUR
// ═══════════════════════════════════════════════════════════════════════════
const char* ssid     = "ENSET";
const char* password = "enset@2022";

AsyncWebServer server(80);
AsyncWebSocket wsRobotArmInput("/RobotArmInput");

// ═══════════════════════════════════════════════════════════════════════════
//  PAGE HTML COMPLÈTE — TRIPLE ONGLET
// ═══════════════════════════════════════════════════════════════════════════
const char* htmlHomePage PROGMEM = R"HTMLHOMEPAGE(
<!DOCTYPE html>
<html lang="fr">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <title>Bras Robot 3-DDL</title>
  <link href="https://fonts.googleapis.com/css2?family=Orbitron:wght@400;700;900&family=Rajdhani:wght@300;400;600&display=swap" rel="stylesheet">
  <style>
  /* ══════════════════════════ VARIABLES & RESET ══════════════════════════ */
  :root {
    --bg:           #0a0e1a;
    --panel:        #0f1525;
    --panel2:       #0c1320;
    --border:       #1e2d4a;
    --accent:       #00d4ff;
    --accent2:      #ff6b35;
    --mgi:          #00ffa3;
    --mgi-dim:      rgba(0,255,163,0.12);
    --warn:         #ffaa00;
    --danger:       #ff3366;
    --ok:           #00e676;
    --text:         #c8d8f0;
    --dim:          #4a6080;
    --slider-track: #1a2540;
    --glow:         rgba(0,212,255,0.15);
    --glow-mgi:     rgba(0,255,163,0.18);
    --tab-h:        52px;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }

  body {
    font-family: 'Rajdhani', sans-serif;
    background-color: var(--bg);
    background-image:
      radial-gradient(ellipse at 20% 10%, rgba(0,212,255,0.05) 0%, transparent 55%),
      radial-gradient(ellipse at 80% 90%, rgba(255,107,53,0.04) 0%, transparent 50%);
    color: var(--text);
    min-height: 100vh;
    overflow-x: hidden;
  }

  /* ══════════════════════════ TAB BAR ══════════════════════════════════ */
  .tab-bar {
    position: sticky; top: 0; z-index: 100;
    display: flex;
    background: rgba(10,14,26,0.95);
    backdrop-filter: blur(12px);
    border-bottom: 1px solid var(--border);
    height: var(--tab-h);
  }
  .tab-btn {
    flex: 1; display: flex; align-items: center; justify-content: center; gap: 8px;
    font-family: 'Orbitron', monospace; font-size: 11px; font-weight: 700;
    letter-spacing: 1.5px; text-transform: uppercase; color: var(--dim);
    background: transparent; border: none; border-bottom: 3px solid transparent;
    cursor: pointer; transition: color 0.25s, border-color 0.25s, background 0.25s;
    padding: 0 10px; text-align: center;
  }
  .tab-btn.active-ctrl { color: var(--accent);  border-bottom-color: var(--accent);  background: rgba(0,212,255,0.04); }
  .tab-btn.active-mgi  { color: var(--mgi);     border-bottom-color: var(--mgi);     background: var(--mgi-dim); }
  .tab-btn.active-data { color: #ffaa00;         border-bottom-color: #ffaa00;        background: rgba(255,170,0,0.06); }
  .tab-btn:hover:not(.active-ctrl):not(.active-mgi):not(.active-data) {
    color: var(--text); background: rgba(255,255,255,0.03);
  }

  /* ══════════════════════════ PANELS ══════════════════════════════════ */
  .tab-panel { display: none; padding: 16px 14px 30px; }
  .tab-panel.visible { display: block; }

  /* ══════════════════════════ HEADER ══════════════════════════════════ */
  h1 {
    font-family: 'Orbitron', monospace; color: var(--accent); text-align: center;
    font-size: 20px; font-weight: 900; letter-spacing: 4px; text-transform: uppercase;
    text-shadow: 0 0 22px rgba(0,212,255,0.55); margin-bottom: 4px;
  }
  .h1-mgi  { color: var(--mgi);   text-shadow: 0 0 22px rgba(0,255,163,0.5); }
  .h1-data { color: #ffaa00;       text-shadow: 0 0 22px rgba(255,170,0,0.5); }
  .subtitle {
    text-align: center; font-size: 12px; color: var(--dim);
    letter-spacing: 2px; text-transform: uppercase; margin-bottom: 18px;
  }

  /* ══════════════════════════ STATUS BAR ══════════════════════════════ */
  .status-bar { display: flex; justify-content: center; gap: 10px; margin-bottom: 18px; flex-wrap: wrap; }
  .status-badge {
    padding: 4px 14px; border-radius: 20px; font-family: 'Orbitron', monospace;
    font-size: 10px; font-weight: 700; letter-spacing: 1px;
    border: 1px solid var(--border); background: var(--panel);
  }
  .status-badge.ok    { border-color: var(--ok);     color: var(--ok); }
  .status-badge.warn  { border-color: var(--warn);   color: var(--warn); animation: pulse-warn 1s infinite; }
  .status-badge.error { border-color: var(--danger); color: var(--danger); animation: pulse-err 0.6s infinite; }
  @keyframes pulse-warn { 0%,100%{opacity:1} 50%{opacity:0.5} }
  @keyframes pulse-err  { 0%,100%{opacity:1} 50%{opacity:0.4} }

  /* ══════════════════════════ SERVO CARDS ═════════════════════════════ */
  .servo-card {
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 12px; padding: 14px 16px; margin-bottom: 12px; transition: border-color 0.3s;
  }
  .servo-card.active  { border-color: var(--accent); box-shadow: 0 0 12px var(--glow); }
  .servo-card.warning { border-color: var(--warn); }
  .card-header { display: flex; align-items: center; justify-content: space-between; margin-bottom: 10px; }
  .servo-name { font-family:'Orbitron',monospace; font-size:13px; font-weight:700; color:var(--accent); letter-spacing:2px; }
  .servo-name span { color:var(--dim); font-size:10px; margin-left:5px; }
  .angle-display {
    font-family:'Orbitron',monospace; font-size:24px; font-weight:900; color:var(--accent);
    min-width:68px; text-align:right; cursor:pointer; transition:color 0.2s, text-shadow 0.2s;
  }
  .angle-display:hover { color:#fff; text-shadow:0 0 10px var(--accent); }
  .angle-display.at-limit { color:var(--warn); }
  .angle-input {
    width:68px; font-family:'Orbitron',monospace; font-size:20px; font-weight:700;
    color:var(--accent); background:transparent; border:none;
    border-bottom:2px solid var(--accent); text-align:right; outline:none;
  }
  .slider-row { display:flex; align-items:center; gap:10px; }
  .limit-label { font-family:'Orbitron',monospace; font-size:10px; color:var(--dim); min-width:28px; text-align:center; }
  input[type=range] {
    -webkit-appearance:none; flex:1; height:6px; border-radius:3px;
    background:var(--slider-track); outline:none;
  }
  input[type=range]::-webkit-slider-thumb {
    -webkit-appearance:none; width:26px; height:26px; border-radius:50%;
    background:var(--accent); cursor:pointer; border:3px solid var(--bg);
    box-shadow:0 0 8px rgba(0,212,255,0.6); transition:transform 0.1s, box-shadow 0.1s;
  }
  input[type=range]:active::-webkit-slider-thumb { transform:scale(1.2); box-shadow:0 0 16px rgba(0,212,255,0.9); }
  input[type=range]:disabled::-webkit-slider-thumb { background:var(--dim); box-shadow:none; }
  .interval-bar-wrap { margin-top:8px; position:relative; height:7px; background:var(--slider-track); border-radius:4px; }
  .interval-allowed {
    position:absolute; height:100%; border-radius:4px;
    background:linear-gradient(90deg,rgba(0,230,118,0.3),rgba(0,212,255,0.3));
    border:1px solid rgba(0,212,255,0.35); transition:left 0.4s, width 0.4s;
  }
  .interval-cursor {
    position:absolute; top:-4px; width:3px; height:15px; background:var(--accent);
    border-radius:2px; transform:translateX(-50%); transition:left 0.2s; box-shadow:0 0 6px var(--accent);
  }
  .interval-labels { display:flex; justify-content:space-between; margin-top:4px; font-size:10px; color:var(--dim); font-family:'Orbitron',monospace; }
  .interval-info { display:flex; gap:8px; margin-top:6px; flex-wrap:wrap; }
  .iinfo { font-size:10px; padding:2px 8px; border-radius:10px; border:1px solid var(--border); background:rgba(255,255,255,0.03); color:var(--dim); }
  .iinfo b { color:var(--text); }
  .iinfo.dynamic { border-color:var(--warn); color:var(--warn); }
  .iinfo.dynamic b { color:#fff; }
  .constraint-warn { display:none; margin-top:6px; padding:5px 10px; border-radius:6px; background:rgba(255,107,53,0.1); border:1px solid var(--accent2); color:var(--accent2); font-size:12px; }
  .gripper-bar { display:flex; align-items:center; gap:10px; margin-top:4px; }
  .gripper-icon { font-size:20px; transition:letter-spacing 0.3s; }
  .actions-grid { display:grid; grid-template-columns:1fr 1fr; gap:10px; margin-top:16px; }
  .btn {
    background:var(--panel); border:1px solid var(--border); border-radius:10px; color:var(--dim);
    font-family:'Orbitron',monospace; font-size:11px; font-weight:700; letter-spacing:1px;
    padding:13px 8px; cursor:pointer; transition:all 0.2s; text-transform:uppercase;
    display:flex; flex-direction:column; align-items:center; gap:5px;
  }
  .btn:hover { border-color:var(--accent); color:var(--accent); }
  .btn.on { border-color:var(--ok); color:var(--ok); background:rgba(0,230,118,0.07); box-shadow:0 0 12px rgba(0,230,118,0.2); }
  .btn .btn-icon { font-size:18px; }
  .btn:disabled { opacity:0.4; cursor:not-allowed; }
  #conn-dot { display:inline-block; width:8px; height:8px; border-radius:50%; background:var(--danger); margin-right:6px; transition:background 0.3s; }
  #conn-dot.connected { background:var(--ok); box-shadow:0 0 6px var(--ok); }

  /* ══════════════════════════ MGI TAB ══════════════════════════════════ */
  .mgi-section-title {
    font-family:'Orbitron',monospace; font-size:10px; font-weight:700; letter-spacing:2px;
    color:var(--dim); text-transform:uppercase; margin:18px 0 10px;
    display:flex; align-items:center; gap:8px;
  }
  .mgi-section-title::after { content:''; flex:1; height:1px; background:var(--border); }
  .xyz-grid { display:grid; grid-template-columns:1fr 1fr 1fr; gap:10px; margin-bottom:14px; }
  .xyz-card {
    background:var(--panel2); border:1px solid var(--border); border-radius:10px;
    padding:10px 12px; display:flex; flex-direction:column; gap:4px; transition:border-color 0.3s;
  }
  .xyz-card:focus-within { border-color:var(--mgi); box-shadow:0 0 10px var(--glow-mgi); }
  .xyz-label { font-family:'Orbitron',monospace; font-size:10px; color:var(--mgi); letter-spacing:2px; font-weight:700; }
  .xyz-input {
    background:transparent; border:none; outline:none; color:#fff;
    font-family:'Orbitron',monospace; font-size:22px; font-weight:900; width:100%; text-align:center;
  }
  .xyz-unit { font-family:'Orbitron',monospace; font-size:9px; color:var(--dim); text-align:center; letter-spacing:1px; }
  .btn-mgi-calc {
    width:100%; padding:16px;
    background:linear-gradient(135deg,#003d2a,#005240); border:1px solid var(--mgi);
    border-radius:12px; color:var(--mgi);
    font-family:'Orbitron',monospace; font-size:13px; font-weight:900; letter-spacing:2px;
    cursor:pointer; transition:all 0.25s; text-transform:uppercase;
    display:flex; align-items:center; justify-content:center; gap:10px;
    box-shadow:0 0 18px rgba(0,255,163,0.15);
  }
  .btn-mgi-calc:hover { background:linear-gradient(135deg,#00553a,#006b50); box-shadow:0 0 28px rgba(0,255,163,0.3); transform:translateY(-1px); }
  .theta-result-grid { display:grid; grid-template-columns:1fr 1fr 1fr; gap:10px; margin:14px 0; }
  .theta-card {
    background:var(--panel2); border:1px solid #1a3028; border-radius:10px;
    padding:12px 10px; text-align:center; transition:border-color 0.4s, box-shadow 0.4s;
  }
  .theta-card.has-val { border-color:var(--mgi); box-shadow:0 0 12px var(--glow-mgi); }
  .theta-label { font-family:'Orbitron',monospace; font-size:10px; color:var(--dim); letter-spacing:1px; margin-bottom:4px; }
  .theta-label b { color:var(--mgi); }
  .theta-value { font-family:'Orbitron',monospace; font-size:26px; font-weight:900; color:#fff; transition:color 0.3s; }
  .theta-value.ok-val  { color:var(--mgi); }
  .theta-value.err-val { color:var(--danger); }
  .theta-unit { font-size:13px; color:var(--dim); }
  .btn-send-robot {
    width:100%; padding:14px;
    background:linear-gradient(135deg,#1a0a00,#2e1400); border:1px solid var(--accent2);
    border-radius:12px; color:var(--accent2);
    font-family:'Orbitron',monospace; font-size:12px; font-weight:900; letter-spacing:2px;
    cursor:pointer; transition:all 0.25s; text-transform:uppercase;
    display:flex; align-items:center; justify-content:center; gap:10px;
    margin-top:8px; box-shadow:0 0 14px rgba(255,107,53,0.12);
  }
  .btn-send-robot:hover { background:linear-gradient(135deg,#2e1a00,#3d2000); box-shadow:0 0 24px rgba(255,107,53,0.3); transform:translateY(-1px); }
  .btn-send-robot:disabled { opacity:0.3; cursor:not-allowed; transform:none; }
  .mgi-info-box {
    background:var(--panel2); border:1px solid var(--border); border-radius:10px;
    padding:12px 14px; font-size:12px; line-height:1.7; color:var(--dim);
  }
  .mgi-info-box b { color:var(--text); }
  .mgi-info-box code { font-family:'Courier New',monospace; color:var(--mgi); font-size:11px; background:rgba(0,255,163,0.06); padding:1px 5px; border-radius:3px; }
  .jac-grid { display:grid; grid-template-columns:1fr 1fr 1fr; gap:6px; margin:8px 0; }
  .jac-cell { background:rgba(0,255,163,0.04); border:1px solid #1a3028; border-radius:7px; padding:6px 8px; text-align:center; }
  .jac-cell .jc-label { font-size:9px; color:var(--dim); font-family:'Orbitron',monospace; letter-spacing:1px; }
  .jac-cell .jc-val   { font-family:'Orbitron',monospace; font-size:13px; color:var(--mgi); font-weight:700; margin-top:2px; }
  .cond-box {
    background:var(--panel2); border-radius:8px; padding:9px 12px; margin-top:8px;
    display:flex; align-items:center; justify-content:space-between; border:1px solid var(--border);
  }
  .cond-label { font-family:'Orbitron',monospace; font-size:10px; color:var(--dim); letter-spacing:1px; }
  .cond-value { font-family:'Orbitron',monospace; font-size:14px; font-weight:900; }
  .cond-ok   { color:var(--ok); }
  .cond-warn { color:var(--warn); }
  .cond-bad  { color:var(--danger); }
  #mgi-send-status {
    text-align:center; margin-top:8px; font-family:'Orbitron',monospace;
    font-size:11px; letter-spacing:1px; min-height:20px; transition:opacity 0.5s;
  }

  /* ══════════════════════════ DATASET TAB ═════════════════════════════ */
  .btn-capture {
    width:100%; padding:16px; margin-bottom:12px;
    background:linear-gradient(135deg,#1a1000,#2e1e00);
    border:2px solid #ffaa00; border-radius:12px; color:#ffaa00;
    font-family:'Orbitron',monospace; font-size:14px; font-weight:900; letter-spacing:2px;
    cursor:pointer; transition:all 0.25s; text-transform:uppercase;
    box-shadow:0 0 20px rgba(255,170,0,0.2);
  }
  .btn-capture:hover { background:linear-gradient(135deg,#2e2000,#3d2800); box-shadow:0 0 30px rgba(255,170,0,0.4); transform:translateY(-1px); }
  .btn-export {
    width:100%; padding:14px; margin-bottom:12px;
    background:linear-gradient(135deg,#002200,#003300);
    border:1px solid #00e676; border-radius:12px; color:#00e676;
    font-family:'Orbitron',monospace; font-size:12px; font-weight:900; letter-spacing:2px;
    cursor:pointer; transition:all 0.25s; text-transform:uppercase;
  }
  .btn-export:hover { background:linear-gradient(135deg,#003300,#004400); box-shadow:0 0 20px rgba(0,230,118,0.3); }
  .btn-clear {
    width:100%; padding:10px; background:transparent;
    border:1px solid var(--danger); border-radius:10px; color:var(--danger);
    font-family:'Orbitron',monospace; font-size:11px; font-weight:700; cursor:pointer; transition:all 0.2s;
  }
  .btn-clear:hover { background:rgba(255,51,102,0.1); }

  .noselect { -webkit-touch-callout:none; -webkit-user-select:none; -moz-user-select:none; user-select:none; }
  </style>
</head>
<body class="noselect">

<!-- ══════════════ BARRE D'ONGLETS ══════════════ -->
<div class="tab-bar">
  <button class="tab-btn active-ctrl" id="tab-btn-ctrl" onclick="switchTab('ctrl')">
    <span>CONTRÔLE<br>MANUEL</span>
  </button>
  <button class="tab-btn" id="tab-btn-mgi" onclick="switchTab('mgi')">
    <span>MGI<br>INVERSE</span>
  </button>
  <button class="tab-btn" id="tab-btn-data" onclick="switchTab('data')">
    <span>📊 DATASET<br>COLLECTE</span>
  </button>
</div>

<!-- ══════════════════════════════════════════════
     TAB 1 — CONTRÔLE MANUEL
════════════════════════════════════════════════ -->
<div class="tab-panel visible" id="panel-ctrl">
  <h1>BRAS ROBOT</h1>
  <p class="subtitle">Contrôle Manuel &amp; Intervalles Sécurisés</p>

  <div class="status-bar">
    <div class="status-badge" id="conn-badge">
      <span id="conn-dot"></span><span id="conn-text">Connexion...</span>
    </div>
    <div class="status-badge ok" id="global-badge">⬤ ANGLES VALIDES</div>
  </div>

  <!-- BASE -->
  <div class="servo-card" id="card_Base">
    <div class="card-header">
      <div class="servo-name">BASE <span>θ₁</span></div>
      <span class="angle-display" id="angle_Base" onclick='showAngleInput("Base")'>90°</span>
    </div>
    <div class="slider-row">
      <span class="limit-label" id="lmin_Base">5°</span>
      <input type="range" min="5" max="165" value="90" id="Base" oninput='onSliderInput("Base",this.value)'>
      <span class="limit-label" id="lmax_Base">165°</span>
    </div>
    <div class="interval-bar-wrap" id="ibar_Base">
      <div class="interval-allowed" id="ibar_allowed_Base"></div>
      <div class="interval-cursor"  id="ibar_cursor_Base"></div>
    </div>
    <div class="interval-labels"><span>5°</span><span>165°</span></div>
    <div class="interval-info">
      <div class="iinfo">Min <b>5°</b></div>
      <div class="iinfo">Max <b>165°</b></div>
      <div class="iinfo">Fixe</div>
    </div>
    <div class="constraint-warn" id="cwarn_Base"></div>
  </div>

  <!-- ÉPAULE -->
  <div class="servo-card" id="card_Epaule">
    <div class="card-header">
      <div class="servo-name">ÉPAULE <span>θ₂</span></div>
      <span class="angle-display" id="angle_Epaule" onclick='showAngleInput("Epaule")'>90°</span>
    </div>
    <div class="slider-row">
      <span class="limit-label" id="lmin_Epaule">90°</span>
      <input type="range" min="90" max="165" value="90" id="Epaule" oninput='onSliderInput("Epaule",this.value)'>
      <span class="limit-label" id="lmax_Epaule">165°</span>
    </div>
    <div class="interval-bar-wrap" id="ibar_Epaule">
      <div class="interval-allowed" id="ibar_allowed_Epaule"></div>
      <div class="interval-cursor"  id="ibar_cursor_Epaule"></div>
    </div>
    <div class="interval-labels"><span>90°</span><span>165°</span></div>
    <div class="interval-info">
      <div class="iinfo">Min <b>90°</b></div>
      <div class="iinfo dynamic" id="imax_badge_Epaule">Max <b id="imax_val_Epaule">160°</b> selon Base</div>
    </div>
    <div class="constraint-warn" id="cwarn_Epaule"></div>
  </div>

  <!-- COUDE -->
  <div class="servo-card" id="card_Coude">
    <div class="card-header">
      <div class="servo-name">COUDE <span>θ₃</span></div>
      <span class="angle-display" id="angle_Coude" onclick='showAngleInput("Coude")'>90°</span>
    </div>
    <div class="slider-row">
      <span class="limit-label" id="lmin_Coude">90°</span>
      <input type="range" min="90" max="180" value="90" id="Coude" oninput='onSliderInput("Coude",this.value)'>
      <span class="limit-label" id="lmax_Coude">130°</span>
    </div>
    <div class="interval-bar-wrap" id="ibar_Coude">
      <div class="interval-allowed" id="ibar_allowed_Coude"></div>
      <div class="interval-cursor"  id="ibar_cursor_Coude"></div>
    </div>
    <div class="interval-labels"><span>90°</span><span>180°</span></div>
    <div class="interval-info">
      <div class="iinfo">Min <b>90°</b></div>
      <div class="iinfo dynamic" id="imax_badge_Coude">Max <b id="imax_val_Coude">130°</b> selon Épaule</div>
    </div>
    <div class="constraint-warn" id="cwarn_Coude"></div>
  </div>

  <!-- GRIPPER -->
  <div class="servo-card" id="card_Gripper">
    <div class="card-header">
      <div class="servo-name">GRIPPER</div>
      <span class="angle-display" id="angle_Gripper" onclick='showAngleInput("Gripper")'>0°</span>
    </div>
    <div class="gripper-bar">
      <span class="gripper-icon" id="gripper_icon">🤏</span>
      <input type="range" min="0" max="180" value="0" id="Gripper" oninput='onSliderInput("Gripper",this.value)' style="flex:1">
    </div>
    <div class="interval-bar-wrap" id="ibar_Gripper">
      <div class="interval-allowed" id="ibar_allowed_Gripper" style="left:0%;width:100%"></div>
      <div class="interval-cursor"  id="ibar_cursor_Gripper"></div>
    </div>
    <div class="interval-labels"><span>0°</span><span>180°</span></div>
    <div class="interval-info">
      <div class="iinfo">Ouvert <b>0°</b></div>
      <div class="iinfo">Fermé <b>180°</b></div>
      <div class="iinfo">Libre</div>
    </div>
  </div>

  <!-- ACTIONS -->
  <div class="actions-grid">
    <button class="btn" id="Record" onclick='onclickButton(this)'>
      <span class="btn-icon">⏺</span>RECORD
    </button>
    <button class="btn" id="Play" onclick='onclickButton(this)'>
      <span class="btn-icon">▶</span>PLAY
    </button>
  </div>
</div><!-- fin panel-ctrl -->


<!-- ══════════════════════════════════════════════
     TAB 2 — MGI INVERSE
════════════════════════════════════════════════ -->
<div class="tab-panel" id="panel-mgi">
  <h1 class="h1-mgi">MGI ROBOT</h1>
  <p class="subtitle">Modèle Géométrique Inverse — Interpolation Polynomiale</p>

  <div class="mgi-section-title">COORDONNÉES CARTÉSIENNES CIBLES</div>
  <div class="xyz-grid">
    <div class="xyz-card">
      <div class="xyz-label">X</div>
      <input class="xyz-input" type="number" id="mgi-x" value="8.85" step="0.1">
      <div class="xyz-unit">cm</div>
    </div>
    <div class="xyz-card">
      <div class="xyz-label">Y</div>
      <input class="xyz-input" type="number" id="mgi-y" value="-0.5" step="0.1">
      <div class="xyz-unit">cm</div>
    </div>
    <div class="xyz-card">
      <div class="xyz-label">Z</div>
      <input class="xyz-input" type="number" id="mgi-z" value="7.6" step="0.1">
      <div class="xyz-unit">cm</div>
    </div>
  </div>

  <button class="btn-mgi-calc" onclick="calcMGI()">
    <span style="font-size:20px">⚡</span>CALCULER LES ANGLES
  </button>

  <div class="mgi-section-title">ANGLES INTERPOLÉS</div>
  <div class="theta-result-grid">
    <div class="theta-card" id="tc1"><div class="theta-label">BASE <b>θ₁</b></div><div class="theta-value" id="tv1">---</div></div>
    <div class="theta-card" id="tc2"><div class="theta-label">ÉPAULE <b>θ₂</b></div><div class="theta-value" id="tv2">---</div></div>
    <div class="theta-card" id="tc3"><div class="theta-label">COUDE <b>θ₃</b></div><div class="theta-value" id="tv3">---</div></div>
  </div>

  <button class="btn-send-robot" id="btn-send" onclick="sendMGItoRobot()" disabled>
    <span>🤖</span>ENVOYER AU ROBOT
  </button>
  <div id="mgi-send-status"></div>

  <div class="mgi-section-title">ANALYSE — JACOBIEN NUMÉRIQUE ∂θ/∂P</div>
  <div class="jac-grid">
    <div class="jac-cell"><div class="jc-label">∂θ₁/∂x</div><div class="jc-val" id="j11">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₁/∂y</div><div class="jc-val" id="j12">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₁/∂z</div><div class="jc-val" id="j13">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₂/∂x</div><div class="jc-val" id="j21">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₂/∂y</div><div class="jc-val" id="j22">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₂/∂z</div><div class="jc-val" id="j23">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₃/∂x</div><div class="jc-val" id="j31">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₃/∂y</div><div class="jc-val" id="j32">—</div></div>
    <div class="jac-cell"><div class="jc-label">∂θ₃/∂z</div><div class="jc-val" id="j33">—</div></div>
  </div>
  <div class="cond-box">
    <span class="cond-label">CONDITIONNEMENT κ(J)</span>
    <span class="cond-value cond-ok" id="cond-val">—</span>
  </div>

  <div class="mgi-section-title">MODÈLE POLYNOMIAL (deg. 2)</div>
  <div class="mgi-info-box">
    <b>Forme :</b> θ(°) = <code>a₀ + a₁·x + a₂·y + a₃·z + a₄·x² + a₅·y² + a₆·z² + a₇·xy + a₈·xz + a₉·yz</code><br>
    <b>Points d'apprentissage :</b> 38 configurations mesurées<br>
    <b>θ₁ ∈</b> [5°, 165°] &nbsp;|&nbsp; <b>θ₂ ∈</b> [90°, 160°] &nbsp;|&nbsp; <b>θ₃ ∈</b> [90°, 150°]<br>
    <b>Contraintes :</b> angles clampés avant envoi au robot
  </div>
</div><!-- fin panel-mgi -->


<!-- ══════════════════════════════════════════════
     TAB 3 — DATASET COLLECTE
════════════════════════════════════════════════ -->
<div class="tab-panel" id="panel-data">
  <h1 class="h1-data">DATASET</h1>
  <p class="subtitle">Collecte Position + Déformation + Masse</p>

  <div class="status-bar">
    <div class="status-badge" id="cam-badge">
      <span id="cam-dot" style="display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--danger);margin-right:5px;"></span>Caméra
    </div>
    <div class="status-badge" id="esp-badge">
      <span id="esp-dot" style="display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--danger);margin-right:5px;"></span>ESP32 ADC
    </div>
    <div class="status-badge ok" id="pts-badge">⬤ 0 points</div>
  </div>

  <div class="mgi-section-title">📷 Position caméra (live)</div>
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:14px;">
    <div style="background:var(--panel2);border:1px solid #1a2d4a;border-radius:10px;padding:12px;text-align:center;">
      <div style="font-family:'Orbitron',monospace;font-size:9px;color:#4fc3f7;letter-spacing:2px;margin-bottom:6px;">X POSITION</div>
      <div style="font-family:'Orbitron',monospace;font-size:22px;font-weight:900;color:#4fc3f7;" id="live-xpx">—</div>
      <div style="font-family:'Orbitron',monospace;font-size:10px;color:#7090b0;">px</div>
    </div>
    <div style="background:var(--panel2);border:1px solid #1a2d4a;border-radius:10px;padding:12px;text-align:center;">
      <div style="font-family:'Orbitron',monospace;font-size:9px;color:#4fc3f7;letter-spacing:2px;margin-bottom:6px;">Y POSITION</div>
      <div style="font-family:'Orbitron',monospace;font-size:22px;font-weight:900;color:#4fc3f7;" id="live-ypy">—</div>
      <div style="font-family:'Orbitron',monospace;font-size:10px;color:#7090b0;">px</div>
    </div>
  </div>

  <div class="mgi-section-title">⚡ Tension ADC ESP32 (live)</div>
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:14px;">
    <div style="background:var(--panel2);border:1px solid var(--border);border-radius:10px;padding:12px;text-align:center;">
      <div style="font-family:'Orbitron',monospace;font-size:9px;color:var(--dim);letter-spacing:2px;margin-bottom:6px;">ADC FILTRÉ</div>
      <div style="font-family:'Orbitron',monospace;font-size:22px;font-weight:900;color:#00ffa3;" id="live-adc">—</div>
      <div style="font-family:'Orbitron',monospace;font-size:10px;color:var(--dim);">/ 4095</div>
    </div>
    <div style="background:var(--panel2);border:1px solid var(--border);border-radius:10px;padding:12px;text-align:center;">
      <div style="font-family:'Orbitron',monospace;font-size:9px;color:var(--dim);letter-spacing:2px;margin-bottom:6px;">TENSION</div>
      <div style="font-family:'Orbitron',monospace;font-size:22px;font-weight:900;color:#00ffa3;" id="live-vadc">—</div>
      <div style="font-family:'Orbitron',monospace;font-size:10px;color:var(--dim);">V</div>
    </div>
  </div>

  <div class="mgi-section-title">🦾 Angles servos actuels</div>
  <div style="background:var(--panel2);border:1px solid var(--border);border-radius:10px;padding:12px;text-align:center;margin-bottom:14px;">
    <div style="font-family:'Orbitron',monospace;font-size:14px;font-weight:900;color:#ff6b35;" id="live-servos">Base:— Épaule:— Coude:—</div>
  </div>

  <div class="mgi-section-title">⚖️ Masse appliquée</div>
  <div style="background:var(--panel2);border:1px solid var(--border);border-radius:10px;padding:12px;display:flex;align-items:center;gap:10px;margin-bottom:14px;">
    <div style="font-family:'Orbitron',monospace;font-size:11px;color:var(--dim);letter-spacing:1px;flex:1;">MASSE </div>
    <button onclick="changeMasse(-100)" style="background:var(--panel);border:1px solid var(--border);border-radius:8px;color:var(--text);font-family:'Orbitron',monospace;font-size:13px;font-weight:700;width:36px;height:36px;cursor:pointer;">−</button>
    <button onclick="changeMasse(-10)"  style="background:var(--panel);border:1px solid var(--border);border-radius:8px;color:var(--text);font-family:'Orbitron',monospace;font-size:11px;font-weight:700;width:40px;height:36px;cursor:pointer;">-10</button>
    <input type="number" id="masse-display" value="0" min="0" step="10"
      oninput="masseG=Math.max(0,parseInt(this.value)||0)"
      style="font-family:'Orbitron',monospace;font-size:20px;font-weight:900;
             color:#ffaa00;background:transparent;border:none;
             border-bottom:2px solid #ffaa00;width:80px;text-align:center;
             outline:none;-moz-appearance:textfield;appearance:textfield;">
    <button onclick="changeMasse(10)"   style="background:var(--panel);border:1px solid var(--border);border-radius:8px;color:var(--text);font-family:'Orbitron',monospace;font-size:11px;font-weight:700;width:40px;height:36px;cursor:pointer;">+10</button>
    <button onclick="changeMasse(100)"  style="background:var(--panel);border:1px solid var(--border);border-radius:8px;color:var(--text);font-family:'Orbitron',monospace;font-size:13px;font-weight:700;width:36px;height:36px;cursor:pointer;">+</button>
  </div>

  <button class="btn-capture" onclick="capturePoint()">⚡ CAPTURER CE POINT</button>

  <div class="mgi-section-title">📋 Points collectés (<span id="nb-pts">0</span>)</div>
  <div style="background:var(--panel2);border:1px solid var(--border);border-radius:10px;overflow:auto;margin-bottom:12px;max-height:300px;">
    <table style="width:100%;border-collapse:collapse;font-size:11px;font-family:'Orbitron',monospace;">
      <thead>
        <tr style="background:#0a1828;">
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">#</th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Base°</th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Ép°</th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Cou°</th>
          <th style="color:#4fc3f7;padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">X px</th>
          <th style="color:#4fc3f7;padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Y px</th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Masse </th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">ADC</th>
          <th style="color:var(--dim);padding:8px 6px;border-bottom:1px solid var(--border);font-size:9px;">Vadc V</th>
        </tr>
      </thead>
      <tbody id="dataset-body">
        <tr><td colspan="9" style="color:var(--dim);padding:20px;text-align:center;">Aucun point — appuie sur CAPTURER</td></tr>
      </tbody>
    </table>
  </div>

  <button class="btn-export" onclick="exportCSV()">⬇ EXPORTER EXCEL (.csv)</button>
  <button class="btn-clear"  onclick="clearDataset()" style="margin-top:8px;">🗑 EFFACER DATASET</button>
</div><!-- fin panel-data -->


<script>
/* ─────────────────────────────────────────────────────────────────────
   NAVIGATION ONGLETS
───────────────────────────────────────────────────────────────────── */
function switchTab(which) {
  ['ctrl','mgi','data'].forEach(function(p) {
    document.getElementById('panel-'+p).classList.toggle('visible', p===which);
    var btn = document.getElementById('tab-btn-'+p);
    btn.className = 'tab-btn' + (p===which ? (' active-'+p) : '');
  });
}

/* ─────────────────────────────────────────────────────────────────────
   WEBSOCKET
───────────────────────────────────────────────────────────────────── */
var ws;
var currentAngles = { Base:90, Epaule:90, Coude:90 };

function initWS() {
  ws = new WebSocket("ws://" + window.location.hostname + "/RobotArmInput");
  ws.onopen    = function() { setConnected(true); };
  ws.onclose   = function() { setConnected(false); setTimeout(initWS, 2000); };
  ws.onmessage = function(event) {
    var kv = event.data.split(",");
    if (kv.length < 2) return;

    // Mise à jour angles courants (pour le Dataset tab)
    if (currentAngles.hasOwnProperty(kv[0])) {
      currentAngles[kv[0]] = parseInt(kv[1]);
      var el = document.getElementById("live-servos");
      if (el) el.textContent =
        "Base:" + currentAngles.Base +
        "° Ép:" + currentAngles.Epaule +
        "° Cou:" + currentAngles.Coude + "°";
    }

    var el2 = document.getElementById(kv[0]);
    if (!el2) return;
    if (kv[0]==="Record" || kv[0]==="Play") {
      el2.className = "btn" + (kv[1]==="ON" ? " on" : "");
      enableDisable(el2);
    } else {
      syncUI(kv[0], parseInt(kv[1]));
    }
  };
}

function setConnected(ok) {
  var dot = document.getElementById("conn-dot");
  var txt = document.getElementById("conn-text");
  dot.className   = ok ? "connected" : "";
  txt.textContent = ok ? "CONNECTÉ" : "DÉCONNECTÉ";
}

function sendWS(key, value) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(key + "," + value);
}

/* ─────────────────────────────────────────────────────────────────────
   CONTRAINTES SERVOS (Tab 1)
───────────────────────────────────────────────────────────────────── */
function getEpauleMax(base)  { return base<=45 ? 135 : base<=90 ? 160 : 90; }
function getCoudeMax(epaule) { return epaule<=110 ? 130 : epaule<=130 ? 115 : 100; }

var vals = { Base:90, Epaule:90, Coude:90, Gripper:0 };

function syncUI(id, value) {
  vals[id] = value;
  var disp = document.getElementById("angle_"+id);
  if (disp) disp.innerText = value+"°";
  var sl = document.getElementById(id);
  if (sl) sl.value = value;
  recomputeConstraints();
}

function recomputeConstraints() {
  var epMax = getEpauleMax(vals.Base);
  var ep = document.getElementById("Epaule");
  ep.max = epMax;
  document.getElementById("lmax_Epaule").textContent     = epMax+"°";
  document.getElementById("imax_val_Epaule").textContent = epMax+"°";
  updateIntervalBar("Epaule",90,165,90,epMax);
  if (vals.Epaule > epMax) {
    vals.Epaule = epMax; ep.value = epMax;
    document.getElementById("angle_Epaule").innerText = epMax+"°";
    sendWS("Epaule", epMax);
    showConstraintWarn("Epaule","Épaule limitée à "+epMax+"° (Base="+vals.Base+"°)");
  } else { hideConstraintWarn("Epaule"); }

  var cdMax = getCoudeMax(vals.Epaule);
  var cd = document.getElementById("Coude");
  cd.max = cdMax;
  document.getElementById("lmax_Coude").textContent     = cdMax+"°";
  document.getElementById("imax_val_Coude").textContent = cdMax+"°";
  updateIntervalBar("Coude",90,180,90,cdMax);
  if (vals.Coude > cdMax) {
    vals.Coude = cdMax; cd.value = cdMax;
    document.getElementById("angle_Coude").innerText = cdMax+"°";
    sendWS("Coude", cdMax);
    showConstraintWarn("Coude","Coude limité à "+cdMax+"° (Épaule="+vals.Epaule+"°)");
  } else { hideConstraintWarn("Coude"); }

  updateIntervalBar("Base",5,165,5,165);
  updateIntervalBar("Gripper",0,180,0,180);
  updateCursor("Base",5,165,vals.Base);
  updateCursor("Epaule",90,165,vals.Epaule);
  updateCursor("Coude",90,180,vals.Coude);
  updateCursor("Gripper",0,180,vals.Gripper);
  setCardState("Base",   vals.Base<=5 || vals.Base>=165);
  setCardState("Epaule", vals.Epaule>=epMax);
  setCardState("Coude",  vals.Coude>=cdMax);
  updateGlobalBadge();
  var pct = vals.Gripper/180;
  document.getElementById("gripper_icon").style.letterSpacing = Math.round(pct*8)+"px";
  highlightIfLimit("Base",   vals.Base,   5,  165);
  highlightIfLimit("Epaule", vals.Epaule, 90, epMax);
  highlightIfLimit("Coude",  vals.Coude,  90, cdMax);
}

function highlightIfLimit(id,val,mn,mx) {
  var el = document.getElementById("angle_"+id);
  if (el) el.classList.toggle("at-limit", val>=mx || val<=mn);
}
function updateIntervalBar(id,absMin,absMax,allowMin,allowMax) {
  var a = document.getElementById("ibar_allowed_"+id);
  if (!a) return;
  var r = absMax-absMin;
  a.style.left  = ((allowMin-absMin)/r*100).toFixed(1)+"%";
  a.style.width = ((allowMax-allowMin)/r*100).toFixed(1)+"%";
}
function updateCursor(id,absMin,absMax,val) {
  var c = document.getElementById("ibar_cursor_"+id);
  if (c) c.style.left = ((val-absMin)/(absMax-absMin)*100).toFixed(1)+"%";
}
function setCardState(id,atLimit) {
  var card = document.getElementById("card_"+id);
  if (card) card.classList.toggle("warning", atLimit);
}
function showConstraintWarn(id,msg) {
  var w = document.getElementById("cwarn_"+id);
  if (w) { w.style.display="block"; w.textContent="⚠ "+msg; }
}
function hideConstraintWarn(id) {
  var w = document.getElementById("cwarn_"+id);
  if (w) w.style.display="none";
}
function updateGlobalBadge() {
  var epMax = getEpauleMax(vals.Base);
  var cdMax = getCoudeMax(vals.Epaule);
  var ok = vals.Base>=5&&vals.Base<=165&&vals.Epaule>=90&&vals.Epaule<=epMax&&vals.Coude>=90&&vals.Coude<=cdMax;
  var badge = document.getElementById("global-badge");
  badge.textContent = ok ? "⬤ ANGLES VALIDES" : "⚠ CORRECTION AUTO";
  badge.className   = "status-badge "+(ok?"ok":"warn");
}
function onSliderInput(id,rawVal) {
  vals[id] = parseInt(rawVal);
  document.getElementById("angle_"+id).innerText = vals[id]+"°";
  recomputeConstraints();
  sendWS(id, vals[id]);
}
function showAngleInput(id) {
  var span = document.getElementById("angle_"+id);
  if (!span) return;
  var cur = parseInt(span.innerText);
  var sl  = document.getElementById(id);
  var mn  = parseInt(sl.min), mx = parseInt(sl.max);
  var input = document.createElement("input");
  input.type="number"; input.min=mn; input.max=mx; input.value=cur; input.className="angle-input";
  span.style.display="none";
  span.parentNode.insertBefore(input, span.nextSibling);
  input.focus(); input.select();
  function apply() {
    var v = parseInt(input.value);
    if (isNaN(v)) v=cur;
    v = Math.max(mn,Math.min(mx,v));
    input.parentNode.removeChild(input);
    span.style.display="";
    onSliderInput(id,v);
  }
  input.addEventListener("keydown",function(e){
    if(e.key==="Enter") apply();
    if(e.key==="Escape"){ input.parentNode.removeChild(input); span.style.display=""; }
  });
  input.addEventListener("blur", apply);
}
function onclickButton(btn) {
  var on = !btn.classList.contains("on");
  btn.className = "btn"+(on?" on":"");
  sendWS(btn.id, on?1:0);
  enableDisable(btn);
}
function enableDisable(btn) {
  var on = btn.classList.contains("on");
  if (btn.id==="Play") {
    ["Base","Epaule","Coude","Gripper"].forEach(function(s){ document.getElementById(s).style.pointerEvents=on?"none":"auto"; });
    document.getElementById("Record").disabled=on;
  }
  if (btn.id==="Record") document.getElementById("Play").disabled=on;
}

/* ─────────────────────────────────────────────────────────────────────
   MGI — COEFFICIENTS POLYNOMIAUX
───────────────────────────────────────────────────────────────────── */
var A1 = [254.658419,-7.078505538,-9.589171478,-32.73090073,-0.042561992,0.015276303,1.422887673,0.263426196,0.963070364,0.280246887];
var A2 = [221.6334099,1.587733632,-1.267901546,-37.59758876,0.228371837,0.225105182,2.188618408,-0.008554663,-0.065448908,0.160672783];
var A3 = [283.5345025,1.364554171,-2.531302853,-70.36113217,0.063527231,0.101909565,5.68763268,-0.006886637,-0.06585599,0.405447691];

function phi(x,y,z) { return [1,x,y,z,x*x,y*y,z*z,x*y,x*z,y*z]; }
function dot(v,w)   { var s=0; for(var i=0;i<v.length;i++) s+=v[i]*w[i]; return s; }
function predictMGI(x,y,z) {
  var p=phi(x,y,z);
  return { t1:dot(p,A1), t2:dot(p,A2), t3:dot(p,A3) };
}

/* ─────────────────────────────────────────────────────────────────────
   MGI — CALCUL + AFFICHAGE
───────────────────────────────────────────────────────────────────── */
var mgiAngles = null;

function calcMGI() {
  var x=parseFloat(document.getElementById("mgi-x").value);
  var y=parseFloat(document.getElementById("mgi-y").value);
  var z=parseFloat(document.getElementById("mgi-z").value);
  if (isNaN(x)||isNaN(y)||isNaN(z)) { setMGIError("Valeurs invalides"); return; }

  var res=predictMGI(x,y,z);
  var t1=Math.round(Math.max(5,  Math.min(165,res.t1)));
  var t2=Math.round(Math.max(90, Math.min(160,res.t2)));
  var t3=Math.round(Math.max(90, Math.min(150,res.t3)));
  mgiAngles={t1:t1,t2:t2,t3:t3};

  function showTheta(tc,tv,val,raw) {
    document.getElementById(tc).classList.add("has-val");
    var el=document.getElementById(tv);
    el.innerHTML = val+'<span class="theta-unit">°</span>';
    el.className = "theta-value "+(Math.abs(val-raw)<2?"ok-val":"err-val");
  }
  showTheta("tc1","tv1",t1,res.t1);
  showTheta("tc2","tv2",t2,res.t2);
  showTheta("tc3","tv3",t3,res.t3);
  document.getElementById("btn-send").disabled=false;
  document.getElementById("mgi-send-status").textContent="";

  var h=0.05, axes=[[h,0,0],[0,h,0],[0,0,h]], J=[];
  for (var c=0;c<3;c++) {
    var rp=predictMGI(x+axes[c][0],y+axes[c][1],z+axes[c][2]);
    var rm=predictMGI(x-axes[c][0],y-axes[c][1],z-axes[c][2]);
    J.push([(rp.t1-rm.t1)/(2*h),(rp.t2-rm.t2)/(2*h),(rp.t3-rm.t3)/(2*h)]);
  }
  var ids=[["j11","j12","j13"],["j21","j22","j23"],["j31","j32","j33"]];
  for (var r=0;r<3;r++)
    for (var c2=0;c2<3;c2++)
      document.getElementById(ids[r][c2]).textContent=J[c2][r].toFixed(3);

  var Jmat=[[J[0][0],J[1][0],J[2][0]],[J[0][1],J[1][1],J[2][1]],[J[0][2],J[1][2],J[2][2]]];
  var cond=condApprox(Jmat);
  var condEl=document.getElementById("cond-val");
  condEl.textContent=cond<1e4?cond.toFixed(1):cond.toExponential(2);
  condEl.className="cond-value "+(cond<100?"cond-ok":cond<1e4?"cond-warn":"cond-bad");
}

function setMGIError(msg) {
  ["tv1","tv2","tv3"].forEach(function(id){ document.getElementById(id).textContent="ERR"; document.getElementById(id).className="theta-value err-val"; });
  document.getElementById("mgi-send-status").style.color="var(--danger)";
  document.getElementById("mgi-send-status").textContent="✗ "+msg;
}
function condApprox(M) {
  var norms=[0,1,2].map(function(c){ return Math.sqrt(M[0][c]*M[0][c]+M[1][c]*M[1][c]+M[2][c]*M[2][c]); });
  var mx=Math.max.apply(null,norms);
  var mn=Math.min.apply(null,norms.filter(function(v){ return v>1e-9; }));
  return mn<1e-9?9999:mx/mn;
}

function sendMGItoRobot() {
  if (!mgiAngles) return;
  var st=document.getElementById("mgi-send-status");
  if (!ws||ws.readyState!==WebSocket.OPEN) { st.style.color="var(--danger)"; st.textContent="✗ WebSocket non connecté"; return; }
  sendWS("Base",   mgiAngles.t1);
  setTimeout(function(){ sendWS("Epaule",mgiAngles.t2); }, 300);
  setTimeout(function(){ sendWS("Coude", mgiAngles.t3); }, 600);
  setTimeout(function(){ syncUI("Base",mgiAngles.t1); syncUI("Epaule",mgiAngles.t2); syncUI("Coude",mgiAngles.t3); }, 700);
  st.style.color="var(--mgi)";
  st.textContent="✓ Envoyé — θ₁="+mgiAngles.t1+"°  θ₂="+mgiAngles.t2+"°  θ₃="+mgiAngles.t3+"°";
  setTimeout(function(){ st.textContent=""; }, 4000);
}

/* ─────────────────────────────────────────────────────────────────────
   DATASET — FLASK POLLING + COLLECTE
   NOTE : FLASK_URL pointe vers le serveur Python qui fournit
          la position caméra (x_mm, y_mm). Modifier si besoin.
───────────────────────────────────────────────────────────────────── */
var FLASK_URL  = "http://localhost:5000";
var liveData   = {};
var masseG     = 0;
var dataset    = [];

function pollFlask() {
  fetch(FLASK_URL + "/data")
    .then(function(r){ return r.json(); })
    .then(function(d){
      liveData = d;
      var camOk = !!d.camera_ok;
      var espOk = !!d.esp_ok;
      var camDot=document.getElementById("cam-dot"), camBadge=document.getElementById("cam-badge");
      var espDot=document.getElementById("esp-dot"), espBadge=document.getElementById("esp-badge");
      camDot.style.background   = camOk ? "#00e676" : "var(--danger)";
      camBadge.style.borderColor= camOk ? "#00e676" : "var(--danger)";
      espDot.style.background   = espOk ? "#00e676" : "var(--danger)";
      espBadge.style.borderColor= espOk ? "#00e676" : "var(--danger)";
      document.getElementById("live-xpx").textContent  = d.x_px    != null ? d.x_px    : "—";
      document.getElementById("live-ypy").textContent  = d.y_px    != null ? d.y_px    : "—";
      document.getElementById("live-adc").textContent  = d.adc     != null ? d.adc     : "—";
      document.getElementById("live-vadc").textContent = d.vadc    != null ? d.vadc    : "—";
    })
    .catch(function(){
      document.getElementById("cam-dot").style.background = "var(--danger)";
      document.getElementById("esp-dot").style.background = "var(--danger)";
    });
}

function changeMasse(delta) {
  var el = document.getElementById("masse-display");
  masseG = Math.max(0, (parseInt(el.value) || 0) + delta);
  el.value = masseG;
}

function capturePoint() {
  masseG = Math.max(0, parseInt(document.getElementById("masse-display").value) || 0);
  var pt = {
    id:     dataset.length+1,
    ts:     new Date().toLocaleTimeString(),
    base:   currentAngles.Base,
    epaule: currentAngles.Epaule,
    coude:  currentAngles.Coude,
    x_px:   liveData.x_px  !== undefined ? liveData.x_px  : null,
    y_px:   liveData.y_px  !== undefined ? liveData.y_px  : null,
    masse:  masseG,
    adc:    liveData.adc   !== undefined ? liveData.adc   : null,
    vadc:   liveData.vadc  !== undefined ? liveData.vadc  : null
  };
  dataset.push(pt);
  addRowToTable(pt);
  document.getElementById("nb-pts").textContent    = dataset.length;
  document.getElementById("pts-badge").textContent = "⬤ "+dataset.length+" points";
  var flash=document.createElement("div");
  flash.style.cssText="position:fixed;top:0;left:0;right:0;bottom:0;background:rgba(255,170,0,0.12);pointer-events:none;animation:flashAnim 0.4s ease-out forwards;";
  document.body.appendChild(flash);
  setTimeout(function(){ if(flash.parentNode) flash.parentNode.removeChild(flash); }, 400);
}

function addRowToTable(pt) {
  var tbody=document.getElementById("dataset-body");
  if (dataset.length===1) tbody.innerHTML="";
  var tr=document.createElement("tr");
  tr.style.background="rgba(255,170,0,0.08)";
  [pt.id,pt.base,pt.epaule,pt.coude,
   pt.x_px!==null?pt.x_px:"—", pt.y_px!==null?pt.y_px:"—",
   pt.masse, pt.adc!==null?pt.adc:"—", pt.vadc!==null?pt.vadc:"—"
  ].forEach(function(v){
    var td=document.createElement("td");
    td.style.cssText="padding:7px 6px;border-bottom:1px solid rgba(30,45,74,0.5);text-align:center;color:var(--text);";
    td.textContent=v; tr.appendChild(td);
  });
  tbody.appendChild(tr);
  tr.scrollIntoView({behavior:"smooth"});
  setTimeout(function(){ tr.style.background=""; }, 1000);
}

function exportCSV() {
  if (!dataset.length) { alert("Aucun point à exporter !"); return; }
  var lines=["ID,Timestamp,Base_deg,Epaule_deg,Coude_deg,X_px,Y_px,Masse_g,ADC,Vadc_V"];
  dataset.forEach(function(pt){
    lines.push([pt.id,pt.ts,pt.base,pt.epaule,pt.coude,
      pt.x_px!==null?pt.x_px:"", pt.y_px!==null?pt.y_px:"",
      pt.masse, pt.adc!==null?pt.adc:"", pt.vadc!==null?pt.vadc:""].join(","));
  });
  var blob=new Blob([lines.join("\n")],{type:"text/csv;charset=utf-8;"});
  var url=URL.createObjectURL(blob);
  var a=document.createElement("a");
  a.href=url; a.download="dataset_robot_"+new Date().toISOString().slice(0,10)+".csv";
  a.click(); URL.revokeObjectURL(url);
}

function clearDataset() {
  if (!confirm("Effacer tous les points ?")) return;
  dataset=[];
  document.getElementById("dataset-body").innerHTML=
    "<tr><td colspan='9' style='color:var(--dim);padding:20px;text-align:center;'>Aucun point</td></tr>";
  document.getElementById("nb-pts").textContent="0";
  document.getElementById("pts-badge").textContent="⬤ 0 points";
}

/* ─────────────────────────────────────────────────────────────────────
   INIT — hookAngles est maintenant au niveau global (bug corrigé)
───────────────────────────────────────────────────────────────────── */
window.onload = function() {
  initWS();
  recomputeConstraints();
  setInterval(pollFlask, 500);
};

/* Style flash (keyframes injectés dynamiquement) */
var styleSheet = document.createElement("style");
styleSheet.textContent = "@keyframes flashAnim { 0%{opacity:1} 100%{opacity:0} }";
document.head.appendChild(styleSheet);
</script>
</body>
</html>
)HTMLHOMEPAGE";

// ═══════════════════════════════════════════════════════════════════════════
//  PROTOTYPES
// ═══════════════════════════════════════════════════════════════════════════
void sendCurrentRobotArmState();
void writeServoValues(int servoIndex, int value);
void playRecordedRobotArmSteps();
void setUpPinModes();
void initADCBuffer();
void updateADCFilter();

// ═══════════════════════════════════════════════════════════════════════════
//  WEBSOCKET EVENT
// ═══════════════════════════════════════════════════════════════════════════
void onRobotArmInputWebSocketEvent(AsyncWebSocket *server,
                                   AsyncWebSocketClient *client,
                                   AwsEventType type,
                                   void *arg,
                                   uint8_t *data,
                                   size_t len)
{
  switch (type)
  {
    case WS_EVT_CONNECT:
      Serial.printf("WS client #%u connecté depuis %s\n", client->id(), client->remoteIP().toString().c_str());
      sendCurrentRobotArmState();
      break;

    case WS_EVT_DISCONNECT:
      Serial.printf("WS client #%u déconnecté\n", client->id());
      break;

    case WS_EVT_DATA:
    {
      AwsFrameInfo *info = (AwsFrameInfo*)arg;
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)
      {
        std::string myData = "";
        myData.assign((char*)data, len);
        std::istringstream ss(myData);
        std::string key, value;
        std::getline(ss, key, ',');
        std::getline(ss, value, ',');
        Serial.printf("Key [%s] Value [%s]\n", key.c_str(), value.c_str());
        int valueInt = atoi(value.c_str());

        if (key == "Record") {
          recordSteps = valueInt;
          if (recordSteps) { recordedSteps.clear(); previousTimeInMilli = millis(); }
        }
        else if (key == "Play") {
          playRecordedSteps = valueInt;
        }
        else if (key == "Base") {
          valueInt = max(5, min(165, valueInt));
          writeServoValues(0, valueInt);
        }
        else if (key == "Epaule") {
          int baseAngle = servoPins[0].servo.read();
          int epMax = (baseAngle <= 45) ? 135 : (baseAngle <= 90) ? 160 : 90;
          valueInt = max(90, min(epMax, valueInt));
          writeServoValues(1, valueInt);
        }
        else if (key == "Coude") {
          int epAngle = servoPins[1].servo.read();
          int cdMax = (epAngle <= 110) ? 130 : (epAngle <= 130) ? 115 : 100;
          valueInt = max(90, min(cdMax, valueInt));
          writeServoValues(2, valueInt);
        }
        else if (key == "Gripper") {
          writeServoValues(3, valueInt);
        }
      }
      break;
    }
    default: break;
  }
}

// ═══════════════════════════════════════════════════════════════════════════
//  FONCTIONS ROBOT
// ═══════════════════════════════════════════════════════════════════════════
void handleRoot(AsyncWebServerRequest *request) {
  request->send_P(200, "text/html", htmlHomePage);
}
void handleNotFound(AsyncWebServerRequest *request) {
  request->send(404, "text/plain", "File Not Found");
}

void sendCurrentRobotArmState() {
  for (int i = 0; i < (int)servoPins.size(); i++)
    wsRobotArmInput.textAll(servoPins[i].servoName + "," + servoPins[i].servo.read());
  wsRobotArmInput.textAll(String("Record,") + (recordSteps ? "ON" : "OFF"));
  wsRobotArmInput.textAll(String("Play,")   + (playRecordedSteps ? "ON" : "OFF"));
}

void writeServoValues(int servoIndex, int value) {
  if (recordSteps) {
    RecordedStep step;
    if (recordedSteps.size() == 0) {
      for (int i = 0; i < (int)servoPins.size(); i++) {
        step.servoIndex  = i;
        step.value       = servoPins[i].servo.read();
        step.delayInStep = 0;
        recordedSteps.push_back(step);
      }
    }
    unsigned long now = millis();
    step.servoIndex  = servoIndex;
    step.value       = value;
    step.delayInStep = (int)(now - previousTimeInMilli);
    recordedSteps.push_back(step);
    previousTimeInMilli = now;
  }
  servoPins[servoIndex].servo.write(value);
  wsRobotArmInput.textAll(servoPins[servoIndex].servoName + "," + value);
}

void playRecordedRobotArmSteps() {
  if (recordedSteps.size() == 0) return;
  for (int i = 0; i < 4 && playRecordedSteps; i++) {
    RecordedStep &step = recordedSteps[i];
    int cur = servoPins[step.servoIndex].servo.read();
    while (cur != step.value && playRecordedSteps) {
      cur = (cur > step.value) ? cur-1 : cur+1;
      servoPins[step.servoIndex].servo.write(cur);
      wsRobotArmInput.textAll(servoPins[step.servoIndex].servoName + "," + cur);
      delay(50);
    }
  }
  delay(2000);
  for (size_t i = 4; i < recordedSteps.size() && playRecordedSteps; i++) {
    RecordedStep &step = recordedSteps[i];
    delay(step.delayInStep);
    servoPins[step.servoIndex].servo.write(step.value);
    wsRobotArmInput.textAll(servoPins[step.servoIndex].servoName + "," + step.value);
  }
}

void setUpPinModes() {
  for (int i = 0; i < (int)servoPins.size(); i++) {
    servoPins[i].servo.attach(servoPins[i].servoPin);
    servoPins[i].servo.write(servoPins[i].initialPosition);
  }
}

// ═══════════════════════════════════════════════════════════════════════════
//  FONCTIONS ADC FILTRÉ
// ═══════════════════════════════════════════════════════════════════════════
void initADCBuffer() {
  analogReadResolution(12);
  for (int i = 0; i < N_ADC; i++) {
    adcBuffer[i] = analogRead(adcPin);
    adcSomme    += adcBuffer[i];
  }
}

void updateADCFilter() {
  adcSomme          -= adcBuffer[adcIndex];
  adcBuffer[adcIndex] = analogRead(adcPin);
  adcSomme          += adcBuffer[adcIndex];
  adcIndex           = (adcIndex + 1) % N_ADC;
  adcFiltre          = (int)(adcSomme / N_ADC);
  adcVadc            = (adcFiltre / 4095.0f) * Vcc;
}

// ═══════════════════════════════════════════════════════════════════════════
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  setUpPinModes();
  initADCBuffer();

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connexion WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nWiFi connecté ! IP : " + WiFi.localIP().toString());

  server.on("/", HTTP_GET, handleRoot);
  server.onNotFound(handleNotFound);
  wsRobotArmInput.onEvent(onRobotArmInputWebSocketEvent);
  server.addHandler(&wsRobotArmInput);
  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  wsRobotArmInput.cleanupClients();

  // Mise à jour filtre ADC (~20 Hz)
  static unsigned long lastADC = 0;
  if (millis() - lastADC >= 50) {
    lastADC = millis();
    updateADCFilter();
    // Envoi sur Serial pour le serveur Flask Python (format "DATA,adc,vadc")
    Serial.print("DATA,");
    Serial.print(adcFiltre);
    Serial.print(",");
    Serial.println(adcVadc, 4);
  }

  if (playRecordedSteps) playRecordedRobotArmSteps();
}
