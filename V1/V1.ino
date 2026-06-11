#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <TMCStepper.h>   
#include "FastAccelStepper.h" 

// --- Pins (ESP32-S3 Configuration) ---
const int STEP_PIN = 1;
const int DIR_PIN  = 2;  
const int EN_PIN   = 4;  
const int inputPin = 5; // PWM or Analog Input

// TMC UART Pins (Single Wire on GPIO 17)
const int RX_PIN = 17;
const int TX_PIN = 17;

// --- Driver & Hardware Stepper Engine Setup ---
#define SERIAL_PORT Serial1 
#define R_SENSE 0.11f       
TMC2209Stepper driver(&SERIAL_PORT, R_SENSE, 0b00);
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper = NULL;

// --- Thread Safety (Spinlock) ---
portMUX_TYPE paramMux = portMUX_INITIALIZER_UNLOCKED;

// --- System Parameters ---
int tmcCurrent = 800;      
int tmcMicrosteps = 16;
bool tmcStealth = true;

float maxSpeedVal = 15000.0;  
float tolerance = 0.5;        
float maxDeg = 180.0;
float gearRatio = 1.0;

float targetDeg = 0.0;
float currentDeg = 0.0;
int controlMode = 0;          
float filterAlpha = 0.15;

// --- TD + 1st-Order ADRC Controller Variables ---
float td_r = 50.0; // Tracking Speed 
float wc = 20.0;   // Controller Bandwidth (Can be higher now)
float wo = 60.0;   // Observer Bandwidth
float b0 = 1.0;    // Expected gain (Keep near 1.0 for velocity tracking)

// Tracking Differentiator (TD) States
float v1 = 0.0; // Ideal planned position
float v2 = 0.0; // Ideal planned velocity

// First-Order ADRC States
float z1 = 0.0; // Estimated Position
float z2 = 0.0; // Estimated Total Disturbance (Velocity Dimension)
float last_u = 0.0; // Previous VELOCITY command

// --- Timing & Velocity Variables ---
unsigned long lastLoopTime = 0;
float lastDegForVel = 0.0;
float actualVelDegFilter = 0.0; 

// --- Encoder Variables ---
int lastRaw = 0;
long totalRaw = 0;
long homeOffset = 0;
volatile unsigned long pulseStart = 0;
volatile int pulseWidth = 0;

Preferences prefs; 
AsyncWebServer server(80);

void IRAM_ATTR handlePWM() {
  if (digitalRead(inputPin) == HIGH) pulseStart = micros();
  else pulseWidth = micros() - pulseStart;
}

void updateEncoder() {
  Wire.beginTransmission(0x36);
  Wire.write(0x0E);
  if (Wire.endTransmission() != 0) return;

  Wire.requestFrom(0x36, 2);
  if (Wire.available() >= 2) {
    int raw = (Wire.read() << 8) | Wire.read();
    int diff = raw - lastRaw;
    
    if (diff > 2048) diff -= 4096;
    if (diff < -2048) diff += 4096;
    
    totalRaw += diff;
    lastRaw = raw;
    currentDeg = ((totalRaw - homeOffset) * (360.0 / 4096.0)) * gearRatio;
  }
}

// --- Core 1 RTOS Loop (Dedicated TD + 1st-Order LADRC) ---
void controlLoopTask(void * pvParameters) {
  lastLoopTime = micros();
  lastDegForVel = currentDeg;
  
  for(;;) {
    updateEncoder();

    portENTER_CRITICAL(&paramMux);
    float safeTarget = targetDeg;
    float safeTdR = td_r, safeWc = wc, safeWo = wo, safeB0 = b0;
    float safeTol = tolerance;
    float safeMaxSpeed = maxSpeedVal;
    int safeMode = controlMode;
    portEXIT_CRITICAL(&paramMux);

    // 1. Process Input Signals
    float rawInput = safeTarget;
    if (safeMode == 1 && pulseWidth > 800 && pulseWidth < 2200) {
      rawInput = map(pulseWidth, 1000, 2000, 0, maxDeg);
    } else if (safeMode == 2) {
      int analogVal = 0;
      for(int i=0; i<4; i++) analogVal += analogRead(inputPin); 
      rawInput = map(analogVal / 4, 0, 4095, 0, maxDeg);
    }

    if (safeMode != 0) {
      safeTarget = (filterAlpha * rawInput) + ((1.0 - filterAlpha) * safeTarget);
      portENTER_CRITICAL(&paramMux);
      targetDeg = safeTarget; 
      portEXIT_CRITICAL(&paramMux);
    }

    // 2. Timing and Actual Velocity
    unsigned long now = micros();
    float dt = (now - lastLoopTime) / 1000000.0;
    if (dt <= 0.0) dt = 0.004; 
    lastLoopTime = now;

    float rawVelDeg = (currentDeg - lastDegForVel) / dt;
    lastDegForVel = currentDeg;
    actualVelDegFilter = (0.3 * rawVelDeg) + (0.7 * actualVelDegFilter);
    float actualVelHz = (actualVelDegFilter * 200.0 * tmcMicrosteps * gearRatio) / 360.0;

    // 3. Tracking Differentiator (TD)
    float fh = -safeTdR * safeTdR * (v1 - safeTarget) - 2.0 * safeTdR * v2;
    v1 += v2 * dt;
    v2 += fh * dt;

    // 4. FIRST-ORDER ADRC - Extended State Observer (LESO)
    float beta1 = 2.0 * safeWo;
    float beta2 = safeWo * safeWo;
    
    float e_obs = z1 - currentDeg;
    z1 += (z2 - beta1 * e_obs + safeB0 * last_u) * dt;
    z2 += (-beta2 * e_obs) * dt;

    // Anti-Windup for the Observer Disturbance
    float maxDisturbanceDegSec = (safeMaxSpeed * 360.0) / (200.0 * tmcMicrosteps * gearRatio);
    if (z2 > maxDisturbanceDegSec) z2 = maxDisturbanceDegSec;
    if (z2 < -maxDisturbanceDegSec) z2 = -maxDisturbanceDegSec;

    // 5. Control Law & Execution
    float error = safeTarget - currentDeg;
    float speedCmdHz = 0.0;
    float absSpeedCmd = 0.0;

    if (abs(error) < safeTol && abs(safeTarget - v1) < 0.1) {
      stepper->stopMove(); 
      last_u = 0.0;
      z2 *= 0.9; // Bleed off disturbance state when at rest
    } else {
      // First-Order Feedback Law
      float u0 = safeWc * (v1 - z1) + v2; // Proportional + Feedforward
      float u = (u0 - z2) / safeB0;       // u is DIRECTLY the desired velocity in deg/sec
      
      // Enforce physical maximums
      float maxSpeedDegSec = maxDisturbanceDegSec;
      if (u > maxSpeedDegSec) u = maxSpeedDegSec;
      if (u < -maxSpeedDegSec) u = -maxSpeedDegSec;

      speedCmdHz = (u * 200.0 * tmcMicrosteps * gearRatio) / 360.0;
      absSpeedCmd = abs(speedCmdHz);
      float absActualVel = abs(actualVelHz);

      // FOC Stall Catch & Magnetic Phase Re-Alignment
      float slipHz = absSpeedCmd - absActualVel;
      float dynamicMaxSpeed = safeMaxSpeed;

      if (slipHz > 1200.0) {
        dynamicMaxSpeed = absActualVel + 400.0;
      } else {
        dynamicMaxSpeed = safeMaxSpeed;
      }

      if (dynamicMaxSpeed < 800.0) dynamicMaxSpeed = 800.0; 
      
      if (absSpeedCmd > dynamicMaxSpeed) {
        absSpeedCmd = dynamicMaxSpeed;
        u = (speedCmdHz > 0 ? 1 : -1) * ((absSpeedCmd * 360.0) / (200.0 * tmcMicrosteps * gearRatio));
      }

      // Execute hardware movement
      if (absSpeedCmd > 0) {
        stepper->setSpeedInHz(absSpeedCmd);
        stepper->applySpeedAcceleration(); 
        
        if (u > 0) stepper->runForward();
        else stepper->runBackward();
      }
      
      last_u = u; // Store velocity output for next ESO loop
    }
    
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// --- HTML Dashboard Visuals ---
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><title>TD-LADRC Servo Controller</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  body { font-family: sans-serif; text-align: center; background: #1a1a1a; color: white; padding: 20px; }
  .card { background: #2d2d2d; padding: 20px; border-radius: 15px; display: inline-block; width: 450px; border: 1px solid #444; max-width: 100%; box-sizing: border-box; }
  .btn { padding: 12px; margin: 5px; cursor: pointer; border: none; border-radius: 8px; font-weight: bold; width: 45%; }
  .on { background: #2ecc71; color: white; }
  .save { background: #3498db; color: white; width: 93%; }
  input, select { width: 85%; padding: 10px; margin: 10px 0; border-radius: 5px; background: #444; color: white; border: none; }
  .row { display: flex; justify-content: space-around; align-items: center; margin: 5px 0; }
  .row input, .row select { width: 75px; text-align: center; }
  .stats { display: flex; justify-content: space-between; background: #111; padding: 10px; border-radius: 8px; margin-bottom: 15px; }
  .stat-box { width: 45%; }
  .stat-val { font-size: 1.6em; font-weight: bold; }
  h4 { margin-bottom: 5px; color: #bbb; }
</style></head>
<body>
  <div class="card">
    <h2>Smart Stepper</h2>
    <div class="stats">
      <div class="stat-box"><div style="font-size:12px; color:#aaa;">Target&deg;</div><div class="stat-val" id="tgt">0.0</div></div>
      <div class="stat-box"><div style="font-size:12px; color:#aaa;">Current&deg;</div><div class="stat-val" id="pos" style="color:#2ecc71;">0.0</div></div>
    </div>
    <hr>
    <h4>Control & Limits</h4>
    <select id="mode">
      <option value="0">Web Dashboard</option>
      <option value="1">External PWM</option>
      <option value="2">Analog Signal</option>
    </select>
    <div class="row"> Ratio: <input type="text" id="ratio"> MaxLimits: <input type="text" id="mDeg"> </div>
 
    <hr>
    <h4>TD + ADRC Tuning</h4>
    <div class="row"> 
      TD(r):<input type="number" id="tdr" step="1.0"> 
      Wc:<input type="number" id="wc" step="1.0"> 
    </div>
    <div class="row"> 
      Wo:<input type="number" id="wo" step="1.0"> 
      b0:<input type="number" id="b0" step="1.0"> 
    </div>

    <hr>
    <h4>TMC UART Setup</h4>
    <div class="row"> 
      mA:<input type="number" id="tmcC" step="50"> 
      M-Step:<select id="tmcM"><option value="4">4</option><option value="8">8</option><option value="16">16</option><option value="32">32</option><option value="64">64</option></select>
      Chop:<select id="tmcS"><option value="1">Stealth</option><option value="0">Spread</option></select>
    </div>
    <hr>
    <h4>Hardware Boundaries</h4>
    <div class="row"> Max Speed (Hz):<input type="text" id="sp"> Tol&deg;:<input type="text" id="t" style="width:75px;"> </div>
    
    <button class="btn save" onclick="saveSettings()">APPLY & SAVE</button>
    <hr>
    <button class="btn on" onclick="fetch('/sethome')">SET ZERO</button>
    <input type="number" id="moveVal" placeholder="Degrees" style="width: 120px; margin-left:10px;">
    <button class="btn on" style="width:93%; background:#9b59b6; margin-top:10px;" onclick="move()">WEB MOVE</button>
  </div>
<script>
  function move() { fetch('/move?val=' + document.getElementById('moveVal').value); }
  function saveSettings() {
    const p = {
      sp: document.getElementById('sp').value, t: document.getElementById('t').value,
      m: document.getElementById('mode').value, max: document.getElementById('mDeg').value, r: document.getElementById('ratio').value,
      tmcC: document.getElementById('tmcC').value, tmcM: document.getElementById('tmcM').value, tmcS: document.getElementById('tmcS').value,
      tdr: document.getElementById('tdr').value, wc: document.getElementById('wc').value, wo: document.getElementById('wo').value, b0: document.getElementById('b0').value
    };
    fetch(`/save?` + new URLSearchParams(p)).then(() => alert("Hardware & LADRC Profiles Updated!"));
  }
  fetch('/getparams').then(r => r.json()).then(data => {
    document.getElementById('sp').value = data.sp; document.getElementById('t').value = data.t;
    document.getElementById('mode').value = data.m; document.getElementById('mDeg').value = data.max; document.getElementById('ratio').value = data.r;
    document.getElementById('tmcC').value = data.tmcC; document.getElementById('tmcM').value = data.tmcM; document.getElementById('tmcS').value = data.tmcS;
    document.getElementById('tdr').value = data.tdr; document.getElementById('wc').value = data.wc; document.getElementById('wo').value = data.wo; document.getElementById('b0').value = data.b0;
  });
  setInterval(() => { 
    fetch('/status').then(r => r.json()).then(data => { 
      document.getElementById('pos').innerText = data.pos; 
      document.getElementById('tgt').innerText = data.tgt;
    }); 
  }, 250);
</script></body></html>)rawliteral";

void setup() {
  Serial.begin(115200);
  
  // Single-Wire Half Duplex Setup via Hardware Serial 1
  SERIAL_PORT.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN); 
  Serial1.setMode(UART_MODE_RS485_HALF_DUPLEX);

  Wire.begin(); 
  Wire.setClock(400000); 
  Wire.setTimeOut(20); 
  
  // Initialize FastAccelStepper Engine
  engine.init();
  stepper = engine.stepperConnectToPin(STEP_PIN);
  if (stepper) {
    stepper->setDirectionPin(DIR_PIN);
    stepper->setEnablePin(EN_PIN, false); 
    stepper->setAutoEnable(false);       
  }

  // Load Parameters from Flash Memory
  prefs.begin("servo-data", false);
  homeOffset = prefs.getLong("offset", 0);
  maxSpeedVal = prefs.getFloat("sp", 15000.0);
  tolerance = prefs.getFloat("tol", 0.5);
  maxDeg = prefs.getFloat("maxDeg", 180.0);
  gearRatio = prefs.getFloat("ratio", 1.0);
  controlMode = prefs.getInt("mode", 0);
  
  tmcCurrent = prefs.getInt("tmcC", 800);
  tmcMicrosteps = prefs.getInt("tmcM", 16);
  tmcStealth = prefs.getInt("tmcS", 1);
  
  td_r = prefs.getFloat("tdr", 50.0);
  wc = prefs.getFloat("wc", 10.0);
  wo = prefs.getFloat("wo", 30.0);
  b0 = prefs.getFloat("b0", 10.0);

  // Configure TMC Chip Hardware Configuration
  driver.begin();
  driver.toff(5);                
  driver.rms_current(tmcCurrent); 
  driver.microsteps(tmcMicrosteps); 
  driver.en_spreadCycle(!tmcStealth);

  if (stepper) {
    // Override the hardware planner - We handle the mathematical ramp now!
    stepper->setAcceleration(500000); 
    stepper->setSpeedInHz(maxSpeedVal);
  }

  // Initial Read on startup
  Wire.beginTransmission(0x36); Wire.write(0x0E); Wire.endTransmission();
  Wire.requestFrom(0x36, 2);
  if (Wire.available() >= 2) {
    lastRaw = (Wire.read() << 8) | Wire.read();
    totalRaw = lastRaw;
  }
  updateEncoder();
  targetDeg = currentDeg;
  lastDegForVel = currentDeg;
  
  // Pre-load observer and TD states
  z1 = currentDeg; 
  v1 = currentDeg;

  if (controlMode == 1) attachInterrupt(digitalPinToInterrupt(inputPin), handlePWM, CHANGE);
  xTaskCreatePinnedToCore(controlLoopTask, "StepperLoop", 4096, NULL, 1, NULL, 1);

  WiFi.softAP("ClosedLoop_Stepper", "");

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *f){ f->send_P(200, "text/html", index_html); });
  
  server.on("/save", [](AsyncWebServerRequest *f){
    portENTER_CRITICAL(&paramMux);
    
    if (f->hasParam("sp")) maxSpeedVal = f->getParam("sp")->value().toFloat();
    if (f->hasParam("t")) tolerance = f->getParam("t")->value().toFloat();
    if (f->hasParam("max")) maxDeg = f->getParam("max")->value().toFloat();
    if (f->hasParam("r")) gearRatio = f->getParam("r")->value().toFloat();
    
    if (f->hasParam("tmcC")) tmcCurrent = f->getParam("tmcC")->value().toInt();
    if (f->hasParam("tmcM")) tmcMicrosteps = f->getParam("tmcM")->value().toInt();
    if (f->hasParam("tmcS")) tmcStealth = f->getParam("tmcS")->value().toInt() == 1;

    if (f->hasParam("tdr")) td_r = f->getParam("tdr")->value().toFloat();
    if (f->hasParam("wc")) wc = f->getParam("wc")->value().toFloat();
    if (f->hasParam("wo")) wo = f->getParam("wo")->value().toFloat();
    if (f->hasParam("b0")) b0 = f->getParam("b0")->value().toFloat();
    
    portEXIT_CRITICAL(&paramMux);

    if (f->hasParam("m")) {
      int newMode = f->getParam("m")->value().toInt();
      if (newMode == 1 && controlMode != 1) attachInterrupt(digitalPinToInterrupt(inputPin), handlePWM, CHANGE);
      else if (newMode != 1 && controlMode == 1) detachInterrupt(digitalPinToInterrupt(inputPin));
      controlMode = newMode;
    }
    
    driver.rms_current(tmcCurrent);
    driver.microsteps(tmcMicrosteps);
    driver.en_spreadCycle(!tmcStealth);

    prefs.putFloat("sp", maxSpeedVal); prefs.putFloat("tol", tolerance);
    prefs.putInt("mode", controlMode);
    prefs.putFloat("maxDeg", maxDeg); prefs.putFloat("ratio", gearRatio);
    prefs.putInt("tmcC", tmcCurrent); prefs.putInt("tmcM", tmcMicrosteps); prefs.putInt("tmcS", tmcStealth ? 1 : 0);
    
    prefs.putFloat("tdr", td_r); prefs.putFloat("wc", wc); prefs.putFloat("wo", wo); prefs.putFloat("b0", b0);
    
    f->send(200);
  });

  server.on("/move", [](AsyncWebServerRequest *f){ 
    if (f->hasParam("val")) {
      portENTER_CRITICAL(&paramMux);
      targetDeg = f->getParam("val")->value().toFloat(); 
      portEXIT_CRITICAL(&paramMux);
    }
    f->send(200); 
  });

  server.on("/getparams", [](AsyncWebServerRequest *f){
    String json = "{\"sp\":"+String(maxSpeedVal)+",\"t\":"+String(tolerance)+
                  ",\"m\":"+String(controlMode)+",\"max\":"+String(maxDeg)+",\"r\":"+String(gearRatio)+
                  ",\"tmcC\":"+String(tmcCurrent)+",\"tmcM\":"+String(tmcMicrosteps)+",\"tmcS\":"+String(tmcStealth ? 1 : 0)+
                  ",\"tdr\":"+String(td_r)+",\"wc\":"+String(wc)+",\"wo\":"+String(wo)+",\"b0\":"+String(b0)+"}";
    f->send(200, "application/json", json);
  });

  server.on("/status", [](AsyncWebServerRequest *f){ 
    String json = "{\"pos\":\"" + String(currentDeg, 1) + "\",\"tgt\":\"" + String(targetDeg, 1) + "\"}";
    f->send(200, "application/json", json);
  });
  
  server.on("/sethome", [](AsyncWebServerRequest *f){ 
    portENTER_CRITICAL(&paramMux);
    homeOffset = totalRaw; 
    targetDeg = 0; currentDeg = 0; lastDegForVel = 0;
    actualVelDegFilter = 0.0;
    
    // Reset First-Order ADRC and TD States
    v1 = 0.0; v2 = 0.0; 
    z1 = 0.0; z2 = 0.0; 
    last_u = 0.0; 
    portEXIT_CRITICAL(&paramMux);

    if (stepper) stepper->setCurrentPosition(0);
    prefs.putLong("offset", homeOffset); 
    f->send(200); 
  });

  server.begin();
}

void loop() {
  vTaskDelay(1 / portTICK_PERIOD_MS); 
}