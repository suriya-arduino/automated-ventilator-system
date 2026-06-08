// Arduino UNO — MAX30105 + servo on D9 + pots/buttons + serial to NodeMCU
// Sends: P:pot1,pot2;B:led1,btn2;M:hr,spo2
// Listens for: S:<pos>\n  (servo position command, 0-180)

#include <Wire.h>
#include <Servo.h>
#include <MAX30105.h>
#include "heartRate.h"   // from the MAX30105 examples (checkForBeat)

#define POT1_PIN A0
#define POT2_PIN A1
#define BUTTON1_PIN 5   // button1 toggles servo ON while pressed
#define BUTTON2_PIN 6
#define LED1_PIN 3
#define LED2_PIN 4
#define SERVO_PIN 9

// Servo positions (adjust if needed)
const int START_POS  = 0;    // servo rest
// ACTIVE_POS removed — now computed dynamically

// Serial send interval
const unsigned long SEND_INTERVAL = 300; // ms

MAX30105 particleSensor;
Servo myServo;

unsigned long lastSend = 0;
unsigned long lastBeatTime = 0;
float lastBPM = 0.0;
float lastSpO2 = 0.0;
unsigned long lastPoxUpdate = 0;

// button tracking
bool lastButton1State = false;
bool led1State = false;

// --- NEW: peak detector buffers for reliable BPM ---
const int IR_RING = 150;
uint32_t irRing[IR_RING];
int irPos = 0;
bool irFull = false;

const int PEAK_SLOTS = 8;
unsigned long peakTimes[PEAK_SLOTS];
int peakIdx = 0;
int peakCount = 0;

// simple smoothing buffer for BPM
#define BPM_BUF_SIZE 6
float bpmBuf[BPM_BUF_SIZE];
int bpmBufPos = 0;

// --- TOUCH DETECTION PARAMETERS (ADDED) ---
const uint32_t TOUCH_IR_THRESHOLD = 2000; // if IR < this, likely no finger. tune if needed
const int TOUCH_MISS_COUNT_REQUIRED = 6;  // consecutive samples below threshold to consider "finger removed"
int touchMissCount = 0;
bool fingerPresent = false; // current touch state

// helper forward decls
void handleIncomingSerial();
void sendTelemetry(int pot1, int pot2, bool led1, bool btn2, int hr, int spo2);
int mapPressureToDelay(int potVal);
int mapVolumeToAngle(int potVal);
void performBreathCycle(int targetAngle, int stepDelayMs);

// push a detected peak timestamp
void pushPeak(unsigned long t) {
  peakTimes[peakIdx++] = t;
  if (peakIdx >= PEAK_SLOTS) peakIdx = 0;
  if (peakCount < PEAK_SLOTS) peakCount++;
}

// compute BPM from stored peaks (averaging intervals)
float computeBPMFromPeaks() {
  if (peakCount < 2) return 0.0f;
  int valid = peakCount;
  unsigned long times[PEAK_SLOTS];
  int idx = (peakIdx - peakCount + PEAK_SLOTS) % PEAK_SLOTS;
  for (int i = 0; i < valid; ++i) {
    times[i] = peakTimes[idx];
    idx = (idx + 1) % PEAK_SLOTS;
  }
  int intervals = valid - 1;
  if (intervals <= 0) return 0.0f;
  double sumMs = 0.0;
  for (int i = 0; i < intervals; ++i) {
    unsigned long dt = times[i+1] - times[i];
    if (dt <= 0) return 0.0f;
    sumMs += dt;
  }
  double avgMs = sumMs / intervals;
  if (avgMs <= 0.0) return 0.0f;
  double bpm = 60000.0 / avgMs;
  return (float)bpm;
}

void pushBpmSmooth(float v) {
  if (v <= 0) return;
  bpmBuf[bpmBufPos++] = v;
  if (bpmBufPos >= BPM_BUF_SIZE) bpmBufPos = 0;
}

float getSmoothedBpm() {
  float s = 0; int c = 0;
  for (int i = 0; i < BPM_BUF_SIZE; ++i) if (bpmBuf[i] > 0) { s += bpmBuf[i]; ++c; }
  return (c==0) ? 0.0f : (s / c);
}

// simple peak detection: compare current sample to recent baseline
bool detectIRPeak(uint32_t irValue) {
  // add sample to ring
  irRing[irPos++] = irValue;
  if (irPos >= IR_RING) { irPos = 0; irFull = true; }
  int used = irFull ? IR_RING : irPos;
  if (used < 30) return false;

  // compute baseline average
  uint64_t sum = 0;
  for (int i = 0; i < used; ++i) sum += irRing[i];
  float avg = (float)sum / (float)used;
  float threshold = avg * 0.30f; // 30% above baseline
  if (threshold < 500) threshold = 500;

  int idx = (irPos - 1 + IR_RING) % IR_RING;
  uint32_t cur = irRing[idx];
  int prevIdx = (idx - 1 + IR_RING) % IR_RING;
  uint32_t prev = irRing[prevIdx];

  unsigned long now = millis();
  static unsigned long lastDetectedPeak = 0;
  if (cur > (avg + threshold) && prev <= (avg + threshold) && (now - lastDetectedPeak) > 300) {
    lastDetectedPeak = now;
    return true;
  }
  return false;
}

// setup
void setup() {
  Serial.begin(9600);
  Wire.begin();

  pinMode(BUTTON1_PIN, INPUT_PULLUP);
  pinMode(BUTTON2_PIN, INPUT_PULLUP);
  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);

  digitalWrite(LED2_PIN, HIGH); // LED2 always ON (as you wanted)

  // Servo
  myServo.attach(SERVO_PIN);
  myServo.write(START_POS);

  // MAX30105 init
  if (!particleSensor.begin(Wire)) {
    Serial.println("MAX30105 not found");
    // don't block — continue, but sensor readings will be invalid
  } else {
    // configure sensor (good baseline values)
    particleSensor.setup();              // default setup
    particleSensor.setPulseAmplitudeRed(0x1F); // a bit stronger by default
    particleSensor.setPulseAmplitudeIR(0x1F);
    particleSensor.setLEDMode(2);        // Red + IR
    // you can tune sample rate/pulse width/ADC range if needed
    Serial.println("MAX30105 OK");
  }

  // zero buffers
  for (int i=0;i<BPM_BUF_SIZE;i++) bpmBuf[i]=0;
  for (int i=0;i<IR_RING;i++) irRing[i]=0;
  for (int i=0;i<PEAK_SLOTS;i++) peakTimes[i]=0;
}

// compute SpO2 heuristic
float computeSpO2(long red, long ir) {
  // Simple heuristic used earlier: spo2 ≈ 110 - 25*(red/ir)
  if (ir <= 0) return lastSpO2;
  double ratio = (double)red / (double)ir;
  double s = 110.0 - 25.0 * ratio;
  if (s > 100.0) s = 100.0;
  if (s < 0.0) s = 0.0;
  return (float)s;
}

void handleIncomingSerial() {
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (line.startsWith("S:")) {
      int pos = line.substring(2).toInt();
      pos = constrain(pos, 0, 180);
      myServo.write(pos);
    }
    // ignore other incoming messages here (NodeMCU -> Arduino commands)
  }
}

void sendTelemetry(int pot1, int pot2, bool led1, bool btn2, int hr, int spo2) {
  Serial.print("P:");
  Serial.print(pot1);
  Serial.print(",");
  Serial.print(pot2);
  Serial.print(";B:");
  Serial.print(led1 ? "1" : "0");
  Serial.print(",");
  Serial.print(btn2 ? "1" : "0");
  Serial.print(";M:");
  Serial.print(hr);
  Serial.print(",");
  Serial.println(spo2);
}

void loop() {
  // Update MAX30105 readings
  particleSensor.check(); // update internal FIFO state

  long ir = particleSensor.getIR();
  long red = particleSensor.getRed();

  // ------------------ finger touch logic (ADDED) ------------------
  // if IR stays below TOUCH_IR_THRESHOLD for consecutive samples -> finger absent
  if (ir < (long)TOUCH_IR_THRESHOLD) {
    touchMissCount++;
  } else {
    touchMissCount = 0;
  }

  if (touchMissCount >= TOUCH_MISS_COUNT_REQUIRED) {
    // finger considered removed — clear detection state and force zeros
    fingerPresent = false;
    lastBPM = 0.0f;
    lastSpO2 = 0.0f;

    // clear peak buffers and smoothing buffers so stale values don't persist
    for (int i = 0; i < PEAK_SLOTS; ++i) peakTimes[i] = 0;
    peakIdx = 0; peakCount = 0;
    for (int i = 0; i < BPM_BUF_SIZE; ++i) bpmBuf[i] = 0;
    bpmBufPos = 0;
    // continue to send zeros below
  } else {
    // finger considered present when any recent sample is above threshold
    if (ir >= (long)TOUCH_IR_THRESHOLD) fingerPresent = true;
  }
  // ----------------------------------------------------------------

  // only attempt BPM detection when fingerPresent is true
  if (fingerPresent) {
    // --- NEW BPM logic: try checkForBeat() first, fallback to peak-detector ---
    bool gotBeat = false;
    if (ir > 2000) { // attempt if signal isn't tiny (tune if needed)
      if (checkForBeat(ir)) {
        unsigned long now = millis();
        unsigned long delta = now - lastBeatTime;
        lastBeatTime = now;
        if (delta > 0) {
          float bpm = 60.0f / (delta / 1000.0f);
          if (bpm >= 30 && bpm <= 220) {
            pushBpmSmooth(bpm);
            lastBPM = getSmoothedBpm();
            gotBeat = true;
          }
        }
      }
    }

    if (!gotBeat) {
      if (detectIRPeak((uint32_t)ir)) {
        unsigned long now = millis();
        unsigned long delta = now - lastBeatTime;
        lastBeatTime = now;
        if (delta > 0) {
          float bpm = 60.0f / (delta / 1000.0f);
          if (bpm >= 30 && bpm <= 220) {
            pushBpmSmooth(bpm);
            lastBPM = getSmoothedBpm();
            // store peak timestamp for optional alternate computation
            pushPeak(now);
            float alt = computeBPMFromPeaks();
            if (alt > 0) lastBPM = getSmoothedBpm(); // preserve smoothing
          }
        }
      }
    }

    // Update SpO2 only when finger is present
    float spo2 = computeSpO2(red, ir);
    if (spo2 > 0) lastSpO2 = spo2;
  } // end fingerPresent block

  // read buttons and pots
  int pot1 = analogRead(POT1_PIN); // pressure pot
  int pot2 = analogRead(POT2_PIN); // volume pot
  bool btn1Pressed = (digitalRead(BUTTON1_PIN) == LOW); // pressed = LOW (INPUT_PULLUP)
  bool btn2Pressed = (digitalRead(BUTTON2_PIN) == LOW);

  // button1 edge: toggle LED1 on press (rising from not pressed -> pressed)
  if (btn1Pressed && !lastButton1State) {
    led1State = !led1State;
    digitalWrite(LED1_PIN, led1State ? HIGH : LOW);
  }
  lastButton1State = btn1Pressed;

  // ----------------- NEW: compute dynamic activePos from volume+pressure (+ small bpm nudge) -----------------
  // base from volume pot -> angle
  int baseAngle = mapVolumeToAngle(pot2); // returns 0..180-ish
  // pressure adjustment: map pot1 0..1023 -> -20..+20 degrees (tweakable)
  int presAdj = map(pot1, 0, 1023, -20, 20);
  int activePos = baseAngle + presAdj;

  // optional: small BPM factor (map 40..180 -> 85..115% multiplier)
  if (lastBPM > 0.0f) {
    int bpmClamped = constrain((int)round(lastBPM), 40, 180);
    float mult = map(bpmClamped, 40, 180, 85, 115) / 100.0f;
    activePos = (int)round(activePos * mult);
  }

  // final clamp
  activePos = constrain(activePos, 0, 180);
  // -----------------------------------------------------------------------------------------------------------

  // Servo behaviour: servo moves to activePos while button2 is pressed; otherwise goes to START_POS
  if (btn2Pressed) {
    myServo.write(START_POS);
  } else {
    myServo.write(activePos);
  }

  // handle any incoming serial commands (e.g., S:pos from NodeMCU)
  handleIncomingSerial();

  // send telemetry at interval
  if (millis() - lastSend >= SEND_INTERVAL) {
    lastSend = millis();
    // if finger not present, force hr/spo2 to zero in telemetry
    int hrInt = fingerPresent ? (int)round(lastBPM) : 0;
    int spo2Int = fingerPresent ? (int)round(lastSpO2) : 0;
    sendTelemetry(pot1, pot2, led1State, btn2Pressed, hrInt, spo2Int);

    // debug line to help tuning if needed
    Serial.print("DBG IR:"); Serial.print(ir);
    Serial.print(" RED:"); Serial.print(red);
    Serial.print(" BPM:"); Serial.print(hrInt);
    Serial.print(" SPO2:"); Serial.print(spo2Int);
    Serial.print(" activePos:"); Serial.print(activePos);
    Serial.print(" baseAngle:"); Serial.print(baseAngle);
    Serial.print(" presAdj:"); Serial.println(presAdj);
  }

  // tiny delay to keep loop sane
  delay(20);
}

// --- unchanged helpers (placeholders) ---
int mapPressureToDelay(int potVal) {
  int d = map(potVal, 0, 1023, 3, 20);
  return constrain(d, 1, 200);
}
int mapVolumeToAngle(int potVal) {
  int ang = map(potVal, 0, 1023, 30, 150);
  return constrain(ang, 0, 180);
}
void performBreathCycle(int targetAngle, int stepDelayMs) {
  int cur = myServo.read();
  if (cur < 0 || cur > 180) cur = START_POS;
  for (int p = cur; p <= targetAngle; p += 3) { myServo.write(p); delay(stepDelayMs); }
  int holdMs = map(stepDelayMs, 3, 20, 50, 400);
  delay(holdMs);
  for (int p = targetAngle; p >= START_POS; p -= 3) { myServo.write(p); delay(stepDelayMs); }
}
