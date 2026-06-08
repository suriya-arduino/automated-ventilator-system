// NodeMCU: ventilator logic + DHT + I2C 20x4 LCD + Blynk
// Sends to Arduino via Serial: S:<pos>\n
// Sends to Blynk: Temp (V1), Hum (V2), HR (V7), SpO2 (V8)

#define BLYNK_TEMPLATE_ID "TMPL3yMzptdto"
#define BLYNK_TEMPLATE_NAME "ventilator"
#define BLYNK_AUTH_TOKEN "TmB9M0Mn_ZgWbyNFAEzLnA2SO4uFpW1R"
#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <math.h>

// WiFi
char ssid[] = "ESP32";
char pass[] = "12345678";

// DHT
#define DHTPIN D5
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// LCD
LiquidCrystal_I2C lcd(0x27, 20, 4);

// Blynk timer
BlynkTimer timer;

// Ventilator constants
const int8_t pot_map_radius[3] = { 5, 5, 5 };
const uint16_t nom_vals[3][3] = { { 500, 300, 25 }, { 5, 5, 5 }, { 12, 25, 50 } };
const uint8_t val_inc[3][3] = { { 10, 5, 1 }, { 1, 1, 1 }, { 1, 1, 2 } };
const uint16_t base_delays[3] = { 950, 550, 200 };
const char *age_titles[3] = { "Adult", "Child", "Infant" };
const char *unit_str[3] = { " mL", "/10", " br/m" };

// State variables
bool ventilating = false;
bool time_to_squeeze = true;
bool time_to_release = true;
long squeeze_time = -100;
long release_time = -100;
bool compression_state = 0;
bool halt = false;
bool warn_user = false;

uint8_t age_state = 0;
int8_t pot_vals[3] = {0,0,0};

// DHT readings
float lastTemp = NAN;
float lastHum  = NAN;

// Inputs from Arduino (populated by serial)
int pot1Val = 0, pot2Val = 0;
int btn1Val = 0, btn2Val = 0;
int hrVal = 0, spo2Val = 0;

// Helpers
int map_pot_val(int unmapped_pot_val, int8_t pot_index) {
  return map(unmapped_pot_val, 0, 1023, pot_map_radius[pot_index], -pot_map_radius[pot_index]);
}

uint16_t vol_to_ang(uint16_t vol) {
  double v = (double)vol;
  double ang = 4.89427e-7 * pow(v, 3) - 8.40105e-4 * pow(v, 2) + 0.64294 * v + 28.072327;
  return (uint16_t)round(ang);
}

uint16_t get_ms_per_breath() {
  uint8_t breath_per_min = nom_vals[2][age_state] + val_inc[2][age_state] * pot_vals[2];
  if (breath_per_min <= 0) breath_per_min = 1;
  return (uint16_t)round(1000.0 / (breath_per_min / 60.0));
}

// Display / Blynk updates
void updateDisplays() {
  lcd.clear();

  // Temp
  lcd.setCursor(0,0);
  lcd.print("T:");
  if (isnan(lastTemp)) lcd.print("--");
  else lcd.print(lastTemp, 1);
  lcd.print(" C");

  // Hum
  lcd.setCursor(10,0);
  lcd.print("H:");
  if (isnan(lastHum)) lcd.print("--");
  else lcd.print(lastHum, 1);
  lcd.print("%");

  // Age / V / P
  lcd.setCursor(0,1);
  lcd.print("Age:"); lcd.print(age_titles[age_state]);
  lcd.setCursor(0,2);
  lcd.print("V:"); lcd.print(nom_vals[0][age_state] + val_inc[0][age_state] * pot_vals[0]);
  lcd.print("mL P:"); lcd.print(nom_vals[1][age_state] + val_inc[1][age_state] * pot_vals[1]);

  // HR SPO2
  lcd.setCursor(0,3);
  lcd.print("BPM:"); lcd.print(hrVal);
  lcd.print(" SPO2:"); lcd.print(spo2Val);

  // Blynk
  if (!isnan(lastTemp)) Blynk.virtualWrite(V1, lastTemp);
  if (!isnan(lastHum))  Blynk.virtualWrite(V2, lastHum);
  Blynk.virtualWrite(V7, hrVal);
  Blynk.virtualWrite(V8, spo2Val);
}

// Called by timer
void sendDHT() {
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (!isnan(h) && !isnan(t)) {
    lastTemp = round(t * 10.0) / 10.0;
    lastHum  = round(h * 10.0) / 10.0;
    updateDisplays();
  }
}

// Serial parsing from Arduino
void processSerialLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  int pIndex = line.indexOf("P:");
  int bIndex = line.indexOf(";B:");
  int mIndex = line.indexOf(";M:");

  if (pIndex >= 0 && bIndex > pIndex) {
    String pots = line.substring(pIndex + 2, bIndex);
    int comma = pots.indexOf(',');
    if (comma > 0) {
      pot1Val = pots.substring(0, comma).toInt();
      pot2Val = pots.substring(comma + 1).toInt();
    }
    if (mIndex > bIndex) {
      String buttons = line.substring(bIndex + 3, mIndex);
      int comma2 = buttons.indexOf(',');
      if (comma2 > 0) {
        btn1Val = buttons.substring(0, comma2).toInt();
        btn2Val = buttons.substring(comma2 + 1).toInt();
      }
      String maxs = line.substring(mIndex + 3);
      int comma3 = maxs.indexOf(',');
      if (comma3 > 0) {
        hrVal = maxs.substring(0, comma3).toInt();
        spo2Val = maxs.substring(comma3 + 1).toInt();
      }
    } else {
      String buttons = line.substring(bIndex + 3);
      int comma2 = buttons.indexOf(',');
      if (comma2 > 0) {
        btn1Val = buttons.substring(0, comma2).toInt();
        btn2Val = buttons.substring(comma2 + 1).toInt();
      }
    }

    pot_vals[0] = map_pot_val(pot1Val, 0);
    pot_vals[1] = map_pot_val(pot2Val, 1);

    // if button1 pressed cycle age (Arduino reports button as 1 when pressed)
    static unsigned long lastBtn1Time = 0;
    if (btn1Val && millis() - lastBtn1Time > 400) {
      lastBtn1Time = millis();
      age_state = (age_state + 1) % 3;
    }
    // if button2 pressed toggle ventilating
    static unsigned long lastBtn2Time = 0;
    if (btn2Val && millis() - lastBtn2Time > 400) {
      lastBtn2Time = millis();
      ventilating = !ventilating;
      if (ventilating) { squeeze_time = millis(); release_time = millis(); compression_state = 0; }
    }

    updateDisplays();
  }
}

void setup() {
  Serial.begin(9600);
  lcd.begin();          // library expects begin()
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(4,0); lcd.print("Ventilator");
  delay(1000);
  dht.begin();
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  timer.setInterval(2000L, sendDHT);
  updateDisplays();
}

void loop() {
  Blynk.run();
  timer.run();

  // read serial batch-lines from Arduino
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    processSerialLine(line);
  }

  // ventilator logic: only compute & send servo command to Arduino when ventilating
  if (ventilating) {
    // compute desired volume & convert to angle
    uint16_t des_vol = nom_vals[0][age_state] + val_inc[0][age_state] * pot_vals[0];
    uint16_t destAng = vol_to_ang(des_vol);          // returns angle in degrees-ish
    // map destAng to 0-180 for servo
    int servoPosToArduino = constrain((int)map(destAng, 0, 300, 0, 180), 0, 180);
    // send to Arduino: "S:pos\n"
    Serial.print("S:"); Serial.println(servoPosToArduino);
  }
}
