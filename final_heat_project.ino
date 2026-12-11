/*
  ======================================================================
   Project : Thermal Management of a Battery-Powered Medical Payload Pod
   Course  : MEP 311s/212s - Heat Transfer - Ain Shams University, Fall 2026
   Team    : Jannah mostafa hassan shazly 2400258
             Fatma Mahrous Mamdouh 2400925
            Rahma Ahmed Sedki 2401008
            Mariam Sayed Abdellatif 2400691  
   Module  : Control Module (Arduino Uno firmware)
   Date    : <11/12/2026>
  ----------------------------------------------------------------------
   Function:
     - Reads 3 DHT sensors (Power / Control / Plant)
     - PWM on pin 10 -> N-MOSFET -> 2x8 ohm heater.
       FULL_POWER_MODE = true : PWM fixed at 255 (100 %) whenever no fault is
       active (instructor requirement). The safety cut-offs below still switch
       the heater OFF. FULL_POWER_MODE = false : proportional control on the
       Plant temperature with the current limit.
     - Battery voltage on A0 (1:2 divider), estimated current and power
     - Protections:
         * over-temperature cut-off with hysteresis
         * low-battery cut-off with hysteresis (3 consecutive samples)
         * sensor failure -> heater OFF
     - LED (pin 5): steady ON = normal
                    fast blink = temp warning / temp limit / sensor error
                    slow blink = low battery
     - LCD 16x2 I2C: 2 pages + fault screens
     - Serial 9600: CSV log (paste into Excel to plot temperature-time)
  ======================================================================
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>

// ========== LCD ==========
LiquidCrystal_I2C lcd(0x27, 16, 2);   // if blank, try address 0x3F

// ========== DHT Sensors ==========
#define DHTTYPE DHT11                 // change to DHT22 if you get one (better accuracy)

const int DHT_POWER_PIN   = 9;
const int DHT_CONTROL_PIN = 6;
const int DHT_PLANT_PIN   = 8;

DHT dhtPower(DHT_POWER_PIN, DHTTYPE);
DHT dhtControl(DHT_CONTROL_PIN, DHTTYPE);
DHT dhtPlant(DHT_PLANT_PIN, DHTTYPE);

// ========== Battery ==========
const int   BATTERY_PIN       = A0;
const float LOW_BATTERY_LIMIT = 5.0;   // safe cut-off under load (project spec)
const float LOW_BATTERY_RESET = 6.4;   // resume voltage (breaks the on/off loop)
const int   LOW_COUNT_NEEDED  = 3;     // consecutive low samples to trip
const float BATT_DIVIDER      = 2.0;   // 10k + 10k divider
const float BATT_CAL          = 1.00;  // calibration: multimeter volts / Arduino volts

// ========== Outputs ==========
const int HEATER_PIN = 10;
const int LED_PIN    = 5;
const int FAN_PIN     = 4;   // Fan MOSFET gate (fan powered from external battery)

// ========== Temperature Limits (project spec: max 30 C) ==========
const float PLANT_TARGET     = 28.0;   // setpoint - MUST be above room temperature
const float WARN_TEMPERATURE = 29.0;   // LED fast blink (heater keeps running)
const float MAX_TEMPERATURE  = 30.0;   // heater OFF at or above this
const float OVERHEAT_RESET   = 29.8;   // heater allowed again at or below this
const float KP               = 40.0;   // PWM counts per degree of error

// ========== Heater (design values: 2 x 8 ohm in parallel = 4 ohm) ==========
// Current/power are ESTIMATED from duty cycle, battery voltage and the design
// resistance. Real values are lower (wires, MOSFET Rds(on), battery internal
// resistance) - discuss the discrepancy in the report.
const float R_LOOP   = 4.0;            // load resistance seen by the battery (design value)
const float R_HEATER = 4.0;            // heater resistance (design value)
const int   MAX_PWM  = 255;            // use 127 (50%) for the very first power-on tests
const float I_MAX    = 2.0;            // max AVERAGE battery current (A): firmware current limit
const bool  FULL_POWER_MODE = true;    // true = PWM always 255 when no fault (instructor requirement)

// ========== Timing (non-blocking) ==========
const unsigned long SPLASH_TIME     = 2000;
const unsigned long SAMPLE_INTERVAL = 2000;
const unsigned long PAGE_INTERVAL   = 2500;
const unsigned long LCD_REFRESH     = 250;
const int           SENSOR_FAIL_MAX = 3;

unsigned long lastSampleTime = 0;
unsigned long lastBlinkTime  = 0;
unsigned long lastPageTime   = 0;
unsigned long lastLcdTime    = 0;

// ========== Shared state ==========
float powerTemp      = NAN;
float controlTemp    = NAN;
float plantTemp      = NAN;
float batteryVoltage = 0;
float vccVolts       = 5.0;
int   pwm            = 0;
float estimatedCurrent = 0;
float estimatedPower   = 0;

bool sensorError = true;               // true until first good read
bool overheat    = false;
bool fanLatched   = false;              // once started at 30 C, fan stays ON until power reset
bool tempWarning = false;
bool lowBattery  = false;
int  failCount   = SENSOR_FAIL_MAX;
int  lowCount    = 0;

bool ledState = false;
int  lcdPage  = 0;
int  lastLcdState = -1;
bool splashDone = false;

// Measure the real Vcc (ATmega328P only) using the internal 1.1 V reference.
// Needed because the ADC reference is Vcc, which sags when the board runs on the battery.
long readVccMv() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);                            // let the reference settle (2 ms)
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  long result = ADC;
  return 1125300L / result;            // millivolts
}

// Battery voltage through the divider (10-sample average) using the measured Vcc
float readBatteryVoltage() {
  vccVolts = readVccMv() / 1000.0;
  analogRead(BATTERY_PIN);             // dummy read: re-selects A0 and settles the ADC
  long sum = 0;
  for (int i = 0; i < 10; i++) sum += analogRead(BATTERY_PIN);
  return (sum / 10.0) * (vccVolts / 1023.0) * BATT_DIVIDER * BATT_CAL;
}

void setup() {
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  analogWrite(HEATER_PIN, 0);
  digitalWrite(FAN_PIN, LOW);  // Fan OFF at startup

  Serial.begin(9600);
  Serial.println(F("t_s,Tpower_C,Tcontrol_C,Tplant_C,Vbatt_V,Vcc_V,PWM,I_A,P_W,S,O,B"));

  dhtPower.begin();
  dhtControl.begin();
  dhtPlant.begin();

  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("Thermal System");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");
}

void loop() {
  unsigned long now = millis();

  // ---- Splash screen (replaces delay(2000) in setup) ----
  if (!splashDone) {
    if (now < SPLASH_TIME) return;
    splashDone = true;
    lcd.clear();
  }

  // ========== SLOW PART: sensors, battery, heater, serial ==========
  if (now - lastSampleTime >= SAMPLE_INTERVAL) {
    lastSampleTime = now;

    float p = dhtPower.readTemperature();
    float c = dhtControl.readTemperature();
    float l = dhtPlant.readTemperature();

    // Keep last good value; flag an error only after several failed samples in a row
    if (isnan(p) || isnan(c) || isnan(l)) {
      if (failCount < SENSOR_FAIL_MAX) failCount++;
    } else {
      failCount = 0;
    }
    if (!isnan(p)) powerTemp = p;
    if (!isnan(c)) controlTemp = c;
    if (!isnan(l)) plantTemp = l;

    sensorError = (failCount >= SENSOR_FAIL_MAX) ||
                  isnan(powerTemp) || isnan(controlTemp) || isnan(plantTemp);

    batteryVoltage = readBatteryVoltage();

    // Over-temperature with hysteresis (latched through a sensor error)
    tempWarning = false;
    if (!sensorError) {
      float hottest = powerTemp;
      if (controlTemp > hottest) hottest = controlTemp;
      if (plantTemp   > hottest) hottest = plantTemp;

      if (hottest >= MAX_TEMPERATURE) {
        overheat = true;
        fanLatched = true;               // start fan on first 30 C event; never auto-stop
      }
      else if (hottest <= OVERHEAT_RESET) overheat = false;

      tempWarning = (hottest >= WARN_TEMPERATURE);
    }

    // Low battery with hysteresis and consecutive-sample check
    if (batteryVoltage <= LOW_BATTERY_LIMIT) {
      if (++lowCount >= LOW_COUNT_NEEDED) lowBattery = true;
    } else {
      lowCount = 0;
      if (batteryVoltage >= LOW_BATTERY_RESET) lowBattery = false;
    }

    // ========== HEATER CONTROL ==========
    float iOn = batteryVoltage / R_LOOP;           // current while the MOSFET is ON
    pwm = 0;
    if (!sensorError && !overheat && !lowBattery) {
      if (FULL_POWER_MODE) {
        pwm = MAX_PWM;                             // fixed 255; faults above force 0
      } else {
        float error = PLANT_TARGET - plantTemp;
        if (error > 0) {
          pwm = (int)(error * KP);
          pwm = constrain(pwm, 0, MAX_PWM);

          // Current limit: reduce the duty so the average current never exceeds I_MAX
          if (iOn > I_MAX) {
            int pwmLimit = (int)(255.0 * I_MAX / iOn);
            if (pwm > pwmLimit) pwm = pwmLimit;
          }
        }
      }
    }
    analogWrite(HEATER_PIN, pwm);

    // ========== FAN CONTROL ==========
    // Fan latches ON the first time ANY box reaches 30 C.
    // It stays ON during normal operation, including after heater reset at 29.8 C.
    // Safety faults override the latch: fan OFF during sensor error or low battery.
    // If the fault clears, the fan resumes ON if it had already been latched.
    bool fanFault = sensorError || lowBattery;
    digitalWrite(FAN_PIN, (fanLatched && !fanFault) ? HIGH : LOW);

    // Estimated values (duty-cycle based)
    float duty = pwm / 255.0;
    estimatedCurrent = duty * iOn;                 // average battery current
    estimatedPower   = duty * iOn * iOn * R_HEATER; // average power dissipated in the heater

    // ========== SERIAL (CSV) ==========
    Serial.print(now / 1000.0, 1);       Serial.print(',');
    Serial.print(powerTemp, 1);          Serial.print(',');
    Serial.print(controlTemp, 1);        Serial.print(',');
    Serial.print(plantTemp, 1);          Serial.print(',');
    Serial.print(batteryVoltage, 2);     Serial.print(',');
    Serial.print(vccVolts, 2);           Serial.print(',');
    Serial.print(pwm);                   Serial.print(',');
    Serial.print(estimatedCurrent, 2);   Serial.print(',');
    Serial.print(estimatedPower, 2);     Serial.print(',');
    Serial.print(sensorError);           Serial.print(',');
    Serial.print(overheat);              Serial.print(',');
    Serial.println(lowBattery);
  }

  // ========== FAST PART: LED (runs every pass) ==========
  if (sensorError || overheat || tempWarning || lowBattery) {
    unsigned long interval = (sensorError || overheat || tempWarning) ? 150 : 700;
    if (now - lastBlinkTime >= interval) {
      lastBlinkTime = now;
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState);
    }
  } else {
    ledState = true;
    digitalWrite(LED_PIN, HIGH);
  }

  // ========== LCD PAGE TIMER ==========
  if (now - lastPageTime >= PAGE_INTERVAL) {
    lastPageTime = now;
    lcdPage = 1 - lcdPage;
  }

  // ========== LCD DISPLAY ==========
  if (now - lastLcdTime >= LCD_REFRESH) {
    lastLcdTime = now;

    // Clear only when the screen content changes
    int state = sensorError ? 1 : overheat ? 2 : lowBattery ? 3 : 4 + lcdPage;
    if (state != lastLcdState) {
      lcd.clear();
      lastLcdState = state;
    }

    if (sensorError) {
      lcd.setCursor(0, 0); lcd.print("SENSOR ERROR");
      lcd.setCursor(0, 1); lcd.print("Heater OFF");
    } else if (overheat) {
      lcd.setCursor(0, 0); lcd.print("TEMP LIMIT!");
      lcd.setCursor(0, 1); lcd.print("Heater OFF");
    } else if (lowBattery) {
      lcd.setCursor(0, 0); lcd.print("LOW BATTERY");
      lcd.setCursor(0, 1); lcd.print("Heater OFF");
    } else if (lcdPage == 0) {
      lcd.setCursor(0, 0); lcd.print("Plant:");  lcd.print(plantTemp, 1);       lcd.print(" C   ");
      lcd.setCursor(0, 1); lcd.print("Batt:");   lcd.print(batteryVoltage, 1);  lcd.print("V ");
      lcd.print("I:");     lcd.print(estimatedCurrent, 1);                      lcd.print("A");
    } else {
      lcd.setCursor(0, 0); lcd.print("Power:");   lcd.print(powerTemp, 1);      lcd.print(" C   ");
      lcd.setCursor(0, 1); lcd.print("Control:"); lcd.print(controlTemp, 1);    lcd.print(" C   ");
    }
  }
}
