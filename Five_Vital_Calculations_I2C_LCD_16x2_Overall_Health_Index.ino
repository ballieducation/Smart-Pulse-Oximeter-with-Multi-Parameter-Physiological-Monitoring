#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <string.h>
#include "MAX30100.h"

MAX30100 sensor;

// Change 0x27 to 0x3F if your LCD I2C scanner reports that address.
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Values retained for the 16x2 LCD display
float displayHR = 0.0;
float displayRMSSD = 0.0;
float displaySDNN = 0.0;
float displayStress = 0.0;
float displayRecovery = 0.0;
float displayHealthIndex = 0.0;
char overallStatus[17] = "WAITING";
char overallMessage[17] = "Collect readings";
uint8_t displayPage = 0;
unsigned long lastLCDUpdate = 0;
unsigned long lastPageChange = 0;

// --- DSP & Signal Processing Constants ---
#define IBI_WINDOW_SIZE     30      // 30 beats (~25-30 seconds rolling window)
#define BREATH_WINDOW_SIZE  6       // 6 breaths rolling average for Respiratory Rate
#define REFRACTORY_MS       300     // Minimum ms between heartbeats (max 200 BPM)
#define BREATH_REFRACTORY   2000    // Minimum ms between breaths (max 30 BrPM)
#define MIN_IR_THRESHOLD    15000   // Finger presence detection threshold

// --- Cardiac Filter State Variables (IR & Red) ---
float dcFilteredIR = 0.0;
float lpFilteredIR = 0.0;
float prevFilteredIR = 0.0;
float prevSlopeIR = 0.0;

float dcFilteredRed = 0.0;
float lpFilteredRed = 0.0;

// --- Respiratory Filter State Variables (0.15 - 0.40 Hz Bandpass) ---
float respBaseline = 0.0;
float respSmooth = 0.0;
float prevRespSmooth = 0.0;
float prevRespSlope = 0.0;
unsigned long lastBreathTime = 0;
uint16_t breathIntervals[BREATH_WINDOW_SIZE];
uint8_t breathCount = 0;
uint8_t breathIndex = 0;
float currentRespRate = 0.0;

// --- Beat-to-Beat AC/DC Trackers for SpO2 & Perfusion Index ---
float maxAC_IR = -10000.0, minAC_IR = 10000.0;
float maxAC_Red = -10000.0, minAC_Red = 10000.0;
float currentSpO2 = 98.0;
float currentPI = 0.0;

// --- Beat & HRV Buffers (AVR RAM-Optimized) ---
unsigned long lastBeatTime = 0;
uint16_t ibiBuffer[IBI_WINDOW_SIZE];
uint8_t ibiCount = 0;
uint8_t ibiIndex = 0;

// --- Personal Calibration Baseline ---
bool isCalibrated = false;
float baselineRMSSD = 0.0;
float baselineSDNN = 0.0;
float baselineBPM = 0.0;

// --- Fuzzy Membership Helper Functions ---
float fuzzyLeft(float x, float a, float b) {
  if (x <= a) return 1.0;
  if (x >= b) return 0.0;
  return (b - x) / (b - a);
}

float fuzzyTriangle(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0;
  if (x == b) return 1.0;
  if (x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}

float fuzzyRight(float x, float a, float b) {
  if (x <= a) return 0.0;
  if (x >= b) return 1.0;
  return (x - a) / (b - a);
}

// --- 1. Mamdani Fuzzy Inference Engine: Mental Stress (0 - 100%) ---
float computeFuzzyStressScore(float rmssdRatio, float bpmDelta) {
  float rLow    = fuzzyLeft(rmssdRatio, 0.55, 0.85);
  float rNormal = fuzzyTriangle(rmssdRatio, 0.65, 0.95, 1.20);
  float rHigh   = fuzzyRight(rmssdRatio, 1.00, 1.30);

  float bLow    = fuzzyLeft(bpmDelta, 0.0, 4.0);
  float bMod    = fuzzyTriangle(bpmDelta, 2.0, 6.0, 11.0);
  float bHigh   = fuzzyRight(bpmDelta, 8.0, 15.0);

  float wRelaxed = 0.0;
  float wModerate = 0.0;
  float wStressed = 0.0;

  wRelaxed = max(wRelaxed, min(rHigh, bLow));
  wRelaxed = max(wRelaxed, min(rNormal, bLow));
  wRelaxed = max(wRelaxed, min(rHigh, bMod));

  wModerate = max(wModerate, min(rLow, bLow));
  wModerate = max(wModerate, min(rNormal, bMod));
  wModerate = max(wModerate, min(rHigh, bHigh));

  wStressed = max(wStressed, min(rLow, bMod));
  wStressed = max(wStressed, min(rNormal, bHigh));
  wStressed = max(wStressed, min(rLow, bHigh));

  float totalWeight = wRelaxed + wModerate + wStressed;
  if (totalWeight <= 0.0001) return 50.0;

  float stressPercent = ((wRelaxed * 15.0) + (wModerate * 50.0) + (wStressed * 90.0)) / totalWeight;
  return constrain(stressPercent, 0.0, 100.0);
}

// --- 2. Physical Recovery & Readiness Score (0 - 100%) ---
float computeRecoveryScore(float rmssdRatio, float sdnnRatio, float bpmDelta, float respRate) {
  // Component A (45%): Vagal recovery (RMSSD relative to baseline)
  float vagalScore = constrain(rmssdRatio * 75.0, 0.0, 100.0);

  // Component B (30%): Overall autonomic reserve (SDNN relative to baseline)
  float reserveScore = constrain(sdnnRatio * 75.0, 0.0, 100.0);

  // Component C (25%): Cardiac & respiratory efficiency penalty
  float strainPenalty = 0.0;
  if (bpmDelta > 0.0) strainPenalty += bpmDelta * 2.5;
  if (respRate > 18.0) strainPenalty += (respRate - 18.0) * 3.0;
  float efficiencyScore = constrain(100.0 - strainPenalty, 0.0, 100.0);

  float recovery = (0.45 * vagalScore) + (0.30 * reserveScore) + (0.25 * efficiencyScore);
  return constrain(recovery, 0.0, 100.0);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Disable ATmega328P internal 5V pull-ups to protect 3.3V MAX30100 bus
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);
  Wire.setClock(400000); // 400 kHz Fast I2C

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Vital Monitor"));
  lcd.setCursor(0, 1);
  lcd.print(F("Starting sensor"));

  if (!sensor.begin()) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(F("MAX30100 ERROR"));
    lcd.setCursor(0, 1);
    lcd.print(F("Check wiring"));
    Serial.println(F("ERROR: MAX30100 not found. Check 3.3V pull-ups and A4/A5 wiring."));
    while (1);
  }

  // Configure MAX30100 for 100 Hz high-resolution Red + IR PPG
  sensor.setMode(MAX30100_MODE_SPO2_HR);
  sensor.setLedsCurrent(MAX30100_LED_CURR_27_1MA, MAX30100_LED_CURR_27_1MA);
  sensor.setLedsPulseWidth(MAX30100_SPC_PW_1600US_16BITS);
  sensor.setSamplingRate(MAX30100_SAMPRATE_100HZ);
  sensor.setHighresModeEnabled(true);

  Serial.println(F("Place finger steadily on MAX30100. Collecting 30-beat baseline..."));
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Place your"));
  lcd.setCursor(0, 1);
  lcd.print(F("finger on sensor"));
}

void loop() {
  uint16_t rawIR, rawRed;
  sensor.update();

  while (sensor.getRawValues(&rawIR, &rawRed)) {
    if (rawIR < MIN_IR_THRESHOLD || rawRed < MIN_IR_THRESHOLD) {
      // Finger is not detected.
      // Do NOT reset buffers, calibration, or displayed values.
      // The last valid LCD readings remain visible until new readings arrive.
      continue;
    }

    unsigned long now = millis();

    // =========================================================
    // A. CARDIAC PPG SIGNAL CONDITIONING (0.5 Hz - 4.0 Hz)
    // =========================================================
    float prevDC_IR = dcFilteredIR;
    dcFilteredIR = (float)rawIR + 0.95 * dcFilteredIR;
    float acSignalIR = dcFilteredIR - prevDC_IR;

    float prevDC_Red = dcFilteredRed;
    dcFilteredRed = (float)rawRed + 0.95 * dcFilteredRed;
    float acSignalRed = dcFilteredRed - prevDC_Red;

    lpFilteredIR = 0.75 * lpFilteredIR + 0.25 * acSignalIR;
    lpFilteredRed = 0.75 * lpFilteredRed + 0.25 * acSignalRed;

    if (lpFilteredIR > maxAC_IR) maxAC_IR = lpFilteredIR;
    if (lpFilteredIR < minAC_IR) minAC_IR = lpFilteredIR;
    if (lpFilteredRed > maxAC_Red) maxAC_Red = lpFilteredRed;
    if (lpFilteredRed < minAC_Red) minAC_Red = lpFilteredRed;

    // =========================================================
    // B. RESPIRATORY WAVE EXTRACTION (0.15 Hz - 0.40 Hz)
    // =========================================================
    if (respBaseline == 0.0) {
      respBaseline = (float)rawIR;
      respSmooth = (float)rawIR;
    }
    respBaseline = (0.994 * respBaseline) + (0.006 * (float)rawIR);
    respSmooth   = (0.972 * respSmooth)   + (0.028 * (float)rawIR);
    float respWave = respSmooth - respBaseline;

    float respSlope = respWave - prevRespSmooth;
    if (prevRespSlope > 0 && respSlope <= 0 && respWave > 8.0) {
      unsigned long breathInterval = now - lastBreathTime;
      if (lastBreathTime != 0 && breathInterval > BREATH_REFRACTORY && breathInterval < 10000) {
        updateRespiratoryRate((uint16_t)breathInterval);
      }
      lastBreathTime = now;
    }
    prevRespSmooth = respWave;
    prevRespSlope = respSlope;

    // =========================================================
    // C. SYSTOLIC PEAK DETECTION (HEARTBEATS)
    // =========================================================
    float currentSlopeIR = lpFilteredIR - prevFilteredIR;

    if (prevSlopeIR > 0 && currentSlopeIR <= 0 && lpFilteredIR > 15.0) {
      unsigned long ibi = now - lastBeatTime;

      if (lastBeatTime != 0 && ibi > REFRACTORY_MS && ibi < 1500) {
        updateSpO2AndPerfusion(rawIR, rawRed);
        processValidBeat((uint16_t)ibi);
      }

      maxAC_IR = -10000.0; minAC_IR = 10000.0;
      maxAC_Red = -10000.0; minAC_Red = 10000.0;
      lastBeatTime = now;
    }

    prevFilteredIR = lpFilteredIR;
    prevSlopeIR = currentSlopeIR;
  }

  updateLCD();
}



// --- Quadratic SpO2 Calibration Coefficients (Maxim Reference Baseline) ---
// Replace a, b, c with your fitted values from numpy.polyfit(R, SpO2, 2)
const float SPO2_A = -45.060;
const float SPO2_B =  30.354;
const float SPO2_C =  94.845;

void updateSpO2AndPerfusion(uint16_t dcIR, uint16_t dcRed) {
  float acIR = maxAC_IR - minAC_IR;
  float acRed = maxAC_Red - minAC_Red;

  if (dcIR > 0 && dcRed > 0 && acIR > 2.0) {
    // 1. Perfusion Index (PI %) = (AC_IR / DC_IR) * 100
    float rawPI = (acIR / (float)dcIR) * 100.0;
    currentPI = (0.75 * currentPI) + (0.25 * rawPI);

    // 2. Calibrated Quadratic SpO2 (%)
    if (acRed > 2.0) {
      float R = (acRed / (float)dcRed) / (acIR / (float)dcIR);

      // Print Raw R during calibration runs (comment out once calibrated)
      Serial.print(F("Raw R: "));
      Serial.println(R, 4);

      float rawSpO2 = (SPO2_A * R * R) + (SPO2_B * R) + SPO2_C;
      rawSpO2 = constrain(rawSpO2, 70.0, 100.0);

      // Exponential smoothing filter
      currentSpO2 = (0.80 * currentSpO2) + (0.20 * rawSpO2);
    }
  }
}










void updateRespiratoryRate(uint16_t intervalMs) {
  breathIntervals[breathIndex] = intervalMs;
  breathIndex = (breathIndex + 1) % BREATH_WINDOW_SIZE;
  if (breathCount < BREATH_WINDOW_SIZE) {
    breathCount++;
  }

  uint32_t sum = 0;
  for (uint8_t i = 0; i < breathCount; i++) {
    sum += breathIntervals[i];
  }
  float avgBreathMs = (float)sum / breathCount;
  currentRespRate = 60000.0 / avgBreathMs;
}

void processValidBeat(uint16_t ibi) {
  if (ibiCount > 3) {
    float avgIBI = computeMeanIBI();
    if (abs((float)ibi - avgIBI) > (0.25 * avgIBI)) {
      return;
    }
  }

  ibiBuffer[ibiIndex] = ibi;
  ibiIndex = (ibiIndex + 1) % IBI_WINDOW_SIZE;
  if (ibiCount < IBI_WINDOW_SIZE) {
    ibiCount++;
  }

  if (ibiCount == IBI_WINDOW_SIZE) {
    computeAllVitalsAndIndexes();
  } else {
    Serial.print(F("Calibrating: "));
    Serial.print(ibiCount);
    Serial.print(F("/"));
    Serial.print(IBI_WINDOW_SIZE);
    Serial.print(F(" | HR: "));
    Serial.print(60000.0 / (float)ibi, 0);
    Serial.print(F(" BPM | PI: "));
    Serial.print(currentPI, 2);
    Serial.println(F("%"));
  }
}

void computeAllVitalsAndIndexes() {
  uint32_t sumIBI = 0;
  float sumSqDiff = 0.0;
  float sumVariance = 0.0;
  uint16_t orderedIBI[IBI_WINDOW_SIZE];

  for (uint8_t i = 0; i < IBI_WINDOW_SIZE; i++) {
    uint8_t idx = (ibiIndex + i) % IBI_WINDOW_SIZE;
    orderedIBI[i] = ibiBuffer[idx];
    sumIBI += orderedIBI[i];
  }

  float meanIBI = (float)sumIBI / IBI_WINDOW_SIZE;
  float avgBPM = 60000.0 / meanIBI;
  displayHR = avgBPM;

  for (uint8_t i = 0; i < IBI_WINDOW_SIZE; i++) {
    float diffMean = (float)orderedIBI[i] - meanIBI;
    sumVariance += diffMean * diffMean;

    if (i > 0) {
      float diffSuccessive = (float)orderedIBI[i] - (float)orderedIBI[i - 1];
      sumSqDiff += diffSuccessive * diffSuccessive;
    }
  }

  float sdnn = sqrt(sumVariance / IBI_WINDOW_SIZE);
  float rmssd = sqrt(sumSqDiff / (IBI_WINDOW_SIZE - 1));
  displayRMSSD = rmssd;
  displaySDNN = sdnn;

  if (!isCalibrated) {
    baselineRMSSD = max(rmssd, 10.0);
    baselineSDNN = max(sdnn, 10.0);
    baselineBPM = avgBPM;
    isCalibrated = true;
    Serial.print(F("\n[BASELINE LOCKED] Resting HR: "));
    Serial.print(baselineBPM, 1);
    Serial.print(F(" BPM | RMSSD: "));
    Serial.print(baselineRMSSD, 1);
    Serial.print(F(" ms | SDNN: "));
    Serial.print(baselineSDNN, 1);
    Serial.println(F(" ms\n"));
    return;
  }

  float rmssdRatio = rmssd / baselineRMSSD;
  float sdnnRatio = sdnn / baselineSDNN;
  float bpmDelta = avgBPM - baselineBPM;

  float stressScore = computeFuzzyStressScore(rmssdRatio, bpmDelta);
  float recoveryScore = computeRecoveryScore(rmssdRatio, sdnnRatio, bpmDelta, currentRespRate);
  displayStress = stressScore;
  displayRecovery = recoveryScore;

  // Overall wellness indicator (educational estimate, not a diagnosis).
  // Combines the existing stress and recovery scores equally.
  displayHealthIndex = constrain(
    (recoveryScore + (100.0 - stressScore)) / 2.0, 0.0, 100.0
  );

  // Apply signal-quality and vital-sign checks before assigning a status.
  if (currentPI < 0.40) {
    strcpy(overallStatus, "SIGNAL LOW");
    strcpy(overallMessage, "Warm finger");
  } else if (currentSpO2 < 94.0) {
    strcpy(overallStatus, "CHECK VITALS");
    strcpy(overallMessage, "O2 below 94%");
  } else if (avgBPM > 100.0 || avgBPM < 50.0 ||
             (breathCount > 0 && (currentRespRate > 20.0 || currentRespRate < 12.0))) {
    strcpy(overallStatus, "CHECK VITALS");
    strcpy(overallMessage, "HR/RR out range");
  } else if (stressScore >= 65.0 || recoveryScore < 45.0) {
    strcpy(overallStatus, "HIGH BODY LOAD");
    strcpy(overallMessage, "Rest and recheck");
  } else if (stressScore >= 35.0 || recoveryScore < 65.0) {
    strcpy(overallStatus, "MILD CAUTION");
    strcpy(overallMessage, "Take a short rest");
  } else {
    strcpy(overallStatus, "NORMAL");
    strcpy(overallMessage, "Vitals look OK");
  }

  // --- Print Complete Biometric & Composite Index Report ---
  Serial.print(F("Overall Health Index: "));
  Serial.print(displayHealthIndex, 0);
  Serial.print(F("/100 | Status: "));
  Serial.print(overallStatus);
  Serial.print(F(" | "));
  Serial.println(overallMessage);

  Serial.println(F("=================================================="));
  Serial.println(F("              CORE PHYSIOLOGICAL VITALS           "));
  Serial.println(F("=================================================="));

  Serial.print(F("Heart Rate    : "));
  Serial.print(avgBPM, 1);
  Serial.println(F(" BPM   (Normal: 60 - 100 BPM)"));

  Serial.print(F("SpO2          : "));
  Serial.print(currentSpO2, 1);
  Serial.println(F(" %     (Normal: 95 - 100 %)"));

  Serial.print(F("Perfusion Idx : "));
  Serial.print(currentPI, 2);
  Serial.println(F(" %     (Normal: 0.4 - 20.0 %)"));

  Serial.print(F("Resp Rate     : "));
  if (breathCount > 0) {
    Serial.print(currentRespRate, 1);
    Serial.println(F(" BrPM  (Normal: 12 - 20 BrPM)"));
  } else {
    Serial.println(F("-- BrPM   (Normal: 12 - 20 BrPM)"));
  }

  Serial.print(F("HRV (RMSSD)   : "));
  Serial.print(rmssd, 1);
  Serial.println(F(" ms    (Normal: 20 - 80 ms)"));

  Serial.print(F("HRV (SDNN)    : "));
  Serial.print(sdnn, 1);
  Serial.println(F(" ms    (Normal: 30 - 100 ms)"));

  Serial.println(F("--------------------------------------------------"));
  Serial.println(F("             COMPOSITE HEALTH INDEXES             "));
  Serial.println(F("--------------------------------------------------"));

  // 1. Mental Stress Index
  Serial.print(F("1. Stress Index   : "));
  Serial.print(stressScore, 1);
  Serial.print(F("%  (Normal: <35%) -> "));
  if (currentPI < 0.40) {
    Serial.println(F("[LOW SIGNAL]"));
  } else if (stressScore < 35.0) {
    Serial.println(F("[RELAXED]"));
  } else if (stressScore < 65.0) {
    Serial.println(F("[MODERATE LOAD]"));
  } else {
    Serial.println(F("[HIGH STRESS]"));
  }

  // 2. Physical Recovery & Readiness Score
  Serial.print(F("2. Recovery Score : "));
  Serial.print(recoveryScore, 1);
  Serial.print(F("%  (Normal: >65%) -> "));
  if (recoveryScore >= 70.0) {
    Serial.println(F("[RECHARGED / READY]"));
  } else if (recoveryScore >= 45.0) {
    Serial.println(F("[MILD FATIGUE]"));
  } else {
    Serial.println(F("[EXHAUSTED / STRAINED]"));
  }

  // 3. Cardiopulmonary Load & Oxygenation Status
  Serial.print(F("3. Cardiopulmonary: "));
  if (currentPI < 0.40) {
    Serial.println(F("[POOR PERFUSION - WARM FINGER]"));
  } else if (currentSpO2 < 94.0) {
    Serial.println(F("[LOW OXYGEN ALERT (<94%)]"));
  } else if (avgBPM > 95.0 && breathCount > 0 && currentRespRate > 20.0) {
    Serial.println(F("[ELEVATED CARDIOPULMONARY LOAD]"));
  } else if (avgBPM < 55.0 && breathCount > 0 && currentRespRate < 11.0 && rmssdRatio > 1.15) {
    Serial.println(F("[DEEP REST / DROWSINESS STATE]"));
  } else {
    Serial.println(F("[NORMAL CARDIOPULMONARY BALANCE]"));
  }
}

float computeMeanIBI() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < ibiCount; i++) {
    sum += ibiBuffer[i];
  }
  return (float)sum / ibiCount;
}

void resetBuffers() {
  ibiCount = 0;
  ibiIndex = 0;
  lastBeatTime = 0;
  isCalibrated = false;
  currentSpO2 = 98.0;
  currentPI = 0.0;
  respBaseline = 0.0;
  respSmooth = 0.0;
  breathCount = 0;
  breathIndex = 0;
  lastBreathTime = 0;
  currentRespRate = 0.0;
  displayHR = displayRMSSD = displaySDNN = 0.0;
  displayStress = displayRecovery = displayHealthIndex = 0.0;
  strcpy(overallStatus, "WAITING");
  strcpy(overallMessage, "Collect readings");
  maxAC_IR = -10000.0; minAC_IR = 10000.0;
  maxAC_Red = -10000.0; minAC_Red = 10000.0;
}

// ---------------------------------------------------------
// 16x2 I2C LCD DISPLAY
// Four pages rotate automatically every 3 seconds.
// ---------------------------------------------------------
void printPadded(const char *text) {
  lcd.print(text);
  int n = strlen(text);
  while (n++ < 16) lcd.print(' ');
}

void printFloatField(float value, uint8_t decimals) {
  char buffer[10];
  dtostrf(value, 1, decimals, buffer);
  lcd.print(buffer);
}

void updateLCD() {
  unsigned long now = millis();

  // Rotate pages every 3 seconds
  if (now - lastPageChange >= 3000UL) {
    lastPageChange = now;
    displayPage = (displayPage + 1) % 4;
    lcd.clear();
  }

  // Refresh the LCD at most twice per second
  if (now - lastLCDUpdate < 500UL) return;
  lastLCDUpdate = now;

  if (ibiCount < IBI_WINDOW_SIZE || !isCalibrated) {
    lcd.setCursor(0, 0);
    printPadded("Calibrating...");
    lcd.setCursor(0, 1);
    lcd.print(F("Beats: "));
    lcd.print(ibiCount);
    lcd.print('/');
    lcd.print(IBI_WINDOW_SIZE);
    lcd.print(F("       "));
    return;
  }

  switch (displayPage) {
    case 0:
      lcd.setCursor(0, 0);
      lcd.print(F("HR:"));
      printFloatField(displayHR, 0);
      lcd.print(F(" BPM"));
      lcd.setCursor(0, 1);
      lcd.print(F("SpO2:"));
      printFloatField(currentSpO2, 1);
      lcd.print(F("% PI:"));
      printFloatField(currentPI, 1);
      lcd.print(' ');
      break;

    case 1:
      lcd.setCursor(0, 0);
      lcd.print(F("Resp:"));
      if (breathCount > 0) {
        printFloatField(currentRespRate, 1);
        lcd.print(F(" BrPM"));
      } else {
        lcd.print(F("-- BrPM"));
      }
      lcd.setCursor(0, 1);
      lcd.print(F("RM:"));
      printFloatField(displayRMSSD, 1);
      lcd.print(F(" SD:"));
      printFloatField(displaySDNN, 1);
      lcd.print(F(" "));
      break;

    case 2:
      lcd.setCursor(0, 0);
      lcd.print(F("Health Index:"));
      printFloatField(displayHealthIndex, 0);
      lcd.print(F("/100"));
      lcd.setCursor(0, 1);
      printPadded(overallStatus);
      break;

    default:
      lcd.setCursor(0, 0);
      printPadded(overallMessage);
      lcd.setCursor(0, 1);
      lcd.print(F("Stress:"));
      printFloatField(displayStress, 0);
      lcd.print(F("% Rec:"));
      printFloatField(displayRecovery, 0);
      lcd.print('%');
      break;
  }
}
