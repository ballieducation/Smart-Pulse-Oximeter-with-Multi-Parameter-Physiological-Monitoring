# Smart Pulse Oximeter with Multi-Parameter Physiological Monitoring

### Beyond SpO₂ – More Insights from a Fingertip!

An Arduino UNO-based smart pulse oximeter using the MAX30100 optical sensor to estimate multiple physiological parameters through fingertip Photoplethysmography (PPG) signals.

## 1. Project Overview

Conventional pulse oximeters primarily measure peripheral oxygen saturation (SpO₂) and heart rate.

This project extends conventional pulse oximetry by integrating optical sensing, digital signal processing, statistical analysis and fuzzy logic to estimate additional physiological parameters and experimental wellness indicators.

Using the MAX30100 sensor and Arduino UNO, the system captures red and infrared PPG signals from the fingertip, processes the signals and displays calculated results through a 16×2 I2C LCD and Serial Monitor.

## 2. Project Objectives

- Estimate blood oxygen saturation (SpO₂).
- Measure heart rate (HR).
- Calculate Perfusion Index (PI).
- Estimate Respiratory Rate (RR).
- Calculate RMSSD and SDNN.
- Develop fuzzy-logic-based stress estimation.
- Calculate an experimental Recovery Score.
- Generate an Overall Health Index.
- Explore low-cost embedded biomedical monitoring.

## 3. Hardware Requirements

| Component | Description |
|---|---|
| Arduino UNO | Main controller |
| MAX30100 | Optical pulse oximeter sensor |
| 16×2 I2C LCD | Display unit |
| Breadboard | Circuit assembly |
| Jumper wires | Connections |
| USB cable | Programming and power |

## 4. Working Principle

The system works on optical Photoplethysmography (PPG).

The MAX30100 emits two wavelengths of light:

- Red light: approximately 660 nm.
- Infrared light: approximately 880 nm.

Oxygenated and deoxygenated haemoglobin absorb these wavelengths differently.

The photodetector measures the returning optical signal. The Arduino processes the red and infrared signals to extract useful physiological information.

### Basic processing sequence

1. Acquire raw red and infrared PPG signals.
2. Filter the signals and estimate AC and DC components.
3. Detect pulse peaks and calculate inter-beat intervals.
4. Calculate Perfusion Index and check signal quality.
5. Estimate SpO₂ using the ratio-of-ratios method.
6. Calculate heart rate and respiratory rate.
7. Calculate RMSSD and SDNN.
8. Estimate stress and recovery scores.
9. Calculate the overall wellness index.

## 5. Parameters Calculated

### Core physiological parameters

| Parameter | Description |
|---|---|
| SpO₂ | Estimated oxygen saturation (%) |
| HR | Heart rate (beats per minute) |
| PI | Perfusion Index (%) |
| RR | Estimated respiratory rate (breaths per minute) |

### Pulse variability parameters

| Parameter | Description |
|---|---|
| RMSSD | Root Mean Square of Successive Differences |
| SDNN | Standard Deviation of NN Intervals |

### Experimental wellness indicators

| Parameter | Description |
|---|---|
| Stress Score | Fuzzy-logic-based stress estimate |
| Recovery Score | Combined recovery estimate |
| Health Index | Overall score derived from stress and recovery |

## 6. Important Mathematical Formulas

**Heart Rate**

HR = 60,000 / Average IBI (milliseconds)

**Perfusion Index**

PI = (AC_IR / DC_IR) × 100

**SpO₂ Ratio of Ratios**

R = (AC_Red / DC_Red) / (AC_IR / DC_IR)

**SpO₂ Calibration Equation**

SpO₂ = -45.060R² + 30.354R + 94.845

**RMSSD**

RMSSD = √[Σ(IBI(i+1) - IBI(i))² / (N - 1)]

**SDNN**

SDNN = √[Σ(IBI(i) - Average IBI)² / N]

**Recovery Score**

Recovery = 0.45V + 0.30S + 0.25E

**Overall Health Index**

Health Index = [Recovery + (100 - Stress)] / 2

Where V is Vagal Score, S is Reserve Score and E is Efficiency Score.

## 7. Software and Technologies

- Arduino IDE
- Arduino C/C++
- MAX30100 sensor library
- Wire (I2C) communication
- LiquidCrystal_I2C library
- Digital signal processing
- Statistical analysis
- Fuzzy Logic

## 8. Installation and Setup

1. Install the Arduino IDE.
2. Connect the MAX30100 sensor to the Arduino UNO using the appropriate I2C connections.
3. Connect the 16×2 I2C LCD.
4. Install the required MAX30100 and LCD libraries.
5. Open the Arduino project sketch.
6. Select Arduino UNO as the board.
7. Select the correct COM port.
8. Upload the program.
9. Open the Serial Monitor and allow the system to establish its baseline.
10. Place your fingertip gently on the sensor and wait for stable readings.

**Note:** Check the sensor breakout board's voltage requirements before connecting its power supply.

## 9. Display and Monitoring

The project provides two output interfaces:

- **LCD:** Displays selected physiological readings and status messages.
- **Serial Monitor:** Displays detailed measurements, baseline values, signal-quality information and experimental wellness scores.

## 10. Project Innovation

The main innovation is the integration of multiple PPG-derived measurements with statistical and fuzzy-logic-based algorithms in a low-cost Arduino platform.

Instead of displaying only oxygen saturation and pulse rate, the prototype explores additional information from fingertip optical signals.

Potential educational applications include:

- Biomedical instrumentation.
- Embedded systems development.
- Digital signal processing.
- Physiological signal analysis.
- STEM and ATL innovation projects.
- Future IoT and TinyML research.

## 11. Limitations and Disclaimer

This project is an experimental educational prototype and is not a certified medical device.

- SpO₂ calibration requires validation against an appropriate reference.
- Respiratory rate is estimated indirectly from PPG and does not directly measure airflow.
- RMSSD and SDNN represent pulse-rate variability estimates derived from PPG, not direct ECG-based HRV.
- Stress Score, Recovery Score and Health Index are custom experimental wellness indicators.
- Low signal quality, movement, finger temperature and sensor placement can affect measurements.

Do not use this prototype for medical diagnosis or treatment decisions.

## 12. Future Scope

- Improved PPG filtering and motion-artifact rejection.
- Validation against reference medical instruments.
- Bluetooth or Wi-Fi connectivity.
- IoT-based physiological data logging.
- TinyML-based PPG signal classification.
- Improved adaptive baseline and signal-quality algorithms.
- Graphical dashboard for long-term experimental monitoring.

## 13. Conclusion

This project demonstrates how an affordable optical sensor and Arduino UNO can be used to explore multi-parameter physiological monitoring.

By combining PPG sensing, signal processing, statistical calculations and fuzzy logic, the project provides an educational platform that goes beyond conventional pulse oximetry.

---

### Project Credit

**Developed by: Balli Education**

*Exploring Embedded Systems, Biomedical Instrumentation and Intelligent Health Monitoring.*

