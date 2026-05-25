# TEST PROCEDURE: RTES F25 Parkinson's Detection System

This document outlines the standard testing procedure for validating the Parkinson's Disease symptom detection system on the STM32L4 Discovery kit IoT Node.

---

## 1. Hardware & Software Setup

1.  **Connect Hardware**: Connect the **B-L475E-IOT01A** board to your PC via the **USB ST-LINK** connector (CN7).
2.  **Upload Firmware**: Compile and Upload the firmware using **PlatformIO**.
3.  **Monitor Output**: Open the **Serial Monitor** in PlatformIO (ensure baud rate is set to `115200`).
4.  **Reset Board**: Press the **Black Button (B1)** to reset the board if necessary.
5.  **Verify Initialization**: Check the Serial Monitor for the message:
    > `BLE Started (Device Name: RTES_F25)...`

---

## 2. BLE App Configuration (Smartphone)

1.  Launch the **nRF Connect** app on your mobile device.
2.  Scan for devices and locate **"RTES_F25"**.
3.  Click **CONNECT**.
4.  Expand the Service with UUID `0xA000`.
5.  **Enable Notifications** for the following characteristics:
    * UUID `0xA002` (Symptom Status): Click the "three downward arrows" icon.
    * UUID `0xA004` (Frequency): Click the "three downward arrows" icon.

---

## 3. Test Case A: Resting State (Baseline)

* **Action**: Place the board flat on a stationary surface and wait for approx. 3 seconds.
* **Verification**:
    * **Serial Monitor**: Displays `Freq: 0.00 Hz`.
    * **LEDs**: All Symptom LEDs (LED1, LED2, LED3) are **OFF**.
    * **BLE Char 0xA002**: Value is `(UTF-8) Normal`.
    * **BLE Char 0xA004**: Value is `(UTF-8) 0.00 Hz`.

---

## 4. Test Case B: Walking Detection

* **Action**: Hold the board and simulate a natural walking arm swing.
* **Parameters**: Frequency between **1.0 Hz - 2.0 Hz**.
* **Duration**: Maintain motion for at least **6 seconds** (logic requires 2 consecutive windows).
* **Verification**:
    * **Serial Monitor**: Frequency fluctuates between `1.00 Hz` and `2.00 Hz`.
    * **BLE Char 0xA002**: Updates to `(UTF-8) Walking` (or remains `Normal` if explicitly set).
    * **Internal State**: System internally flags `is_walking = true`.

---

## 5. Test Case C: Freezing of Gait (FOG)

* **Pre-requisite**: Successfully perform **Test Case B** (Walking) for >6 seconds.
* **Action**: Abruptly **STOP** all movement and hold the board still.
* **Verification**:
    * **Serial Monitor**: Prints `>>> ALERT: FOG (Motion Stopped) <<<`.
    * **LEDs**: **LED3** (Red/Green depending on board revision) turns **ON**.
    * **BLE Char 0xA002**: Updates to `(UTF-8) FOG Detect`.
    * **BLE Char 0xA004**: Updates to `(UTF-8) 0.00 Hz`.

---

## 6. Test Case D: Tremor Detection

* **Action**: Shake the board quickly to simulate a hand tremor.
* **Parameters**: Frequency between **3.0 Hz** and **5.0 Hz**.
* **Verification**:
    * **Serial Monitor**: Prints `>>> ALERT: TREMOR <<<` with Freq ~3.xx - 4.xx Hz.
    * **LEDs**: **LED1** (Green) turns **ON**.
    * **BLE Char 0xA002**: Updates to `(UTF-8) Tremor`.
    * **BLE Char 0xA004**: Shows specific frequency (e.g., `3.50 Hz`).

---

## 7. Test Case E: Dyskinesia Detection

* **Action**: Shake the board vigorously to simulate rapid involuntary movement.
* **Parameters**: Frequency between **5.0 Hz** and **7.0 Hz**.
* **Note**: Do not exceed 7 Hz, or the system will filter it as noise.
* **Verification**:
    * **Serial Monitor**: Prints `>>> ALERT: DYSKINESIA <<<` with Freq ~5.xx - 6.xx Hz.
    * **LEDs**: **LED2** (Green) turns **ON**.
    * **BLE Char 0xA002**: Updates to `(UTF-8) Dyskinesia`.
    * **BLE Char 0xA004**: Shows high frequency value (e.g., `5.80 Hz`).

---

## 8. Data Integrity Check

* **Action**: Perform any movement above, then pause to observe both screens.
* **Verification**:
    * Ensure the frequency shown on the **PC Serial Monitor** matches the text string received on the **Phone App** exactly.
        * *Example*: Serial `3.25` matches BLE `3.25 Hz`.