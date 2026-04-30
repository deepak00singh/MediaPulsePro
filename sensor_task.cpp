// ═══════════════════════════════════════════════════════════════════
//  MediPulse Pro — Sensor Task (implementation)
//  100 ms cycle: read → alert detect → buzzer → OLED
// ═══════════════════════════════════════════════════════════════════

#include "sensor_task.h"
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "config.h"
#include "types.h"
#include "utils.h"
#include "display.h"
#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"

MAX30105 particleSensor;

void sensorTask(void*) {
  // ── Initialize MAX30102 ────────────────────
  bool sensorFound = false;
  // Lowering to I2C_SPEED_STANDARD (100kHz) fixes connection issues on breadboards
  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("[WARN] MAX30102 was not found. Please check wiring/power.");
  } else {
    sensorFound = true;
    particleSensor.setup(60, 4, 2, 100, 411, 4096);
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeIR(0x1F);   // IR LED was missing — critical fix
    particleSensor.setPulseAmplitudeGreen(0);
  }

  // ── Per-task local state ───────────────────
  int      soundStreak    = 0;
  int      heartOutCount  = 0;
  uint32_t lastAlertAt[4] = {0};
  bool     buzState       = false;
  uint32_t buzToggle      = 0;

  // ── BPM Calculation state ──────────────────
  const byte RATE_SIZE = 4; // Increase this for more averaging. 4 is good.
  byte rates[RATE_SIZE]; // Array of heart rates
  byte rateSpot = 0;
  long lastBeat = 0; // Time at which the last beat occurred
  float beatsPerMinute;
  int beatAvg = 0;
  uint32_t lastOledUpdate = 0;

  for (;;) {
    uint32_t now = millis();

    // ── 1. Read sensors ──────────────────────
    int sv = digitalRead(PIN_SOUND);
    
    long irValue = 0;
    
    if (sensorFound) {
      irValue = particleSensor.getIR();
      
      // Print IR value twice a second to monitor sensor detection
      static uint32_t lastIrPrint = 0;
      if (now - lastIrPrint > 500) {
        Serial.print("[DEBUG] IR Value: ");
        Serial.println(irValue);
        lastIrPrint = now;
      }
      
      if (checkForBeat(irValue) == true) {
        long delta = millis() - lastBeat;
        lastBeat = millis();

        beatsPerMinute = 60 / (delta / 1000.0);

        if (beatsPerMinute < 255 && beatsPerMinute > 20) {
          rates[rateSpot++] = (byte)beatsPerMinute;
          rateSpot %= RATE_SIZE;

          // Take average of readings
          beatAvg = 0;
          for (byte x = 0 ; x < RATE_SIZE ; x++)
            beatAvg += rates[x];
          beatAvg /= RATE_SIZE;
          
          Serial.print("[DEBUG] Beat Detected! BPM: ");
          Serial.print(beatsPerMinute);
          Serial.print(" | Avg: ");
          Serial.println(beatAvg);
        }
      }
    } else {
      // Auto-retry connection every 2 seconds
      static uint32_t lastRetry = 0;
      if (now - lastRetry > 2000) {
        Serial.println("[WARN] Retrying MAX30102 connection...");
        if (particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
          sensorFound = true;
          particleSensor.setup(60, 4, 2, 100, 411, 4096);
          particleSensor.setPulseAmplitudeRed(0x0A);
          particleSensor.setPulseAmplitudeIR(0x1F);
          particleSensor.setPulseAmplitudeGreen(0);
          Serial.println("[OK] MAX30102 reconnected successfully!");
        }
        lastRetry = now;
      }
    }

    // If irValue is too low, no finger is attached.
    bool hasFinger = (irValue > 50000);
    static bool lastHasFinger = true;
    if (hasFinger != lastHasFinger) {
      if (!hasFinger) Serial.println("[DEBUG] No Finger Detected!");
      else Serial.println("[DEBUG] Finger Detected!");
      lastHasFinger = hasFinger;
    }
    int hv = hasFinger ? beatAvg : 0;

    // ── 2. Sound debounce ────────────────────
    soundStreak = (sv == HIGH) ? soundStreak + 1 : 0;
    bool soundTripped = (soundStreak >= SOUND_DEBOUNCE);

    // ── 3. Heart rolling counter ─────────────
    bool heartOut = (hv < HEART_LOW || hv > HEART_HIGH);
    if (heartOut) {
      if (heartOutCount < 50) heartOutCount++;
    } else {
      heartOutCount = max(0, heartOutCount - 2);
    }
    bool heartTripped = (heartOutCount >= 10);

    // ── 4. Determine alert level ─────────────
    AlertLevel lvl;
    if      (soundTripped && heartTripped) lvl = LVL_CRITICAL;
    else if (heartTripped)                 lvl = LVL_HEART;
    else if (soundTripped)                 lvl = LVL_NOISE;
    else                                   lvl = LVL_NORMAL;

    // ── 5. Cooldown-gated logging ────────────
    bool doLog = false;
    if (lvl != LVL_NORMAL && now - lastAlertAt[lvl] > ALERT_COOLDOWN) {
      lastAlertAt[lvl] = now;
      doLog = true;
    }

    // ── 6. Update shared state ───────────────
    xSemaphoreTake(xMutex, portMAX_DELAY);
      G.heartVal   = hv;
      G.soundVal   = sv;
      G.alertLevel = lvl;
      strncpy(G.statusStr, levelStr(lvl), 19);
      G.readings++;
      if (doLog) {
        pushLog(lvl, hv, sv);
        G.alertsFired++;
      }
    xSemaphoreGive(xMutex);

    // ── 7. Non-blocking buzzer ───────────────
    uint32_t bInt = 0;
    switch (lvl) {
      case LVL_CRITICAL: bInt = BUZ_CRITICAL; break;
      case LVL_HEART:    bInt = BUZ_HEART;    break;
      case LVL_NOISE:    bInt = BUZ_NOISE;    break;
      default:
        digitalWrite(PIN_BUZZER, LOW);
        buzState = false;
        break;
    }
    if (lvl != LVL_NORMAL && now - buzToggle >= bInt) {
      buzState = !buzState;
      digitalWrite(PIN_BUZZER, buzState ? HIGH : LOW);
      buzToggle = now;
    }

    // ── 8. OLED update ───────────────────────
    if (now - lastOledUpdate >= 100) {
      displayUpdate(hv, sv, lvl);
      lastOledUpdate = now;
    }

    // 10ms delay gives ~100Hz polling rate, perfectly matching MAX30102 default 100Hz sample rate.
    // This prevents FIFO buffer overflows which ruins checkForBeat() algorithm.
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
