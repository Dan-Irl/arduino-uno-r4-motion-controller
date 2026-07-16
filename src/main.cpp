#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// -----------------------------
// Hardware pin configuration (UNO R4 digital pins)
// -----------------------------
static constexpr uint8_t DIR_PIN = 5;
static constexpr uint8_t STEP_PIN = 6;
static constexpr uint8_t ENABLE_PIN = 4;
static constexpr uint8_t LIMIT_PIN = 13;

// -----------------------------
// Mechanics and drive settings
// -----------------------------
static constexpr double STEP_ANGLE_DEG = 1.8;
static constexpr int32_t MICROSTEP_MODE = 1;
static constexpr double LEAD_MM_PER_REV = 4.0;
static constexpr double STROKE_MM = 200.0;

static constexpr double MAX_SPEED_MM_S = 80.0;
static constexpr double ACCEL_MM_S2 = 300.0;
static constexpr double MIN_SPEED_MM_S = 1.0;
static constexpr double HOME_FAST_MM_S = 20.0;
static constexpr double HOME_SLOW_MM_S = 3.0;
static constexpr double HOME_BACKOFF_MM = 3.0;
static constexpr double HOME_SEARCH_MAX_MM = STROKE_MM + 20.0;

// If homing runs away from the switch, flip this value.
static constexpr bool HOME_DIR_LEVEL = false;

// -----------------------------
// A4988 timing constraints
// -----------------------------
static constexpr double STEP_MIN_HIGH_S = 1e-6;
static constexpr double STEP_MIN_LOW_S = 1e-6;

class Controller {
public:
  void begin() {
    pinMode(DIR_PIN, OUTPUT);
    pinMode(STEP_PIN, OUTPUT);
    pinMode(ENABLE_PIN, OUTPUT);
    pinMode(LIMIT_PIN, INPUT_PULLUP);

    digitalWrite(DIR_PIN, LOW);
    digitalWrite(STEP_PIN, LOW);

    // Active LOW: HIGH disables outputs (no torque at rest).
    digitalWrite(ENABLE_PIN, HIGH);

    const double fullStepsPerRev = 360.0 / STEP_ANGLE_DEG;
    const double microstepsPerRev = fullStepsPerRev * (double)MICROSTEP_MODE;
    stepsPerMm = microstepsPerRev / LEAD_MM_PER_REV;
    strokeSteps = (int64_t)llround(STROKE_MM * stepsPerMm);
    positionSteps = 0;
    homed = false;
  }

  void motorEnable() { digitalWrite(ENABLE_PIN, LOW); }
  void motorDisable() { digitalWrite(ENABLE_PIN, HIGH); }
  bool limitPressed() const { return digitalRead(LIMIT_PIN) == LOW; }

  void setDirection(bool towardHome) {
    const bool level = towardHome ? HOME_DIR_LEVEL : !HOME_DIR_LEVEL;
    digitalWrite(DIR_PIN, level ? HIGH : LOW);
  }

  void pulseStep(double periodS) {
    const double half = periodS * 0.5;
    const uint32_t highUs = (uint32_t)llround(1e6 * fmax(STEP_MIN_HIGH_S, half));
    const uint32_t lowUs = (uint32_t)llround(1e6 * fmax(STEP_MIN_LOW_S, half));

    digitalWrite(STEP_PIN, HIGH);
    sleepUs(highUs);
    digitalWrite(STEP_PIN, LOW);
    sleepUs(lowUs);
  }

  int64_t mmToSteps(double distanceMm) const {
    return (int64_t)llround(fabs(distanceMm) * stepsPerMm);
  }

  double stepsToMm(int64_t steps) const {
    return (double)steps / stepsPerMm;
  }

  double stepPeriodForIndex(int64_t stepIndex, int64_t totalSteps,
                            double maxRateStepsS, double accelStepsS2) const {
    if (totalSteps <= 0) {
      return 1.0;
    }

    const double accelStepsToMax = (maxRateStepsS * maxRateStepsS) / (2.0 * accelStepsS2);

    int64_t accelSteps;
    int64_t decelStart;
    if ((2.0 * accelStepsToMax) > (double)totalSteps) {
      accelSteps = totalSteps / 2;
      decelStart = accelSteps + 1;
    } else {
      accelSteps = (int64_t)accelStepsToMax;
      decelStart = totalSteps - accelSteps + 1;
    }

    double targetRate;
    if (stepIndex <= accelSteps) {
      targetRate = sqrt(2.0 * accelStepsS2 * (double)stepIndex);
    } else if (stepIndex >= decelStart) {
      const double remaining = (double)max((int64_t)1, totalSteps - stepIndex + 1);
      targetRate = sqrt(2.0 * accelStepsS2 * remaining);
    } else {
      targetRate = maxRateStepsS;
    }

    targetRate = fmin(targetRate, maxRateStepsS);
    return 1.0 / fmax(targetRate, 1.0);
  }

  int64_t moveSteps(int64_t steps, double speedMmS, double accelMmS2) {
    if (steps == 0) {
      return 0;
    }

    int64_t allowedSteps = steps;
    if (homed) {
      const int64_t requestedTarget = positionSteps + steps;
      const int64_t clampedTarget = clampSteps(requestedTarget, 0, strokeSteps);
      allowedSteps = clampedTarget - positionSteps;

      if (allowedSteps != steps) {
        Serial.print(F("soft limit: requested target "));
        Serial.print(stepsToMm(requestedTarget), 4);
        Serial.print(F(" mm clamped to "));
        Serial.print(stepsToMm(clampedTarget), 4);
        Serial.println(F(" mm"));
      }
    }

    if (allowedSteps == 0) {
      return 0;
    }

    const bool towardHome = allowedSteps < 0;
    setDirection(towardHome);
    motorEnable();

    const int64_t stepCount = llabs(allowedSteps);
    speedMmS = clampDouble(speedMmS, MIN_SPEED_MM_S, MAX_SPEED_MM_S);
    accelMmS2 = fmax(accelMmS2, 1.0);
    const double maxRateStepsS = speedMmS * stepsPerMm;
    const double accelStepsS2 = accelMmS2 * stepsPerMm;

    int64_t moved = 0;
    for (int64_t stepIndex = 1; stepIndex <= stepCount; stepIndex++) {
      if (towardHome && limitPressed()) {
        break;
      }

      const double periodS =
          stepPeriodForIndex(stepIndex, stepCount, maxRateStepsS, accelStepsS2);

      pulseStep(periodS);
      moved += 1;
      positionSteps += towardHome ? -1 : 1;
    }

    motorDisable();
    return moved;
  }

  int64_t moveMm(double distanceMm, double speedMmS) {
    int64_t steps = mmToSteps(distanceMm);
    if (distanceMm < 0.0) {
      steps = -steps;
    }

    return moveSteps(steps, speedMmS, ACCEL_MM_S2);
  }

  bool home() {
    Serial.println(F("Starting homing..."));
    motorEnable();

    // 1) Ensure switch is released first.
    if (limitPressed()) {
      Serial.println(F("Limit already active, backing off..."));
      const int64_t releaseSteps = mmToSteps(HOME_BACKOFF_MM * 2.0);
      setDirection(false);
      const double periodS = 1.0 / (HOME_SLOW_MM_S * stepsPerMm);

      for (int64_t i = 0; i < releaseSteps; i++) {
        pulseStep(periodS);
        if (!limitPressed()) {
          break;
        }
      }

      if (limitPressed()) {
        Serial.println(F("ERROR: Limit switch stayed active during backoff."));
        motorDisable();
        return false;
      }
    }

    // 2) Fast seek toward home switch.
    setDirection(true);
    const double fastPeriodS = 1.0 / (HOME_FAST_MM_S * stepsPerMm);
    const int64_t searchSteps = mmToSteps(HOME_SEARCH_MAX_MM);

    bool hit = false;
    for (int64_t i = 0; i < searchSteps; i++) {
      if (limitPressed()) {
        hit = true;
        break;
      }
      pulseStep(fastPeriodS);
    }

    if (!hit) {
      Serial.println(F("ERROR: Homing failed, switch not found in search window."));
      motorDisable();
      return false;
    }

    // 3) Back off from switch.
    setDirection(false);
    const int64_t backoffSteps = mmToSteps(HOME_BACKOFF_MM);
    for (int64_t i = 0; i < backoffSteps; i++) {
      pulseStep(fastPeriodS);
      if (!limitPressed()) {
        break;
      }
    }

    // 4) Slow re-approach for better repeatability.
    setDirection(true);
    const double slowPeriodS = 1.0 / (HOME_SLOW_MM_S * stepsPerMm);
    const int64_t refineSteps = mmToSteps(HOME_BACKOFF_MM * 2.0);

    hit = false;
    for (int64_t i = 0; i < refineSteps; i++) {
      if (limitPressed()) {
        hit = true;
        break;
      }
      pulseStep(slowPeriodS);
    }

    if (!hit) {
      Serial.println(F("ERROR: Slow homing re-touch failed."));
      motorDisable();
      return false;
    }

    motorDisable();
    positionSteps = 0;
    homed = true;
    Serial.println(F("Homing complete. Position set to 0.000 mm"));
    return true;
  }

  void cycleTest(int64_t repeats) {
    if (!homed) {
      Serial.println(F("ERROR: Machine not homed. Run 'home' first."));
      return;
    }

    Serial.print(F("Starting cycle test: "));
    Serial.print((long)repeats);
    Serial.print(F(" repeats, 0 mm <-> "));
    Serial.print(stepsToMm(strokeSteps), 1);
    Serial.println(F(" mm"));

    for (int64_t i = 1; i <= repeats; i++) {
      const double targetFar = stepsToMm(strokeSteps) - stepsToMm(positionSteps);
      if (fabs(targetFar) > 0.001) {
        moveMm(targetFar, MAX_SPEED_MM_S);
      }
      Serial.print(F("cycle "));
      Serial.print((long)i);
      Serial.print(F("/"));
      Serial.print((long)repeats);
      Serial.print(F(": at "));
      Serial.print(stepsToMm(positionSteps), 4);
      Serial.println(F(" mm"));

      const double targetHome = -stepsToMm(positionSteps);
      if (fabs(targetHome) > 0.001) {
        moveMm(targetHome, MAX_SPEED_MM_S);
      }
      Serial.print(F("cycle "));
      Serial.print((long)i);
      Serial.print(F("/"));
      Serial.print((long)repeats);
      Serial.print(F(": at "));
      Serial.print(stepsToMm(positionSteps), 4);
      Serial.println(F(" mm"));
    }

    Serial.println(F("Cycle test complete."));
  }

  void printStatus() const {
    Serial.print(F("status: homed="));
    Serial.print(homed ? F("true") : F("false"));
    Serial.print(F(", position_steps="));
    Serial.print((long)positionSteps);
    Serial.print(F(", position_mm="));
    Serial.print(stepsToMm(positionSteps), 4);
    Serial.print(F(", range_mm=[0.0000,"));
    Serial.print(stepsToMm(strokeSteps), 4);
    Serial.print(F("], limit_pressed="));
    Serial.println(limitPressed() ? F("true") : F("false"));
  }

  void printHelp() const {
    Serial.println(F("Commands:"));
    Serial.println(F("  home                -> run homing cycle"));
    Serial.println(F("  jog <mm>            -> relative move in mm (ex: jog 10, jog -2.5)"));
    Serial.println(F("  move_steps <n>      -> relative move in microsteps"));
    Serial.println(F("  status              -> print current position and inputs"));
    Serial.println(F("  cycle <n>           -> jog 0<->200 mm N times (default 5)"));
    Serial.println(F("  help                -> show this help"));
    Serial.println(F("  quit / exit         -> no-op on MCU (prints message)"));
  }

  double getStepsPerMm() const { return stepsPerMm; }
  int64_t getPositionSteps() const { return positionSteps; }

  void shutdown() {
    digitalWrite(STEP_PIN, LOW);
    motorDisable();
  }

private:
  int64_t positionSteps = 0;
  bool homed = false;
  double stepsPerMm = 0.0;
  int64_t strokeSteps = 0;

  static int64_t clampSteps(int64_t value, int64_t minV, int64_t maxV) {
    if (value < minV) return minV;
    if (value > maxV) return maxV;
    return value;
  }

  static double clampDouble(double value, double minV, double maxV) {
    if (value < minV) return minV;
    if (value > maxV) return maxV;
    return value;
  }

  // Handles long waits safely by chunking into ms + us.
  static void sleepUs(uint32_t totalUs) {
    if (totalUs >= 1000) {
      delay(totalUs / 1000);
      totalUs %= 1000;
    }
    if (totalUs > 0) {
      delayMicroseconds(totalUs);
    }
  }
};

static Controller controller;
static char cmdBuf[96];
static size_t cmdLen = 0;

static void runCommand(char *line) {
  char *parts[8] = {0};
  size_t count = 0;

  char *token = strtok(line, " \t");
  while (token != nullptr && count < 8) {
    parts[count++] = token;
    token = strtok(nullptr, " \t");
  }
  if (count == 0) return;

  if (strcmp(parts[0], "quit") == 0 || strcmp(parts[0], "exit") == 0) {
    Serial.println(F("Stopping controller (MCU keeps running)."));
    controller.shutdown();
    return;
  }

  if (strcmp(parts[0], "help") == 0) {
    controller.printHelp();
    return;
  }

  if (strcmp(parts[0], "status") == 0) {
    controller.printStatus();
    return;
  }

  if (strcmp(parts[0], "home") == 0) {
    controller.home();
    return;
  }

  if (strcmp(parts[0], "jog") == 0) {
    if (count != 2) {
      Serial.println(F("Usage: jog <mm>"));
      return;
    }

    const double distance = atof(parts[1]);
    const int64_t moved = controller.moveMm(distance, MAX_SPEED_MM_S);
    Serial.print(F("jog done: requested_mm="));
    Serial.print(distance, 4);
    Serial.print(F(", moved_steps="));
    Serial.print((long)moved);
    Serial.print(F(", position_mm="));
    Serial.println(controller.stepsToMm(controller.getPositionSteps()), 4);
    return;
  }

  if (strcmp(parts[0], "move_steps") == 0) {
    if (count != 2) {
      Serial.println(F("Usage: move_steps <n>"));
      return;
    }

    const int64_t steps = atoll(parts[1]);
    const int64_t moved = controller.moveSteps(steps, MAX_SPEED_MM_S, ACCEL_MM_S2);
    Serial.print(F("move_steps done: requested="));
    Serial.print((long)steps);
    Serial.print(F(", moved="));
    Serial.print((long)moved);
    Serial.print(F(", position_mm="));
    Serial.println(controller.stepsToMm(controller.getPositionSteps()), 4);
    return;
  }

  if (strcmp(parts[0], "cycle") == 0) {
    int64_t repeats = 5;
    if (count == 2) {
      repeats = atoll(parts[1]);
      if (repeats < 1) {
        Serial.println(F("Repeat count must be >= 1"));
        return;
      }
    }
    controller.cycleTest(repeats);
    return;
  }

  Serial.println(F("Unknown command. Type 'help'."));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    delay(10);
  }

  controller.begin();

  Serial.println(F("A4988 basic motion controller (Arduino UNO R4 WiFi)"));
  Serial.println(F("STEP=D6 DIR=D5 ENABLE=D4 LIMIT=D13 (NO+pull-up)"));
  Serial.print(F("STEPS_PER_MM = "));
  Serial.println(controller.getStepsPerMm(), 3);

  controller.home();
  controller.printHelp();
  Serial.print(F("> "));
}

void loop() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) {
        runCommand(cmdBuf);
      }
      cmdLen = 0;
      Serial.print(F("> "));
      continue;
    }

    if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}