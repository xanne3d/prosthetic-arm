// InMoov hand servo controller.
// Protocol: one line "thumb,index,middle,ring,pinky,wrist\n", six integers.

#include <Arduino.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

enum ServoId { THUMB, INDEX, MIDDLE, RING, PINKY, WRIST, SERVO_COUNT };

struct ServoConfig {
  uint8_t pin;
  uint8_t minAngle;
  uint8_t maxAngle;
  bool invert;
};

// Pin map is the wiring in AGENTS.md; keep both in sync.
static const ServoConfig SERVO_CONFIG[SERVO_COUNT] = {
  {3,  45, 125, false},  // servo 1, thumb,  D3
  {5,  45, 125, false},  // servo 2, index,  D5
  {6,  45, 125, false},  // servo 3, middle, D6
  {9,  45, 125, false},  // servo 4, ring,   D9
  {10, 45, 125, false},  // servo 5, pinky,  D10
  {11, 45, 125, false},  // servo 6, wrist,  D11
};

static const long BAUD_RATE = 115200;
static const uint8_t NEUTRAL = 45;
// 2 deg per 20 ms update = 100 deg/s, below the host's 120 deg/s so this is the
// binding limit on tendon load no matter what arrives over serial.
static const uint8_t MAX_STEP_DEG = 2;
static const unsigned long UPDATE_INTERVAL_MS = 20;
static const unsigned long TIMEOUT_MS = 500;
static const uint8_t BUFFER_SIZE = 48;

static Servo servos[SERVO_COUNT];
static uint8_t targets[SERVO_COUNT];
static uint8_t current[SERVO_COUNT];

static char buffer[BUFFER_SIZE];
static uint8_t bufferLen = 0;
static bool bufferOverflow = false;

static unsigned long lastValidLineMs = 0;
static unsigned long lastUpdateMs = 0;
static bool hasReceivedCommand = false;

static void updateStatusLed(unsigned long now) {
  const bool receiving = hasReceivedCommand && now - lastValidLineMs <= TIMEOUT_MS;
  if (receiving) {
    digitalWrite(LED_BUILTIN, (now / 250) % 2 ? HIGH : LOW);
    return;
  }

  // Morse H (....): four short flashes identify this firmware while idle.
  const unsigned long phase = now % 2200;
  digitalWrite(LED_BUILTIN, phase < 1050 && phase % 300 < 150 ? HIGH : LOW);
}

static uint8_t clampAngle(ServoId id, long angle) {
  const ServoConfig &cfg = SERVO_CONFIG[id];
  if (cfg.invert) {
    angle = (long)cfg.minAngle + (long)cfg.maxAngle - angle;
  }
  return (uint8_t)constrain(angle, (long)cfg.minAngle, (long)cfg.maxAngle);
}

static void parseLine() {
  long parsed[SERVO_COUNT];
  char *token = strtok(buffer, ",");
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    if (token == NULL) {
      return;  // malformed: too few fields
    }
    char *end;
    long value = strtol(token, &end, 10);
    if (end == token || *end != '\0') {
      return;  // malformed: not an integer
    }
    parsed[i] = value;
    token = strtok(NULL, ",");
  }
  if (token != NULL) {
    return;  // malformed: too many fields
  }

  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    targets[i] = clampAngle((ServoId)i, parsed[i]);
  }
  lastValidLineMs = millis();
  hasReceivedCommand = true;
}

static void readSerial() {
  if (!Serial.available()) {
    return;
  }
  char c = Serial.read();
  if (c == '\n') {
    if (!bufferOverflow && bufferLen > 0) {
      buffer[bufferLen] = '\0';
      parseLine();
    }
    bufferLen = 0;
    bufferOverflow = false;
    return;
  }
  if (c == '\r') {
    return;
  }
  if (bufferLen >= BUFFER_SIZE - 1) {
    bufferOverflow = true;  // drop the whole line, never a partial one
    return;
  }
  buffer[bufferLen++] = c;
}

static void updateServos() {
  const bool stale = millis() - lastValidLineMs > TIMEOUT_MS;
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    uint8_t goal = stale ? clampAngle((ServoId)i, NEUTRAL) : targets[i];
    int delta = (int)goal - (int)current[i];
    if (delta > MAX_STEP_DEG) {
      delta = MAX_STEP_DEG;
    } else if (delta < -MAX_STEP_DEG) {
      delta = -MAX_STEP_DEG;
    }
    current[i] = (uint8_t)constrain((int)current[i] + delta,
                                    SERVO_CONFIG[i].minAngle,
                                    SERVO_CONFIG[i].maxAngle);
    servos[i].write(current[i]);
  }
}

void setup() {
  Serial.begin(BAUD_RATE);
  pinMode(LED_BUILTIN, OUTPUT);
  for (uint8_t i = 0; i < SERVO_COUNT; i++) {
    uint8_t neutral = clampAngle((ServoId)i, NEUTRAL);
    targets[i] = neutral;
    current[i] = neutral;
    servos[i].attach(SERVO_CONFIG[i].pin);
    servos[i].write(neutral);
  }
  lastValidLineMs = millis();
  lastUpdateMs = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();
  updateStatusLed(now);
  if (now - lastUpdateMs >= UPDATE_INTERVAL_MS) {
    lastUpdateMs = now;
    updateServos();
  }
}
