#include <Arduino.h>
#include <math.h>
#include <PS4Controller.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#else
#define ESP_IDF_VERSION_MAJOR 3
#endif
#include "driver/mcpwm.h"

// Use the classic Bluetooth MAC of your ESP32 (adjust if you change boards)
const char* ESP32_BT_MAC = "04:83:08:A6:CD:16";

// Left motor pins (used to be the right side)
#define AIN1 16
#define AIN2 19

// Right motor pins (used to be the left side)
#define BIN1 18
#define BIN2 5

// ======= WATCHDOG =======
#define WDT_TIMEOUT_SEC 5

// ======= SPEED TUNING =======
#define DUTY_FULL 100.0f
#define DUTY_HALF 50.0f

// Boost forward/backward speed (1.30 = +30%)
const float MOVE_GAIN = 1.30f;
// Reduce turning speed (0.60 = 60% of full)
const float TURN_GAIN = 0.60f;

// Logical range for v_cmd / w_cmd (percentage for MCPWM)
const int MAX_SPEED = 100;

// Accel/decel ramp step
const int SLEW_STEP = 10;

// Brake instead of coast when stopping
const bool BRAKE_ON_ZERO = true;

// Command inactivity timeout
const unsigned long COMMAND_TIMEOUT = 500;  // ms
unsigned long lastCmdMs = 0;

// ==== High-level commands ====
int v_cmd = 0;  // forward/backward (-MAX_SPEED..+MAX_SPEED)
int w_cmd = 0;  // turn (-MAX_SPEED..+MAX_SPEED)
int v_tgt = 0;  // forward/backward target
int w_tgt = 0;  // turn target

int lastLeftCmd = 0;
int lastRightCmd = 0;

// ======= DIAGNOSTICS (NVS + RING BUFFER) =======
Preferences prefs;

struct Snapshot {
  uint32_t ms;
  int16_t v, w;
  int16_t left, right;
};

static const size_t RING_SIZE = 64;
Snapshot ring[RING_SIZE];
volatile size_t ring_head = 0;

uint32_t bootCount = 0;
uint32_t countBrownout = 0;
uint32_t countWDT = 0;
uint32_t countPowerOn = 0;
uint32_t countOther = 0;

// ================== HELPERS ==================
static inline float clampDuty(float d) {
  if (d < 0.0f) return 0.0f;
  if (d > 100.0f) return 100.0f;
  return d;
}

static inline int clampSigned(int v, int maxAbs) {
  if (v > maxAbs) return maxAbs;
  if (v < -maxAbs) return -maxAbs;
  return v;
}

static inline int roundToInt(float x) {
  return (int)(x >= 0 ? x + 0.5f : x - 0.5f);
}

inline int slew(int cur, int target) {
  if (cur < target) return min(cur + SLEW_STEP, target);
  if (cur > target) return max(cur - SLEW_STEP, target);
  return cur;
}

// ======= DIAG RING =======
inline void ringPush(uint32_t ms, int v, int w, int left, int right) {
  size_t i = ring_head % RING_SIZE;
  ring[i].ms = ms;
  ring[i].v = v;
  ring[i].w = w;
  ring[i].left = left;
  ring[i].right = right;
  ring_head++;
}

unsigned long lastPersist = 0;
void maybePersistState() {
  unsigned long now = millis();
  if (now - lastPersist < 1000) return;
  lastPersist = now;

  prefs.putULong("bootCount", bootCount);
  prefs.putULong("cntBrown", countBrownout);
  prefs.putULong("cntWDT", countWDT);
  prefs.putULong("cntPwrOn", countPowerOn);
  prefs.putULong("cntOther", countOther);

  const size_t N = 8;
  for (size_t k = 0; k < N; ++k) {
    size_t idx = (ring_head == 0) ? 0 : ((ring_head - 1 - k) % RING_SIZE);
    char key[16];

    snprintf(key, sizeof(key), "s%02u_ms", (unsigned)k);
    prefs.putULong(key, ring[idx].ms);

    snprintf(key, sizeof(key), "s%02u_v", (unsigned)k);
    prefs.putShort(key, ring[idx].v);

    snprintf(key, sizeof(key), "s%02u_w", (unsigned)k);
    prefs.putShort(key, ring[idx].w);

    snprintf(key, sizeof(key), "s%02u_l", (unsigned)k);
    prefs.putShort(key, ring[idx].left);

    snprintf(key, sizeof(key), "s%02u_r", (unsigned)k);
    prefs.putShort(key, ring[idx].right);
  }
}

void printPrevTailFromNVS() {
  Serial.println("\n[Prev Session Tail] (most recent first)");
  const size_t N = 8;
  for (size_t k = 0; k < N; ++k) {
    char key[16];
    Snapshot s{};

    snprintf(key, sizeof(key), "s%02u_ms", (unsigned)k);
    s.ms = prefs.getULong(key, 0);

    snprintf(key, sizeof(key), "s%02u_v", (unsigned)k);
    s.v = prefs.getShort(key, 0);

    snprintf(key, sizeof(key), "s%02u_w", (unsigned)k);
    s.w = prefs.getShort(key, 0);

    snprintf(key, sizeof(key), "s%02u_l", (unsigned)k);
    s.left = prefs.getShort(key, 0);

    snprintf(key, sizeof(key), "s%02u_r", (unsigned)k);
    s.right = prefs.getShort(key, 0);

    if (s.ms == 0 && s.v == 0 && s.w == 0 && s.left == 0 && s.right == 0)
      continue;

    Serial.printf("  t=%ums  v=%d  w=%d  L=%d  R=%d\n", s.ms, s.v, s.w, s.left,
                  s.right);
  }
}

void logResetReason() {
  esp_reset_reason_t rr = esp_reset_reason();
  Serial.print("Reset reason: ");
  switch (rr) {
    case ESP_RST_POWERON:
      Serial.println("ESP_RST_POWERON");
      countPowerOn++;
      break;
    case ESP_RST_EXT:
      Serial.println("ESP_RST_EXT");
      countOther++;
      break;
    case ESP_RST_SW:
      Serial.println("ESP_RST_SW");
      countOther++;
      break;
    case ESP_RST_PANIC:
      Serial.println("ESP_RST_PANIC");
      countOther++;
      break;
    case ESP_RST_INT_WDT:
      Serial.println("ESP_RST_INT_WDT");
      countWDT++;
      break;
    case ESP_RST_TASK_WDT:
      Serial.println("ESP_RST_TASK_WDT (loop hang)");
      countWDT++;
      break;
    case ESP_RST_WDT:
      Serial.println("ESP_RST_WDT");
      countWDT++;
      break;
    case ESP_RST_DEEPSLEEP:
      Serial.println("ESP_RST_DEEPSLEEP");
      countOther++;
      break;
    case ESP_RST_BROWNOUT:
      Serial.println("ESP_RST_BROWNOUT (voltage sag)");
      countBrownout++;
      break;
    case ESP_RST_SDIO:
      Serial.println("ESP_RST_SDIO");
      countOther++;
      break;
    default:
      Serial.printf("Unknown (%d)\n", (int)rr);
      countOther++;
      break;
  }
}

// ================== MOTOR HELPERS ==================
void motorCoast() {
  // Duty 0 on both motors -> freewheel
  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 0);
  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 0);
  mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, 0);
  mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, 0);
}

void motorBrake() {
  // Active brake: both sides at 100% (driver dependent)
  float d = 100.0f;
  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, d);
  mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, d);
  mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, d);
  mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, d);
}

void motorStop() {
  if (BRAKE_ON_ZERO)
    motorBrake();
  else
    motorCoast();
}

// leftPercent / rightPercent: -100..100
void setMotorsPercent(float leftPercent, float rightPercent) {
  leftPercent = clampSigned((int)leftPercent, MAX_SPEED);
  rightPercent = clampSigned((int)rightPercent, MAX_SPEED);

  // Left motor: MCPWM_UNIT_0 (AIN1/2)
  if (leftPercent > 0.0f) {
    float d = clampDuty(leftPercent);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, d);  // forward
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 0);
    mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A,
                        MCPWM_DUTY_MODE_0);
  } else if (leftPercent < 0.0f) {
    float d = clampDuty(-leftPercent);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 0);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, d);  // reverse
    mcpwm_set_duty_type(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B,
                        MCPWM_DUTY_MODE_0);
  } else {
    // Stop left side
    if (BRAKE_ON_ZERO) {
      float d = 100.0f;
      mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, d);
      mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, d);
    } else {
      mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, 0);
      mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_B, 0);
    }
  }

  // Right motor: MCPWM_UNIT_1 (BIN1/2)
  if (rightPercent > 0.0f) {
    float d = clampDuty(rightPercent);
    mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, d);  // forward
    mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, 0);
    mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A,
                        MCPWM_DUTY_MODE_0);
  } else if (rightPercent < 0.0f) {
    float d = clampDuty(-rightPercent);
    mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, 0);
    mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, d);  // reverse
    mcpwm_set_duty_type(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B,
                        MCPWM_DUTY_MODE_0);
  } else {
    // Stop right side
    if (BRAKE_ON_ZERO) {
      float d = 100.0f;
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, d);
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, d);
    } else {
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_A, 0);
      mcpwm_set_duty(MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM_OPR_B, 0);
    }
  }
}

// ================== MOTOR CONFIG ==================
void configureMotor() {
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, AIN1);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, AIN2);
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1A, BIN1);
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1B, BIN2);

  mcpwm_config_t pwm_config = {
      .frequency = 1000,
      .cmpr_a = 0.0f,
      .cmpr_b = 0.0f,
      .duty_mode = MCPWM_DUTY_MODE_0,
      .counter_mode = MCPWM_UP_COUNTER};

  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_1, &pwm_config);
}

// ================== MOTION UPDATE ==================
void updateMotion() {
  // Slew toward the targets
  v_cmd = slew(v_cmd, v_tgt);
  w_cmd = slew(w_cmd, w_tgt);

  // Inactivity timeout -> zero targets
  if (millis() - lastCmdMs > COMMAND_TIMEOUT) {
    v_tgt = 0;
    w_tgt = 0;
  }

  if (v_cmd == 0 && w_cmd == 0) {
    motorStop();
    lastLeftCmd = 0;
    lastRightCmd = 0;
    return;
  }

  // Differential mixing
  int left_cmd = clampSigned(v_cmd + w_cmd, MAX_SPEED);
  int right_cmd = clampSigned(v_cmd - w_cmd, MAX_SPEED);

  lastLeftCmd = left_cmd;
  lastRightCmd = right_cmd;

  setMotorsPercent(left_cmd, right_cmd);

  // Lightweight RAM log (pushed from loop periodically)
}

// ================== PS4 INPUT ==================
void handlePS4Input() {
  lastCmdMs = millis();

  // Stick deadzone
  const int DEADZONE = 15;
  int ly = PS4.LStickY();
  int rx = PS4.RStickX();

  if (abs(ly) < DEADZONE) ly = 0;
  if (abs(rx) < DEADZONE) rx = 0;

  float v = (-ly / 127.0f) * DUTY_FULL * MOVE_GAIN;  // up = forward
  float w = (rx / 127.0f) * DUTY_FULL * TURN_GAIN;   // right = turn right

  v_tgt = clampSigned(roundToInt(v), MAX_SPEED);
  w_tgt = clampSigned(roundToInt(w), MAX_SPEED);

  // Emergency stop with PS or Options button
  if (PS4.PSButton() || PS4.Options()) {
    v_tgt = 0;
    w_tgt = 0;
    v_cmd = 0;
    w_cmd = 0;
    motorStop();
  }
}

void onConnect() {
  Serial.println("PS4 connected");
  PS4.setLed(0, 80, 160);
  PS4.sendToController();
}

void onDisconnect() {
  Serial.println("PS4 disconnected");
  v_tgt = 0;
  w_tgt = 0;
  v_cmd = 0;
  w_cmd = 0;
  motorStop();
}

void onReceive() { handlePS4Input(); }

void initWdt() {
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("Hold Share+PS to pair the PS4 controller with the ESP32.");
  Serial.printf("Using BT MAC: %s\n", ESP32_BT_MAC);

  initWdt();

  configureMotor();
  motorStop();

  // NVS for diagnostics
  prefs.begin("diagBT", false);
  bootCount = prefs.getULong("bootCount", 0) + 1;
  prefs.putULong("bootCount", bootCount);

  uint32_t prevBrown = prefs.getULong("cntBrown", 0);
  uint32_t prevWDT = prefs.getULong("cntWDT", 0);
  uint32_t prevPwrOn = prefs.getULong("cntPwrOn", 0);
  uint32_t prevOther = prefs.getULong("cntOther", 0);
  Serial.printf("Boot #%u | Prev counters: brownout=%u, wdt=%u, poweron=%u, other=%u\n",
                bootCount, prevBrown, prevWDT, prevPwrOn, prevOther);

  printPrevTailFromNVS();
  logResetReason();

  PS4.attachOnConnect(onConnect);
  PS4.attachOnDisconnect(onDisconnect);
  PS4.attach(onReceive);

  if (!PS4.begin(ESP32_BT_MAC)) {
    Serial.println("Failed to start the PS4 host (check the MAC).");
  }

  delay(3000);
  Serial.println("Waiting 3 seconds before enabling motion...");
}

// ================== LOOP ==================
void loop() {
  esp_task_wdt_reset();

  // Update motion with ramp and mixing
  updateMotion();

  // Store breadcrumbs every ~50 ms
  static unsigned long lastPush = 0;
  unsigned long now = millis();
  if (now - lastPush >= 50) {
    lastPush = now;
    ringPush(now, v_cmd, w_cmd, lastLeftCmd, lastRightCmd);
  }

  // Persist to NVS every ~1 s
  maybePersistState();

  delay(20);
}
