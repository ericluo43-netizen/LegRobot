#include "RobotMonitor.h"

#if __has_include("MonitorWifi.local.h")
#include "MonitorWifi.local.h"

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <memory>
#include <new>
#include "RobotMonitorPage.h"

namespace {
constexpr uint32_t samplePeriodMs = 10;
constexpr uint32_t maxJumpMs = 5000;
constexpr size_t maxSamples = 520;
constexpr uint8_t timeoutEvent = 32;

struct JumpSample {
  uint32_t elapsedMs;
  float pitchDeg, accelZ, wheelRadPerSec;
  int16_t leftTarget, rightTarget, chargeCount, jumpCount;
  uint8_t events;
};

struct JumpRecord {
  uint32_t id = 0;
  size_t count = 0;
  JumpSample rows[maxSamples];
};

portMUX_TYPE monitorLock = portMUX_INITIALIZER_UNLOCKED;
RobotMonitorSample latest{};
bool consoleEnabled = false;
bool consoleBusy = false;
bool stepPending = false;
bool stopPending = false;
ActionStep pendingStep{};
uint32_t latestMs = 0;
bool hasStatus = false;
JumpRecord records[2];
unsigned writing = 0;
unsigned completed = 1;
bool recording = false;
uint32_t startMs = 0;
uint32_t lastSampleMs = 0;
uint32_t nextId = 1;

const char* jsonNumber(float value, char (&buffer)[32]) {
  if (!isfinite(value)) return "null";
  snprintf(buffer, sizeof(buffer), "%.3f", value);
  return buffer;
}

void sendStatus(WebServer& server) {
  RobotMonitorSample sample;
  uint32_t stamp, jumpId;
  bool valid;
  portENTER_CRITICAL(&monitorLock);
  sample = latest;
  stamp = latestMs;
  valid = hasStatus;
  jumpId = records[completed].id;
  portEXIT_CRITICAL(&monitorLock);
  server.sendHeader("Cache-Control", "no-store");
  if (!valid) {
    server.send(503, "text/plain", "No sample");
    return;
  }
  char battery[32], pitch[32], accel[32], speed[32];
  char pitchTarget[32], pitchRate[32], motor1[32], motor2[32], wheel[32], reference[32], body[1792];
  char motor1Angle[32], motor2Angle[32], motor1Speed[32], motor2Speed[32];
  char leftPosition[32], rightPosition[32];
  char pending[] = "\"X\"";
  pending[1] = sample.requested;
  snprintf(body, sizeof(body),
           "{\"stampMs\":%lu,\"ageMs\":%lu,\"batteryV\":%s,\"pitchDeg\":%s,"
           "\"accelZ\":%s,\"wheelRadPerSec\":%s,\"controllerReady\":%s,"
           "\"robotEnabled\":%s,\"chargeCount\":%d,\"jumpCount\":%d,\"lastJumpId\":%lu,"
           "\"pitchTargetDeg\":%s,\"pitchRateDegPerSec\":%s,\"motor1TargetV\":%s,\"motor2TargetV\":%s,"
           "\"pitchControl\":%.3f,\"rateControl\":%.3f,\"speedControl\":%.3f,\"positionControl\":%.3f,"
           "\"balanceOutput\":%.3f,\"yawOutput\":%.3f,\"desiredWheelSpeed\":%.3f,"
           "\"motor1AngleRad\":%s,\"motor2AngleRad\":%s,\"motor1RadPerSec\":%s,\"motor2RadPerSec\":%s,"
           "\"seated\":%s,\"standingUp\":%s,\"attitudeProtection\":%s,\"fallDetected\":%s,"
           "\"obstacleArmed\":%s,\"obstacleActive\":%s,\"superBalance\":%s,\"actionActive\":%s,\"balanceMode\":\"%c\",\"pendingMode\":%s,"
           "\"assistOffset\":%.2f,\"manualBase\":%.2f,\"assistRaising\":%s,\"turning\":%s,\"driveCentered\":%s,\"releaseMs\":%lu,\"wheelAngleRad\":%s,\"referenceRad\":%s,"
           "\"servo1Target\":%d,\"servo1Position\":%s,\"servo1Moving\":%s,\"servo1Release\":%u,"
           "\"servo2Target\":%d,\"servo2Position\":%s,\"servo2Moving\":%s,\"servo2Release\":%u,"
           "\"pitchWithinLimit\":%s,\"rateWithinLimit\":%s,\"speedWithinLimit\":%s}",
           static_cast<unsigned long>(stamp), static_cast<unsigned long>(millis() - stamp),
           jsonNumber(sample.batteryV, battery), jsonNumber(sample.pitchDeg, pitch),
           jsonNumber(sample.accelZ, accel), jsonNumber(sample.wheelRadPerSec, speed),
           sample.controllerReady ? "true" : "false", sample.robotEnabled ? "true" : "false",
           sample.chargeCount, sample.jumpCount, static_cast<unsigned long>(jumpId),
           jsonNumber(sample.pitchTargetDeg, pitchTarget), jsonNumber(sample.pitchRateDegPerSec, pitchRate),
           jsonNumber(sample.motor1TargetV, motor1), jsonNumber(sample.motor2TargetV, motor2),
           sample.pitchControl, sample.rateControl, sample.speedControl, sample.positionControl,
           sample.balanceOutput, sample.yawOutput, sample.desiredWheelSpeed,
           jsonNumber(sample.motor1AngleRad, motor1Angle), jsonNumber(sample.motor2AngleRad, motor2Angle),
           jsonNumber(sample.motor1RadPerSec, motor1Speed), jsonNumber(sample.motor2RadPerSec, motor2Speed),
           sample.seated ? "true" : "false", sample.standingUp ? "true" : "false",
           sample.attitudeProtection ? "true" : "false", sample.fallDetected ? "true" : "false",
           sample.obstacleArmed ? "true" : "false", sample.obstacleActive ? "true" : "false",
           sample.superBalance ? "true" : "false", sample.actionActive ? "true" : "false",
           sample.mode, sample.requested == sample.mode ? "null" : pending,
           sample.assistOffset, sample.manualBase, sample.assistRaising ? "true" : "false",
           sample.turning ? "true" : "false", sample.driveCentered ? "true" : "false", static_cast<unsigned long>(sample.releaseMs),
           jsonNumber(sample.wheelAngle, wheel), jsonNumber(sample.positionReference, reference),
           sample.leftServo.target,
           jsonNumber(sample.leftServo.moving < 0 ? NAN : sample.leftServo.position, leftPosition),
           sample.leftServo.moving < 0 ? "null" : sample.leftServo.moving ? "true" : "false",
           static_cast<unsigned>(sample.leftServo.release),
           sample.rightServo.target,
           jsonNumber(sample.rightServo.moving < 0 ? NAN : sample.rightServo.position, rightPosition),
           sample.rightServo.moving < 0 ? "null" : sample.rightServo.moving ? "true" : "false",
           static_cast<unsigned>(sample.rightServo.release),
           sample.pitchWithinLimit ? "true" : "false",
           sample.rateWithinLimit ? "true" : "false",
           sample.speedWithinLimit ? "true" : "false");
  server.send(200, "application/json", body);
}

void sendJump(WebServer& server) {
  portENTER_CRITICAL(&monitorLock);
  const size_t count = records[completed].count;
  const uint32_t id = records[completed].id;
  portEXIT_CRITICAL(&monitorLock);
  server.sendHeader("Cache-Control", "no-store");
  if (id == 0) {
    server.send(404, "text/plain", "No completed jump");
    return;
  }

  std::unique_ptr<JumpSample[]> rows(new (std::nothrow) JumpSample[count]);
  if (!rows) {
    server.send(503, "text/plain", "Insufficient memory");
    return;
  }
  for (size_t i = 0; i < count; ++i) {
    portENTER_CRITICAL(&monitorLock);
    const bool current = records[completed].id == id;
    if (current) rows[i] = records[completed].rows[i];
    portEXIT_CRITICAL(&monitorLock);
    if (!current) {
      server.send(409, "text/plain", "Jump changed; retry");
      return;
    }
  }

  server.sendHeader("X-Jump-Id", String(id));
  if (server.hasArg("download")) {
    server.sendHeader("Content-Disposition", "attachment; filename=jump-" + String(id) + ".csv");
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("elapsed_ms,pitch_deg,accel_z_g,wheel_rad_s,left_target,right_target,charge_count,jump_count,events\n");
  char batch[1024];
  size_t used = 0;
  for (size_t i = 0; i < count; ++i) {
    if (!server.client().connected()) return;
    const auto& row = rows[i];
    used += snprintf(batch + used, sizeof(batch) - used, "%lu,%.3f,%.3f,%.3f,%d,%d,%d,%d,%u\n",
                     static_cast<unsigned long>(row.elapsedMs), row.pitchDeg, row.accelZ,
                     row.wheelRadPerSec, row.leftTarget, row.rightTarget,
                     row.chargeCount, row.jumpCount, static_cast<unsigned>(row.events));
    if (used >= sizeof(batch) - 320 || i + 1 == count) {
      server.sendContent(batch, used);
      used = 0;
    }
  }
  server.sendContent("");
}

bool readNumber(WebServer& server, const char* name, float min, float max,
                float& value, bool integer = true) {
  if (!server.hasArg(name)) return false;
  const String arg = server.arg(name);
  char* end = nullptr;
  value = strtof(arg.c_str(), &end);
  return end != arg.c_str() && *end == '\0' && isfinite(value) &&
         value >= min && value <= max && (!integer || truncf(value) == value);
}

void sendConsoleStatus(WebServer& server) {
  portENTER_CRITICAL(&monitorLock);
  const bool enabled = consoleEnabled;
  const bool busy = consoleBusy || stepPending;
  const int left = latest.leftTarget;
  const int right = latest.rightTarget;
  const float roll = latest.rollDeg;
  portEXIT_CRITICAL(&monitorLock);
  char body[144], rollText[32];
  snprintf(body, sizeof(body), "{\"enabled\":%s,\"busy\":%s,\"left\":%d,\"right\":%d,\"rollDeg\":%s}",
           enabled ? "true" : "false", busy ? "true" : "false", left, right,
           jsonNumber(roll, rollText));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

void postConsoleStep(WebServer& server) {
  if (server.header("X-Robot-Console") != "1") {
    server.send(403, "text/plain", "Console header required");
    return;
  }
  float x, y, roll, height, duration, pause;
  if (!readNumber(server, "joyx", -100, 100, x) ||
      !readNumber(server, "joyy", -100, 100, y) ||
      !readNumber(server, "roll_adjust", -60, 60, roll, false) ||
      !readNumber(server, "leg_height_base", 5, 45, height, false) ||
      !readNumber(server, "stepDuration", 50, 3000, duration) ||
      !readNumber(server, "pauseDuration", 0, 3000, pause)) {
    server.send(400, "text/plain", "Invalid ActionStep");
    return;
  }
  portENTER_CRITICAL(&monitorLock);
  const bool accepted = consoleEnabled && !stopPending;
  if (accepted) {
    pendingStep = {int(x), int(y), 0, roll, height,
                   static_cast<unsigned long>(duration), static_cast<unsigned long>(pause),
                   -1, -1, -1, -1};
    stepPending = true;
  }
  portEXIT_CRITICAL(&monitorLock);
  server.send(accepted ? 202 : 409, "text/plain", accepted ? "Queued" : "Console inactive");
}

void postConsoleStop(WebServer& server) {
  if (server.header("X-Robot-Console") != "1") {
    server.send(403, "text/plain", "Console header required");
    return;
  }
  portENTER_CRITICAL(&monitorLock);
  stopPending = consoleEnabled;
  stepPending = false;
  portEXIT_CRITICAL(&monitorLock);
  server.send(202, "text/plain", "Stop requested");
}

void monitorTask(void*) {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  const IPAddress consoleAddress = MONITOR_WIFI_IP;
  if (!WiFi.config(consoleAddress, MONITOR_WIFI_GATEWAY, MONITOR_WIFI_SUBNET)) {
    vTaskDelete(nullptr);
    return;
  }
  WiFi.setAutoReconnect(true);
  WiFi.begin(MONITOR_WIFI_SSID, MONITOR_WIFI_PASSWORD);
  WebServer server(80);
  server.on("/", HTTP_GET, [&] { server.send_P(200, "text/html; charset=utf-8", robotMonitorPage); });
  server.on("/api/status", HTTP_GET, [&] { sendStatus(server); });
  server.on("/api/jump.csv", HTTP_GET, [&] { sendJump(server); });
  const char* headers[] = {"X-Robot-Console"};
  server.collectHeaders(headers, 1);
  server.on("/api/action", HTTP_GET, [&] { sendConsoleStatus(server); });
  server.on("/api/action", HTTP_POST, [&] { postConsoleStep(server); });
  server.on("/api/action/stop", HTTP_POST, [&] { postConsoleStop(server); });
  server.begin();

  for (;;) {
    if (WiFi.status() == WL_CONNECTED && WiFi.localIP() == consoleAddress) {
      server.handleClient();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
}  // namespace

void startRobotMonitor() {
  if (xTaskCreatePinnedToCore(monitorTask, "robot-monitor", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Robot Monitor task could not start");
  }
}

void publishRobotMonitor(const RobotMonitorSample& sample, uint8_t events) {
  const uint32_t now = millis();
  if ((events & static_cast<uint8_t>(JumpEvent::Charge)) && !recording) {
    records[writing].count = 0;
    startMs = now;
    recording = true;
  }
  if (now - latestMs >= samplePeriodMs || events) {
    portENTER_CRITICAL(&monitorLock);
    latest = sample;
    latestMs = now;
    hasStatus = true;
    portEXIT_CRITICAL(&monitorLock);
  }
  if (!recording || (!events && now - lastSampleMs < samplePeriodMs)) return;

  auto& record = records[writing];
  if (now - startMs >= maxJumpMs || record.count == maxSamples - 1) events |= timeoutEvent;
  lastSampleMs = now;
  record.rows[record.count++] = {
    now - startMs, sample.pitchDeg, sample.accelZ, sample.wheelRadPerSec,
    sample.leftTarget, sample.rightTarget, sample.chargeCount, sample.jumpCount, events
  };
  constexpr uint8_t endEvents = static_cast<uint8_t>(JumpEvent::Complete)
                              | static_cast<uint8_t>(JumpEvent::Cancel) | timeoutEvent;
  if (events & endEvents) {
    portENTER_CRITICAL(&monitorLock);
    record.id = nextId++;
    completed = writing;
    writing ^= 1;
    portEXIT_CRITICAL(&monitorLock);
    recording = false;
  }
}

void setActionConsoleState(bool enabled, bool busy) {
  portENTER_CRITICAL(&monitorLock);
  consoleEnabled = enabled;
  consoleBusy = busy;
  if (!enabled) stepPending = stopPending = false;
  portEXIT_CRITICAL(&monitorLock);
}

bool takeConsoleStep(ActionStep& step) {
  portENTER_CRITICAL(&monitorLock);
  const bool available = consoleEnabled && stepPending && !stopPending;
  if (available) {
    step = pendingStep;
    stepPending = false;
    consoleBusy = true;
  }
  portEXIT_CRITICAL(&monitorLock);
  return available;
}

bool takeConsoleStop() {
  portENTER_CRITICAL(&monitorLock);
  const bool requested = stopPending;
  stopPending = false;
  portEXIT_CRITICAL(&monitorLock);
  return requested;
}

#else
void setActionConsoleState(bool, bool) {}
bool takeConsoleStep(ActionStep&) { return false; }
bool takeConsoleStop() { return false; }
void startRobotMonitor() {}
void publishRobotMonitor(const RobotMonitorSample&, uint8_t) {}
#endif
