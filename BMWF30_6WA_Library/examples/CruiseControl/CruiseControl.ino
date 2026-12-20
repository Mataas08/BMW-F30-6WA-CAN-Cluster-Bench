/*
  BMW F30 6WA — cruise control and speed limiter.

  The cluster shows the set-speed mark on the speedometer and, for a while after
  every change, the set-speed number on the display (default 3 s).

  Automatic demo (one step every 6 s):
    1. cruise control 80 km/h         2. cruise control 100 km/h
    3. speed limiter 50 km/h ("LIMIT") 4. limiter exceeded: flashing "LIMIT", 58 km/h
    5. everything off

  Serial Monitor (115200, newline) — any command stops the demo:
    c KMH     cruise control ON at KMH (e.g. "c 110")
    l KMH     speed limiter ON at KMH (e.g. "l 50")
    b 0/1     flashing "LIMIT" (limiter only)
    o         cruise control and limiter OFF
    t MS      how long the set-speed number stays on the display after a change
              (65535 = always, default 3000; with 0 the cluster still shows it briefly by itself)
    v KMH     vehicle speed

  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t CAN_CS = 10;
static const unsigned long STEP_MS = 6000;
MCP2515 canController(CAN_CS);
BMWF30Bench cluster(canController, CAN_CS, CAN_500KBPS, MCP_8MHZ);

static bool started = false, demo = true, blink = false;
static uint8_t step = 0, limiterKmh = 50;
static unsigned long nextStep = 0;

static void demoStep(uint8_t i) {
  BMWF30Bench::Powertrain &p = cluster.powertrain;
  switch (i % 5) {
    case 0: p.setSpeed(80);  p.setRpm(1800); p.setCruiseControl(true, 80);   break;
    case 1: p.setSpeed(100); p.setRpm(2100); p.setCruiseControl(true, 100);  break;
    case 2: p.setSpeed(45);  p.setRpm(1500); p.setSpeedLimiter(true, 50);    break;
    case 3: p.setSpeed(58);  p.setRpm(1900); p.setSpeedLimiter(true, 50, true); break;
    default: p.setSpeed(30); p.setRpm(1200); p.setSpeedLimiter(false);      break;
  }
  Serial.print(F("Demo step ")); Serial.println(i % 5 + 1);
}

// Non-blocking line reader (cluster.update() must keep running).
static char line[24];
static bool readLine() {
  static uint8_t n = 0;
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { line[n] = 0; n = 0; return true; }
    if (n < sizeof(line) - 1) line[n++] = ch;
  }
  return false;
}

static void handleCommand() {
  const char cmd = line[0];
  const long arg = atol(line + 1);
  BMWF30Bench::Powertrain &p = cluster.powertrain;
  demo = false;
  switch (cmd) {
    case 'c': p.setCruiseControl(true, (uint8_t)constrain(arg, 30, 250)); break;
    case 'l': limiterKmh = (uint8_t)constrain(arg, 30, 250); p.setSpeedLimiter(true, limiterKmh, blink); break;
    case 'b': blink = arg != 0; if (p.speedLimiter()) p.setSpeedLimiter(true, limiterKmh, blink); break;
    case 'o': p.setCruiseControl(false); p.setSpeedLimiter(false); break;
    case 't': p.setSetSpeedDisplayTime((uint16_t)constrain(arg, 0, 65535)); break;
    case 'v': p.setSpeed((int)constrain(arg, 0, 260)); break;
    default: Serial.println(F("? commands: c l b o t v")); return;
  }
  Serial.print(F("cruise=")); Serial.print(p.cruiseControl());
  Serial.print(F(" limiter=")); Serial.print(p.speedLimiter());
  Serial.print(F(" set=")); Serial.print(p.cruiseSpeed());
  Serial.print(F(" km/h blink=")); Serial.println(p.speedLimiterBlink());
}

void setup() {
  Serial.begin(115200);
  cluster.setBootDelay(4000);   // wait for the physical cluster startup
  if (!cluster.clusterStart(true)) {
    Serial.println(F("MCP2515 initialization failed."));
    while (true) { }
  }
}

void loop() {
  cluster.update();

  if (!started && cluster.startupReady()) {
    started = true;
    demoStep(0);
    nextStep = millis() + STEP_MS;
    Serial.println(F("Ready. Commands: c KMH | l KMH | b 0/1 | o | t MS | v KMH"));
  }
  if (!started) return;

  if (demo && (long)(millis() - nextStep) >= 0) {
    nextStep = millis() + STEP_MS;
    demoStep(++step);
  }
  if (readLine()) handleCommand();
}
