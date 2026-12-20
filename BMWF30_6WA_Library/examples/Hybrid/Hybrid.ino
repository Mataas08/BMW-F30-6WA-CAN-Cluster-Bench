/*
  BMW F30 6WA — hybrid indicators of the 330e (PHEV) cluster.

  - eDrive mode: AUTO eDRIVE, MAX eDRIVE (message) or SAVE BATTERY (indicator)
  - "A OFF" lamp (auto start-stop deactivated) and the "ePower" message
  - high-voltage battery level (0..100 %) shown in the on-board computer
  - CHARGE bars (0..3) on the charging side of the power meter
  - charging screen (date, time, plug icon, charge gauge)

  Automatic demo: the battery "charges" from 20 % to 100 % (3 bars when low, then 2, then 1)
  and then "drives" back down to 20 % with no bars. The eDrive mode changes on the way.
  The charging screen is shown for the first seconds of each charging phase.

  CHARGE bars note: the cluster redraws the bars only when the RPM value changes. The library
  therefore shifts the RPM by 10 rpm after each bars change (setChargeBarsRpmNudge, ON by default).
  Turn it off when the RPM keeps changing anyway, e.g. when it comes from a driving simulator.

  Serial Monitor (115200, newline) — any command stops the demo:
    e a/m/s   eDrive mode AUTO / MAX / SAVE
    a 0/1     "A OFF" lamp
    p 0/1     "ePower" message
    b N       battery level 0..100 %
    c N       CHARGE bars 0..3
    n 0/1     10 rpm nudge for the CHARGE bars
    s 0/1     charging screen (0 = hide: the gauge fades out)

  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t CAN_CS = 10;
static const unsigned long DEMO_STEP_MS = 500;   // 1 % per step; the cluster smooths fast changes
MCP2515 canController(CAN_CS);
BMWF30Bench cluster(canController, CAN_CS, CAN_500KBPS, MCP_8MHZ);

static bool started = false, demo = true, charging = true;
static uint8_t level = 20;
static unsigned long nextStep = 0;

static void demoStep() {
  BMWF30Bench::Powertrain &p = cluster.powertrain;
  if (charging) {
    if (++level >= 100) { level = 100; charging = false; }
  } else {
    if (--level <= 20) { level = 20; charging = true; }
  }
  p.setBatteryLevel(level);
  // Charging screen for the first 10 % of each charging phase. The cluster keeps it on until
  // setChargingScreen(false) is sent; then the gauge is shown briefly and fades out.
  p.setChargingScreen(charging && level < 30);
  // Charging power drops as the battery fills up.
  p.setChargeBars(!charging ? 0 : level < 50 ? 3 : level < 80 ? 2 : 1);
  // SAVE while charging, MAX eDRIVE on a full battery, AUTO while driving.
  p.setEDriveMode(charging ? BMWF30Bench::EDRIVE_SAVE
                           : level > 95 ? BMWF30Bench::EDRIVE_MAX : BMWF30Bench::EDRIVE_AUTO);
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
  BMWF30Bench::Powertrain &p = cluster.powertrain;
  const char cmd = line[0];
  const char *arg = line + 1;
  while (*arg == ' ') ++arg;
  const int num = atoi(arg);
  demo = false;
  switch (cmd) {
    case 'e':
      if (*arg == 'm') p.setEDriveMode(BMWF30Bench::EDRIVE_MAX);
      else if (*arg == 's') p.setEDriveMode(BMWF30Bench::EDRIVE_SAVE);
      else p.setEDriveMode(BMWF30Bench::EDRIVE_AUTO);
      break;
    case 'a': p.setStartStopOff(num != 0); break;
    case 'p': p.setEPowerMessage(num != 0); break;
    case 'b': p.setBatteryLevel((uint8_t)constrain(num, 0, 100)); break;
    case 'c': p.setChargeBars((uint8_t)constrain(num, 0, 3)); break;
    case 'n': p.setChargeBarsRpmNudge(num != 0); break;
    case 's': p.setChargingScreen(num != 0); break;
    default: Serial.println(F("? commands: e a p b c n s")); return;
  }
  Serial.print(F("eDrive=")); Serial.print((uint8_t)p.eDriveMode());
  Serial.print(F(" A_OFF=")); Serial.print(p.startStopOff());
  Serial.print(F(" ePower=")); Serial.print(p.ePowerMessage());
  Serial.print(F(" battery=")); Serial.print(p.batteryLevel());
  Serial.print(F("% bars=")); Serial.print(p.chargeBars());
  Serial.print(F(" nudge=")); Serial.print(p.chargeBarsRpmNudge());
  Serial.print(F(" screen=")); Serial.println(p.chargingScreen());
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
    cluster.powertrain.setRpm(1500);
    cluster.powertrain.setSpeed(0);
    cluster.powertrain.setBatteryLevel(level);
    nextStep = millis();
    Serial.println(F("Ready. Commands: e a/m/s | a 0/1 | p 0/1 | b N | c N | n 0/1 | s 0/1"));
  }
  if (!started) return;

  if (demo && (long)(millis() - nextStep) >= 0) {
    nextStep = millis() + DEMO_STEP_MS;
    demoStep();
  }
  if (readLine()) handleCommand();
}
