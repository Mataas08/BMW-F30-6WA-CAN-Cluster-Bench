/*
  BMW F30 6WA — showcase of the newer library features.

  Every STEP_MS the sketch switches to the next combination of:
  cruise control / speed limiter, rear seat belts, eDrive mode (330e cluster),
  "A OFF" start-stop lamp, hybrid battery level and CHARGE bars, high beam assistant icon
  and 12h/24h clock format.
  The tachometer shows the step number (500, 1000, 1500 ... rpm).
  After startup the cluster clock is set to the sketch compile time.

  Serial Monitor (115200): n = next step, s = stop/start automatic stepping.
  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t CAN_CS = 10;
static const unsigned long STEP_MS = 6000;
MCP2515 canController(CAN_CS);
BMWF30Bench cluster(canController, CAN_CS, CAN_500KBPS, MCP_8MHZ);

enum : uint8_t { OFF, CRUISE, LIMIT, LIMIT_BLINK };

struct Step {
  uint16_t rpm;
  uint8_t cruise, setKmh, speed;
  bool beltL, beltM, beltR;          // true = fastened (green)
  BMWF30Bench::EDriveMode edrive;
  bool aOff, fla, h12;
  uint8_t battery, bars;             // hybrid battery % and CHARGE bars (0..3)
};

static const Step STEPS[] = {
  //  rpm  cruise       set  speed  L      M      R      eDrive                    A OFF  FLA    12h    bat% bars
  {  500, OFF,           0,   0,   true,  true,  true,  BMWF30Bench::EDRIVE_AUTO, false, false, false,  15, 3 },
  { 1000, CRUISE,       50,  50,   false, true,  true,  BMWF30Bench::EDRIVE_AUTO, false, false, false,  30, 3 },
  { 1500, CRUISE,       90,  90,   true,  false, true,  BMWF30Bench::EDRIVE_SAVE, false, false, false,  45, 2 },
  { 2000, CRUISE,      130, 130,   true,  true,  false, BMWF30Bench::EDRIVE_MAX,  false, false, false,  60, 2 },
  { 2500, LIMIT,        50,  45,   true,  true,  true,  BMWF30Bench::EDRIVE_AUTO, true,  false, false,  70, 1 },
  { 3000, LIMIT_BLINK,  50,  52,   true,  true,  true,  BMWF30Bench::EDRIVE_AUTO, false, true,  false,  80, 1 },
  { 3500, CRUISE,      110, 110,   false, false, false, BMWF30Bench::EDRIVE_SAVE, false, true,  false,  90, 0 },
  { 4000, OFF,           0,   0,   true,  true,  true,  BMWF30Bench::EDRIVE_AUTO, false, false, true,  100, 0 },
  { 4500, CRUISE,       70,  70,   true,  true,  true,  BMWF30Bench::EDRIVE_MAX,  true,  false, false,  85, 0 },
  { 5000, LIMIT,        30,  28,   false, false, true,  BMWF30Bench::EDRIVE_SAVE, false, true,  false,  65, 2 },
  { 5500, CRUISE,      150, 150,   true,  false, false, BMWF30Bench::EDRIVE_SAVE, true,  true,  true,   40, 3 },
  { 6000, OFF,           0,   0,   true,  true,  true,  BMWF30Bench::EDRIVE_AUTO, false, false, false,  20, 0 },
};
static const uint8_t STEP_COUNT = sizeof(STEPS) / sizeof(STEPS[0]);

static uint8_t stepIdx = 0;
static bool started = false, autoRun = true, clockDone = false;
static unsigned long nextStep = 0;

static uint8_t monthFromBuild(const char *m) {
  static const char names[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  for (uint8_t i = 0; i < 12; ++i)
    if (!strncmp(m, names + i * 3, 3)) return i + 1;
  return 1;
}

static void setClockFromBuild() {
  const char *d = __DATE__;   // "Dec 18 2026"
  const char *t = __TIME__;   // "20:15:05"
  const uint8_t day = (uint8_t)((d[4] == ' ' ? 0 : d[4] - '0') * 10 + (d[5] - '0'));
  cluster.clock.setDateTime((uint16_t)atoi(d + 7), monthFromBuild(d), day,
                            (uint8_t)atoi(t), (uint8_t)atoi(t + 3), (uint8_t)atoi(t + 6));
}

static void applyStep(uint8_t i) {
  stepIdx = i % STEP_COUNT;
  const Step &s = STEPS[stepIdx];
  cluster.powertrain.setRpm(s.rpm);
  cluster.powertrain.setSpeed(s.speed);
  cluster.powertrain.setCruiseControl(s.cruise == CRUISE, s.setKmh ? s.setKmh : 80);
  cluster.powertrain.setSpeedLimiter(s.cruise == LIMIT || s.cruise == LIMIT_BLINK, s.setKmh ? s.setKmh : 50,
                                     s.cruise == LIMIT_BLINK);
  cluster.warnings.seatBelts.setRear(s.beltL, s.beltM, s.beltR);
  cluster.powertrain.setEDriveMode(s.edrive);
  cluster.powertrain.setStartStopOff(s.aOff);
  cluster.powertrain.setBatteryLevel(s.battery);
  cluster.powertrain.setChargeBars(s.bars);
  cluster.lights.setHighBeamAssistant(s.fla);
  cluster.clock.setTimeFormat(s.h12 ? BMWF30Bench::TIME_FORMAT_12H : BMWF30Bench::TIME_FORMAT_24H);
  Serial.print(F("Step ")); Serial.print(stepIdx + 1); Serial.print(F(" rpm ")); Serial.println(s.rpm);
}

void setup() {
  Serial.begin(115200);
  cluster.setBootDelay(2000);
  if (!cluster.clusterStart(true)) {
    Serial.println(F("MCP2515 initialization failed."));
    while (true) { }
  }
}

void loop() {
  cluster.update();

  BMWF30Bench::Event ev;
  while (cluster.popEvent(ev)) {
    if (ev.type == BMWF30Bench::EVENT_CLOCK_OK) Serial.println(F("Clock set"));
    if (ev.type == BMWF30Bench::EVENT_CLOCK_FAIL) { Serial.print(F("Clock write failed, NRC ")); Serial.println(ev.value); }
  }

  if (!started && cluster.startupReady()) {
    started = true;
    applyStep(0);
    nextStep = millis() + STEP_MS;
  }
  if (!started) return;

  if (!clockDone) { clockDone = true; setClockFromBuild(); }
  if (autoRun && (long)(millis() - nextStep) >= 0) { nextStep = millis() + STEP_MS; applyStep(stepIdx + 1); }

  if (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == 'n') { applyStep(stepIdx + 1); nextStep = millis() + STEP_MS; }
    if (ch == 's') { autoRun = !autoRun; nextStep = millis() + STEP_MS; }
  }
}
