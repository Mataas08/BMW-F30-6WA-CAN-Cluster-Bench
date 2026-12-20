/*
  BMW F30 6WA — seat belts: driver warning and the three rear seat-belt icons.

  Driver: Check Control warning (red belt lamp / message) — true = warning ON (not fastened).
  Rear seats (frame 0x297): true = fastened (green icon), false = unfastened (red icon).
  The cluster shows the rear icons for a while after a change and then hides them by itself.

  Automatic demo (one step every 6 s): the rear passengers fasten their belts one by one,
  then the driver fastens too.

  Serial Monitor (115200, newline) — any command stops the demo:
    d 0/1      driver belt warning OFF / ON
    r L M R    rear belts, 1 = fastened, e.g. "r 0 1 1" = left red, middle and right green
    h          hide the rear icons (no status sent)

  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t CAN_CS = 10;
static const unsigned long STEP_MS = 6000;
MCP2515 canController(CAN_CS);
BMWF30Bench cluster(canController, CAN_CS, CAN_500KBPS, MCP_8MHZ);

static bool started = false, demo = true;
static uint8_t step = 0;
static unsigned long nextStep = 0;

static void demoStep(uint8_t i) {
  BMWF30Bench::Warnings::SeatBelts &b = cluster.warnings.seatBelts;
  switch (i % 5) {
    case 0: b.driver(true);  b.setRear(false, false, false); break;   // nobody fastened
    case 1: b.driver(true);  b.setRear(true,  false, false); break;   // rear left
    case 2: b.driver(true);  b.setRear(true,  true,  false); break;   // + rear middle
    case 3: b.driver(true);  b.setRear(true,  true,  true);  break;   // + rear right
    default: b.driver(false); b.setRear(true, true,  true);  break;   // driver fastened too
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
  BMWF30Bench::Warnings::SeatBelts &b = cluster.warnings.seatBelts;
  demo = false;
  if (line[0] == 'd') {
    const bool on = atoi(line + 1) != 0;
    b.driver(on);
    Serial.print(F("Driver belt warning ")); Serial.println(on ? F("ON") : F("OFF"));
  } else if (line[0] == 'r') {
    // Read three 0/1 digits, spaces optional: "r 0 1 1" or "r011".
    bool v[3] = { false, false, false };
    uint8_t n = 0;
    for (const char *p = line + 1; *p && n < 3; ++p)
      if (*p == '0' || *p == '1') v[n++] = (*p == '1');
    if (n < 3) { Serial.println(F("Use: r L M R  (e.g. r 0 1 1)")); return; }
    b.setRear(v[0], v[1], v[2]);
    Serial.print(F("Rear L/M/R fastened: ")); Serial.print(v[0]); Serial.print(v[1]); Serial.println(v[2]);
  } else if (line[0] == 'h') {
    b.hideRear();
    Serial.println(F("Rear icons hidden"));
  } else {
    Serial.println(F("? commands: d 0/1 | r L M R | h"));
  }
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
    Serial.println(F("Ready. Commands: d 0/1 | r L M R | h"));
  }
  if (!started) return;

  if (demo && (long)(millis() - nextStep) >= 0) {
    nextStep = millis() + STEP_MS;
    demoStep(++step);
  }
  if (readLine()) handleCommand();
}
