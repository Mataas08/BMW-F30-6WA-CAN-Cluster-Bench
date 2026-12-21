/*
  BMW F30 6WA serial bridge for the Bench App.
  CAN transmission, instrument state, timing, and calibration are handled
  by the BMWF30Bench library. This sketch handles serial commands and telemetry.

  Hardware: Arduino Nano + MCP2515, CS D10, CAN 500 kbit/s.
  Serial: 115200 baud, newline-delimited JSON commands.
*/

#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t MCP2515_CS_PIN = 10;
static const CAN_SPEED BMW_CAN_SPEED = CAN_500KBPS;
static const CAN_CLOCK BMW_CAN_CLOCK = MCP_8MHZ; // Use MCP_16MHZ if the module has a 16 MHz oscillator.
static const uint16_t REPORT_DEFAULT_MS = 500;
#define FW_VERSION "1.8.0"

MCP2515 canController(MCP2515_CS_PIN);
BMWF30Bench cluster(canController, MCP2515_CS_PIN, BMW_CAN_SPEED, BMW_CAN_CLOCK);

static uint16_t reportIntervalMs = REPORT_DEFAULT_MS;
static unsigned long nextReportAt = 0;
static char line[160];
static uint8_t lineLen = 0;

#define IS(s) (strcmp_P(cmd, PSTR(s)) == 0)

static bool argOnOff(const char *a) {
  return a && (a[0] == '1' || strcasecmp_P(a, PSTR("on")) == 0 || strcasecmp_P(a, PSTR("yes")) == 0 || strcasecmp_P(a, PSTR("true")) == 0);
}

static long argNum(const char *a, long def = 0) {
  return a ? strtol(a, nullptr, 0) : def;
}

static void printActiveCc() {
  Serial.print(F("CCLIST "));
  cluster.warnings.printActive(Serial);
  Serial.println();
}

static void print2(uint8_t v) { if (v < 10) Serial.print('0'); Serial.print(v); }

// Parses "A<sep>B<sep>C" decimal fields; returns the number of fields read (max n).
static uint8_t parseFields(const char *s, char sep, unsigned int *out, uint8_t n) {
  uint8_t k = 0;
  while (k < n && *s) {
    if (!isdigit(*s)) return k;
    unsigned int v = 0;
    while (isdigit(*s)) v = v * 10 + (unsigned int)(*s++ - '0');
    out[k++] = v;
    if (*s == sep) ++s; else break;
  }
  return k;
}

// Keep the ST telemetry format compatible with the desktop application.
static void printState() {
  Serial.print(F("ST ready=")); Serial.print(cluster.startupReady());
  Serial.print(F(" ign="));   Serial.print(cluster.ignition.on());
  Serial.print(F(" ignout="));  Serial.print(cluster.ignition.sentAsOn());
  Serial.print(F(" rpm="));     Serial.print(cluster.powertrain.rpm());
  Serial.print(F(" spd="));     Serial.print(cluster.powertrain.speed());
  Serial.print(F(" gear="));    Serial.print((uint8_t)cluster.powertrain.gear());
  Serial.print(F(" mode="));    Serial.print((uint8_t)cluster.powertrain.driveMode());
  Serial.print(F(" hb="));      Serial.print(cluster.powertrain.parkingBrake());
  Serial.print(F(" cr="));      Serial.print(cluster.powertrain.cruiseControl());
  Serial.print(F(" crk="));     Serial.print(cluster.powertrain.cruiseSpeed());
  Serial.print(F(" lim="));     Serial.print(cluster.powertrain.speedLimiter());
  Serial.print(F(" limb="));    Serial.print(cluster.powertrain.speedLimiterBlink());
  Serial.print(F(" ed="));      Serial.print((uint8_t)cluster.powertrain.eDriveMode());
  Serial.print(F(" aoff="));    Serial.print(cluster.powertrain.startStopOff());
  Serial.print(F(" epw="));     Serial.print(cluster.powertrain.ePowerMessage());
  Serial.print(F(" bat="));     Serial.print(cluster.powertrain.batteryLevel());
  Serial.print(F(" chb="));     Serial.print(cluster.powertrain.chargeBars());
  Serial.print(F(" chn="));     Serial.print(cluster.powertrain.chargeBarsRpmNudge());
  Serial.print(F(" chs="));     Serial.print(cluster.powertrain.chargingScreen());
  Serial.print(F(" cons="));    Serial.print((int)(cluster.powertrain.fuelConsumption() * 10.0f + 0.5f));
  Serial.print(F(" fla="));     Serial.print(cluster.lights.highBeamAssistant());
  Serial.print(F(" brl="));     Serial.print(cluster.warnings.seatBelts.isRearFastened(0));
  Serial.print(F(" brm="));     Serial.print(cluster.warnings.seatBelts.isRearFastened(1));
  Serial.print(F(" brr="));     Serial.print(cluster.warnings.seatBelts.isRearFastened(2));
  Serial.print(F(" brh="));     Serial.print(cluster.warnings.seatBelts.isRearHidden());
  Serial.print(F(" tf="));      Serial.print((uint8_t)cluster.clock.timeFormat());
  Serial.print(F(" clk="));
  if (cluster.clock.valid()) {
    print2(cluster.clock.hour()); Serial.print(':'); print2(cluster.clock.minute()); Serial.print(':'); print2(cluster.clock.second());
    Serial.print(F(" cdate=")); print2(cluster.clock.day()); Serial.print('.'); print2(cluster.clock.month());
    Serial.print('.'); Serial.print(cluster.clock.year());
  } else Serial.print('-');
  Serial.print(F(" fuel="));    Serial.print(cluster.fuel.percent());
  Serial.print(F(" raw="));     Serial.print(cluster.fuel.rawMode() ? cluster.fuel.rawLeft() : cluster.fuel.raw());
  Serial.print(F(" fmap="));    Serial.print(cluster.fuel.map() == BMWF30Bench::FUEL_MAP_STOCK ? 'S' : 'K');
  Serial.print(F(" frm="));     Serial.print(cluster.fuel.rawMode());
  Serial.print(F(" fauto="));   Serial.print(cluster.fuel.autoIgnitionCycle());
  Serial.print(F(" cfl="));
  if (cluster.fuel.clusterDataValid()) Serial.print(cluster.fuel.clusterLitres()); else Serial.print('-');
  Serial.print(F(" crng="));
  if (cluster.fuel.clusterDataValid()) Serial.print(cluster.fuel.clusterRangeKm()); else Serial.print('-');
  Serial.print(F(" low="));     Serial.print(cluster.lights.lowBeam());
  Serial.print(F(" high="));    Serial.print(cluster.lights.highBeam());
  Serial.print(F(" ffog="));    Serial.print(cluster.lights.frontFogLights());
  Serial.print(F(" rfog="));    Serial.print(cluster.lights.rearFogLight());
  Serial.print(F(" L="));       Serial.print(cluster.lights.left());
  Serial.print(F(" R="));       Serial.print(cluster.lights.right());
  Serial.print(F(" bl="));      Serial.print(cluster.lights.backlight());
  Serial.print(F(" cool="));    Serial.print(cluster.gauges.coolantTemperature());
  Serial.print(F(" lang="));    Serial.print((uint8_t)cluster.gauges.language());
  Serial.print(F(" abs="));     Serial.print(cluster.warnings.isAbsFaultActive());
  Serial.print(F(" eps="));     Serial.print(cluster.warnings.isEpsFaultActive());
  Serial.print(F(" tpms="));    Serial.print(cluster.warnings.isTpmsLampActive());
  Serial.print(F(" c586="));    Serial.print(cluster.warnings.is586ClearingActive());
  Serial.print(F(" cc="));      Serial.print(cluster.warnings.activeCount());
  Serial.print(F(" scan="));    Serial.print(cluster.service.scannerMode());
  Serial.print(F(" sval="));    Serial.print(cluster.service.scannerValue());
  Serial.print(F(" onboardcomputer="));      Serial.print(cluster.onBoardComputer.active());
  Serial.print(F(" tx="));      Serial.print(cluster.txFrames());
  Serial.print(F(" err="));     Serial.print(cluster.txErrors());
  Serial.print(F(" up="));      Serial.println(millis() / 1000);
}

// The library does not write to Serial. Translate its events into the desktop protocol here.
static void pollClusterEvents() {
  BMWF30Bench::Event event;
  while (cluster.popEvent(event)) {
    switch (event.type) {
      case BMWF30Bench::EVENT_BC:
        Serial.print(F("EV BC ")); Serial.println(event.value);
        break;
      case BMWF30Bench::EVENT_IGN_ON:
        Serial.println(F("EV IGN ON"));
        break;
      case BMWF30Bench::EVENT_SCAN_CC:
        Serial.print(F("SCAN CC ")); Serial.println(event.value);
        break;
      case BMWF30Bench::EVENT_SCAN_RDC:
        Serial.print(F("SCAN RDC ")); Serial.print(event.index);
        Serial.print(' '); Serial.println(event.value);
        break;
      case BMWF30Bench::EVENT_SCAN_PAUSE:
        Serial.print(F("SCAN PAUSE ")); Serial.println(event.value);
        break;
      case BMWF30Bench::EVENT_SCAN_STOP:
        Serial.println(F("SCAN STOP"));
        break;
      case BMWF30Bench::EVENT_CC:
        Serial.print(F("CC ")); Serial.println(event.value);
        break;
      case BMWF30Bench::EVENT_CLOCK_OK:
        Serial.println(F("CLOCK OK"));
        break;
      case BMWF30Bench::EVENT_CLOCK_FAIL:
        Serial.print(F("CLOCK FAIL ")); Serial.println(event.value);
        break;
    }
  }
}

static void printHelp() {
  Serial.println(F(
    "# --- POWERTRAIN ---\n"
    "# rpm N | speed N | gear P/R/N/D/M1..M9/10..13 | mode 1..7 or traction/comfort/sport/sport+/dscoff/eco\n"
    "# cruise 0/1 [kmh] | limiter 0/1 [kmh] [blink 0/1] | setnum MS (0=off, 65535=always)\n"
    "# edrive auto/max/save | aoff 0/1 | epower 0/1 | handbrake 0/1 | trip reset | trip freeze 0/1\n"
    "# battery 0..100 | chgbars 0..3 | chgnudge 0/1 | chgscreen 0/1 | consumption L/100KM (e.g. 7.5)\n"
    "# --- LIGHTS ---\n"
    "# light lowBeam/highBeam/frontFog/rearFog 0/1 | fla 0/1 | blink L/R/A/0 | backlight N\n"
    "# --- GAUGES ---\n"
    "# coolant N | lang pl/de/en\n"
    "# --- FUEL ---\n"
    "# fuel N | fuelmap correction/stock | fuelraw L [R] | fuelpct | fuelfast | fuelauto 0/1\n"
    "# --- IGNITION ---\n"
    "# ign 0/1 | cycle [ms]\n"
    "# --- WARNINGS ---\n"
    "# cc CODE 0/1 (0..1023) | ccoff | cclist | door fl/fr/rl/rr/hood/trunk/all 0/1\n"
    "# abs 0/1 | eps 0/1 | tpms 0/1 | c586 0/1\n"
    "# belt rl/rm/rr 0/1 | belts L M R (1=fastened) | belts hide\n"
    "# --- CLOCK ---\n"
    "# clock YYYY-MM-DD HH:MM[:SS] | timefmt 12/24/keep\n"
    "# --- BC / SERVICE ---\n"
    "# onboardcomputer | bc_down | bc_up | scan cc FROM TO [ms] | scan rdc BYTE [FROM TO] | scan stop/pause/resume/next/prev\n"
    "# rx 0/1 | report MS (0=off) | fast 0/1 | slow 0/1\n"
    "# state | ping | defaults | help"));
}

static void handleCommand(char *s) {
  char *cmd = strtok(s, " ");
  if (!cmd) return;
  char name[32];
  strncpy(name, cmd, sizeof(name) - 1);
  name[sizeof(name) - 1] = 0;
  for (char *p = cmd; *p; ++p) *p = (char)tolower(*p);

  char *a1 = strtok(nullptr, " ");
  char *a2 = strtok(nullptr, " ");
  char *a3 = strtok(nullptr, " ");
  char *a4 = strtok(nullptr, " ");
  bool ok = true;

  // During physical boot and gauge calibration, reject all setting commands.
  // This prevents startup values from overwriting the user's first adjustment.
  if (!cluster.startupReady() && !IS("state") && !IS("ping") && !IS("help") && !IS("report")) {
    Serial.println(F("BUSY STARTUP"));
    return;
  }

  // POWERTRAIN
  if (IS("rpm")) cluster.powertrain.setRpm(argNum(a1));
  else if (IS("speed")) cluster.powertrain.setSpeed(argNum(a1));
  else if (IS("gear") && a1) {
    char g = (char)toupper(a1[0]);
    if (g == 'P') cluster.powertrain.setGear(BMWF30Bench::GEAR_P);
    else if (g == 'R') cluster.powertrain.setGear(BMWF30Bench::GEAR_R);
    else if (g == 'N') cluster.powertrain.setGear(BMWF30Bench::GEAR_N);
    else if (g == 'D') cluster.powertrain.setGear(BMWF30Bench::GEAR_D);
    else if (g == 'M') cluster.powertrain.setGear((BMWF30Bench::Gear)constrain(atoi(a1 + 1), 1, 9));
    else if (isdigit(g)) {
      int n = atoi(a1);
      if ((n >= 1 && n <= 9) || (n >= 10 && n <= 13)) cluster.powertrain.setGear((BMWF30Bench::Gear)n);
      else ok = false;
    } else ok = false;
  }
  else if (IS("mode") && a1) {
    if (isdigit(a1[0])) {
      int n = atoi(a1);
      if (n == 1 || n == 2 || (n >= 4 && n <= 7)) cluster.powertrain.setDriveMode((BMWF30Bench::DriveMode)n);
      else ok = false;
    }
    else if (!strcasecmp_P(a1, PSTR("traction"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_TRACTION);
    else if (!strcasecmp_P(a1, PSTR("comfort"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_COMFORT);
    else if (!strcasecmp_P(a1, PSTR("sport"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_SPORT);
    else if (!strcasecmp_P(a1, PSTR("sport+"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_SPORT_PLUS);
    else if (!strcasecmp_P(a1, PSTR("dscoff"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_DSC_OFF);
    else if (!strcasecmp_P(a1, PSTR("eco"))) cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_ECO_PRO);
    else ok = false;
  }
  else if (IS("cruise")) cluster.powertrain.setCruiseControl(argOnOff(a1), (uint8_t)argNum(a2, 80));
  else if (IS("limiter")) cluster.powertrain.setSpeedLimiter(argOnOff(a1), (uint8_t)argNum(a2, 50), argOnOff(a3));
  else if (IS("setnum")) cluster.powertrain.setSetSpeedDisplayTime((uint16_t)argNum(a1, 3000));
  else if (IS("edrive") && a1) {
    const char e = (char)tolower(a1[0]);
    if (e == 'a' || e == '0') cluster.powertrain.setEDriveMode(BMWF30Bench::EDRIVE_AUTO);
    else if (e == 'm' || e == '1') cluster.powertrain.setEDriveMode(BMWF30Bench::EDRIVE_MAX);
    else if (e == 's' || e == '2') cluster.powertrain.setEDriveMode(BMWF30Bench::EDRIVE_SAVE);
    else ok = false;
  }
  else if (IS("aoff")) cluster.powertrain.setStartStopOff(argOnOff(a1));
  else if (IS("epower")) cluster.powertrain.setEPowerMessage(argOnOff(a1));
  else if (IS("battery") && a1) cluster.powertrain.setBatteryLevel((uint8_t)constrain(atoi(a1), 0, 100));
  else if (IS("chgbars") && a1) cluster.powertrain.setChargeBars((uint8_t)constrain(atoi(a1), 0, 3));
  else if (IS("chgnudge")) cluster.powertrain.setChargeBarsRpmNudge(argOnOff(a1));
  else if (IS("chgscreen")) cluster.powertrain.setChargingScreen(argOnOff(a1));
  else if (IS("consumption") && a1) {
    // "7.5" or "7,5" -> tenths, without pulling atof() into the sketch.
    long tenths = atol(a1) * 10;
    const char *dot = strpbrk(a1, ".,");
    if (dot && dot[1] >= '0' && dot[1] <= '9') tenths += dot[1] - '0';
    cluster.powertrain.setFuelConsumption((float)constrain(tenths, 0L, 999L) * 0.1f);
  }
  else if (IS("fla")) cluster.lights.setHighBeamAssistant(argOnOff(a1));
  else if (IS("handbrake")) cluster.powertrain.setParkingBrake(argOnOff(a1));
  else if (IS("trip") && a1) {
    if (!strcasecmp_P(a1, PSTR("reset"))) cluster.powertrain.resetTrip();
    else if (!strcasecmp_P(a1, PSTR("freeze"))) cluster.powertrain.freezeTrip(argOnOff(a2));
    else ok = false;
  }

  // LIGHTS
  else if (IS("light") && a1) {
    bool v = argOnOff(a2);
    if (!strcasecmp_P(a1, PSTR("lowBeam"))) cluster.lights.setLowBeam(v);
    else if (!strcasecmp_P(a1, PSTR("highBeam"))) cluster.lights.setHighBeam(v);
    else if (!strcasecmp_P(a1, PSTR("frontFog"))) cluster.lights.setFrontFogLights(v);
    else if (!strcasecmp_P(a1, PSTR("rearFog"))) cluster.lights.setRearFogLight(v);
    else ok = false;
  }
  else if (IS("blink") && a1) {
    char b = (char)toupper(a1[0]);
    cluster.lights.setTurnSignals(b == 'L' || b == 'A', b == 'R' || b == 'A');
  }
  else if (IS("backlight")) cluster.lights.setBacklight(argNum(a1, 80));

  // GAUGES
  else if (IS("coolant")) cluster.gauges.setCoolantTemperature(argNum(a1, 90));
  else if (IS("lang") && a1) {
    if (!strcasecmp_P(a1, PSTR("pl"))) cluster.gauges.setLanguage(BMWF30Bench::LANGUAGE_POLISH);
    else if (!strcasecmp_P(a1, PSTR("de"))) cluster.gauges.setLanguage(BMWF30Bench::LANGUAGE_GERMAN);
    else if (!strcasecmp_P(a1, PSTR("en"))) cluster.gauges.setLanguage(BMWF30Bench::LANGUAGE_ENGLISH);
    else ok = false;
  }

  // FUEL
  else if (IS("fuel") && a1) cluster.fuel.setPercent(argNum(a1));
  else if (IS("fuelmap") && a1) cluster.fuel.setMap(tolower(a1[0]) == 's' ? BMWF30Bench::FUEL_MAP_STOCK : BMWF30Bench::FUEL_MAP_CORRECTION);
  else if (IS("fuelraw") && a1) cluster.fuel.setRaw(argNum(a1), argNum(a2, argNum(a1)));
  else if (IS("fuelpct")) cluster.fuel.usePercentMode();
  else if (IS("fuelfast")) cluster.fuel.quickUpdate();
  else if (IS("fuelauto")) cluster.fuel.setAutoIgnitionCycle(argOnOff(a1));

  // IGNITION
  else if (IS("ign")) cluster.ignition.set(argOnOff(a1));
  else if (IS("cycle")) cluster.ignition.cycle((uint16_t)argNum(a1, 3000));

  // Warning command: "warning <name> 0/1". The desktop app sends a stable English name, not a numeric Check Control code.

  // WARNINGS
  else if (IS("cc") && a1) cluster.warnings.set((uint16_t)argNum(a1), a2 ? argOnOff(a2) : true);
  else if (IS("ccoff")) cluster.warnings.clearAll();
  else if (IS("cclist")) printActiveCc();
  else if (IS("door") && a1) {
    bool v = argOnOff(a2);
    if (!strcasecmp_P(a1, PSTR("all"))) cluster.warnings.doors.all(v);
    else if (!strcasecmp_P(a1, PSTR("fl"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_FRONT_LEFT, v);
    else if (!strcasecmp_P(a1, PSTR("fr"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_FRONT_RIGHT, v);
    else if (!strcasecmp_P(a1, PSTR("rl"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_REAR_LEFT, v);
    else if (!strcasecmp_P(a1, PSTR("rr"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_REAR_RIGHT, v);
    else if (!strcasecmp_P(a1, PSTR("hood"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_HOOD, v);
    else if (!strcasecmp_P(a1, PSTR("trunk"))) cluster.warnings.doors.open(BMWF30Bench::DOOR_TRUNK, v);
    else ok = false;
  }
  else if (IS("belt") && a1) {
    const bool v = argOnOff(a2);
    if (!strcasecmp_P(a1, PSTR("rl"))) cluster.warnings.seatBelts.rearLeft(v);
    else if (!strcasecmp_P(a1, PSTR("rm"))) cluster.warnings.seatBelts.rearMiddle(v);
    else if (!strcasecmp_P(a1, PSTR("rr"))) cluster.warnings.seatBelts.rearRight(v);
    else ok = false;
  }
  else if (IS("belts") && a1) {
    if (!strcasecmp_P(a1, PSTR("hide"))) cluster.warnings.seatBelts.hideRear();
    else if (a2 && a3) cluster.warnings.seatBelts.setRear(argOnOff(a1), argOnOff(a2), argOnOff(a3));
    else ok = false;
  }
  else if (IS("timefmt") && a1) {
    if (!strcmp_P(a1, PSTR("12"))) cluster.clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_12H);
    else if (!strcmp_P(a1, PSTR("24"))) cluster.clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_24H);
    else if (!strcasecmp_P(a1, PSTR("keep"))) cluster.clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_KEEP);
    else ok = false;
  }
  else if (IS("clock") && a1 && a2) {
    // clock YYYY-MM-DD HH:MM[:SS]
    unsigned int dt[3] = {0, 0, 0}, tm[3] = {0, 0, 0};
    if (parseFields(a1, '-', dt, 3) != 3 || parseFields(a2, ':', tm, 3) < 2) ok = false;
    else ok = cluster.clock.setDateTime((uint16_t)dt[0], (uint8_t)dt[1], (uint8_t)dt[2],
                                        (uint8_t)tm[0], (uint8_t)tm[1], (uint8_t)tm[2]);
  }
  else if (IS("abs")) cluster.warnings.setAbsFault(argOnOff(a1));
  else if (IS("eps")) cluster.warnings.setEpsFault(argOnOff(a1));
  else if (IS("tpms")) cluster.warnings.setTpmsLamp(argOnOff(a1));
  else if (IS("c586")) cluster.warnings.setClearCode586(argOnOff(a1));

  // BC / SERVICE
  else if (IS("bc_down")) cluster.onBoardComputer.setPressed(true);
  else if (IS("bc_up")) cluster.onBoardComputer.setPressed(false);
  else if (IS("onboardcomputer")) cluster.onBoardComputer.press();
  else if (IS("scan") && a1) {
    if (!strcasecmp_P(a1, PSTR("cc"))) cluster.service.scanCheckControl(argNum(a2, 1), argNum(a3, 999), argNum(a4, 1500));
    else if (!strcasecmp_P(a1, PSTR("rdc"))) cluster.service.scanTpms(argNum(a2, 1), argNum(a3, 0), argNum(a4, 0xFF), 1500);
    else if (!strcasecmp_P(a1, PSTR("stop"))) cluster.service.stop();
    else if (!strcasecmp_P(a1, PSTR("pause"))) cluster.service.pause();
    else if (!strcasecmp_P(a1, PSTR("resume"))) cluster.service.resume();
    else if (!strcasecmp_P(a1, PSTR("next"))) cluster.service.step(1);
    else if (!strcasecmp_P(a1, PSTR("prev"))) cluster.service.step(-1);
    else ok = false;
  }
  else if (IS("rx")) cluster.service.monitorRx(argOnOff(a1));
  else if (IS("report")) {
    reportIntervalMs = (uint16_t)constrain(argNum(a1, REPORT_DEFAULT_MS), 0, 60000);
    nextReportAt = millis() + reportIntervalMs;
  }
  else if (IS("fast")) cluster.setFastUpdates(argOnOff(a1));
  else if (IS("slow")) cluster.setSlowUpdates(argOnOff(a1));
  else if (IS("state") || IS("status")) { printState(); printActiveCc(); }
  else if (IS("ping")) Serial.println(F("PONG"));
  else if (IS("defaults")) cluster.restoreDefaults();
  else if (IS("help") || IS("?")) printHelp();
  else ok = false;

  Serial.print(ok ? F("OK ") : F("ERR "));
  Serial.println(name);

  if (ok && (IS("cc") || IS("ccoff") || IS("door") || IS("defaults"))) printActiveCc();
}

// Decode the JSON transport envelope: {"type":"command","payload":"..."}.
// The payload is a logical UI command; only this firmware translates it to
// BMWF30Bench API calls. No JSON library dependency is required on the Nano.
static bool readJsonString(const char *&p, char *out, size_t outSize) {
  while (*p == ' ' || *p == '\t') ++p;
  if (*p++ != '"') return false;
  size_t n = 0;
  while (*p && *p != '"') {
    char c = *p++;
    if (c == '\\') {
      if (!*p) return false;
      char e = *p++;
      if (e == '"' || e == '\\' || e == '/') c = e;
      else if (e == 'n') c = '\n';
      else if (e == 'r') c = '\r';
      else if (e == 't') c = '\t';
      else return false;
    }
    if (n + 1 >= outSize) return false;
    out[n++] = c;
  }
  if (*p++ != '"') return false;
  out[n] = 0;
  return true;
}

// JSON protocol examples:
// {"fuel":35}
// {"type":"command","name":"rpm","args":["2500"]}
// Arduino reconstructs a logical command and dispatches it to the library.
static bool decodeJsonPayload(const char *json, char *out, size_t outSize) {
  // Direct fuel packet from the UI: {"fuel": 0..100}.
  // Percentage-to-RAW mapping remains exclusively inside BMWF30Bench.
  const char *directFuel = strstr(json, "\"fuel\"");
  if (directFuel) {
    const char *colon = strchr(directFuel, ':');
    if (colon) {
      char *end = nullptr;
      long pct = strtol(colon + 1, &end, 10);
      if (end != colon + 1 && pct >= 0 && pct <= 100) {
        return (size_t)snprintf(out, outSize, "fuel %ld", pct) < outSize;
      }
      return false;
    }
  }

  const char *nameKey = strstr(json, "\"name\"");
  if (!nameKey) return false;
  const char *p = strchr(nameKey, ':');
  if (!p) return false;
  ++p;
  char name[24];
  if (!readJsonString(p, name, sizeof(name))) return false;

  if (strcmp(name, "fuel") == 0) {
    const char *valueKey = strstr(p, "\"value\"");
    if (!valueKey) return false;
    const char *value = strchr(valueKey, ':');
    if (!value) return false;
    char *end = nullptr;
    long pct = strtol(value + 1, &end, 10);
    if (end == value + 1 || pct < 0 || pct > 100) return false;
    return (size_t)snprintf(out, outSize, "fuel %ld", pct) < outSize;
  }

  const char *argsKey = strstr(p, "\"args\"");
  if (!argsKey) return false;
  p = strchr(argsKey, ':');
  if (!p) return false;
  ++p;
  while (*p == ' ' || *p == '\t') ++p;
  if (*p++ != '[') return false;

  size_t used = (size_t)snprintf(out, outSize, "%s", name);
  if (used >= outSize) return false;
  while (true) {
    while (*p == ' ' || *p == '\t' || *p == ',') ++p;
    if (*p == ']') break;
    char arg[48];
    if (!readJsonString(p, arg, sizeof(arg))) return false;
    int wrote = snprintf(out + used, outSize - used, " %s", arg);
    if (wrote < 0 || (size_t)wrote >= outSize - used) return false;
    used += (size_t)wrote;
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == ']') break;
    if (*p != ',') return false;
  }
  return *p == ']';
}
static void pollSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[lineLen] = 0;
      if (lineLen) {
        char payload[96];
        if (line[0] == '{') {
          if (decodeJsonPayload(line, payload, sizeof(payload))) handleCommand(payload);
          else Serial.println(F("ERR JSON"));
        } else {
          // Plain text is accepted only for manual diagnostics in Serial Monitor.
          handleCommand(line);
        }
      }
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    } else {
      lineLen = 0;
      Serial.println(F("ERR LINE_TOO_LONG"));
    }
  }
}

void setup() {
  Serial.begin(115200);
  cluster.setBootDelay(2000); // half the previous physical-cluster startup wait

  if (!cluster.clusterStart(true)) {
    Serial.println(F("ERROR: MCP2515 was not initialized."));
    Serial.println(F("Check CS=D10, power, SPI wiring, and MCP2515 oscillator."));
    while (true) { }
  }
  // Optional BC (on-board computer) button: D7 -> push button -> GND.
  // Internal pull-up, so a free pin does nothing.
  cluster.attachMenuButton(7);

  Serial.print(F("HELLO BMWF30-6WA "));
  Serial.println(F(FW_VERSION));
  Serial.println(F("# Type 'help'."));
  Serial.println(F("# Startup: physical cluster boot wait, then gauge calibration."));
  Serial.println(F("# Serial protocol: JSON {\"type\":\"command\",\"name\":\"rpm\",\"args\":[\"2500\"]}"));
  Serial.println(F("BUSY STARTUP"));
  printActiveCc();
  nextReportAt = millis() + reportIntervalMs;
}

void loop() {
  cluster.update();
  static bool readyReported = false;
  if (cluster.startupReady() && !readyReported) {
    readyReported = true;
    Serial.println(F("READY"));
  }
  pollClusterEvents();
  pollSerial();

  if (reportIntervalMs && (long)(millis() - nextReportAt) >= 0) {
    nextReportAt = millis() + reportIntervalMs;
    printState();
  }
}
