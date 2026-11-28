/*
  BMW F30 6WA serial bridge for the Bench App.
  CAN transmission, instrument state, timing, and calibration are handled
  by the BMWF30Bench library. This sketch handles serial commands and telemetry.

  Hardware: Arduino Nano + MCP2515, CS D10, CAN 500 kbit/s.
  Buttons to GND: D5 left indicator, D6 right indicator, D7 BC/menu.
  Serial: 115200 baud, newline-delimited JSON commands.
*/

#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t MCP2515_CS_PIN = 10;
static const CAN_SPEED BMW_CAN_SPEED = CAN_500KBPS;
static const CAN_CLOCK BMW_CAN_CLOCK = MCP_8MHZ; // Use MCP_16MHZ if the module has a 16 MHz oscillator.
static const uint16_t REPORT_DEFAULT_MS = 500;
#define FW_VERSION "1.1.2"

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
  Serial.print(F("CCLIST"));
  for (uint16_t code = 0; code < 256; ++code) {
    if (cluster.warnings.isOn((uint8_t)code)) {
      Serial.print(' ');
      Serial.print(code);
    }
  }
  Serial.println();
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
  Serial.print(F(" fuel="));    Serial.print(cluster.fuel.percent());
  Serial.print(F(" raw="));     Serial.print(cluster.fuel.rawMode() ? cluster.fuel.rawLeft() : cluster.fuel.raw());
  Serial.print(F(" fmap="));    Serial.print(cluster.fuel.map() == BMWF30Bench::FUEL_MAP_STOCK ? 'S' : 'K');
  Serial.print(F(" frm="));     Serial.print(cluster.fuel.rawMode());
  Serial.print(F(" fauto="));   Serial.print(cluster.fuel.autoIgnitionCycle());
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
  Serial.print(F(" tpi="));     Serial.print(cluster.warnings.tpmsIndex());
  Serial.print(F(" tpv="));     Serial.print(cluster.warnings.tpmsValue());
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
    }
  }
}

static void printHelp() {
  Serial.println(F(
    "# --- POWERTRAIN ---\n"
    "# rpm N | speed N | gear P/R/N/D/M1..M9/10..13 | mode 1..7 or traction/comfort/sport/sport+/dscoff/eco\n"
    "# cruise 0/1 [kmh] | handbrake 0/1 | trip reset | trip freeze 0/1\n"
    "# --- LIGHTS ---\n"
    "# light lowBeam/highBeam/frontFog/rearFog 0/1 | blink L/R/A/0 | backlight N\n"
    "# --- GAUGES ---\n"
    "# coolant N | lang pl/de/en\n"
    "# --- FUEL ---\n"
    "# fuel N | fuelmap correction/stock | fuelraw L [R] | fuelpct | fuelfast | fuelauto 0/1\n"
    "# --- IGNITION ---\n"
    "# ign 0/1 | cycle [ms]\n"
    "# --- WARNINGS ---\n"
    "# warning NAME 0/1 | ccoff | cclist | door fl/fr/rl/rr/hood/trunk/all 0/1\n"
    "# abs 0/1 | eps 0/1 | tpms 0/1 | tpmsset BYTE VALUE | c586 0/1\n"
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
  else if (IS("warning") && a1 && a2) {
    const bool on = argOnOff(a2);
    bool found = false;
    if (!strcmp_P(a1, PSTR("front_left_door_open"))) { cluster.warnings.set(15, on); found = true; }
    if (!strcmp_P(a1, PSTR("front_right_door_open"))) { cluster.warnings.set(14, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_left_door_open"))) { cluster.warnings.set(16, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_right_door_open"))) { cluster.warnings.set(17, on); found = true; }
    if (!strcmp_P(a1, PSTR("hood_open"))) { cluster.warnings.set(18, on); found = true; }
    if (!strcmp_P(a1, PSTR("trunk_open"))) { cluster.warnings.set(19, on); found = true; }
    if (!strcmp_P(a1, PSTR("fuel_filler_door_close"))) { cluster.warnings.set(32, on); found = true; }
    if (!strcmp_P(a1, PSTR("front_window_unlocked"))) { cluster.warnings.set(225, on); found = true; }
    if (!strcmp_P(a1, PSTR("check_engine_fault"))) { cluster.warnings.set(34, on); found = true; }
    if (!strcmp_P(a1, PSTR("drivetrain_fault"))) { cluster.warnings.set(170, on); found = true; }
    if (!strcmp_P(a1, PSTR("starter_fault"))) { cluster.warnings.set(21, on); found = true; }
    if (!strcmp_P(a1, PSTR("glow_plugs_preheating_wait"))) { cluster.warnings.set(25, on); found = true; }
    if (!strcmp_P(a1, PSTR("engine_overheating_red"))) { cluster.warnings.set(39, on); found = true; }
    if (!strcmp_P(a1, PSTR("engine_oil_pressure_red"))) { cluster.warnings.set(212, on); found = true; }
    if (!strcmp_P(a1, PSTR("engine_oil_level_low_red"))) { cluster.warnings.set(27, on); found = true; }
    if (!strcmp_P(a1, PSTR("add_engine_oil_yellow"))) { cluster.warnings.set(28, on); found = true; }
    if (!strcmp_P(a1, PSTR("press_brake_to_start_engine"))) { cluster.warnings.set(40, on); found = true; }
    if (!strcmp_P(a1, PSTR("press_start_again_to_start_engine"))) { cluster.warnings.set(206, on); found = true; }
    if (!strcmp_P(a1, PSTR("key_not_recognized"))) { cluster.warnings.set(38, on); found = true; }
    if (!strcmp_P(a1, PSTR("hold_key_at_steering_column"))) { cluster.warnings.set(217, on); found = true; }
    if (!strcmp_P(a1, PSTR("key_left_in_vehicle"))) { cluster.warnings.set(209, on); found = true; }
    if (!strcmp_P(a1, PSTR("steering_lock_fault"))) { cluster.warnings.set(186, on); found = true; }
    if (!strcmp_P(a1, PSTR("press_brake_to_engage_gear"))) { cluster.warnings.set(250, on); found = true; }
    if (!strcmp_P(a1, PSTR("select_park_only_when_stopped"))) { cluster.warnings.set(174, on); found = true; }
    if (!strcmp_P(a1, PSTR("transmission_fault_drive_carefully"))) { cluster.warnings.set(173, on); found = true; }
    if (!strcmp_P(a1, PSTR("gear_indicator_warning"))) { cluster.warnings.set(185, on); found = true; }
    if (!strcmp_P(a1, PSTR("transmission_temperature_high"))) { cluster.warnings.set(103, on); found = true; }
    if (!strcmp_P(a1, PSTR("transmission_temperature_very_high"))) { cluster.warnings.set(104, on); found = true; }
    if (!strcmp_P(a1, PSTR("clutch_temperature_high"))) { cluster.warnings.set(105, on); found = true; }
    if (!strcmp_P(a1, PSTR("abs_fault"))) { cluster.warnings.brakes.absWarning(on); found = true; }
    if (!strcmp_P(a1, PSTR("dsc_warning"))) { cluster.warnings.set(215, on); found = true; }
    if (!strcmp_P(a1, PSTR("dsc_off"))) { cluster.warnings.set(36, on); found = true; }
    if (!strcmp_P(a1, PSTR("parking_brake_warning_yellow"))) { cluster.warnings.set(24, on); found = true; }
    if (!strcmp_P(a1, PSTR("parking_brake_fault_yellow"))) { cluster.warnings.set(240, on); found = true; }
    if (!strcmp_P(a1, PSTR("parking_brake_warning_red"))) { cluster.warnings.set(71, on); found = true; }
    if (!strcmp_P(a1, PSTR("parking_brake_fault_p"))) { cluster.warnings.set(210, on); found = true; }
    if (!strcmp_P(a1, PSTR("auto_hold_brake_manually_red"))) { cluster.warnings.set(201, on); found = true; }
    if (!strcmp_P(a1, PSTR("secure_vehicle_against_rolling_yellow"))) { cluster.warnings.set(175, on); found = true; }
    if (!strcmp_P(a1, PSTR("secure_vehicle_against_rolling_red"))) { cluster.warnings.set(203, on); found = true; }
    if (!strcmp_P(a1, PSTR("steering_assistance_increased_effort"))) { cluster.warnings.set(70, on); found = true; }
    if (!strcmp_P(a1, PSTR("chassis_fault_yellow"))) { cluster.warnings.set(10, on); found = true; }
    if (!strcmp_P(a1, PSTR("chassis_fault_red"))) { cluster.warnings.set(11, on); found = true; }
    if (!strcmp_P(a1, PSTR("tire_pressure_loss_front_left"))) { cluster.warnings.set(139, on); found = true; }
    if (!strcmp_P(a1, PSTR("tire_pressure_loss_front_right"))) { cluster.warnings.set(143, on); found = true; }
    if (!strcmp_P(a1, PSTR("tire_pressure_loss_rear_left"))) { cluster.warnings.set(141, on); found = true; }
    if (!strcmp_P(a1, PSTR("tire_pressure_loss_rear_right"))) { cluster.warnings.set(140, on); found = true; }
    if (!strcmp_P(a1, PSTR("tire_pressure_loss_all_tires"))) { cluster.warnings.set(147, on); found = true; }
    if (!strcmp_P(a1, PSTR("tpms_monitoring_fault"))) { cluster.warnings.set(149, on); found = true; }
    if (!strcmp_P(a1, PSTR("tpms_reset_in_progress"))) { cluster.warnings.set(192, on); found = true; }
    if (!strcmp_P(a1, PSTR("speed_limiter_red"))) { cluster.warnings.set(2, on); found = true; }
    if (!strcmp_P(a1, PSTR("speed_limiter_yellow"))) { cluster.warnings.set(3, on); found = true; }
    if (!strcmp_P(a1, PSTR("set_speed_exceeded"))) { cluster.warnings.set(78, on); found = true; }
    if (!strcmp_P(a1, PSTR("cruise_control_warning"))) { cluster.warnings.set(85, on); found = true; }
    if (!strcmp_P(a1, PSTR("left_low_beam"))) { cluster.warnings.set(120, on); found = true; }
    if (!strcmp_P(a1, PSTR("right_low_beam"))) { cluster.warnings.set(121, on); found = true; }
    if (!strcmp_P(a1, PSTR("left_high_beam"))) { cluster.warnings.set(128, on); found = true; }
    if (!strcmp_P(a1, PSTR("right_high_beam"))) { cluster.warnings.set(130, on); found = true; }
    if (!strcmp_P(a1, PSTR("position_light"))) { cluster.warnings.set(131, on); found = true; }
    if (!strcmp_P(a1, PSTR("front_fog_light"))) { cluster.warnings.set(126, on); found = true; }
    if (!strcmp_P(a1, PSTR("front_left_turn_signal"))) { cluster.warnings.set(122, on); found = true; }
    if (!strcmp_P(a1, PSTR("front_right_turn_signal"))) { cluster.warnings.set(119, on); found = true; }
    if (!strcmp_P(a1, PSTR("left_tail_light"))) { cluster.warnings.set(123, on); found = true; }
    if (!strcmp_P(a1, PSTR("right_tail_light"))) { cluster.warnings.set(118, on); found = true; }
    if (!strcmp_P(a1, PSTR("left_brake_light"))) { cluster.warnings.set(136, on); found = true; }
    if (!strcmp_P(a1, PSTR("right_brake_light"))) { cluster.warnings.set(134, on); found = true; }
    if (!strcmp_P(a1, PSTR("brake_light_control_fault"))) { cluster.warnings.set(148, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_left_turn_signal"))) { cluster.warnings.set(116, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_right_turn_signal"))) { cluster.warnings.set(125, on); found = true; }
    if (!strcmp_P(a1, PSTR("reverse_light"))) { cluster.warnings.set(115, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_fog_light"))) { cluster.warnings.set(114, on); found = true; }
    if (!strcmp_P(a1, PSTR("position_lights_on_information"))) { cluster.warnings.set(113, on); found = true; }
    if (!strcmp_P(a1, PSTR("tow_bar_electrical_system"))) { cluster.warnings.set(75, on); found = true; }
    if (!strcmp_P(a1, PSTR("trailer_rear_lights"))) { cluster.warnings.set(4, on); found = true; }
    if (!strcmp_P(a1, PSTR("trailer_turn_signals"))) { cluster.warnings.set(6, on); found = true; }
    if (!strcmp_P(a1, PSTR("trailer_brake_lights"))) { cluster.warnings.set(8, on); found = true; }
    if (!strcmp_P(a1, PSTR("trailer_fog_light"))) { cluster.warnings.set(9, on); found = true; }
    if (!strcmp_P(a1, PSTR("trailer_reverse_light"))) { cluster.warnings.set(90, on); found = true; }
    if (!strcmp_P(a1, PSTR("driver_seat_belt_warning"))) { cluster.warnings.set(77, on); found = true; }
    if (!strcmp_P(a1, PSTR("fasten_seat_belts"))) { cluster.warnings.set(91, on); found = true; }
    if (!strcmp_P(a1, PSTR("passenger_safety_system"))) { cluster.warnings.set(109, on); found = true; }
    if (!strcmp_P(a1, PSTR("rear_safety_system"))) { cluster.warnings.set(94, on); found = true; }
    if (!strcmp_P(a1, PSTR("passive_safety_system"))) { cluster.warnings.set(97, on); found = true; }
    if (!strcmp_P(a1, PSTR("airbag_warning_light_no_message"))) { cluster.warnings.set(181, on); found = true; }
    if (!strcmp_P(a1, PSTR("battery_charging_fault"))) { cluster.warnings.set(213, on); found = true; }
    if (!strcmp_P(a1, PSTR("battery_discharged_yellow"))) { cluster.warnings.set(229, on); found = true; }
    if (!strcmp_P(a1, PSTR("electrical_system_fault"))) { cluster.warnings.set(223, on); found = true; }
    if (!strcmp_P(a1, PSTR("high_voltage_insulation_fault"))) { cluster.warnings.set(224, on); found = true; }
    if (!strcmp_P(a1, PSTR("communication_fault"))) { cluster.warnings.set(233, on); found = true; }
    if (!strcmp_P(a1, PSTR("vehicle_service_due"))) { cluster.warnings.set(41, on); found = true; }
    if (!strcmp_P(a1, PSTR("wiper_fault"))) { cluster.warnings.set(183, on); found = true; }
    if (!strcmp_P(a1, PSTR("parking_assist_manual_parking_required"))) { cluster.warnings.set(195, on); found = true; }
    if (!strcmp_P(a1, PSTR("armored_door_or_trunk_open"))) { cluster.warnings.set(150, on); found = true; }
    if (!strcmp_P(a1, PSTR("emergency_exit_fault"))) { cluster.warnings.set(193, on); found = true; }
    if (!strcmp_P(a1, PSTR("fire_suppression_system_fault"))) { cluster.warnings.set(226, on); found = true; }
    if (!strcmp_P(a1, PSTR("gas_alarm_leave_vehicle"))) { cluster.warnings.set(221, on); found = true; }
    if (!strcmp_P(a1, PSTR("safety_systems_fault"))) { cluster.warnings.set(232, on); found = true; }
    if (!strcmp_P(a1, PSTR("panic_alarm_fault"))) { cluster.warnings.set(234, on); found = true; }
    if (!strcmp_P(a1, PSTR("lighting_fault_red"))) { cluster.warnings.set(231, on); found = true; }
    if (!found) ok = false;
  }

  // WARNINGS
  else if (IS("cc") && a1) cluster.warnings.set((uint8_t)argNum(a1), a2 ? argOnOff(a2) : true);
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
  else if (IS("abs")) cluster.warnings.setAbsFault(argOnOff(a1));
  else if (IS("eps")) cluster.warnings.setEpsFault(argOnOff(a1));
  else if (IS("tpms")) cluster.warnings.setTpmsLamp(argOnOff(a1));
  else if (IS("tpmsset") && a2) cluster.warnings.setTpmsByte((uint8_t)argNum(a1), (uint8_t)argNum(a2));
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

  Serial.print(F("HELLO BMWF30-6WA "));
  Serial.println(F(FW_VERSION));
  Serial.println(F("# Buttons: D5 left turn signal, D6 right turn signal, D7 BC. Type 'help'."));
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
