/*
  BMW F30 6WA — extended library example.
  All Check Control warnings can be enabled or disabled using boolean methods.
  This example does not require the desktop application. The serial bridge is a separate sketch.
  Focused examples: CruiseControl, SeatBelts, Hybrid, CheckControlCatalog, Showcase.

  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

static const uint8_t CAN_CS = 10;
MCP2515 canController(CAN_CS);
BMWF30Bench cluster(canController, CAN_CS, CAN_500KBPS, MCP_8MHZ);

bool demoReady = false;
bool demoState = false;
unsigned long lastDemo = 0;

void setup() {
  Serial.begin(115200);  // Used only for diagnostics in this example; the library does not use Serial.

  cluster.setBootDelay(4000); // wait for the physical cluster startup
  if (!cluster.clusterStart(true)) {
    Serial.println(F("MCP2515 initialization failed."));
    while (true) { }
  }

  // clusterStart(true) enables ignition and schedules gauge calibration after boot.
}

void loop() {
  cluster.update();

  // Apply demo values only after the boot wait and gauge calibration are complete.
  if (!demoReady && cluster.startupReady()) {
    cluster.ignition.set(true);

    // Powertrain
    cluster.powertrain.setRpm(1800);
    cluster.powertrain.setSpeed(65);
    cluster.powertrain.setGear(BMWF30Bench::GEAR_D);
    cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_COMFORT);
    cluster.powertrain.setCruiseControl(false, 80);
    cluster.powertrain.setParkingBrake(false);
    cluster.powertrain.freezeTrip(false);

    // Gauges and fuel.
    cluster.gauges.setCoolantTemperature(92);
    cluster.gauges.setLanguage(BMWF30Bench::LANGUAGE_ENGLISH);
    cluster.fuel.setMap(BMWF30Bench::FUEL_MAP_CORRECTION);
    cluster.fuel.setPercent(68);

    // Lights
    cluster.lights.setLowBeam(true);
    cluster.lights.setHighBeam(false);
    cluster.lights.setFrontFogLights(false);
    cluster.lights.setRearFogLight(false);
    cluster.lights.setBacklight(80);
    cluster.lights.setTurnSignals(false, false);

    // Check Control warnings — no numeric codes need to be specified:
    cluster.warnings.doors.leftFront(false);
    cluster.warnings.doors.rightFront(false);
    cluster.warnings.doors.hood(false);
    cluster.warnings.engine.checkEngine(false);
    cluster.warnings.engine.oilPressure(false);
    cluster.warnings.brakes.absWarning(false);
    cluster.warnings.brakes.dsc(false);
    cluster.warnings.tires.pressureLossFrontLeft(false);
    cluster.warnings.seatBelts.driver(true);
    cluster.warnings.seatBelts.setRear(false, true, true);  // rear L red, middle + right green

    // Cruise control / speed limiter (the set speed is shown on the display for 3 s after a change).
    // cluster.powertrain.setCruiseControl(true, 110);
    // cluster.powertrain.setSpeedLimiter(true, 50);         // "LIMIT" 50
    // cluster.powertrain.setSpeedLimiter(true, 50, true);   // flashing "LIMIT"
    // cluster.powertrain.setSetSpeedDisplayTime(0xFFFF);    // keep the set-speed number on screen

    // Hybrid (330e cluster) and start-stop indicators.
    // cluster.powertrain.setEDriveMode(BMWF30Bench::EDRIVE_SAVE);  // AUTO / MAX / SAVE
    // cluster.powertrain.setStartStopOff(true);                    // "A OFF" lamp
    // cluster.powertrain.setBatteryLevel(65);                      // hybrid battery 65 % in the BC
    // cluster.powertrain.setChargeBars(2);                         // CHARGE bars 0..3
    // cluster.lights.setHighBeamAssistant(true);                   // auto high beam icon

    // Clock: written into the cluster once, kept after ignition off.
    // cluster.clock.setDateTime(2026, 12, 18, 20, 15, 0);
    // cluster.clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_24H);

    // Examples of additional library functions:
    // cluster.warnings.setAbsFault(true);       // Missing ABS/DSC frame indicates a module fault after timeout.
    // cluster.warnings.setEpsFault(true);       // Missing EPS frame indicates a steering-assist fault after timeout.
    // cluster.warnings.setTpmsLamp(true);       // TPMS indicator lamp (no text)
    // cluster.warnings.starting.ignitionOn(true); // yellow "ignition on" message
    // cluster.warnings.setClearCode586(false);    // Disable periodic clearing of CC 586/585.
    // cluster.warnings.clearAll();       // disable all CC

    // Ignition and fuel.
    // cluster.ignition.cycle(3000);               // Turn ignition OFF for 3 seconds, then automatically ON.
    // cluster.fuel.setAutoIgnitionCycle(true);        // After a fuel change, stop the vehicle and cycle the ignition.
    // cluster.fuel.setRaw(18, 18);           // Manually set RAW values for the left and right sides.
    // cluster.fuel.usePercentMode();
    // cluster.fuel.quickUpdate();     // Set speed to 0 and cycle the ignition.

    // On-board computer and scanner.
    // cluster.onBoardComputer.press();
    // cluster.service.scanCheckControl(1, 999, 1500);
    // cluster.service.scanTpms(1, 0, 255, 1500);
    // cluster.service.pause(); cluster.service.resume();
    // cluster.service.step(1); cluster.service.stop();

    demoReady = true;
    lastDemo = millis();
  }

  // Periodically change speed and lighting.
  if (demoReady && (unsigned long)(millis() - lastDemo) >= 3000UL) {
    lastDemo = millis();
    demoState = !demoState;
    cluster.powertrain.setSpeed(demoState ? 95 : 55);
    cluster.powertrain.setRpm(demoState ? 2600 : 1600);
    cluster.lights.setHighBeam(demoState);
  }

  // Enable or disable periodic CAN frame groups:
  // cluster.setFastUpdates(false);  // Fast 50 ms frames OFF.
  // cluster.setFastUpdates(true);   // Fast 50 ms frames ON.
  // cluster.setSlowUpdates(false);  // Slow 250 ms frames OFF.
  // cluster.setSlowUpdates(true);   // Slow 250 ms frames ON.
  // cluster.service.monitorRx(false); // RX OFF
  // cluster.service.monitorRx(true);  // RX ON
}
