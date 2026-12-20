/*
  BMW F30 6WA — Check Control warnings by name.

  Every warning from the catalog has its own boolean method grouped by area
  (doors, engine, transmission, brakes, tires, electrical, seatBelts, special ...).
  Messages without a named method are switched by number with
  cluster.warnings.set(code, on), any code 0..1023. The full list is in the
  README ("Check Control catalog") and in BMWF30Bench.h.

  IMPORTANT: call cluster.update() continuously from loop(); do not add delay().
*/
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

MCP2515 canController(10);
BMWF30Bench cluster(canController, 10, CAN_500KBPS, MCP_8MHZ);

void setup() {
  if (!cluster.clusterStart(true)) while (true) { }
}

void loop() {
  cluster.update();

  // Toggle selected warnings without specifying numeric Check Control codes:
  static bool once = false;
  if (!once && cluster.startupReady()) {
    cluster.warnings.engine.checkEngine(true);
    cluster.warnings.transmission.highTransmissionTemperature(true);
    cluster.warnings.brakes.absWarning(true);
    cluster.warnings.tires.pressureLossFrontLeft(true);
    cluster.warnings.electrical.batteryDischarged(true);
    cluster.warnings.special.gasAlarm(false);
    cluster.warnings.starting.ignitionOn(true);   // CC 335 "Ignition on"
    cluster.warnings.setTpmsLamp(true);           // TPMS lamp only (CC 336)
    cluster.warnings.set(900, true);              // by number: "Low HV battery charge"
    once = true;
  }
}
