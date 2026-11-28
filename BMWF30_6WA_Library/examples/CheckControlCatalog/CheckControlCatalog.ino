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
    once = true;
  }
}
