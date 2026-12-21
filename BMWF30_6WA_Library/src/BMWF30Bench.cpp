// =====================================================================================
//  BMWF30Bench implementation — Arduino-side CAN and cluster logic
// =====================================================================================
#include <SPI.h>
#include "BMWF30Bench.h"

// Warnings in this list are explicitly cleared on every slow tick when inactive.
static const uint8_t ALWAYS_CLEAR[] PROGMEM = {
  14, 15, 16, 17, 18, 19, 24, 34, 36, 42, 70, 71, 77, 213, 215,
  139, 140, 141, 143, 147, 149
};

// Baseline RDC 0x369 frame (bytes 1..3). The 6WA test cluster ignores it for the TPMS lamp.
static const uint8_t RDC_BASE[3] = { 0x80, 0xA0, 0xA0 };

static inline bool due(unsigned long now, unsigned long t) { return (long)(now - t) >= 0; }

// C/C++ integer division truncates toward zero, matching Python trunc_div.
static int interp(int x, int x0, int x1, int y0, int y1) {
  return (int)((long)(x - x0) * (y1 - y0) / (x1 - x0)) + y0;
}

// =====================================================================================
//  Ignition
// =====================================================================================
void BMWF30Bench::Ignition::set(bool on) {
  on_ = on;
  offActive_ = false;
}

void BMWF30Bench::Ignition::cycle(uint16_t ms) {
  offUntil_ = millis() + ms;
  offActive_ = true;
}

bool BMWF30Bench::Ignition::sentAsOn() const {
  if (offActive_ && !due(millis(), offUntil_)) return false;
  return on_;
}

// =====================================================================================
//  Powertrain
// =====================================================================================
void BMWF30Bench::Powertrain::setRpm(int rpm)          { rpm_ = (uint16_t)constrain(rpm, 0, 7000); }
void BMWF30Bench::Powertrain::setChargingScreen(bool on) {
  if (!on && chargeScreen_) { chargeHide_ = true; chargeHideAt_ = millis(); }   // start the hide sequence
  if (on) chargeHide_ = false;
  chargeScreen_ = on;
}

void BMWF30Bench::Powertrain::setChargeBars(uint8_t bars) {
  if (bars > 3) bars = 3;
  if (bars != bars_ && barsNudge_) nudge_ = !nudge_;   // force the cluster to redraw the bars
  bars_ = bars;
}
void BMWF30Bench::Powertrain::setFuelConsumption(float litersPer100km) {
  consumption_ = (uint16_t)constrain((long)(litersPer100km * 10.0f + 0.5f), 0L, 999L);
}
void BMWF30Bench::Powertrain::setSpeed(int kmh)     { speed_ = (uint16_t)constrain(kmh, 0, 260); }
void BMWF30Bench::Powertrain::setGear(Gear g)          { gear_ = g; }
void BMWF30Bench::Powertrain::setDriveMode(DriveMode m){ mode_ = m; }
void BMWF30Bench::Powertrain::setParkingBrake(bool on){ handbrake_ = on; }
void BMWF30Bench::Powertrain::setCruiseControl(bool on, uint8_t kmh) {
  const CruiseMode m = on ? CRUISE_ON : (cruiseMode_ == CRUISE_ON ? CRUISE_OFF : cruiseMode_);
  const uint8_t k = (uint8_t)constrain(kmh, 30, 250);
  if (m != cruiseMode_ || (on && k != cruiseKmh_)) touchCruise();
  cruiseMode_ = m;
  if (on) cruiseKmh_ = k;
}

void BMWF30Bench::Powertrain::setSpeedLimiter(bool on, uint8_t kmh, bool blink) {
  const CruiseMode m = on ? CRUISE_LIMITER : (cruiseMode_ == CRUISE_LIMITER ? CRUISE_OFF : cruiseMode_);
  const uint8_t k = (uint8_t)constrain(kmh, 30, 250);
  if (m != cruiseMode_ || (on && k != cruiseKmh_)) touchCruise();
  cruiseMode_ = m;
  limiterBlink_ = on && blink;
  if (on) cruiseKmh_ = k;
}
void BMWF30Bench::Powertrain::freezeTrip(bool on)      { freezeTrip_ = on; }
void BMWF30Bench::Powertrain::resetTrip()              { resetTrip_ = true; }

// =====================================================================================
//  Fuel
// =====================================================================================
uint8_t BMWF30Bench::Fuel::mapPercent(uint8_t pct, FuelMap m) {
  int p = pct > 100 ? 100 : pct;
  int raw;
  if (m == FUEL_MAP_STOCK) {           // CarCluster: 0->37, 50->18, 100->4
    raw = (p <= 50) ? interp(p, 0, 50, 37, 18) : interp(p, 50, 100, 18, 4);
  } else {                             // correction map: 0->37, 30->17, 100->4
    // (4 = full; values outside 4..37 are out of range and can freeze the needle)
    raw = (p <= 30) ? interp(p, 0, 30, 37, 17) : interp(p, 30, 100, 17, 4);
  }
  return (uint8_t)constrain(raw, 0, 255);
}

uint8_t BMWF30Bench::Fuel::raw() const { return mapPercent(pct_, map_); }

void BMWF30Bench::Fuel::setPercent(int pct) {
  uint8_t p = (uint8_t)constrain(pct, 0, 100);
  bool changed = (p != pct_) || rawMode_;
  pct_ = p;
  rawMode_ = false;
  if (changed && autoIgnitionCycle_) quickUpdate();
}

void BMWF30Bench::Fuel::setMap(FuelMap m) { map_ = m; }

void BMWF30Bench::Fuel::setRaw(uint8_t left, uint8_t right) {
  rawL_ = left; rawR_ = right; rawMode_ = true;
}

void BMWF30Bench::Fuel::usePercentMode() { rawMode_ = false; }

void BMWF30Bench::Fuel::quickUpdate() {
  o_->powertrain.setSpeed(0);
  o_->ignition.cycle(3000);
}

// =====================================================================================
//  Warnings
// =====================================================================================
void BMWF30Bench::Warnings::set(uint16_t code, bool on) {
  if (code >= CC_MAX) return;
  const uint8_t bit = (uint8_t)(1U << (code & 7));
  if (on) {
    on_[code >> 3] |= bit;
    for (auto &e : off_) if (e.ticks && e.code == code) e.ticks = 0;
  } else {
    on_[code >> 3] &= (uint8_t)~bit;
    // Always queue an explicit OFF state. The physical cluster may still hold
    // a previously received warning even after Arduino has rebooted.
    queueOff(code);
  }
}

bool BMWF30Bench::Warnings::isOn(uint16_t code) const {
  return code < CC_MAX && (on_[code >> 3] & (1U << (code & 7)));
}

void BMWF30Bench::Warnings::queueOff(uint16_t code) {
  for (auto &e : off_) if (e.ticks && e.code == code) { e.ticks = 255; return; }
  for (auto &e : off_) if (!e.ticks) { e.code = code; e.ticks = 255; return; }
  o_->sendCheckControl(code, false);   // If the queue is full, send the clear command immediately.
}

void BMWF30Bench::Warnings::clearAll() {
  for (uint16_t c = 0; c < CC_MAX; ++c) if (isOn(c)) set(c, false);
}

uint8_t BMWF30Bench::Warnings::activeCount() const {
  uint8_t n = 0;
  for (uint16_t c = 0; c < CC_MAX; ++c) if (isOn(c)) ++n;
  return n;
}

void BMWF30Bench::Warnings::printActive(Stream &s) const {
  bool first = true;
  for (uint16_t c = 0; c < CC_MAX; ++c) {
    if (!isOn(c)) continue;
    if (!first) s.print(' ');
    s.print(c);
    first = false;
  }
}


// ------ Doors
void BMWF30Bench::Warnings::Doors::open(Door d, bool open) {
  static const uint8_t codes[DOOR_COUNT] = {
    CC::Doors::FRONT_RIGHT, CC::Doors::FRONT_LEFT, CC::Doors::REAR_LEFT,
    CC::Doors::REAR_RIGHT, CC::Doors::HOOD, CC::Doors::TRUNK
  };
  if ((uint8_t)d < DOOR_COUNT) k_->set(codes[d], open);
}

void BMWF30Bench::Warnings::Doors::all(bool isOpen) {
  this->open(DOOR_FRONT_RIGHT, isOpen); this->open(DOOR_FRONT_LEFT, isOpen);
  this->open(DOOR_REAR_LEFT, isOpen);   this->open(DOOR_REAR_RIGHT, isOpen);
}

void BMWF30Bench::Warnings::Doors::setAllOpenings(bool isOpen) {
  all(isOpen);
  this->open(DOOR_HOOD, isOpen);
  this->open(DOOR_TRUNK, isOpen);
}

// =====================================================================================
//  Clock — UDS 2E D1 13 hh mm ss DD MM YYhi YYlo 00 to the cluster (address 0x86)
// =====================================================================================
static const uint8_t KOMBI_DIAG = 0x86;

bool BMWF30Bench::Clock::setDateTime(uint16_t year, uint8_t month, uint8_t day,
                                     uint8_t hour, uint8_t minute, uint8_t second) {
  if (state_ || !o_->initialized_) return false;
  if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
      hour > 23 || minute > 59 || second > 59) return false;
  // 11-byte request = ISO-TP First Frame + one Consecutive Frame (extended addressing).
  const uint8_t ff[8] = { KOMBI_DIAG, 0x10, 0x0B, 0x2E, 0xD1, 0x13, hour, minute };
  const uint8_t cf[8] = { KOMBI_DIAG, 0x21, second, day, month,
                          (uint8_t)(year >> 8), (uint8_t)year, 0x00 };
  memcpy(cf_, cf, 8);
  result_ = 0; nrc_ = 0;
  state_ = 1;
  deadline_ = millis() + 1000;
  o_->sendFrame(0x6F1, ff, 8);
  return true;
}

void BMWF30Bench::Clock::finish(uint8_t result, uint8_t nrc) {
  state_ = 0;
  result_ = result;
  nrc_ = nrc;
  if (result == 1) o_->pushEvent(EVENT_CLOCK_OK);
  else o_->pushEvent(EVENT_CLOCK_FAIL, nrc);
}

// =====================================================================================
//  BC
// =====================================================================================
void BMWF30Bench::OnBoardComputer::press() {
  const unsigned long now = millis();
  if (now - lastTrigger_ < 250) return;          // Match the desktop UI: do not trigger more often than every 250 ms.
  lastTrigger_ = now;
  pressSteps_ = (holdMs_ == 0) ? 1 : (uint8_t)(holdMs_ / gapMs_ + 1);
  steps_ = pressSteps_ + 2;                      // + 2 ramki idle
  step_ = 0;
  next_ = now;
  active_ = true;
  o_->pushEvent(BMWF30Bench::EVENT_BC, pressSteps_);
}

// =====================================================================================
//  Service — scanner
// =====================================================================================
void BMWF30Bench::Service::apply(uint16_t v) {
  if (mode_ == 1) {
    if (val_ != v && val_ != 0) o_->sendCheckControl(val_, false);
    o_->pushEvent(BMWF30Bench::EVENT_SCAN_CC, v);
  } else if (mode_ == 2) {
    o_->pushEvent(BMWF30Bench::EVENT_SCAN_RDC, v, idx_);
  }
  val_ = v;
}

void BMWF30Bench::Service::scanCheckControl(uint16_t fromCode, uint16_t toCode, uint16_t intervalMs) {
  stop();
  mode_ = 1;
  from_ = min(fromCode, toCode); to_ = max(fromCode, toCode);
  dwell_ = max(intervalMs, (uint16_t)300);
  paused_ = false;
  val_ = 0;
  apply(from_);
  next_ = millis() + dwell_;
}

void BMWF30Bench::Service::scanTpms(uint8_t byteIndex, uint8_t fromValue, uint8_t toValue, uint16_t intervalMs) {
  stop();
  mode_ = 2;
  idx_ = (uint8_t)constrain(byteIndex, 1, 3);
  from_ = min(fromValue, toValue); to_ = max(fromValue, toValue);
  dwell_ = max(intervalMs, (uint16_t)300);
  paused_ = false;
  apply(from_);
  next_ = millis() + dwell_;
}

void BMWF30Bench::Service::pause() {
  paused_ = true;
  o_->pushEvent(BMWF30Bench::EVENT_SCAN_PAUSE, val_);
}

void BMWF30Bench::Service::resume() { paused_ = false; next_ = millis() + dwell_; }

void BMWF30Bench::Service::step(int8_t d) {
  if (!mode_) return;
  paused_ = true;
  int v = (int)val_ + d;
  apply((uint16_t)constrain(v, (int)from_, (int)to_));
}

void BMWF30Bench::Service::stop() {
  if (mode_ == 1 && val_) o_->sendCheckControl(val_, false);
  if (mode_) o_->pushEvent(BMWF30Bench::EVENT_SCAN_STOP);
  mode_ = 0;
  val_ = 0;
  paused_ = false;
}

// =====================================================================================
//  BMWF30Bench
// =====================================================================================
BMWF30Bench::BMWF30Bench(MCP2515 &can, uint8_t csPin, CAN_SPEED speed, CAN_CLOCK canClock)
  : fuel(this), warnings(this), onBoardComputer(this), clock(this), service(this),
    can_(can), csPin_(csPin), canSpeed_(speed), canClock_(canClock) {
  warnings.set(CC::SeatBelts::DRIVER, true);   // Match the desktop application: the driver seat-belt warning is active by default.
}

bool BMWF30Bench::begin() {
  pinMode(csPin_, OUTPUT);
  digitalWrite(csPin_, HIGH);
  SPI.begin();
  can_.reset();
  if (can_.setBitrate(canSpeed_, canClock_) != MCP2515::ERROR_OK) return initialized_ = false;
  if (can_.setNormalMode() != MCP2515::ERROR_OK) return initialized_ = false;
  initialized_ = true;
  const unsigned long now = millis();
  nextFast_ = now;
  nextSlow_ = now + 50;                 // Phase offset matching the desktop application.
  return true;
}

void BMWF30Bench::setDefaults() {
  ignition.set(true);
  powertrain.setRpm(3000);
  powertrain.setSpeed(0);
  powertrain.setGear(GEAR_D);
  powertrain.setDriveMode(DRIVE_COMFORT);
  powertrain.setParkingBrake(false);
  powertrain.setCruiseControl(false, 80);
  powertrain.setSpeedLimiter(false, 50);
  powertrain.setEDriveMode(EDRIVE_AUTO);
  powertrain.setStartStopOff(false);
  powertrain.setEPowerMessage(false);
  powertrain.setBatteryLevel(80);
  powertrain.setChargeBars(0);
  powertrain.setChargeBarsRpmNudge(true);
  powertrain.setChargingScreen(false);   // hides a screen that was left on
  powertrain.setFuelConsumption(0);

  lights.setLowBeam(true);
  lights.setHighBeam(false);
  lights.setFrontFogLights(false);
  lights.setRearFogLight(false);
  lights.setTurnSignals(false, false);
  lights.setBacklight(80);
  lights.setHighBeamAssistant(false);

  gauges.setCoolantTemperature(90);
  gauges.setLanguage(LANGUAGE_ENGLISH);

  fuel.setAutoIgnitionCycle(false);
  fuel.setMap(FUEL_MAP_STOCK);          // CarCluster calibration (default since 1.8.0)
  fuel.setPercent(100);

  warnings.doors.closeAll();
  warnings.set(CC::SeatBelts::DRIVER, true);
  warnings.setAbsFault(false);
  warnings.setEpsFault(false);
  warnings.setTpmsLamp(false);
  warnings.setClearCode586(true);
  warnings.seatBelts.setRear(false, false, false);
  clock.setTimeFormat(TIME_FORMAT_24H);
}

void BMWF30Bench::restoreDefaults() {
  service.stop();
  warnings.clearAll();
  setDefaults();
}

bool BMWF30Bench::clusterStart(bool ignitionOn) {
  if (!begin()) return false;

  setPeriods(50, 250);
  setFastUpdates(true);
  setSlowUpdates(true);
  setDefaults();
  ignition.set(ignitionOn);
  service.monitorRx(true);

  // Let the physical instrument cluster complete its factory ignition-on startup.
  // The delay is non-blocking: update() continues sending CAN frames during this period.
  powertrain.setSpeed(0);
  powertrain.setRpm(0);
  gauges.setCoolantTemperature(0);
  gaugePhase_ = GAUGE_BOOT_WAIT;
  gaugeNext_ = millis() + bootDelayMs_;
  return true;
}

bool BMWF30Bench::gaugeStart(uint16_t sweepStepMs) {
  if (!initialized_) return false;

  // Move speed and RPM to their maximum values and hold for 2 seconds.
  gaugeSweepMs_ = max((uint16_t)1, sweepStepMs);
  powertrain.setSpeed(260);
  powertrain.setRpm(7000);
  gaugePhase_ = GAUGE_PEAK_HOLD;
  gaugeNext_ = millis() + 2000UL;
  return true;
}

void BMWF30Bench::updateGaugeStart(unsigned long now) {
  if (gaugePhase_ == GAUGE_BOOT_WAIT && due(now, gaugeNext_)) {
    gaugeStart(gaugeSweepMs_);
    return;
  }

  if (gaugePhase_ == GAUGE_PEAK_HOLD && due(now, gaugeNext_)) {
    // Return speed and RPM needles to zero after the 2-second peak hold.
    powertrain.setSpeed(0);
    powertrain.setRpm(0);
    gaugePhase_ = GAUGE_ZERO_HOLD;
    gaugeNext_ = now + 2000UL;
    return;
  }

  if (gaugePhase_ == GAUGE_ZERO_HOLD && due(now, gaugeNext_)) {
    // Fuel-level prime: after power-up the cluster ignores the 0x349 level until it has
    // seen several changes. Toggle empty/full a few times, then 0x349 returns to fuel.percent().
    gaugePhase_ = GAUGE_FUEL_PRIME;
    fuelPrimeStep_ = 0;
    gaugeNext_ = now + FUEL_PRIME_STEP_MS;
    return;
  }

  if (gaugePhase_ == GAUGE_FUEL_PRIME && due(now, gaugeNext_)) {
    if (++fuelPrimeStep_ >= FUEL_PRIME_STEPS) gaugePhase_ = GAUGE_IDLE;   // startup complete
    else gaugeNext_ = now + FUEL_PRIME_STEP_MS;
  }
}

void BMWF30Bench::setFastUpdates(bool enabled) {
  if (fastEnabled_ == enabled) return;
  fastEnabled_ = enabled;
  if (enabled) nextFast_ = millis();
}

void BMWF30Bench::setSlowUpdates(bool enabled) {
  if (slowEnabled_ == enabled) return;
  slowEnabled_ = enabled;
  if (enabled) nextSlow_ = millis();
}

void BMWF30Bench::pushEvent(EventType type, uint16_t value, uint8_t index) {
  if (eventCount_ >= EVENT_QUEUE_SIZE) {
    eventTail_ = (uint8_t)((eventTail_ + 1) % EVENT_QUEUE_SIZE);
    --eventCount_;
  }
  eventQueue_[eventHead_].type = type;
  eventQueue_[eventHead_].value = value;
  eventQueue_[eventHead_].index = index;
  eventHead_ = (uint8_t)((eventHead_ + 1) % EVENT_QUEUE_SIZE);
  ++eventCount_;
}

bool BMWF30Bench::popEvent(Event &event) {
  if (!eventCount_) return false;
  event = eventQueue_[eventTail_];
  eventTail_ = (uint8_t)((eventTail_ + 1) % EVENT_QUEUE_SIZE);
  --eventCount_;
  return true;
}

bool BMWF30Bench::pollButton(Button &b, unsigned long now) {
  if (!b.enabled) return false;
  const bool raw = digitalRead(b.pin) == LOW;
  if (raw != b.raw) { b.raw = raw; b.lastChange = now; }
  if (raw != b.stable && now - b.lastChange >= b.debounce) {
    b.stable = raw;
    return b.stable;                    // true true only while pressed
  }
  return false;
}

void BMWF30Bench::attachMenuButton(uint8_t pin, uint16_t debounceMs) {
  pinMode(pin, INPUT_PULLUP);
  btnMenu_.pin = pin; btnMenu_.debounce = debounceMs;
  btnMenu_.raw = btnMenu_.stable = digitalRead(pin) == LOW;
  btnMenu_.lastChange = millis();
  btnMenu_.enabled = true;
}

// ------------------------------------------------------------------ Low-level helpers
uint8_t BMWF30Bench::crc8(const uint8_t *data, uint8_t len, uint8_t finalXor) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
  }
  return crc ^ finalXor;
}

void BMWF30Bench::sendFrame(uint16_t id, const uint8_t *data, uint8_t len) {
  if (!initialized_ || len > 8) return;
  struct can_frame f;
  f.can_id = id;
  f.can_dlc = len;
  for (uint8_t i = 0; i < 8; ++i) f.data[i] = (i < len) ? data[i] : 0;
  // Retry when MCP2515 TX buffers are full (up to approximately 3 ms).
  const unsigned long t0 = micros();
  MCP2515::ERROR rc;
  do {
    rc = can_.sendMessage(&f);
    if (rc != MCP2515::ERROR_ALLTXBUSY) break;
  } while (micros() - t0 < 3000);
  if (rc == MCP2515::ERROR_OK) ++txFrames_; else ++txErrors_;
}

void BMWF30Bench::sendCrcFrame(uint16_t id, uint8_t *raw, uint8_t rawLen, uint8_t finalXor) {
  uint8_t out[8];
  out[0] = crc8(raw, rawLen, finalXor);
  for (uint8_t i = 0; i < rawLen; ++i) out[i + 1] = raw[i];
  sendFrame(id, out, rawLen + 1);
}

void BMWF30Bench::sendCheckControl(uint16_t code, bool active) {
  // 0x5C0: 16-bit message code (byte 1 = low, byte 2 = high).
  const uint8_t d[8] = { 0x40, (uint8_t)code, (uint8_t)(code >> 8),
                         (uint8_t)(active ? 0x29 : 0x28), 0xFF, 0xFF, 0xFF, 0xFF };
  sendFrame(0x5C0, d, 8);
}

// ------------------------------------------------------------------ Main update loop
void BMWF30Bench::update() {
  if (!initialized_) return;
  const unsigned long now = millis();

  // Optional BC button (only when attachMenuButton() was called).
  if (pollButton(btnMenu_, now)) onBoardComputer.press();

  // End of the ignition cycle.
  if (ignition.offActive_ && due(now, ignition.offUntil_)) {
    ignition.offActive_ = false;
    pushEvent(EVENT_IGN_ON);
  }

  // Gauge startup sequence (does not block CAN processing).
  updateGaugeStart(now);

  // 1) Manual BC press/release has priority over the legacy timed button pulse.
  if (onBoardComputer.manualPressPending_ && due(now, onBoardComputer.next_)) {
    const uint8_t d[2] = { onBoardComputer.code_, onBoardComputer.byte1_ };
    sendFrame(0x1EE, d, 2);
    onBoardComputer.manualPressPending_ = false;
    onBoardComputer.next_ = now + onBoardComputer.gapMs_;
  } else if (onBoardComputer.manualPressed_ && due(now, onBoardComputer.next_)) {
    const uint8_t d[2] = { onBoardComputer.code_, onBoardComputer.byte1_ };
    sendFrame(0x1EE, d, 2);
    onBoardComputer.next_ = now + onBoardComputer.gapMs_;
  } else if (onBoardComputer.manualReleasePending_ && due(now, onBoardComputer.next_)) {
    const uint8_t d[2] = { 0x00, 0xFF };
    sendFrame(0x1EE, d, 2);
    onBoardComputer.manualReleasePending_ = false;
    onBoardComputer.active_ = false;
  } else if (onBoardComputer.active_ && due(now, onBoardComputer.next_)) {
    const bool pressed = onBoardComputer.step_ < onBoardComputer.pressSteps_;
    const uint8_t d[2] = { pressed ? onBoardComputer.code_ : (uint8_t)0x00, pressed ? onBoardComputer.byte1_ : (uint8_t)0xFF };
    sendFrame(0x1EE, d, 2);
    onBoardComputer.next_ += onBoardComputer.gapMs_;
    if (++onBoardComputer.step_ >= onBoardComputer.steps_) onBoardComputer.active_ = false;
  }

  // 2) Fast update tick.
  if (fastEnabled_ && due(now, nextFast_)) {
    nextFast_ += fastMs_;
    if ((long)(now - nextFast_) > 500) nextFast_ = now + fastMs_;   // Large scheduling delay: skip missed ticks instead of sending a burst.
    sendFastFrames();
    cnt_ = (cnt_ >= 13) ? 0 : cnt_ + 1;
    alive_ = (alive_ >= 253) ? 0 : alive_ + 1;
  }

  // 3) Slow update tick.
  if (slowEnabled_ && due(millis(), nextSlow_)) {
    nextSlow_ += slowMs_;
    if ((long)(millis() - nextSlow_) > 1000) nextSlow_ = millis() + slowMs_;
    sendSlowFrames();
  }

  // 4) Scanner.
  if (service.mode_ && !service.paused_ && due(millis(), service.next_)) {
    service.next_ += service.dwell_;
    service.apply(service.val_ >= service.to_ || service.val_ < service.from_ ? service.from_ : service.val_ + 1);
  }

  // 5) Date/time write timeout.
  if (clock.state_ && due(millis(), clock.deadline_)) clock.finish(3, 0);

  // 6) Receive frames from the instrument cluster (Check Control, clock, diagnostics).
  pollRx();

}

// ------------------------------------------------------------------ Fast CAN frames.
static uint8_t gearForRpm(uint8_t g) {
  if (g >= 1 && g <= 9) return g + 4;
  if (g == 11) return 2;   // R
  if (g == 12) return 1;   // N
  return 0;
}

static uint8_t gearByte3FD(uint8_t g) {
  if (g >= 1 && g <= 9) return 0x81;
  switch (g) { case 10: return 0x20; case 11: return 0x40; case 12: return 0x60; case 13: return 0x80; }
  return 0x00;
}

void BMWF30Bench::sendFastFrames() {
  const uint8_t c = cnt_ & 0x0F;
  const uint16_t speed = powertrain.speed_;

  // 0x12F ignition (0x8A = ON, 0x08 = OFF; OFF is also sent during the ignition cycle).
  { uint8_t r[7] = { (uint8_t)(0x80 | c), (uint8_t)(ignition.sentAsOn() ? 0x8A : 0x08),
                     0xDD, 0xF1, 0x01, 0x30, 0x06 };
    sendCrcFrame(0x12F, r, 7, 0x44); }

  // 0x21A lights (fast frame so the lamps follow quick toggles): bit1 highBeam, bit2 lowBeam, bit5 front fog, bit6 rear fog.
  { const uint8_t st = (uint8_t)((lights.highBeam_ << 1) | (lights.lowBeam_ << 2) |
                                 (lights.frontFogLights_ << 5) | (lights.rearFogLight_ << 6));
    const uint8_t d[3] = { st, 0xC0, 0xF7 };
    sendFrame(0x21A, d, 3); }

  // 0x349 fuel — CarCluster sendFuel (isCarMini=false): [hi, lo, hi, lo, 0]
  { uint8_t l = fuel.rawMode_ ? fuel.rawL_ : fuel.raw();
    uint8_t p = fuel.rawMode_ ? fuel.rawR_ : fuel.raw();
    if (gaugePhase_ == GAUGE_FUEL_PRIME)   // even steps = empty, odd steps = full
      l = p = Fuel::mapPercent((fuelPrimeStep_ & 1) ? 100 : 0, fuel.map_);
    const uint8_t d[5] = { 0x00, l, 0x00, p, 0x00 };
    sendFrame(0x349, d, 5); }

  // CC 586/585 are cleared every tick unless the scanner is testing them.
  if (warnings.clear586_) {
    if (!(service.mode_ == 1 && service.val_ == 586)) sendCheckControl(586, false);
    if (!(service.mode_ == 1 && service.val_ == 585)) sendCheckControl(585, false);
  }

  // 0x1A1 speed
  { const uint16_t v = (uint16_t)((float)speed * 64.01f);
    uint8_t r[4] = { (uint8_t)(0xC0 | c), (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(speed == 0 ? 0x81 : 0x91) };
    sendCrcFrame(0x1A1, r, 4, 0xA9); }

  // 0x0F3 engine RPM: 12 bits from bit 12 (byte 1 high nibble + byte 2), 10 rpm per bit.
  // +1 bit (10 rpm) after a CHARGE bars change makes the cluster redraw the bars.
  // Below 100 rpm the value is always a hard 0 without the nudge: a hybrid cluster switches between
  // "engine running" and "engine off / electric" on 0 <-> 10 rpm and the display flickers.
  { const uint16_t raw = (powertrain.rpm_ < 100) ? 0 : (uint16_t)(powertrain.rpm_ / 10) + (powertrain.nudge_ ? 1 : 0);
    uint8_t r[7] = { (uint8_t)(((raw & 0x0F) << 4) | c), (uint8_t)(raw >> 4),
                     0xC0, 0xF0, gearForRpm(powertrain.gear_), 0xFF, 0xFF };
    sendCrcFrame(0x0F3, r, 7, 0x7A); }

  // 0x3FD gear
  { uint8_t r[4] = { c, gearByte3FD(powertrain.gear_), 0xFC, 0xFF };
    sendCrcFrame(0x3FD, r, 4, 0xD6); }

  // 0x36E ABS/DSC — missing frame indicates a module fault
  if (!warnings.absFail_) {
    uint8_t r[4] = { (uint8_t)(0xF0 | c), 0xFE, 0xFF, 0x14 };
    sendCrcFrame(0x36E, r, 4, 0xD8);
  }

  // 0x0D7 alive
  { const uint8_t d[2] = { alive_, 0xFF }; sendFrame(0x0D7, d, 2); }

  // 0x2A7 EPS — missing frame indicates a steering-assist fault
  if (!warnings.epsFail_) {
    uint8_t r[4] = { (uint8_t)(0xF0 | c), 0xFE, 0xFF, 0x14 };
    sendCrcFrame(0x2A7, r, 4, 0x9E);
  }

  // 0x289 cruise control / speed limiter.
  // Byte 2: 0x22 = set-speed mark on the speedometer, 0x26 = mark + set-speed number on the display.
  // Byte 5: 0x80 = cruise control; limiter: 0xE0 = "LIMIT", 0x96 = flashing "LIMIT".
  // Bytes 6-7: set speed * 16, low 2 bits = mode (0 cruise, 2 limiter).
  if (powertrain.cruiseMode_ != CRUISE_OFF) {
    const bool number = powertrain.numberMs_ == 0xFFFF ||
                        (powertrain.numberMs_ && !due(millis(), powertrain.numberUntil_));
    const bool lim = powertrain.cruiseMode_ == CRUISE_LIMITER;
    const uint16_t s = (uint16_t)(((uint16_t)powertrain.cruiseKmh_ * 16) | (lim ? 2 : 0));
    const uint8_t symbol = lim ? (powertrain.limiterBlink_ ? 0x96 : 0xE0) : 0x80;
    uint8_t r[7] = { (uint8_t)(0xF0 | c), (uint8_t)(number ? 0x26 : 0x22), 0xE0, 0xE1, symbol,
                     (uint8_t)s, (uint8_t)(s >> 8) };
    sendCrcFrame(0x289, r, 7, 0x82);
  } else {
    uint8_t r[7] = { (uint8_t)(0xF0 | c), 0xE0, 0xE0, 0xE1, 0x00, 0xEC, 0x01 };
    sendCrcFrame(0x289, r, 7, 0x82);
  }

  // 0x308 hybrid eDrive mode (byte 3: 1 = MAX eDRIVE, 2 = SAVE).
  { const uint8_t d[8] = { 0, 0, 0, (uint8_t)powertrain.edrive_, 0, 0, 0, 0 };
    sendFrame(0x308, d, 8); }

  // 0x30B auto start-stop (byte 3: bit 0x02 = "A OFF" lamp, bit 0x04 = "ePower" message).
  { const uint8_t b = (uint8_t)((powertrain.startStopOff_ ? 0x02 : 0) | (powertrain.ePower_ ? 0x04 : 0));
    const uint8_t d[8] = { 0, 0, 0, b, 0, 0, 0, 0 };
    sendFrame(0x30B, d, 8); }

  // 0x3AD hybrid battery: byte 5 = level * 2 (0.5 %/bit), byte 2 low nibble = CHARGE bars
  // (0 none, 1-3 one, 4-6 two, 7-10 three). No CRC/counter; the cluster keeps the last value.
  { static const uint8_t BARS[4] = { 0, 2, 5, 8 };
    const uint8_t d[8] = { 0, 0, BARS[powertrain.bars_], 0, 0, (uint8_t)(powertrain.battery_ * 2), 0, 0 };
    sendFrame(0x3AD, d, 8); }

  // 0x3B4 charging state (byte 2, bits 0-1): 1 = charging - full charging screen (latched by the
  // cluster), 2 = plugged in - gauge only, fades out (used for 5 s to hide the screen), 0 = not
  // plugged in. Always sent: once the cluster has seen this frame, a missing frame or a plugged-in
  // state blocks the battery level / CHARGE bars and causes CC 586.
  { uint8_t state = 0x00;
    if (powertrain.chargeScreen_) state = 0x01;
    else if (powertrain.chargeHide_) {
      if (millis() - powertrain.chargeHideAt_ < 5000) state = 0x02;
      else powertrain.chargeHide_ = false;
    }
    const uint8_t d[8] = { 0, 0, state, 0, 0, 0, 0, 0 };
    sendFrame(0x3B4, d, 8); }

  // 0x36A high beam assistant (byte 0: bit 0x02 = FLA icon).
  { const uint8_t d[8] = { (uint8_t)(lights.fla_ ? 0x02 : 0x00), 0, 0, 0, 0, 0, 0, 0 };
    sendFrame(0x36A, d, 8); }

  // 0x19B / 0x297 safety systems.
  { uint8_t r[7] = { (uint8_t)(0x40 | c), 0x40, 0x55, 0xFD, 0xFF, 0xFF, 0xFF };
    sendCrcFrame(0x19B, r, 7, 0xFF); }
  // 0x297 seat belts: byte 2 driver, 3 passenger, 4 rear left, 5 rear right, 6 rear middle.
  // Rear seat values: 0xF1 = fastened (green), 0xF2 = unfastened (red), 0xF0 = no status.
  { uint8_t rl = 0xF0, rr = 0xF0, rm = 0xF0;
    if (!warnings.rearBeltHidden_) {
      rl = warnings.rearBelt_[0] ? 0xF1 : 0xF2;
      rm = warnings.rearBelt_[1] ? 0xF1 : 0xF2;
      rr = warnings.rearBelt_[2] ? 0xF1 : 0xF2;
    }
    uint8_t r[6] = { (uint8_t)(0xE0 | c), 0xF1, 0xF0, rl, rr, rm };
    sendCrcFrame(0x297, r, 6, 0x28); }

  // 0x368
  { const uint8_t d[8] = { 0x01, (uint8_t)(0xF0 | c), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    sendFrame(0x368, d, 8); }

  // 0x369 RDC/TPMS — bytes 1..3 (baseline; the RDC scanner can override one byte).
  { uint8_t r[4] = { (uint8_t)(0xF0 | c), RDC_BASE[0], RDC_BASE[1], RDC_BASE[2] };
    if (service.mode_ == 2) r[service.idx_] = (uint8_t)service.val_;
    sendCrcFrame(0x369, r, 4, 0xC5); }

  // 0x3F9 / 0x2C4 coolant temperature
  { const uint8_t t = gauges.coolant_;
    uint8_t r[7] = { (uint8_t)(0x10 | c), 0x82, 0x4E, 0x7E, (uint8_t)(t + 50), 0x05, 0x89 };
    sendCrcFrame(0x3F9, r, 7, 0xF1);
    // 0x2C4 byte 1 = injected-fuel counter (one step = 256 ul). The cluster works out the instant
    // consumption from how fast it grows and from the road speed (0x1A1), not from 0x2BB.
    // 1 l/100km = 10 ul/m, so ul/ms = (consumption_ / 10) * 10 * (km/h / 3.6) / 1000 * 1.3 and
    // counter steps/ms = consumption_ * km/h * 1.3 / 3600 / 256, i.e. one step per
    // 256 * 3600 / 1.3 = 708923 units of consumption_ * km/h * ms (integer math, no float).
    // 1.3 = correction measured on the bench (without it the needle shows about 75 % of the value).
    { const unsigned long now = millis();
      const unsigned long dt = now - fuelAt_;
      fuelAt_ = now;
      // Bench fit 2026-12-21: the cluster shows about (0.62 * flow - 1.0 l/h) / v_eff, where it uses
      // v_eff = 22 km/h up to 15 km/h, blends to the real speed by 30 km/h, and shows 0 below ~8 km/h.
      // So send (consumption * v_eff + 1.0 l/h) / 0.62. Flow unit = consumption_ * km/h = l/h * 1000.
      const uint16_t vEff = speed <= 15 ? 22 : speed >= 30 ? speed : (uint16_t)(22 + (speed - 15) * 8 / 15);
      const uint32_t flow = (uint32_t)powertrain.consumption_ * vEff;
      if (dt < 1000 && powertrain.consumption_ && speed) fuelSteps_ += (flow + 1000UL) * dt;   // max 260740*999
      while (fuelSteps_ >= 439532UL) { fuelSteps_ -= 439532UL; ++fuelCount_; } }   // 708923 * 0.62
    uint8_t r2[7] = { fuelCount_, 0xFF, 0x64, 0x64, 0x64, 0x01, 0xF1 };   // byte 2 = 0xFF as in tests/ClusterFuel
    sendCrcFrame(0x2C4, r2, 7, 0xB2); }

  // 0x36F parking brake
  { uint8_t r[4] = { (uint8_t)(0xF0 | c), 0x38, 0x00, (uint8_t)(powertrain.handbrake_ ? 0x15 : 0x14) };
    sendCrcFrame(0x36F, r, 4, 0x17); }

  // 0x2BB trip distance.
  if (powertrain.resetTrip_) { powertrain.resetTrip_ = false; dist_ = 0; }
  { uint8_t r[4] = { (uint8_t)(0xF0 | c), (uint8_t)dist_, (uint8_t)(dist_ >> 8), 0xF2 };
    sendCrcFrame(0x2BB, r, 4, 0xDE); }
  if (!powertrain.freezeTrip_) dist_ += (uint16_t)((float)speed * 2.9f);

  // 0x33B ACC
  { uint8_t r[5] = { (uint8_t)(0xF0 | (acc_ & 0x0F)), 0x5C, 0x70, 0x00, 0x00 };
    sendCrcFrame(0x33B, r, 5, 0x6B); }
  acc_ += 4;
  if (acc_ > 0x0E) acc_ -= 0x0F;
}

// ------------------------------------------------------------------ Slow CAN frames.
void BMWF30Bench::sendSlowFrames() {
  const uint8_t c = cnt_ & 0x0F;

  // 0x1F6 turn signals (both enabled = hazard lights).
  { const uint8_t b = (!lights.leftSignal_ && !lights.rightSignal_)
        ? 0x80 : (uint8_t)(0x81 | (lights.leftSignal_ << 4) | (lights.rightSignal_ << 5));
    const uint8_t d[2] = { b, 0xF0 };
    sendFrame(0x1F6, d, 2); }

  // 0x202 backlight
  { const uint8_t d[2] = { (uint8_t)map(lights.backlight_, 0, 100, 0, 253), 0xFF };
    sendFrame(0x202, d, 2); }

  // 0x291 language / units. Byte 1: Celsius + time format (bits 2-3: 1 = 12h, 2 = 24h, 0 = keep).
  // Byte 2 = 89: km, l/100km.
  { const uint8_t units = (uint8_t)(0x12 | ((uint8_t)clock.format_ << 2));
    const uint8_t d[8] = { gauges.lang_, units, 89, 0, 0, 0, 0, 0 };
    sendFrame(0x291, d, 8); }

  // 0x1EE BC idle state (when no button pulse is active).
  if (!onBoardComputer.manualPressed_ && !onBoardComputer.manualReleasePending_ && !onBoardComputer.active_) { const uint8_t d[2] = { 0x00, 0xFF }; sendFrame(0x1EE, d, 2); }

  // 0x3A7 drive mode
  { uint8_t r[6] = { (uint8_t)(0xF0 | c), 0x00, 0x00, (uint8_t)powertrain.mode_, 0x11, 0xC0 };
    sendCrcFrame(0x3A7, r, 6, 0x4A); }

  sendCheckControlFrames();
}

void BMWF30Bench::sendCheckControlFrames() {
  // Re-send every active warning and every explicitly cleared warning on each
  // slow update. This makes the requested state persistent on the physical cluster.
  uint8_t sent[Warnings::CC_MAX / 8] = {0};
  auto mark = [&](uint16_t code) { if (code < Warnings::CC_MAX) sent[code >> 3] |= (uint8_t)(1U << (code & 7)); };
  auto was  = [&](uint16_t code) { return code < Warnings::CC_MAX && (sent[code >> 3] & (uint8_t)(1U << (code & 7))) != 0; };

  if (service.mode_ == 1 && service.val_) {
    sendCheckControl(service.val_, true);
    mark(service.val_);
  }

  for (uint16_t code = 0; code < Warnings::CC_MAX; ++code) {
    if (warnings.isOn(code) && !was(code)) {
      sendCheckControl(code, true);
      mark(code);
    }
  }

  // Factory-clear codes are refreshed continuously while inactive.
  for (uint8_t i = 0; i < sizeof(ALWAYS_CLEAR); ++i) {
    const uint8_t code = pgm_read_byte(&ALWAYS_CLEAR[i]);
    if (!was(code) && !warnings.isOn(code)) {
      sendCheckControl(code, false);
      mark(code);
    }
  }

  // TPMS lamp (CC 336, lamp only): its state is sent on every slow tick.
  if (!was(CC::Tires::TPMS_LAMP)) {
    sendCheckControl(CC::Tires::TPMS_LAMP, warnings.tpmsLamp_);
    mark(CC::Tires::TPMS_LAMP);
  }

  // User-cleared codes remain queued and are re-sent on every slow tick.
  // They are removed from the queue automatically when the same code is enabled again.
  for (auto &e : warnings.off_) {
    if (e.ticks && !was(e.code) && !warnings.isOn(e.code)) {
      sendCheckControl(e.code, false);
      mark(e.code);
    }
  }
}

// ------------------------------------------------------------------ RX / statistics.
void BMWF30Bench::pollRx() {
  struct can_frame f;
  for (uint8_t n = 0; n < 8; ++n) {
    if (can_.readMessage(&f) != MCP2515::ERROR_OK) return;
    const uint16_t id = (uint16_t)(f.can_id & CAN_SFF_MASK);

    // Diagnostic answers from the cluster (0x686, extended address 0xF1 = tester).
    if (id == 0x686 && f.can_dlc >= 4 && f.data[0] == 0xF1 && clock.state_) {
      if (clock.state_ == 1 && (f.data[1] & 0xF0) == 0x30) {          // Flow Control
        sendFrame(0x6F1, clock.cf_, 8);
        clock.state_ = 2;
        clock.deadline_ = millis() + 1000;
      } else if (f.data[1] == 0x03 && f.data[2] == 0x6E && f.data[3] == 0xD1) {
        clock.finish(1, 0);                                            // positive response
      } else if (f.data[2] == 0x7F && f.data[3] == 0x2E && f.can_dlc >= 5) {
        if (f.data[4] == 0x78) clock.deadline_ = millis() + 3000;      // response pending
        else clock.finish(2, f.data[4]);
      }
      continue;
    }

    // 0x2F8 cluster date/time: hh mm ss DD (MM<<4|0x0F) YYlo YYhi flags.
    if (id == 0x2F8 && f.can_dlc >= 7) {
      clock.valid_ = f.data[0] < 24 && f.data[1] < 60;
      if (clock.valid_) {
        clock.h_ = f.data[0]; clock.mi_ = f.data[1]; clock.s_ = f.data[2];
        clock.d_ = f.data[3]; clock.mo_ = f.data[4] >> 4;
        clock.y_ = (uint16_t)(f.data[5] | ((uint16_t)f.data[6] << 8));
      }
      continue;
    }

    // 0x330 cluster fuel estimate: byte 3 ~ litres, bytes 6-7 range x16 (little-endian).
    if (id == 0x330 && f.can_dlc >= 8) {
      fuel.clusterLitres_ = f.data[3];
      fuel.clusterRange16_ = (uint16_t)(f.data[6] | ((uint16_t)f.data[7] << 8));
      fuel.clusterValid_ = true;
      continue;
    }

    if (!service.rx_) continue;
    if (id == 0x336 && f.can_dlc >= 3) {
      uint16_t code = f.data[1] | ((uint16_t)f.data[2] << 8);
      if (code == 0xFFFF) code = 0;
      if (code != service.lastCc_) {
        service.lastCc_ = code;
        if (code) pushEvent(EVENT_CC, code);
      }
    }
  }
}

