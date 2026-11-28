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

// Baseline RDC 0x369 frame without warning flags (bytes 1..3).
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
void BMWF30Bench::Powertrain::setSpeed(int kmh)     { speed_ = (uint16_t)constrain(kmh, 0, 260); }
void BMWF30Bench::Powertrain::setGear(Gear g)          { gear_ = g; }
void BMWF30Bench::Powertrain::setDriveMode(DriveMode m){ mode_ = m; }
void BMWF30Bench::Powertrain::setParkingBrake(bool on){ handbrake_ = on; }
void BMWF30Bench::Powertrain::setCruiseControl(bool on, uint8_t kmh) {
  cruiseOn_ = on;
  cruiseKmh_ = (uint8_t)constrain(kmh, 30, 210);
}
void BMWF30Bench::Powertrain::freezeTrip(bool on)      { freezeTrip_ = on; }
void BMWF30Bench::Powertrain::resetTrip()              { resetTrip_ = true; }

// =====================================================================================
//  Fuel
// =====================================================================================
uint8_t BMWF30Bench::Fuel::mapPercent(uint8_t pct, FuelMap m) {
  int p = constrain((int)pct, 0, 100);
  int raw;
  if (m == FUEL_MAP_STOCK) {           // CarCluster: 0->37, 50->18, 100->4
    raw = (p <= 50) ? interp(p, 0, 50, 37, 18) : interp(p, 50, 100, 18, 4);
  } else {                             // correction map: 0->37, 30->17, 100->3
    raw = (p <= 30) ? interp(p, 0, 30, 37, 17) : interp(p, 30, 100, 17, 3);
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
void BMWF30Bench::Warnings::set(uint8_t code, bool on) {
  const uint8_t byte_ = code >> 3, bit = 1 << (code & 7);
  if (on) {
    on_[byte_] |= bit;
    for (auto &e : off_) if (e.ticks && e.code == code) e.ticks = 0;
  } else {
    on_[byte_] &= (uint8_t)~bit;
    // Always queue an explicit OFF state. The physical cluster may still hold
    // a previously received warning even after Arduino has rebooted.
    queueOff(code);
  }
}

bool BMWF30Bench::Warnings::isOn(uint8_t code) const {
  return on_[code >> 3] & (1 << (code & 7));
}

void BMWF30Bench::Warnings::queueOff(uint8_t code) {
  for (auto &e : off_) if (e.ticks && e.code == code) { e.ticks = 255; return; }
  for (auto &e : off_) if (!e.ticks) { e.code = code; e.ticks = 255; return; }
  o_->sendCheckControl(code, false);   // If the queue is full, send the clear command immediately.
}

void BMWF30Bench::Warnings::clearAll() {
  for (uint16_t c = 0; c < 256; ++c) if (isOn((uint8_t)c)) set((uint8_t)c, false);
}

uint8_t BMWF30Bench::Warnings::activeCount() const {
  uint8_t n = 0;
  for (uint16_t c = 0; c < 256; ++c) if (isOn((uint8_t)c)) ++n;
  return n;
}

void BMWF30Bench::Warnings::printActive(Stream &s) const {
  bool first = true;
  for (uint16_t c = 0; c < 256; ++c) {
    if (!isOn((uint8_t)c)) continue;
    if (!first) s.print(' ');
    s.print(c);
    first = false;
  }
}


void BMWF30Bench::Warnings::setTpmsByte(uint8_t byteIndex, uint8_t value) {
  tpmsIdx_ = (uint8_t)constrain(byteIndex, 1, 3);
  tpmsVal_ = value;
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
BMWF30Bench::BMWF30Bench(MCP2515 &can, uint8_t csPin, CAN_SPEED speed, CAN_CLOCK clock)
  : fuel(this), warnings(this), onBoardComputer(this), service(this),
    can_(can), csPin_(csPin), canSpeed_(speed), canClock_(clock) {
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

  lights.setLowBeam(true);
  lights.setHighBeam(false);
  lights.setFrontFogLights(false);
  lights.setRearFogLight(false);
  lights.setTurnSignals(false, false);
  lights.setBacklight(80);

  gauges.setCoolantTemperature(90);
  gauges.setLanguage(LANGUAGE_ENGLISH);

  fuel.setAutoIgnitionCycle(false);
  fuel.setMap(FUEL_MAP_CORRECTION);
  fuel.setPercent(100);

  warnings.doors.closeAll();
  warnings.set(CC::SeatBelts::DRIVER, true);
  warnings.setAbsFault(false);
  warnings.setEpsFault(false);
  warnings.setTpmsLamp(false);
  warnings.setClearCode586(true);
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
  attachMenuButton(7);
  attachIndicatorButtons(5, 6);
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
    // No fuel calibration is performed. Startup is complete after the zero hold.
    gaugePhase_ = GAUGE_IDLE;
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

void BMWF30Bench::attachIndicatorButtons(uint8_t leftPin, uint8_t rightPin, uint16_t debounceMs) {
  pinMode(leftPin, INPUT_PULLUP);
  pinMode(rightPin, INPUT_PULLUP);
  btnLeft_.pin = leftPin;   btnLeft_.debounce = debounceMs;
  btnRight_.pin = rightPin; btnRight_.debounce = debounceMs;
  btnLeft_.raw = btnLeft_.stable = digitalRead(leftPin) == LOW;
  btnRight_.raw = btnRight_.stable = digitalRead(rightPin) == LOW;
  btnLeft_.lastChange = btnRight_.lastChange = millis();
  btnLeft_.enabled = btnRight_.enabled = true;
  lights.setTurnSignals(false, false);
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

  // Buttons: D7 = BC, D5/D6 = turn signals (toggle; activating one disables the other).
  if (pollButton(btnMenu_, now)) onBoardComputer.press();
  if (pollButton(btnLeft_, now)) {        // Left: pressing again turns it off.
    const bool onlyLeft = lights.left() && !lights.right();
    lights.setTurnSignals(!onlyLeft, false);
  }
  if (pollButton(btnRight_, now)) {       // Right: pressing again turns it off.
    const bool onlyRight = lights.right() && !lights.left();
    lights.setTurnSignals(false, !onlyRight);
  }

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

  // 5) Receive frames from the instrument cluster.
  if (service.rx_) pollRx();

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

  // 0x349 fuel — CarCluster sendFuel (isCarMini=false): [hi, lo, hi, lo, 0]
  { const uint8_t l = fuel.rawMode_ ? fuel.rawL_ : fuel.raw();
    const uint8_t p = fuel.rawMode_ ? fuel.rawR_ : fuel.raw();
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

  // 0x0F3 engine RPM
  { uint8_t r[7] = { (uint8_t)(0x60 | c), (uint8_t)map(powertrain.rpm_, 0, 7000, 0x00, 0x2B),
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

  // 0x289 cruise control
  if (powertrain.cruiseOn_) {
    const uint16_t s = (uint16_t)powertrain.cruiseKmh_ * 16;
    uint8_t r[7] = { (uint8_t)(0xF0 | c), 0x22, 0xE0, 0xE1, 0x80, (uint8_t)s, (uint8_t)(s >> 8) };
    sendCrcFrame(0x289, r, 7, 0x82);
  } else {
    uint8_t r[7] = { (uint8_t)(0xF0 | c), 0xE0, 0xE0, 0xE1, 0x00, 0xEC, 0x01 };
    sendCrcFrame(0x289, r, 7, 0x82);
  }

  // 0x19B / 0x297 safety systems.
  { uint8_t r[7] = { (uint8_t)(0x40 | c), 0x40, 0x55, 0xFD, 0xFF, 0xFF, 0xFF };
    sendCrcFrame(0x19B, r, 7, 0xFF); }
  { uint8_t r[6] = { (uint8_t)(0xE0 | c), 0xF1, 0xF0, 0xF2, 0xF2, 0xFE };
    sendCrcFrame(0x297, r, 6, 0x28); }

  // 0x368
  { const uint8_t d[8] = { 0x01, (uint8_t)(0xF0 | c), 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    sendFrame(0x368, d, 8); }

  // 0x369 RDC/TPMS — bytes 1..3 (TPMS lamp and RDC scanner).
  { uint8_t r[4] = { (uint8_t)(0xF0 | c), RDC_BASE[0], RDC_BASE[1], RDC_BASE[2] };
    if (warnings.tpmsLamp_) r[warnings.tpmsIdx_] = warnings.tpmsVal_;
    if (service.mode_ == 2) r[service.idx_] = (uint8_t)service.val_;
    sendCrcFrame(0x369, r, 4, 0xC5); }

  // 0x3F9 / 0x2C4 coolant temperature
  { const uint8_t t = gauges.coolant_;
    uint8_t r[7] = { (uint8_t)(0x10 | c), 0x82, 0x4E, 0x7E, (uint8_t)(t + 50), 0x05, 0x89 };
    sendCrcFrame(0x3F9, r, 7, 0xF1);
    uint8_t r2[7] = { 0x3E, t, 0x64, 0x64, 0x64, 0x01, 0xF1 };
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

  // 0x21A lights: bit1 highBeam, bit2 lowBeam, bit5 front fog, bit6 rear fog.
  { const uint8_t st = (uint8_t)((lights.highBeam_ << 1) | (lights.lowBeam_ << 2) |
                                 (lights.frontFogLights_ << 5) | (lights.rearFogLight_ << 6));
    const uint8_t d[3] = { st, 0xC0, 0xF7 };
    sendFrame(0x21A, d, 3); }

  // 0x1F6 turn signals (both enabled = hazard lights).
  { const uint8_t b = (!lights.leftSignal_ && !lights.rightSignal_)
        ? 0x80 : (uint8_t)(0x81 | (lights.leftSignal_ << 4) | (lights.rightSignal_ << 5));
    const uint8_t d[2] = { b, 0xF0 };
    sendFrame(0x1F6, d, 2); }

  // 0x202 backlight
  { const uint8_t d[2] = { (uint8_t)map(lights.backlight_, 0, 100, 0, 253), 0xFF };
    sendFrame(0x202, d, 2); }

  // 0x291 language / units (18 = Polish, 18 = Celsius, 89 = km).
  { const uint8_t d[8] = { gauges.lang_, 18, 89, 0, 0, 0, 0, 0 };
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
  uint8_t sent[32] = {0};
  auto mark = [&](uint8_t code) { sent[code >> 3] |= (uint8_t)(1U << (code & 7)); };
  auto was  = [&](uint8_t code) { return (sent[code >> 3] & (uint8_t)(1U << (code & 7))) != 0; };

  if (service.mode_ == 1 && service.val_) {
    sendCheckControl(service.val_, true);
    if (service.val_ < 256) mark((uint8_t)service.val_);
  }

  for (uint16_t code = 0; code < 256; ++code) {
    if (warnings.isOn((uint8_t)code) && !was((uint8_t)code)) {
      sendCheckControl(code, true);
      mark((uint8_t)code);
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
    if (f.can_id == 0x336 && f.can_dlc >= 3) {
      uint16_t code = f.data[1] | ((uint16_t)f.data[2] << 8);
      if (code == 0xFFFF) code = 0;
      if (code != service.lastCc_) {
        service.lastCc_ = code;
        if (code) pushEvent(EVENT_CC, code);
      }
    }
  }
}

