#ifndef BMWF30_BENCH_H
#define BMWF30_BENCH_H
/*
  BMW F30 6WA instrument-cluster bench library for Arduino Nano.
  The library owns CAN frames, CRC, update intervals, gauge sequencing,
  Check Control messages, and hardware-button handling.

  Hardware: Arduino Nano + MCP2515, CS on D10, CAN at 500 kbit/s.
  No buttons are needed. Optional BC/menu button: attachMenuButton(pin),
  wired from the pin to GND (INPUT_PULLUP).

  Public modules: ignition, powertrain, lights, gauges, fuel, warnings,
  onBoardComputer, clock, and service.
*/

#include <Arduino.h>
#include <mcp2515.h>

// =====================================================================================
//  CHECK CONTROL MESSAGE CATALOG (verified on a 6WA cluster using the scanner)
// =====================================================================================
namespace CC {
  namespace Doors {
    constexpr uint8_t FRONT_LEFT  = 15;
    constexpr uint8_t FRONT_RIGHT = 14;
    constexpr uint8_t REAR_LEFT     = 16;
    constexpr uint8_t REAR_RIGHT    = 17;
    constexpr uint8_t HOOD          = 18;
    constexpr uint8_t TRUNK       = 19;
    constexpr uint8_t FUEL_DOOR   = 32;   // close the fuel filler flap
    constexpr uint8_t FRONT_WINDOW = 225;  // front window unlocked
  }
  namespace Engine {
    constexpr uint8_t CHECK_ENGINE    = 34;
    constexpr uint8_t POWERTRAIN_FAULT   = 170;
    constexpr uint8_t STARTER      = 21;
    constexpr uint8_t GLOW_PLUGS   = 25;  // preheating — wait
    constexpr uint8_t OVERHEATING     = 39;  // red
    constexpr uint8_t OIL_PRESSURE = 212; // red
    constexpr uint8_t LOW_OIL_LEVEL    = 27;  // red
    constexpr uint8_t ADD_OIL     = 28;  // yellow
  }
  namespace Starting {
    constexpr uint8_t PRESS_BRAKE       = 40;
    constexpr uint8_t RESTART_REQUIRED         = 206;
    constexpr uint8_t KEY_NOT_RECOGNIZED = 38;
    constexpr uint8_t KEY_AT_STEERING_COLUMN    = 217;
    constexpr uint8_t KEY_LEFT_IN_VEHICLE   = 209;
    constexpr uint8_t STEERING_LOCK_FAULT    = 186;
    constexpr uint16_t IGNITION_ON           = 335; // yellow "ignition on" message
  }
  namespace Transmission {
    constexpr uint8_t PRESS_BRAKE_TO_SHIFT = 250;
    constexpr uint8_t SELECT_PARK_ONLY_WHEN_STOPPED     = 174;
    constexpr uint8_t DRIVE_CAREFULLY       = 173;
    constexpr uint8_t GEAR_INDICATOR_WARNING       = 185;
    constexpr uint8_t HIGH_TEMPERATURE          = 103;
    constexpr uint8_t VERY_HIGH_TEMPERATURE   = 104;
    constexpr uint8_t CLUTCH_TEMPERATURE        = 105;
  }
  namespace Brakes {
    constexpr uint8_t ABS                    = 42;  // + parking brake warning
    constexpr uint8_t DSC                    = 215;
    constexpr uint8_t DSC_OFF                = 36;
    constexpr uint8_t PARKING_BRAKE_YELLOW        = 24;
    constexpr uint8_t PARKING_BRAKE_FAULT_YELLOW   = 240;
    constexpr uint8_t PARKING_BRAKE_RED     = 71;
    constexpr uint8_t PARKING_BRAKE_FAULT_P       = 210;
    constexpr uint8_t AUTO_HOLD              = 201; // red
    constexpr uint8_t ROLL_AWAY_WARNING_YELLOW        = 175;
    constexpr uint8_t ROLL_AWAY_WARNING_RED     = 203;
  }
  namespace Steering {
    constexpr uint8_t STEERING_ASSIST       = 70;  // increased steering effort
    constexpr uint8_t CHASSIS_FAULT_YELLOW    = 10;
    constexpr uint8_t CHASSIS_FAULT_RED = 11;
  }
  namespace Tires {
    constexpr uint8_t FRONT_LEFT  = 139;
    constexpr uint8_t FRONT_RIGHT = 143;
    constexpr uint8_t REAR_LEFT     = 141; // unconfirmed
    constexpr uint8_t REAR_RIGHT    = 140;
    constexpr uint8_t ALL_TIRES      = 147;
    constexpr uint8_t TPMS_FAULT     = 149;
    constexpr uint8_t TPMS_RESET      = 192;
    constexpr uint16_t TPMS_LAMP      = 336; // TPMS indicator lamp only, no text (use setTpmsLamp)
  }
  namespace Speed {
    constexpr uint8_t SPEED_LIMITER_RED = 2;
    constexpr uint8_t SPEED_LIMITER_YELLOW    = 3;
    constexpr uint8_t SPEED_EXCEEDED        = 78;
    constexpr uint8_t CRUISE_CONTROL             = 85;
  }
  namespace FrontLights {
    constexpr uint8_t LEFT_LOW_BEAM   = 120;
    constexpr uint8_t RIGHT_LOW_BEAM  = 121;
    constexpr uint8_t LEFT_HIGH_BEAM   = 128;
    constexpr uint8_t RIGHT_HIGH_BEAM  = 130;
    constexpr uint8_t POSITION_LIGHTS      = 131;
    constexpr uint8_t FOG_LIGHTS = 126;
    constexpr uint8_t LEFT_TURN_SIGNAL  = 122;
    constexpr uint8_t RIGHT_TURN_SIGNAL = 119;
  }
  namespace RearLights {
    constexpr uint8_t LEFT_TAIL_LIGHT         = 123;
    constexpr uint8_t RIGHT_TAIL_LIGHT        = 118;
    constexpr uint8_t LEFT_BRAKE_LIGHT          = 136;
    constexpr uint8_t RIGHT_BRAKE_LIGHT         = 134;
    constexpr uint8_t BRAKE_LIGHT_CONTROL_FAULT    = 148;
    constexpr uint8_t LEFT_TURN_SIGNAL      = 116;
    constexpr uint8_t RIGHT_TURN_SIGNAL     = 125;
    constexpr uint8_t REVERSE_LIGHT            = 115;
    constexpr uint8_t FOG_LIGHTS     = 114;
    constexpr uint8_t POSITION_LIGHTS_ON = 113; // information
  }
  namespace Trailer {
    constexpr uint8_t TOW_BAR_ELECTRICAL            = 75;
    constexpr uint8_t REAR          = 4;
    constexpr uint8_t TURN_SIGNALS = 6;
    constexpr uint8_t STOP           = 8;
    constexpr uint8_t FOG_LIGHTS = 9;
    constexpr uint8_t REVERSE_LIGHT        = 90;
  }
  namespace SeatBelts {
    constexpr uint8_t DRIVER    = 77;
    constexpr uint8_t FASTEN_SEAT_BELTS = 91;
    constexpr uint8_t PASSENGER     = 109;
    constexpr uint8_t REAR         = 94;
    constexpr uint8_t PASSIVE_SAFETY      = 97;
    constexpr uint8_t AIRBAG    = 181;
  }
  namespace Electrical {
    constexpr uint8_t CHARGING_FAULT              = 213;
    constexpr uint8_t BATTERY_DISCHARGED = 229;
    constexpr uint8_t ELECTRICAL_SYSTEM_FAULT             = 223;
    constexpr uint8_t HIGH_VOLTAGE_INSULATION_FAULT            = 224;
    constexpr uint8_t COMMUNICATION_FAULT            = 233;
  }
  namespace Service {
    constexpr uint8_t SERVICE_DUE    = 41;
    constexpr uint8_t WIPER_FAULT = 183;
    constexpr uint8_t PARKING_ASSIST  = 195;
  }
  namespace Special {
    constexpr uint8_t ARMORED_DOOR   = 150;
    constexpr uint8_t EMERGENCY_EXIT_FAULT = 193;
    constexpr uint8_t FIRE_SUPPRESSION_FAULT         = 226;
    constexpr uint8_t GAS_ALARM     = 221;
    constexpr uint8_t SAFETY_SYSTEMS_FAULT = 232;
    constexpr uint8_t PANIC_ALARM_FAULT   = 234;
    constexpr uint8_t LIGHTING_FAULT      = 231;
  }
}

class BMWF30Bench {
public:
  enum Gear : uint8_t {
    GEAR_NONE = 0,
    GEAR_M1 = 1, GEAR_M2, GEAR_M3, GEAR_M4, GEAR_M5, GEAR_M6, GEAR_M7, GEAR_M8, GEAR_M9,
    GEAR_P = 10, GEAR_R = 11, GEAR_N = 12, GEAR_D = 13
  };
  enum DriveMode : uint8_t {
    DRIVE_TRACTION = 1, DRIVE_COMFORT = 2, DRIVE_SPORT = 4,
    DRIVE_SPORT_PLUS = 5, DRIVE_DSC_OFF = 6, DRIVE_ECO_PRO = 7
  };
  enum Door : uint8_t {
    DOOR_FRONT_RIGHT = 0, DOOR_FRONT_LEFT, DOOR_REAR_LEFT, DOOR_REAR_RIGHT,
    DOOR_HOOD, DOOR_TRUNK, DOOR_COUNT
  };
  enum FuelMap : uint8_t { FUEL_MAP_CORRECTION = 0, FUEL_MAP_STOCK = 1 };
  enum Language : uint8_t { LANGUAGE_GERMAN = 1, LANGUAGE_ENGLISH = 2, LANGUAGE_POLISH = 18 };
  // Cruise control display (0x289).
  enum CruiseMode : uint8_t { CRUISE_OFF = 0, CRUISE_ON = 1, CRUISE_LIMITER = 2 };
  // Hybrid (330e) eDrive mode shown by the cluster (0x308 byte 3).
  enum EDriveMode : uint8_t { EDRIVE_AUTO = 0, EDRIVE_MAX = 1, EDRIVE_SAVE = 2 };
  // Clock format requested from the cluster (0x291 byte 1, bits 2-3).
  enum TimeFormat : uint8_t { TIME_FORMAT_KEEP = 0, TIME_FORMAT_12H = 1, TIME_FORMAT_24H = 2 };

  // ---------------------------------------------------------------- Ignition
  class Ignition {
  public:
    void set(bool on);
    bool on() const { return on_; }
    bool cycleActive() const { return offActive_; }
    // ignition OFF for the specified duration, then automatically ON (e.g. after refueling)
    void cycle(uint16_t ms = 3000);
    bool sentAsOn() const;
  private:
    friend class BMWF30Bench;
    bool on_ = true;
    unsigned long offUntil_ = 0;
    bool offActive_ = false;
  };

  // ---------------------------------------------------------------- Powertrain
  class Powertrain {
  public:
    void setRpm(int rpm);
    void setSpeed(int kmh);
    void setGear(Gear g);
    void setDriveMode(DriveMode m);
    void setParkingBrake(bool on);
    void setCruiseControl(bool on, uint8_t kmh = 80);
    // Speed limiter: the cluster shows "LIMIT" and the set speed; blink = flashing LIMIT.
    void setSpeedLimiter(bool on, uint8_t kmh = 50, bool blink = false);
    // How long the set-speed number stays on the display after a change
    // (0 = only the mark on the speedometer, 0xFFFF = always). Default 3000 ms.
    void setSetSpeedDisplayTime(uint16_t ms) { numberMs_ = ms; touchCruise(); }
    // Hybrid / start-stop indicators.
    void setEDriveMode(EDriveMode m) { edrive_ = m; }
    void setStartStopOff(bool on) { startStopOff_ = on; }     // "A OFF" lamp (auto start-stop deactivated)
    void setEPowerMessage(bool on) { ePower_ = on; }          // "ePower" message
    // Hybrid high-voltage battery (330e, frame 0x3AD): level in the on-board computer (0..100 %)
    // and the CHARGE bars of the power meter (0..3).
    void setBatteryLevel(uint8_t percent) { battery_ = percent > 100 ? 100 : percent; }
    void setChargeBars(uint8_t bars);
    // The cluster refreshes the CHARGE bars only when the RPM value changes. When enabled (default),
    // every bars change shifts the RPM by 10 rpm (barely visible) to force a refresh. Disable it
    // when the RPM changes anyway (e.g. driven by a game/simulator) to keep the needle perfectly still.
    // Below 100 rpm no nudge is applied (RPM stays a hard 0), so the bars refresh only above 100 rpm.
    void setChargeBarsRpmNudge(bool on) { barsNudge_ = on; if (!on) nudge_ = false; }
    // Charging screen (330e, frame 0x3B4): true = full charging screen (date, time, plug icon,
    // charge gauge). The cluster latches the screen, so false sends "hide" for 5 s (the gauge is
    // shown briefly and fades out), then "not plugged in". The frame is sent all the time: while it
    // reports a plugged-in car (or is missing) the cluster blocks the driving displays (battery
    // level, CHARGE bars) and shows CC 586. Default false (not plugged in).
    void setChargingScreen(bool on);
    // Instant fuel consumption needle (small l/100km gauge on the rev counter), 0..99.9 l/100km.
    // The cluster works it out from the injected-fuel counter (0x2C4) and the road speed, so the
    // needle shows the value only while the speed is above 0. On the 330e cluster the gauge is
    // shown in SPORT mode. Default 0.
    void setFuelConsumption(float litersPer100km);
    void freezeTrip(bool on);
    void resetTrip();
    float fuelConsumption() const { return consumption_ * 0.1f; }
    uint16_t rpm() const { return rpm_; }
    uint16_t speed() const { return speed_; }
    Gear gear() const { return gear_; }
    DriveMode driveMode() const { return mode_; }
    bool parkingBrake() const { return handbrake_; }
    bool cruiseControl() const { return cruiseMode_ == CRUISE_ON; }
    bool speedLimiter() const { return cruiseMode_ == CRUISE_LIMITER; }
    bool speedLimiterBlink() const { return limiterBlink_; }
    CruiseMode cruiseMode() const { return cruiseMode_; }
    uint8_t cruiseSpeed() const { return cruiseKmh_; }
    uint16_t setSpeedDisplayTime() const { return numberMs_; }
    EDriveMode eDriveMode() const { return edrive_; }
    bool startStopOff() const { return startStopOff_; }
    bool ePowerMessage() const { return ePower_; }
    uint8_t batteryLevel() const { return battery_; }
    uint8_t chargeBars() const { return bars_; }
    bool chargeBarsRpmNudge() const { return barsNudge_; }
    bool chargingScreen() const { return chargeScreen_; }
    bool tripFrozen() const { return freezeTrip_; }
  private:
    friend class BMWF30Bench;
    uint16_t rpm_ = 3000;
    uint16_t speed_ = 0;
    Gear gear_ = GEAR_D;
    DriveMode mode_ = DRIVE_COMFORT;
    bool handbrake_ = false;
    CruiseMode cruiseMode_ = CRUISE_OFF;
    bool limiterBlink_ = false;
    uint8_t cruiseKmh_ = 80;
    uint16_t numberMs_ = 3000;
    unsigned long numberUntil_ = 0;
    EDriveMode edrive_ = EDRIVE_AUTO;
    bool startStopOff_ = false, ePower_ = false;
    uint8_t battery_ = 80, bars_ = 0;
    bool barsNudge_ = true, nudge_ = false;
    bool chargeScreen_ = false, chargeHide_ = false;
    unsigned long chargeHideAt_ = 0;
    void touchCruise() { numberUntil_ = millis() + numberMs_; }
    bool freezeTrip_ = false;
    bool resetTrip_ = false;
    uint16_t consumption_ = 0;   // 0.1 l/100km
  };

  // ---------------------------------------------------------------- Lights
  class Lights {
  public:
    void setLowBeam(bool on)          { lowBeam_ = on; }
    void setHighBeam(bool on)          { highBeam_ = on; }
    void setFrontFogLights(bool on) { frontFogLights_ = on; }
    void setRearFogLight(bool on)   { rearFogLight_ = on; }
    void setTurnSignals(bool left, bool right) { leftSignal_ = left; rightSignal_ = right; }
    void setHazardLights(bool on)         { leftSignal_ = on; rightSignal_ = on; }
    void setLeftTurnSignal(bool on) { leftSignal_ = on; }
    void setRightTurnSignal(bool on) { rightSignal_ = on; }
    void setBacklight(int pct)    { backlight_ = (uint8_t)constrain(pct, 0, 100); }
    void setHighBeamAssistant(bool on) { fla_ = on; }   // "auto high beam" (FLA) icon, 0x36A
    bool highBeamAssistant() const { return fla_; }
    bool left() const { return leftSignal_; }
    bool right() const { return rightSignal_; }
    bool lowBeam() const { return lowBeam_; }
    bool highBeam() const { return highBeam_; }
    bool frontFogLights() const { return frontFogLights_; }
    bool rearFogLight() const { return rearFogLight_; }
    uint8_t backlight() const { return backlight_; }
  private:
    friend class BMWF30Bench;
    bool lowBeam_ = true, highBeam_ = false, frontFogLights_ = false, rearFogLight_ = false;
    bool leftSignal_ = false, rightSignal_ = false;
    uint8_t backlight_ = 80;
    bool fla_ = false;
  };

  // ---------------------------------------------------------------- Gauges
  class Gauges {
  public:
    void setCoolantTemperature(int c) { coolant_ = (uint8_t)constrain(c, 0, 200); }
    void setLanguage(Language l)       { lang_ = l; }
    uint8_t coolantTemperature() const { return coolant_; }
    Language language() const { return (Language)lang_; }
  private:
    friend class BMWF30Bench;
    uint8_t coolant_ = 90;
    uint8_t lang_ = LANGUAGE_ENGLISH;
  };

  // ---------------------------------------------------------------- Fuel
  class Fuel {
  public:
    explicit Fuel(BMWF30Bench *o) : o_(o) {}
    void setPercent(int pct);              // using the active fuel map
    void setMap(FuelMap m);
    void setRaw(uint8_t left, uint8_t right); // manual RAW calibration
    void usePercentMode();
    void setAutoIgnitionCycle(bool on) { autoIgnitionCycle_ = on; } // after each change: stop vehicle and cycle ignition
    void quickUpdate();             // set speed to 0 and turn ignition OFF for 3 s
    uint8_t percent() const { return pct_; }
    uint8_t raw() const;                   // RAW value sent in CAN frame 0x349
    bool rawMode() const { return rawMode_; }
    bool autoIgnitionCycle() const { return autoIgnitionCycle_; }
    FuelMap map() const { return map_; }
    uint8_t rawLeft() const { return rawL_; }
    uint8_t rawRight() const { return rawR_; }
    static uint8_t mapPercent(uint8_t pct, FuelMap m);
    // The cluster's own fuel estimate, read from its 0x330 broadcast (sent every few seconds).
    // It fuses the 0x349 level with the 0x2C4 consumption counter, so it can differ from percent().
    bool clusterDataValid() const { return clusterValid_; }
    uint8_t clusterLitres() const { return clusterLitres_; }     // 0x330 byte 3
    uint16_t clusterRangeKm() const { return clusterRange16_ >> 4; } // 0x330 bytes 6-7 / 16
  private:
    friend class BMWF30Bench;
    BMWF30Bench *o_;
    bool clusterValid_ = false;
    uint8_t clusterLitres_ = 0;
    uint16_t clusterRange16_ = 0;
    uint8_t pct_ = 100;
    FuelMap map_ = FUEL_MAP_STOCK;
    bool rawMode_ = false;
    uint8_t rawL_ = 18, rawR_ = 18;
    bool autoIgnitionCycle_ = false;
  };

  // ---------------------------------------------------------------- Warnings Check Control
  // Each warning method accepts only true/false. Numeric Check Control codes stay inside the library.
  class Warnings {
  public:
    class Doors {
    public:
      explicit Doors(Warnings *k) : k_(k) {}
      void open(Door d, bool open);
      void all(bool isOpen);          // all four doors
      void setAllOpenings(bool isOpen);  // all four doors + hood + trunk
      void closeAll() { setAllOpenings(false); }
      void leftFront(bool on) { k_->set(CC::Doors::FRONT_LEFT, on); }
      void rightFront(bool on) { k_->set(CC::Doors::FRONT_RIGHT, on); }
      void leftRear(bool on) { k_->set(CC::Doors::REAR_LEFT, on); }
      void rightRear(bool on) { k_->set(CC::Doors::REAR_RIGHT, on); }
      void hood(bool on) { k_->set(CC::Doors::HOOD, on); }
      void trunk(bool on) { k_->set(CC::Doors::TRUNK, on); }
      void fuelDoor(bool on) { k_->set(CC::Doors::FUEL_DOOR, on); }
      void frontWindow(bool on) { k_->set(CC::Doors::FRONT_WINDOW, on); }
    private:
      Warnings *k_;
    };

    class Engine {
    public:
      explicit Engine(Warnings *k) : k_(k) {}
      void checkEngine(bool on) { k_->set(CC::Engine::CHECK_ENGINE, on); }
      void powertrainFault(bool on) { k_->set(CC::Engine::POWERTRAIN_FAULT, on); }
      void starter(bool on) { k_->set(CC::Engine::STARTER, on); }
      void glowPlugs(bool on) { k_->set(CC::Engine::GLOW_PLUGS, on); }
      void overheating(bool on) { k_->set(CC::Engine::OVERHEATING, on); }
      void oilPressure(bool on) { k_->set(CC::Engine::OIL_PRESSURE, on); }
      void lowOilLevel(bool on) { k_->set(CC::Engine::LOW_OIL_LEVEL, on); }
      void addOil(bool on) { k_->set(CC::Engine::ADD_OIL, on); }
    private:
      Warnings *k_;
    };

    class Starting {
    public:
      explicit Starting(Warnings *k) : k_(k) {}
      void pressBrake(bool on) { k_->set(CC::Starting::PRESS_BRAKE, on); }
      void restartRequired(bool on) { k_->set(CC::Starting::RESTART_REQUIRED, on); }
      void keyNotRecognized(bool on) { k_->set(CC::Starting::KEY_NOT_RECOGNIZED, on); }
      void keyAtSteeringColumn(bool on) { k_->set(CC::Starting::KEY_AT_STEERING_COLUMN, on); }
      void keyLeftInVehicle(bool on) { k_->set(CC::Starting::KEY_LEFT_IN_VEHICLE, on); }
      void steeringLockFault(bool on) { k_->set(CC::Starting::STEERING_LOCK_FAULT, on); }
      void ignitionOn(bool on) { k_->set(CC::Starting::IGNITION_ON, on); }
    private:
      Warnings *k_;
    };

    class Transmission {
    public:
      explicit Transmission(Warnings *k) : k_(k) {}
      void pressBrakeToShift(bool on) { k_->set(CC::Transmission::PRESS_BRAKE_TO_SHIFT, on); }
      void selectParkOnlyWhenStopped(bool on) { k_->set(CC::Transmission::SELECT_PARK_ONLY_WHEN_STOPPED, on); }
      void driveCarefully(bool on) { k_->set(CC::Transmission::DRIVE_CAREFULLY, on); }
      void gearIndicatorWarning(bool on) { k_->set(CC::Transmission::GEAR_INDICATOR_WARNING, on); }
      void highTransmissionTemperature(bool on) { k_->set(CC::Transmission::HIGH_TEMPERATURE, on); }
      void veryHighTransmissionTemperature(bool on) { k_->set(CC::Transmission::VERY_HIGH_TEMPERATURE, on); }
      void clutchTemperature(bool on) { k_->set(CC::Transmission::CLUTCH_TEMPERATURE, on); }
    private:
      Warnings *k_;
    };

    class Brakes {
    public:
      explicit Brakes(Warnings *k) : k_(k) {}
      void absWarning(bool on) { k_->set(CC::Brakes::ABS, on); }
      void dsc(bool on) { k_->set(CC::Brakes::DSC, on); }
      void dscOff(bool on) { k_->set(CC::Brakes::DSC_OFF, on); }
      void parkingBrakeYellow(bool on) { k_->set(CC::Brakes::PARKING_BRAKE_YELLOW, on); }
      void parkingBrakeFaultYellow(bool on) { k_->set(CC::Brakes::PARKING_BRAKE_FAULT_YELLOW, on); }
      void parkingBrakeRed(bool on) { k_->set(CC::Brakes::PARKING_BRAKE_RED, on); }
      void parkingBrakeFaultP(bool on) { k_->set(CC::Brakes::PARKING_BRAKE_FAULT_P, on); }
      void autoHold(bool on) { k_->set(CC::Brakes::AUTO_HOLD, on); }
      void rollAwayWarningYellow(bool on) { k_->set(CC::Brakes::ROLL_AWAY_WARNING_YELLOW, on); }
      void rollAwayWarningRed(bool on) { k_->set(CC::Brakes::ROLL_AWAY_WARNING_RED, on); }
    private:
      Warnings *k_;
    };

    class Steering {
    public:
      explicit Steering(Warnings *k) : k_(k) {}
      void steeringAssist(bool on) { k_->set(CC::Steering::STEERING_ASSIST, on); }
      void chassisFaultYellow(bool on) { k_->set(CC::Steering::CHASSIS_FAULT_YELLOW, on); }
      void chassisFaultRed(bool on) { k_->set(CC::Steering::CHASSIS_FAULT_RED, on); }
    private:
      Warnings *k_;
    };

    class Tires {
    public:
      explicit Tires(Warnings *k) : k_(k) {}
      void pressureLossFrontLeft(bool on) { k_->set(CC::Tires::FRONT_LEFT, on); }
      void pressureLossFrontRight(bool on) { k_->set(CC::Tires::FRONT_RIGHT, on); }
      void pressureLossRearLeft(bool on) { k_->set(CC::Tires::REAR_LEFT, on); }
      void pressureLossRearRight(bool on) { k_->set(CC::Tires::REAR_RIGHT, on); }
      void pressureLossAllTires(bool on) { k_->set(CC::Tires::ALL_TIRES, on); }
      void tpmsFault(bool on) { k_->set(CC::Tires::TPMS_FAULT, on); }
      void tpmsReset(bool on) { k_->set(CC::Tires::TPMS_RESET, on); }
    private:
      Warnings *k_;
    };

    class Speed {
    public:
      explicit Speed(Warnings *k) : k_(k) {}
      void speedLimiterRed(bool on) { k_->set(CC::Speed::SPEED_LIMITER_RED, on); }
      void speedLimiterYellow(bool on) { k_->set(CC::Speed::SPEED_LIMITER_YELLOW, on); }
      void speedExceeded(bool on) { k_->set(CC::Speed::SPEED_EXCEEDED, on); }
      void cruiseControl(bool on) { k_->set(CC::Speed::CRUISE_CONTROL, on); }
    private:
      Warnings *k_;
    };

    class FrontLights {
    public:
      explicit FrontLights(Warnings *k) : k_(k) {}
      void leftLowBeam(bool on) { k_->set(CC::FrontLights::LEFT_LOW_BEAM, on); }
      void rightLowBeam(bool on) { k_->set(CC::FrontLights::RIGHT_LOW_BEAM, on); }
      void leftHighBeam(bool on) { k_->set(CC::FrontLights::LEFT_HIGH_BEAM, on); }
      void rightHighBeam(bool on) { k_->set(CC::FrontLights::RIGHT_HIGH_BEAM, on); }
      void positionLights(bool on) { k_->set(CC::FrontLights::POSITION_LIGHTS, on); }
      void fogLights(bool on) { k_->set(CC::FrontLights::FOG_LIGHTS, on); }
      void leftTurnSignal(bool on) { k_->set(CC::FrontLights::LEFT_TURN_SIGNAL, on); }
      void rightTurnSignal(bool on) { k_->set(CC::FrontLights::RIGHT_TURN_SIGNAL, on); }
    private:
      Warnings *k_;
    };

    class RearLights {
    public:
      explicit RearLights(Warnings *k) : k_(k) {}
      void leftTailLight(bool on) { k_->set(CC::RearLights::LEFT_TAIL_LIGHT, on); }
      void rightTailLight(bool on) { k_->set(CC::RearLights::RIGHT_TAIL_LIGHT, on); }
      void leftBrakeLight(bool on) { k_->set(CC::RearLights::LEFT_BRAKE_LIGHT, on); }
      void rightBrakeLight(bool on) { k_->set(CC::RearLights::RIGHT_BRAKE_LIGHT, on); }
      void brakeLightControlFault(bool on) { k_->set(CC::RearLights::BRAKE_LIGHT_CONTROL_FAULT, on); }
      void leftTurnSignal(bool on) { k_->set(CC::RearLights::LEFT_TURN_SIGNAL, on); }
      void rightTurnSignal(bool on) { k_->set(CC::RearLights::RIGHT_TURN_SIGNAL, on); }
      void reverseLight(bool on) { k_->set(CC::RearLights::REVERSE_LIGHT, on); }
      void fogLights(bool on) { k_->set(CC::RearLights::FOG_LIGHTS, on); }
      void positionLightsOn(bool on) { k_->set(CC::RearLights::POSITION_LIGHTS_ON, on); }
    private:
      Warnings *k_;
    };

    class Trailer {
    public:
      explicit Trailer(Warnings *k) : k_(k) {}
      void towBarElectrical(bool on) { k_->set(CC::Trailer::TOW_BAR_ELECTRICAL, on); }
      void rear(bool on) { k_->set(CC::Trailer::REAR, on); }
      void turnSignals(bool on) { k_->set(CC::Trailer::TURN_SIGNALS, on); }
      void stop(bool on) { k_->set(CC::Trailer::STOP, on); }
      void fogLights(bool on) { k_->set(CC::Trailer::FOG_LIGHTS, on); }
      void reverseLight(bool on) { k_->set(CC::Trailer::REVERSE_LIGHT, on); }
    private:
      Warnings *k_;
    };

    class SeatBelts {
    public:
      explicit SeatBelts(Warnings *k) : k_(k) {}
      void driver(bool on) { k_->set(CC::SeatBelts::DRIVER, on); }
      void fastenSeatBelts(bool on) { k_->set(CC::SeatBelts::FASTEN_SEAT_BELTS, on); }
      void passenger(bool on) { k_->set(CC::SeatBelts::PASSENGER, on); }
      void rear(bool on) { k_->set(CC::SeatBelts::REAR, on); }
      void passiveSafety(bool on) { k_->set(CC::SeatBelts::PASSIVE_SAFETY, on); }
      void airbag(bool on) { k_->set(CC::SeatBelts::AIRBAG, on); }

      // Rear seat-belt icons (3 seats) in the cluster display, sent in 0x297.
      // true = fastened (green), false = unfastened (red). The cluster shows the
      // icons for a while after a state change and then hides them by itself.
      enum RearSeat : uint8_t { REAR_LEFT = 0, REAR_MIDDLE = 1, REAR_RIGHT = 2 };
      void rearLeft(bool fastened) { setRearSeat(REAR_LEFT, fastened); }
      void rearMiddle(bool fastened) { setRearSeat(REAR_MIDDLE, fastened); }
      void rearRight(bool fastened) { setRearSeat(REAR_RIGHT, fastened); }
      void setRear(bool left, bool middle, bool right) {
        setRearSeat(REAR_LEFT, left); setRearSeat(REAR_MIDDLE, middle); setRearSeat(REAR_RIGHT, right);
      }
      void setRearSeat(uint8_t seat, bool fastened) {
        if (seat < 3) { k_->rearBelt_[seat] = fastened; k_->rearBeltHidden_ = false; }
      }
      // Sends "no status" for all rear seats: no rear icons are shown.
      // (The cluster cannot hide a single seat - a seat without status is drawn red.)
      void hideRear() { k_->rearBeltHidden_ = true; }
      bool isRearFastened(uint8_t seat) const { return seat < 3 && k_->rearBelt_[seat]; }
      bool isRearHidden() const { return k_->rearBeltHidden_; }
    private:
      Warnings *k_;
    };

    class Electrical {
    public:
      explicit Electrical(Warnings *k) : k_(k) {}
      void chargingFault(bool on) { k_->set(CC::Electrical::CHARGING_FAULT, on); }
      void batteryDischarged(bool on) { k_->set(CC::Electrical::BATTERY_DISCHARGED, on); }
      void electricalSystemFault(bool on) { k_->set(CC::Electrical::ELECTRICAL_SYSTEM_FAULT, on); }
      void highVoltageInsulationFault(bool on) { k_->set(CC::Electrical::HIGH_VOLTAGE_INSULATION_FAULT, on); }
      void communicationFault(bool on) { k_->set(CC::Electrical::COMMUNICATION_FAULT, on); }
    private:
      Warnings *k_;
    };

    class ServiceMessages {
    public:
      explicit ServiceMessages(Warnings *k) : k_(k) {}
      void serviceDue(bool on) { k_->set(CC::Service::SERVICE_DUE, on); }
      void wiperFault(bool on) { k_->set(CC::Service::WIPER_FAULT, on); }
      void parkingAssist(bool on) { k_->set(CC::Service::PARKING_ASSIST, on); }
    private:
      Warnings *k_;
    };

    class Special {
    public:
      explicit Special(Warnings *k) : k_(k) {}
      void armoredDoor(bool on) { k_->set(CC::Special::ARMORED_DOOR, on); }
      void emergencyExitFault(bool on) { k_->set(CC::Special::EMERGENCY_EXIT_FAULT, on); }
      void fireSuppressionFault(bool on) { k_->set(CC::Special::FIRE_SUPPRESSION_FAULT, on); }
      void gasAlarm(bool on) { k_->set(CC::Special::GAS_ALARM, on); }
      void safetySystemsFault(bool on) { k_->set(CC::Special::SAFETY_SYSTEMS_FAULT, on); }
      void panicAlarmFault(bool on) { k_->set(CC::Special::PANIC_ALARM_FAULT, on); }
      void lightingFault(bool on) { k_->set(CC::Special::LIGHTING_FAULT, on); }
    private:
      Warnings *k_;
    };

    explicit Warnings(BMWF30Bench *o)
      : doors(this),
        engine(this),
        starting(this),
        transmission(this),
        brakes(this),
        steering(this),
        tires(this),
        speed(this),
        frontLights(this),
        rearLights(this),
        trailer(this),
        seatBelts(this),
        electrical(this),
        serviceMessages(this),
        special(this),
        o_(o) {}

    Doors doors;
    Engine engine;
    Starting starting;
    Transmission transmission;
    Brakes brakes;
    Steering steering;
    Tires tires;
    Speed speed;
    FrontLights frontLights;
    RearLights rearLights;
    Trailer trailer;
    SeatBelts seatBelts;
    Electrical electrical;
    ServiceMessages serviceMessages;
    Special special;

    // Any Check Control code 0..1023 by number (also the ones without a named method).
    static const uint16_t CC_MAX = 1024;
    void set(uint16_t code, bool on);
    bool isOn(uint16_t code) const;
    void clearAll();
    uint8_t activeCount() const;

    // Missing module frames trigger cluster diagnostics after a timeout.
    void setAbsFault(bool on) { absFail_ = on; }
    void setEpsFault(bool on) { epsFail_ = on; }
    bool isAbsFaultActive() const { return absFail_; }
    bool isEpsFaultActive() const { return epsFail_; }

    // TPMS indicator lamp (Check Control code 336: lamp only, no text). The state is sent all the
    // time, so the lamp is actively switched off by default.
    void setTpmsLamp(bool on) { tpmsLamp_ = on; }
    bool isTpmsLampActive() const { return tpmsLamp_; }

    void setClearCode586(bool on) { clear586_ = on; }
    bool is586ClearingActive() const { return clear586_; }
    void printActive(Stream &s) const;

  private:
    friend class BMWF30Bench;
    BMWF30Bench *o_;
    uint8_t on_[CC_MAX / 8] = {0};
    struct OffEntry { uint16_t code; uint8_t ticks; };
    OffEntry off_[64] = {};
    bool absFail_ = false, epsFail_ = false;
    bool tpmsLamp_ = false;
    bool clear586_ = true;
    bool rearBelt_[3] = { false, false, false };   // left, middle, right: true = fastened
    bool rearBeltHidden_ = false;
    void queueOff(uint16_t code);
  };

  // ---------------------------------------------------------------- BC
  class OnBoardComputer {
  public:
    explicit OnBoardComputer(BMWF30Bench *o) : o_(o) {}
    void press();               // legacy timed button pulse
    void setPressed(bool pressed) {
      if (pressed) {
        manualPressed_ = true;
        manualPressPending_ = true;
        manualReleasePending_ = false;
      } else {
        manualPressed_ = false;
        manualReleasePending_ = true;
      }
      next_ = millis();
    } // momentary button state
    void setCode(uint8_t code) { code_ = code; }
    void setTiming(uint16_t holdMs, uint16_t gapMs) { holdMs_ = holdMs; gapMs_ = max(gapMs, (uint16_t)20); }
    bool active() const { return active_; }
  private:
    friend class BMWF30Bench;
    BMWF30Bench *o_;
    uint8_t code_ = 0x4C, byte1_ = 0xFF;
    uint16_t holdMs_ = 300, gapMs_ = 100;
    bool active_ = false;
    bool manualPressed_ = false;
    bool manualPressPending_ = false;
    bool manualReleasePending_ = false;
    uint8_t step_ = 0, steps_ = 0, pressSteps_ = 0;
    unsigned long next_ = 0, lastTrigger_ = 0;
  };

  // ---------------------------------------------------------------- Clock (date / time)
  // Date and time are written into the cluster with UDS WriteDataByIdentifier 0xD113
  // (diagnostic address 0x86). The cluster keeps the time after ignition off and
  // broadcasts it in 0x2F8, which is decoded here.
  class Clock {
  public:
    explicit Clock(BMWF30Bench *o) : o_(o) {}
    // Returns false if a previous write is still in progress or the values are invalid.
    bool setDateTime(uint16_t year, uint8_t month, uint8_t day,
                     uint8_t hour, uint8_t minute, uint8_t second = 0);
    void setTimeFormat(TimeFormat f) { format_ = f; }
    TimeFormat timeFormat() const { return format_; }
    bool busy() const { return state_ != 0; }
    // Result of the last write: 0 none, 1 OK, 2 rejected (see lastError()), 3 no answer.
    uint8_t lastResult() const { return result_; }
    uint8_t lastError() const { return nrc_; }
    // Time reported by the cluster (0x2F8); valid() is false until it has been set.
    bool valid() const { return valid_; }
    uint8_t hour() const { return h_; }
    uint8_t minute() const { return mi_; }
    uint8_t second() const { return s_; }
    uint8_t day() const { return d_; }
    uint8_t month() const { return mo_; }
    uint16_t year() const { return y_; }
  private:
    friend class BMWF30Bench;
    BMWF30Bench *o_;
    TimeFormat format_ = TIME_FORMAT_24H;
    uint8_t state_ = 0;            // 0 idle, 1 waiting for flow control, 2 waiting for response
    uint8_t cf_[8] = {0};
    unsigned long deadline_ = 0;
    uint8_t result_ = 0, nrc_ = 0;
    bool valid_ = false;
    uint8_t h_ = 0, mi_ = 0, s_ = 0, d_ = 0, mo_ = 0;
    uint16_t y_ = 0;
    void finish(uint8_t result, uint8_t nrc);
  };

  // ---------------------------------------------------------------- Service
  class Service {
  public:
    explicit Service(BMWF30Bench *o) : o_(o) {}
    void scanCheckControl(uint16_t fromCode, uint16_t toCode, uint16_t intervalMs = 1500);
    void scanTpms(uint8_t byteIndex, uint8_t od = 0x00, uint8_t toValue = 0xFF, uint16_t intervalMs = 1500);
    void pause();
    void resume();
    void step(int8_t d);           // +1 / -1 manual step
    void stop();                   // stop and clear pending message
    bool isScanning() const { return mode_ != 0; }
    void monitorRx(bool on) { rx_ = on; }
    bool rxMonitorEnabled() const { return rx_; }
    uint8_t scannerMode() const { return mode_; }
    uint16_t scannerValue() const { return val_; }
  private:
    friend class BMWF30Bench;
    BMWF30Bench *o_;
    uint8_t mode_ = 0;             // 0 = idle, 1 = Check Control, 2 = RDC 0x369
    bool paused_ = false;
    uint16_t val_ = 0, from_ = 0, to_ = 0, dwell_ = 1500;
    uint8_t idx_ = 1;
    unsigned long next_ = 0;
    bool rx_ = true;
    uint16_t lastCc_ = 0xFFFF;
    void apply(uint16_t v);
  };

  // ---------------------------------------------------------------- API glowne
  BMWF30Bench(MCP2515 &can, uint8_t csPin = 10,
              CAN_SPEED speed = CAN_500KBPS, CAN_CLOCK clock = MCP_8MHZ);

  // Low-level CAN initialization.
  bool begin();

  // Full cluster startup: CAN, defaults, RX, and gauge test.
  // gaugeStart() starts a non-blocking sequence; call update() continuously from loop().
  bool clusterStart(bool ignitionOn = true);
  bool gaugeStart(uint16_t sweepStepMs = 100);
  bool gaugeStartBusy() const { return gaugePhase_ != GAUGE_IDLE; }
  bool startupReady() const { return initialized_ && gaugePhase_ == GAUGE_IDLE; }
  void setBootDelay(uint32_t delayMs) { bootDelayMs_ = delayMs; }
  uint32_t bootDelay() const { return bootDelayMs_; }
  void setDefaults();
  void restoreDefaults(); // stop scanner + clear CC + apply default state

  void update();                     // call from loop() without delay()
  bool ready() const { return initialized_; }

  // Periodic CAN transmission: false disables the corresponding frame group.
  void setFastUpdates(bool enabled);
  void setSlowUpdates(bool enabled);
  bool fastUpdatesEnabled() const { return fastEnabled_; }
  bool slowUpdatesEnabled() const { return slowEnabled_; }

  // Events for the application layer (for example, the Serial/Python bridge).
  enum EventType : uint8_t {
    EVENT_BC, EVENT_IGN_ON, EVENT_SCAN_CC, EVENT_SCAN_RDC,
    EVENT_SCAN_PAUSE, EVENT_SCAN_STOP, EVENT_CC,
    EVENT_CLOCK_OK, EVENT_CLOCK_FAIL      // date/time write finished (FAIL value = NRC, 0 = no answer)
  };
  struct Event {
    EventType type;
    uint16_t value;
    uint8_t index;
  };
  bool popEvent(Event &event);

  // Optional hardware BC/menu button (INPUT_PULLUP, active LOW to GND). Not attached by default.
  void attachMenuButton(uint8_t pin = 7, uint16_t debounceMs = 35);

  // CAN update intervals (50 / 250 ms)
  void setPeriods(uint16_t fastMs, uint16_t slowMs) { fastMs_ = max((uint16_t)1, fastMs); slowMs_ = max((uint16_t)1, slowMs); }
  uint16_t fastPeriod() const { return fastMs_; }
  uint16_t slowPeriod() const { return slowMs_; }

  // ------ modules
  Ignition    ignition;
  Powertrain     powertrain;
  Lights   lights;
  Gauges gauges;
  Fuel    fuel;
  Warnings warnings;
  OnBoardComputer        onBoardComputer;
  Clock      clock;
  Service    service;

  // statistics
  uint32_t txFrames() const { return txFrames_; }
  uint32_t txErrors() const { return txErrors_; }

  // low-level access
  void sendFrame(uint16_t id, const uint8_t *data, uint8_t len);
  void sendCheckControl(uint16_t code, bool active);

private:
  MCP2515 &can_;
  uint8_t csPin_;
  CAN_SPEED canSpeed_;
  CAN_CLOCK canClock_;
  bool initialized_ = false;
  bool fastEnabled_ = true, slowEnabled_ = true;

  enum GaugePhase : uint8_t {
    GAUGE_IDLE, GAUGE_BOOT_WAIT, GAUGE_PEAK_HOLD, GAUGE_ZERO_HOLD, GAUGE_FUEL_PRIME
  };
  GaugePhase gaugePhase_ = GAUGE_IDLE;
  static const uint8_t FUEL_PRIME_STEPS = 8;        // startup fuel prime: 0,100,0,100... (4 cycles)
  static const uint16_t FUEL_PRIME_STEP_MS = 1000;
  uint8_t fuelPrimeStep_ = 0;
  uint16_t gaugeSweepMs_ = 100;
  uint32_t bootDelayMs_ = 2000;
  unsigned long gaugeNext_ = 0;
  void updateGaugeStart(unsigned long now);

  static const uint8_t EVENT_QUEUE_SIZE = 16;
  Event eventQueue_[EVENT_QUEUE_SIZE];
  uint8_t eventHead_ = 0, eventTail_ = 0, eventCount_ = 0;
  void pushEvent(EventType type, uint16_t value = 0, uint8_t index = 0);

  uint16_t fastMs_ = 50, slowMs_ = 250;
  unsigned long nextFast_ = 0, nextSlow_ = 0;
  uint8_t cnt_ = 0, alive_ = 0, acc_ = 0;
  uint16_t dist_ = 0;
  uint8_t fuelCount_ = 0;          // 0x2C4 injected-fuel counter
  uint32_t fuelSteps_ = 0;         // progress to the next counter step (see sendFastFrames)
  unsigned long fuelAt_ = 0;
  uint32_t txFrames_ = 0, txErrors_ = 0;

  // buttons
  struct Button {
    bool enabled = false;
    uint8_t pin = 0;
    uint16_t debounce = 35;
    bool raw = false, stable = false;
    unsigned long lastChange = 0;
  };
  Button btnMenu_;
  bool pollButton(Button &b, unsigned long now); // true when a stable press is detected

  static uint8_t crc8(const uint8_t *data, uint8_t len, uint8_t finalXor);
  void sendCrcFrame(uint16_t id, uint8_t *raw, uint8_t rawLen, uint8_t finalXor);

  void sendFastFrames();
  void sendSlowFrames();
  void sendCheckControlFrames();
  void pollRx();
};

#endif
