# BMW F30 6WA Instrument Cluster Bench

**Arduino Nano + MCP2515 + Python desktop app**

Run a BMW F30 **6WA** instrument cluster on your desk. An Arduino library generates the CAN frames the cluster expects: gauges, lamps, Check Control messages, hybrid displays and the clock. A desktop app lets you control everything with a mouse.

**In total: about 250 functions** — **194 independent Check Control messages** (any code 0–1023 can be sent) plus **55 other functions**: gauges, lamps, gears and driving modes, lights, cruise control, hybrid displays, fuel, clock and tools.

<img width="1451" height="811" alt="image" src="https://github.com/user-attachments/assets/6a731df7-a2ab-4da5-a11c-ba3cbb38bc16" />

```
BenchApp.py  ──USB serial──►  Arduino Nano (Serial Bridge + library)  ──CAN 500k──►  6WA cluster
```

> Developed and tested on a **6WA cluster from a 2017 BMW 330e (F30 plug-in hybrid)**, part number 6847245-02. Hybrid features need a hybrid cluster; everything else should work on other 6WA clusters, but they have not been tested.



## Contents

- [Hardware](#hardware)
- [Quick start](#quick-start)
- [Desktop app](#desktop-app)
- [Library features](#library-features)
- [Check Control catalog](#check-control-catalog)
- [Using the library in your own sketch](#using-the-library-in-your-own-sketch)
- [Examples](#examples)
- [Serial commands](#serial-commands)
- [Known limitations](#known-limitations)
- [Troubleshooting](#troubleshooting)

---

https://github.com/user-attachments/assets/ef9146f4-4ba6-4f60-a52a-88b80c21b03d

---

## Hardware

You need just two boards and a 12 V supply. **No buttons are needed.** Everything is controlled from the app or from code. Optionally, a push button from **D7 to GND** works as the on-board computer (BC) button in the Serial Bridge.

| Part | Notes |
|---|---|
| Arduino Nano (ATmega328P) | Connected to the PC over USB |
| MCP2515 CAN module (with TJA1050) | The common blue module with an **8 MHz** crystal |
| BMW F30 6WA cluster | 12 V bench supply + CAN-H / CAN-L |

**Wiring**

| MCP2515 | Arduino Nano |
|---|---|
| VCC | 5V |
| GND | GND |
| CS | D10 |
| SI | D11 |
| SO | D12 |
| SCK | D13 |
| INT | not used |
| *(optional)* BC button | D7 → button → GND |

Connect the module's **CAN-H / CAN-L** to the cluster's CAN pair. The cluster also needs **12 V and ground**. Check the connector pinout for your exact cluster part number before you power it up. If your module has a 16 MHz crystal, change `MCP_8MHZ` to `MCP_16MHZ` in the sketch.

---

## Quick start

1. **Library:** copy `BMWF30_6WA_Library` into your Arduino `libraries` folder, or use *Sketch → Include Library → Add .ZIP Library* with the release zip. Also install **autowp-mcp2515** from the Library Manager.
2. **Firmware:** open *File → Examples → BMWF30 6WA Cluster Library → BMWF30_SerialBridge*, select **Arduino Nano**, then upload it.
3. **App:** install Python 3, then run:

   ```bash
   pip install pyserial          # required on Windows, optional on Linux/macOS
   python BenchApp.py            # or: python3 BenchApp.py /dev/ttyUSB0
   ```

4. Pick the Arduino port and click **Connect**. The cluster does its needle sweep and the fuel gauge start-up sequence (about 15 s), and the app unlocks when the bridge reports `READY`.

The library, the Serial Bridge and `BenchApp.py` must come from the **same release** (1.8.0). The app warns you if the firmware version does not match. After updating the library, upload the bridge again.

---

## Desktop app

`BenchApp.py` is a single-file Tkinter app. It sends commands to the Serial Bridge, and the bridge calls the library. Each card in the app shows the library call it triggers (the **LIBRARY** line), so the app also works as a live demo of the API.

<img width="1887" height="1152" alt="BenchApp" src="https://github.com/user-attachments/assets/b119956e-cac8-4c71-9b09-6d04f841e811" />

| Category | Page | What you can do |
|---|---|---|
| Overview | Dashboard | Live RPM and speed dials, status tiles, quick scenes, active warnings |
| Driving | Engine & gears | RPM, speed, instant fuel consumption, P/R/N/D and M1–M9, driving mode, ignition |
| Driving | Cruise & limiter | Cruise control or speed limiter, set speed, flashing LIMIT |
| Hybrid · 330e | eDrive & battery | eDrive mode, battery level, CHARGE bars, A OFF, ePower |
| Hybrid · 330e | Charging | Charging screen on/off, battery level |
| Body | Doors & tyres | Clickable car top view: doors, bonnet, boot, tyres, fuel flap, TPMS lamp |
| Body | Seat belts | Driver belt warning, three rear seat-belt icons |
| Lights | Headlights | Low/high beam, fog lights, high beam assistant |
| Lights | Turn signals | Left, right, hazard lights |
| Instruments | Fuel & temperature | Fuel level, instant refuel, coolant temperature |
| Instruments | Clock & date | Set the cluster clock from the PC, 12 h / 24 h |
| Instruments | Display | Backlight, cluster language (the app switches to the same language) |
| Warnings | Warning lamps | The cluster's warning lamps in one place (Check Engine, ABS, DSC, airbag, parking brake, TPMS, A OFF …), linked to the same switches as the other pages |
| Warnings | Check Control | All 194 messages by category (library order), colour dot per message, search, "active only" filter, expand / collapse all |
| Tools | Console | Live log and manual commands |
| Tools | Advanced | Auto-reconnect, CC 586 clearing, CAN RX monitor, defaults |

**Language:** the app follows the cluster language. Choose *Polski*, *Deutsch* or *English* on the *Display* page (or send `lang pl/de/en`), and every text of the app switches with it: menus, buttons, hints, status messages and all Check Control message names.

**Quick scenes** set up a whole situation in one click: *Park & idle*, *City drive*, *Motorway cruise*, *Sport run*, *Electric drive*, *Plugged in*. If the USB cable is pulled out, the app reconnects automatically.

---

## Library features

All calls are made on the `cluster` object, for example `cluster.powertrain.setRpm(2500)`. The library sends every frame periodically by itself. You only set the state and call `cluster.update()` in `loop()`.

### Startup and ignition

| Function | Description | Library call |
|---|---|---|
| Cluster start | Starts CAN, applies defaults and runs the needle sweep (non-blocking) | `clusterStart(true)` |
| Main loop | Sends all frames on time. Call it all the time, never use `delay()` | `update()` |
| Startup finished | `true` once the needle sweep and the fuel start-up sequence have finished | `startupReady()` |
| Boot delay | Wait before the needle sweep while the cluster boots | `setBootDelay(ms)` |
| Ignition | Ignition on / off | `ignition.set(on)` |
| Ignition cycle | Ignition off for a moment, then on again | `ignition.cycle(3000)` |
| "Ignition on" message | Yellow "Ignition switched on" Check Control message (CC 335) | `warnings.starting.ignitionOn(on)` |
| Defaults | Restore the default state of everything | `setDefaults()` |

### Engine and driving

| Function | Description | Library call |
|---|---|---|
| Rev counter | Engine speed, 10 rpm resolution | `powertrain.setRpm(2500)` |
| Speedometer | Vehicle speed in km/h | `powertrain.setSpeed(100)` |
| Instant consumption | Small l/100km needle on the rev counter. The gauge scale ends at 20 l/100km (the library accepts up to 99.9, higher values put the needle at the end of the scale). Reads the set value at any speed from about 8 km/h; below that the cluster shows 0. On the 330e cluster it is shown in SPORT mode | `powertrain.setFuelConsumption(7.5)` |
| Gear | P, R, N, D or manual M1–M9 | `powertrain.setGear(BMWF30Bench::GEAR_D)` |
| Driving mode | Comfort, Sport, Sport+, Eco Pro, Traction, DSC off | `powertrain.setDriveMode(BMWF30Bench::DRIVE_SPORT)` |
| Parking brake | Parking brake lamp | `powertrain.setParkingBrake(on)` |
| Trip | Freeze or reset the trip distance | `powertrain.freezeTrip(on)` / `resetTrip()` |

### Cruise control

| Function | Description | Library call |
|---|---|---|
| Cruise control | Cruise on, with the set speed shown on the cluster | `powertrain.setCruiseControl(on, 120)` |
| Speed limiter | "LIMIT" with the set speed; optional flashing LIMIT | `powertrain.setSpeedLimiter(on, 50, blink)` |
| Set-speed number | How long the number stays on screen (`0` = mark only, `0xFFFF` = always) | `powertrain.setSetSpeedDisplayTime(3000)` |

### Hybrid (330e cluster)

| Function | Description | Library call |
|---|---|---|
| eDrive mode | AUTO eDRIVE, MAX eDRIVE, SAVE BATTERY | `powertrain.setEDriveMode(BMWF30Bench::EDRIVE_MAX)` |
| Battery level | High-voltage battery level in the on-board computer, 0–100 % | `powertrain.setBatteryLevel(65)` |
| CHARGE bars | Regeneration bars on the power meter, 0–3 | `powertrain.setChargeBars(2)` |
| Bars refresh | Small 10 rpm nudge so the cluster redraws the bars (on by default) | `powertrain.setChargeBarsRpmNudge(on)` |
| Charging screen | Full charging screen with date, time, plug icon and charge gauge | `powertrain.setChargingScreen(on)` |
| A OFF | Auto start-stop off lamp | `powertrain.setStartStopOff(on)` |
| ePower | "ePower" message | `powertrain.setEPowerMessage(on)` |

### Lights

| Function | Description | Library call |
|---|---|---|
| Low beam | Low beam indicator | `lights.setLowBeam(on)` |
| High beam | Blue high beam lamp | `lights.setHighBeam(on)` |
| Fog lights | Front / rear fog lamps | `lights.setFrontFogLights(on)` / `setRearFogLight(on)` |
| Turn signals | Blinking arrows with ticking sound | `lights.setTurnSignals(left, right)` |
| Hazard lights | Both arrows | `lights.setHazardLights(on)` |
| High beam assistant | Automatic high beam icon | `lights.setHighBeamAssistant(on)` |
| Backlight | Cluster illumination, 0–100 % | `lights.setBacklight(80)` |

### Instruments

| Function | Description | Library call |
|---|---|---|
| Fuel level | Fuel gauge in percent. At standstill the needle reaches a new value in about 20–30 s | `fuel.setPercent(65)` |
| Instant refuel | Stops the car and cycles the ignition so the needle jumps at once | `fuel.quickUpdate()` |
| Auto refuel | Does the same automatically after every fuel change | `fuel.setAutoIgnitionCycle(on)` |
| Fuel calibration | Fuel map or raw sender values for your cluster. Default: the CarCluster map (`FUEL_MAP_STOCK`) | `fuel.setMap(BMWF30Bench::FUEL_MAP_CORRECTION)` / `setRaw(l, r)` |
| Cluster fuel estimate | Litres and range the cluster itself calculates (read from its frame `0x330`) | `fuel.clusterLitres()` / `fuel.clusterRangeKm()` / `fuel.clusterDataValid()` |
| Coolant temperature | Temperature in °C | `gauges.setCoolantTemperature(90)` |
| Language | English, German or Polish | `gauges.setLanguage(BMWF30Bench::LANGUAGE_POLISH)` |

### Clock and date

| Function | Description | Library call |
|---|---|---|
| Set date and time | Written into the cluster, which keeps it after ignition off | `clock.setDateTime(2026, 12, 24, 18, 30)` |
| Time format | 12 h or 24 h | `clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_24H)` |
| Read the clock | Time reported back by the cluster | `clock.valid()`, `clock.hour()`, `clock.minute()` ... |
| Write result | 1 = OK, 2 = rejected, 3 = no answer | `clock.lastResult()` |

### Doors and seat belts

| Function | Description | Library call |
|---|---|---|
| Door open | Any door, bonnet or boot | `warnings.doors.open(BMWF30Bench::DOOR_FRONT_LEFT, on)` |
| All openings | All doors + bonnet + boot open / closed | `warnings.doors.setAllOpenings(on)` |
| Fuel flap | "Close fuel filler flap" | `warnings.doors.fuelDoor(on)` |
| Driver seat belt | Seat belt warning | `warnings.seatBelts.driver(on)` |
| Rear seat belts | Three rear icons: green = fastened, red = unfastened | `warnings.seatBelts.setRear(left, middle, right)` |
| Hide rear icons | No rear seat status | `warnings.seatBelts.hideRear()` |

### Check Control warnings

195 known messages in 16 groups. About 100 have their own named method; all of them (and any other code 0–1023) can be switched by number. See the [full catalog](#check-control-catalog).

| Function | Description | Library call |
|---|---|---|
| Named warning | Any message from the catalog | `warnings.engine.checkEngine(on)`, `warnings.tires.tpmsFault(on)` ... |
| By number | Any Check Control code 0–1023, including ones not in the catalog | `warnings.set(851, on)` |
| Clear all | Switches every active message off | `warnings.clearAll()` |
| Active count | How many messages are on | `warnings.activeCount()` |
| CC 586 clearing | Keeps clearing "Drivetrain no restart" on the bench (on by default) | `warnings.setClearCode586(on)` |
| ABS / EPS fault | Stops the ABS or steering frame so the cluster reports a fault | `warnings.setAbsFault(on)` / `setEpsFault(on)` |
| TPMS lamp | Yellow tyre pressure lamp only, no message (CC 336). Off by default | `warnings.setTpmsLamp(on)` |

### On-board computer and tools

| Function | Description | Library call |
|---|---|---|
| BC button | Pages through the on-board computer, like the stalk button | `onBoardComputer.press()` |
| BC hold | Hold / release the BC button | `onBoardComputer.setPressed(on)` |
| Message scanner | Shows Check Control codes one after another | `service.scanCheckControl(1, 255, 1500)` |
| Events | Startup, clock and scanner events for your own code | `popEvent(event)` |
| Raw frame | Send any CAN frame yourself | `sendFrame(id, data, len)` |
| Optional button | Hardware BC button from a pin to GND (not attached by default; the Serial Bridge uses D7) | `attachMenuButton(7)` |

---

## Check Control catalog

The library sends the numeric code; the cluster picks the text and icon itself, in its own language. Codes with a named method can be switched by name; **every** code from 0 to 1023 can be switched by number with `warnings.set(code, on)` (serial: `cc CODE 1`). Messages marked *(2)* are a second code that shows the same text as another one. Expand a group to see its messages.

<details>
<summary><b>Doors, lids and body</b> (15)</summary>

| Message | Library call | CC |
|---|---|---:|
| Left front door open | `warnings.doors.leftFront(on)` | 15 |
| Right front door open | `warnings.doors.rightFront(on)` | 14 |
| Left rear door open | `warnings.doors.leftRear(on)` | 16 |
| Right rear door open | `warnings.doors.rightRear(on)` | 17 |
| Bonnet open | `warnings.doors.hood(on)` | 18 |
| Boot lid open | `warnings.doors.trunk(on)` | 19 |
| Close fuel filler flap | `warnings.doors.fuelDoor(on)` | 32 |
| Front window unlocked | `warnings.doors.frontWindow(on)` | 225 |
| Use manual window closing | `warnings.set(160, on)` | 160 |
| Rain closing not possible (yellow) | `warnings.set(262, on)` | 262 |
| Roof — drive slowly | `warnings.set(271, on)` | 271 |
| Roof movement completed | `warnings.set(320, on)` | 320 |
| Rear spoiler (yellow) | `warnings.set(822, on)` | 822 |
| Roof — boot load incorrect (yellow) | `warnings.set(869, on)` | 869 |
| Charging flap open (orange) | `warnings.set(875, on)` | 875 |

</details>

<details>
<summary><b>Engine</b> (19)</summary>

| Message | Library call | CC |
|---|---|---:|
| Engine fault (Check Engine) | `warnings.engine.checkEngine(on)` | 34 |
| Drivetrain fault | `warnings.engine.powertrainFault(on)` | 170 |
| Starter fault | `warnings.engine.starter(on)` | 21 |
| Preheating — wait (glow plugs) | `warnings.engine.glowPlugs(on)` | 25 |
| Engine overheating (red) | `warnings.engine.overheating(on)` | 39 |
| Engine oil pressure (red) | `warnings.engine.oilPressure(on)` | 212 |
| Oil below minimum — top up (red) | `warnings.engine.lowOilLevel(on)` | 27 |
| Top up oil (yellow) | `warnings.engine.addOil(on)` | 28 |
| Starter — do not switch off engine (yellow) | `warnings.set(22, on)` | 22 |
| Fuel supply — drive slowly | `warnings.set(216, on)` | 216 |
| Engine temperature too high — drive moderately (yellow) | `warnings.set(257, on)` | 257 |
| Oil level too high (yellow) | `warnings.set(400, on)` | 400 |
| Low oil level — top up (orange) | `warnings.set(916, on)` | 916 |
| Engine fan — you can continue (yellow) | `warnings.set(567, on)` | 567 |
| High temperature under bonnet — open carefully (yellow) | `warnings.set(737, on)` | 737 |
| Fuel tank empty — reduced power (orange) | `warnings.set(908, on)` | 908 |
| Refuelling possible (orange) | `warnings.set(577, on)` | 577 |
| AdBlue reserve (orange) | `warnings.set(646, on)` | 646 |
| Top up AdBlue (yellow) | `warnings.set(648, on)` | 648 |

</details>

<details>
<summary><b>Starting and key</b> (13)</summary>

| Message | Library call | CC |
|---|---|---:|
| Press the brake to start the engine | `warnings.starting.pressBrake(on)` | 40 |
| Press Start again to start the engine | `warnings.starting.restartRequired(on)` | 206 |
| Key not recognised | `warnings.starting.keyNotRecognized(on)` | 38 |
| Hold key against steering column | `warnings.starting.keyAtSteeringColumn(on)` | 217 |
| Key left inside vehicle | `warnings.starting.keyLeftInVehicle(on)` | 209 |
| Steering lock faulty | `warnings.starting.steeringLockFault(on)` | 186 |
| Ignition on (yellow) | `warnings.starting.ignitionOn(on)` | 335 |
| No key — engine cannot be started (red) | `warnings.set(66, on)` | 66 |
| Hold key against steering column (2) | `warnings.set(652, on)` | 652 |
| Ignition off only in P (yellow) | `warnings.set(349, on)` | 349 |
| Test mode! End — switch ignition off (orange) | `warnings.set(764, on)` | 764 |
| Engine start not possible for --- min (orange) | `warnings.set(879, on)` | 879 |
| Vehicle ready to drive (orange) | `warnings.set(828, on)` | 828 |

</details>

<details>
<summary><b>Transmission</b> (16)</summary>

| Message | Library call | CC |
|---|---|---:|
| Press brake to engage a gear | `warnings.transmission.pressBrakeToShift(on)` | 250 |
| Select P only when stopped | `warnings.transmission.selectParkOnlyWhenStopped(on)` | 174 |
| Transmission fault — drive carefully | `warnings.transmission.driveCarefully(on)` | 173 |
| Gear indicator warning (!) | `warnings.transmission.gearIndicatorWarning(on)` | 185 |
| High transmission temperature | `warnings.transmission.highTransmissionTemperature(on)` | 103 |
| Very high transmission temperature | `warnings.transmission.veryHighTransmissionTemperature(on)` | 104 |
| High clutch temperature | `warnings.transmission.clutchTemperature(on)` | 105 |
| Press brake to engage a gear (2) | `warnings.set(244, on)` | 244 |
| Select P only when stopped (2) | `warnings.set(565, on)` | 565 |
| Transmission in N — ignition on (yellow) | `warnings.set(455, on)` | 455 |
| Park position P faulty (yellow) | `warnings.set(698, on)` | 698 |
| Press Unlock to engage a gear | `warnings.set(717, on)` | 717 |
| Wait for clutch to cool down (yellow) | `warnings.set(777, on)` | 777 |
| Rear differential lock (yellow) | `warnings.set(781, on)` | 781 |
| Emergency release — manoeuvring only (orange) | `warnings.set(790, on)` | 790 |
| Apply parking brake or select P (orange) | `warnings.set(904, on)` | 904 |

</details>

<details>
<summary><b>Brakes and driving stability</b> (16)</summary>

| Message | Library call | CC |
|---|---|---:|
| ABS fault (plus parking brake warning) | `warnings.brakes.absWarning(on)` | 42 |
| DSC warning | `warnings.brakes.dsc(on)` | 215 |
| DSC disabled | `warnings.brakes.dscOff(on)` | 36 |
| Parking brake warning (yellow) | `warnings.brakes.parkingBrakeYellow(on)` | 24 |
| Parking brake faulty (yellow) | `warnings.brakes.parkingBrakeFaultYellow(on)` | 240 |
| Parking brake warning (red) | `warnings.brakes.parkingBrakeRed(on)` | 71 |
| Parking brake faulty — P | `warnings.brakes.parkingBrakeFaultP(on)` | 210 |
| Auto Hold — brake manually (red) | `warnings.brakes.autoHold(on)` | 201 |
| Secure vehicle against rolling (yellow) | `warnings.brakes.rollAwayWarningYellow(on)` | 175 |
| Secure vehicle against rolling (red) | `warnings.brakes.rollAwayWarningRed(on)` | 203 |
| Driving stability — drive slowly | `warnings.set(35, on)` | 35 |
| Secure vehicle against rolling (2) | `warnings.set(326, on)` | 326 |
| HDC deactivated | `warnings.set(332, on)` | 332 |
| Parking brake limited | `warnings.set(410, on)` | 410 |
| High brake load (yellow) | `warnings.set(431, on)` | 431 |
| Brake assist — brake manually (yellow) | `warnings.set(868, on)` | 868 |

</details>

<details>
<summary><b>Steering and chassis</b> (5)</summary>

| Message | Library call | CC |
|---|---|---:|
| Steering assistance — increased effort | `warnings.steering.steeringAssist(on)` | 70 |
| Chassis fault (yellow) | `warnings.steering.chassisFaultYellow(on)` | 10 |
| Chassis fault (red) | `warnings.steering.chassisFaultRed(on)` | 11 |
| Chassis fault (red, 2) | `warnings.set(204, on)` | 204 |
| Jack back in automatic mode (orange) | `warnings.set(393, on)` | 393 |

</details>

<details>
<summary><b>Tyre pressure monitoring (RDC)</b> (10)</summary>

| Message | Library call | CC |
|---|---|---:|
| Pressure loss — front left | `warnings.tires.pressureLossFrontLeft(on)` | 139 |
| Pressure loss — front right | `warnings.tires.pressureLossFrontRight(on)` | 143 |
| Pressure loss — rear left | `warnings.tires.pressureLossRearLeft(on)` | 141 |
| Pressure loss — rear right | `warnings.tires.pressureLossRearRight(on)` | 140 |
| Pressure loss — all tyres | `warnings.tires.pressureLossAllTires(on)` | 147 |
| Tyre pressure monitoring fault | `warnings.tires.tpmsFault(on)` | 149 |
| RDC reset in progress | `warnings.tires.tpmsReset(on)` | 192 |
| Check tyre pressure | `warnings.set(265, on)` | 265 |
| Tyre inflation note (orange) | `warnings.set(955, on)` | 955 |
| TPMS warning lamp (lamp only, no message) | `warnings.setTpmsLamp(on)` | 336 |

</details>

<details>
<summary><b>Speed and cruise control</b> (7)</summary>

| Message | Library call | CC |
|---|---|---:|
| Speed limiter (red) | `warnings.speed.speedLimiterRed(on)` | 2 |
| Speed limiter (yellow) | `warnings.speed.speedLimiterYellow(on)` | 3 |
| Set speed exceeded | `warnings.speed.speedExceeded(on)` | 78 |
| Cruise control | `warnings.speed.cruiseControl(on)` | 85 |
| Cruise control — be careful (red) | `warnings.set(1, on)` | 1 |
| Cruise control — brake manually (red) | `warnings.set(443, on)` | 443 |
| Cruise control (orange) | `warnings.set(592, on)` | 592 |

</details>

<details>
<summary><b>Front lights</b> (10)</summary>

| Message | Library call | CC |
|---|---|---:|
| Left low beam | `warnings.frontLights.leftLowBeam(on)` | 120 |
| Right low beam | `warnings.frontLights.rightLowBeam(on)` | 121 |
| Left high beam | `warnings.frontLights.leftHighBeam(on)` | 128 |
| Right high beam | `warnings.frontLights.rightHighBeam(on)` | 130 |
| Position light | `warnings.frontLights.positionLights(on)` | 131 |
| Front fog light | `warnings.frontLights.fogLights(on)` | 126 |
| Front left turn signal | `warnings.frontLights.leftTurnSignal(on)` | 122 |
| Front right turn signal | `warnings.frontLights.rightTurnSignal(on)` | 119 |
| Cornering light fault | `warnings.set(295, on)` | 295 |
| Light sensitivity changed (red) | `warnings.set(377, on)` | 377 |

</details>

<details>
<summary><b>Rear lights</b> (12)</summary>

| Message | Library call | CC |
|---|---|---:|
| Left tail light | `warnings.rearLights.leftTailLight(on)` | 123 |
| Right tail light | `warnings.rearLights.rightTailLight(on)` | 118 |
| Left brake light | `warnings.rearLights.leftBrakeLight(on)` | 136 |
| Right brake light | `warnings.rearLights.rightBrakeLight(on)` | 134 |
| Brake light control fault | `warnings.rearLights.brakeLightControlFault(on)` | 148 |
| Rear left turn signal | `warnings.rearLights.leftTurnSignal(on)` | 116 |
| Rear right turn signal | `warnings.rearLights.rightTurnSignal(on)` | 125 |
| Reverse light | `warnings.rearLights.reverseLight(on)` | 115 |
| Rear fog light | `warnings.rearLights.fogLights(on)` | 114 |
| Position lights on (information) | `warnings.rearLights.positionLightsOn(on)` | 113 |
| Brake/tail light right fault (yellow) | `warnings.set(345, on)` | 345 |
| Two brake lights / right brake light fault | `warnings.set(373, on)` | 373 |

</details>

<details>
<summary><b>Trailer and tow bar</b> (8)</summary>

| Message | Library call | CC |
|---|---|---:|
| Tow bar electrical system | `warnings.trailer.towBarElectrical(on)` | 75 |
| Trailer — rear lights | `warnings.trailer.rear(on)` | 4 |
| Trailer — turn signals | `warnings.trailer.turnSignals(on)` | 6 |
| Trailer — brake lights | `warnings.trailer.stop(on)` | 8 |
| Trailer — fog light | `warnings.trailer.fogLights(on)` | 9 |
| Trailer — reverse light | `warnings.trailer.reverseLight(on)` | 90 |
| Trailer — left turn signals and brake | `warnings.set(404, on)` | 404 |
| Tow hitch — warning state (red) | `warnings.set(423, on)` | 423 |

</details>

<details>
<summary><b>Seat belts and airbags</b> (12)</summary>

| Message | Library call | CC |
|---|---|---:|
| Driver seat belt warning | `warnings.seatBelts.driver(on)` | 77 |
| Fasten seat belts | `warnings.seatBelts.fastenSeatBelts(on)` | 91 |
| Passenger safety system | `warnings.seatBelts.passenger(on)` | 109 |
| Rear safety system | `warnings.seatBelts.rear(on)` | 94 |
| Passive safety system | `warnings.seatBelts.passiveSafety(on)` | 97 |
| Airbag warning light (without message) | `warnings.seatBelts.airbag(on)` | 181 |
| Fasten seat belt (2) | `warnings.set(389, on)` | 389 |
| Driver passive safety system (red) | `warnings.set(108, on)` | 108 |
| Driver seat backrest not locked (red) | `warnings.set(279, on)` | 279 |
| Seat backrest monitoring (yellow) | `warnings.set(301, on)` | 301 |
| Rear seat not locked (red) | `warnings.set(414, on)` | 414 |
| Airbag ECU test — cannot deploy (red) | `warnings.set(464, on)` | 464 |

</details>

<details>
<summary><b>Battery and electrical system (hybrid)</b> (25)</summary>

| Message | Library call | CC |
|---|---|---:|
| Battery charging fault | `warnings.electrical.chargingFault(on)` | 213 |
| Battery discharged (yellow) | `warnings.electrical.batteryDischarged(on)` | 229 |
| Electrical system fault | `warnings.electrical.electricalSystemFault(on)` | 223 |
| Insulation fault (high voltage) | `warnings.electrical.highVoltageInsulationFault(on)` | 224 |
| Communication fault | `warnings.electrical.communicationFault(on)` | 233 |
| Risk of power supply interruption (yellow) | `warnings.set(305, on)` | 305 |
| Replace battery (red) | `warnings.set(460, on)` | 460 |
| Battery not charging (yellow) | `warnings.set(960, on)` | 960 |
| Switch ignition on to charge (orange) | `warnings.set(588, on)` | 588 |
| High-voltage system switched off (red) | `warnings.set(636, on)` | 636 |
| HV system switched off (yellow) | `warnings.set(832, on)` | 832 |
| HV battery charge --- (yellow) | `warnings.set(685, on)` | 685 |
| Low HV battery charge (orange) | `warnings.set(900, on)` | 900 |
| Drive system — stop carefully (red) | `warnings.set(568, on)` | 568 |
| Drive system — drive slowly (yellow) | `warnings.set(800, on)` | 800 |
| Drive system — watch remaining range (yellow) | `warnings.set(844, on)` | 844 |
| Drive system — have checked soon (red) | `warnings.set(852, on)` | 852 |
| Limited remaining driving time --- min (yellow) | `warnings.set(761, on)` | 761 |
| Charging not possible (yellow) | `warnings.set(804, on)` | 804 |
| Check charging cable (yellow) | `warnings.set(808, on)` | 808 |
| Heating/cooling only when parked (orange) | `warnings.set(881, on)` | 881 |
| Range Extender — maintenance (orange) | `warnings.set(897, on)` | 897 |
| Maintenance — remaining time --- min (orange) | `warnings.set(898, on)` | 898 |
| NEDC range test finished — discharge (orange) | `warnings.set(911, on)` | 911 |
| Stop carefully — fire hazard (red) | `warnings.set(970, on)` | 970 |

</details>

<details>
<summary><b>Driver assistance</b> (12)</summary>

| Message | Library call | CC |
|---|---|---:|
| Night Vision camera fault (yellow) | `warnings.set(356, on)` | 356 |
| Night Vision limited availability (orange) | `warnings.set(466, on)` | 466 |
| Collision warning off (orange) | `warnings.set(626, on)` | 626 |
| Distance information system faulty (yellow) | `warnings.set(757, on)` | 757 |
| Distance information unavailable (orange) | `warnings.set(812, on)` | 812 |
| Pedestrian warning fault (yellow) | `warnings.set(849, on)` | 849 |
| Parking assistant — park manually (2) | `warnings.set(883, on)` | 883 |
| Automatic PDC fault (yellow) | `warnings.set(888, on)` | 888 |
| Traffic jam assistant — motorways only (orange) | `warnings.set(910, on)` | 910 |
| Mode not possible (orange) | `warnings.set(871, on)` | 871 |
| --- ! (orange) | `warnings.set(838, on)` | 838 |
| N.T.A. (US) (orange) | `warnings.set(923, on)` | 923 |

</details>

<details>
<summary><b>Service and comfort</b> (4)</summary>

| Message | Library call | CC |
|---|---|---:|
| Service due | `warnings.serviceMessages.serviceDue(on)` | 41 |
| Wiper fault | `warnings.serviceMessages.wiperFault(on)` | 183 |
| Parking assistant — park manually | `warnings.serviceMessages.parkingAssist(on)` | 195 |
| Instrument cluster (red) | `warnings.set(60, on)` | 60 |

</details>

<details>
<summary><b>Special vehicles (armoured)</b> (11)</summary>

| Message | Library call | CC |
|---|---|---:|
| Armoured door / boot open | `warnings.special.armoredDoor(on)` | 150 |
| Emergency exit faulty | `warnings.special.emergencyExitFault(on)` | 193 |
| Fire suppression system fault | `warnings.special.fireSuppressionFault(on)` | 226 |
| Gas alarm — leave vehicle | `warnings.special.gasAlarm(on)` | 221 |
| Protection systems faulty | `warnings.special.safetySystemsFault(on)` | 232 |
| Panic alarm faulty | `warnings.special.panicAlarmFault(on)` | 234 |
| Lighting fault (red) | `warnings.special.lightingFault(on)` | 231 |
| Gas alarm — fresh-air system on | `warnings.set(151, on)` | 151 |
| Fresh-air system not working (yellow) | `warnings.set(156, on)` | 156 |
| Danger — CO2 concentration (yellow) | `warnings.set(507, on)` | 507 |
| Caution — protection systems inactive (orange) | `warnings.set(511, on)` | 511 |

</details>


---

## Using the library in your own sketch

The library works without the app. A minimal sketch:

```cpp
#include <SPI.h>
#include <mcp2515.h>
#include <BMWF30Bench.h>

MCP2515 can(10);                                     // MCP2515 CS on D10
BMWF30Bench cluster(can, 10, CAN_500KBPS, MCP_8MHZ);
bool done = false;

void setup() {
  cluster.clusterStart(true);                        // CAN, defaults, needle sweep
}

void loop() {
  cluster.update();                                  // keep calling, no delay()

  if (!done && cluster.startupReady()) {             // once, after the needle sweep
    done = true;
    cluster.powertrain.setRpm(2500);
    cluster.powertrain.setSpeed(60);
    cluster.powertrain.setGear(BMWF30Bench::GEAR_D);
    cluster.fuel.setPercent(65);
    cluster.warnings.engine.checkEngine(true);
  }
}
```

---

## Examples

Open them in *File → Examples → BMWF30 6WA Cluster Library*. Each one runs on the same Nano + MCP2515 setup and accepts simple commands in the Serial Monitor (115200 baud).

| Example | What it shows |
|---|---|
| `BMWF30_SerialBridge` | Firmware for `BenchApp.py`: every feature over USB serial |
| `Basic` | Minimal sketch with commented calls to most functions |
| `CruiseControl` | Cruise control, speed limiter, flashing LIMIT, set-speed number |
| `SeatBelts` | Driver warning and the three rear seat-belt icons |
| `Hybrid` | eDrive modes, battery level, CHARGE bars, charging screen (330e) |
| `CheckControlCatalog` | Check Control messages switched by name and by number, TPMS lamp |
| `Showcase` | Cycles through all newer features and sets the clock |

---

## Serial commands

The bridge also accepts plain-text commands in the Arduino Serial Monitor (115200 baud, newline). Type `help` for the list.

<details>
<summary><b>Command reference</b></summary>

| Command | Example | Description |
|---|---|---|
| `rpm` | `rpm 2500` | Set engine RPM |
| `speed` | `speed 60` | Set vehicle speed in km/h |
| `gear` | `gear D`, `gear M3` | Set gear |
| `mode` | `mode sport` | Set driving mode |
| `consumption` | `consumption 7.5` | Instant fuel consumption needle in l/100km (`7,5` also works) |
| `cruise` | `cruise 1 100` | Enable cruise control and set target speed |
| `limiter` | `limiter 1 50 1` | Speed limiter ON, 50 km/h, flashing LIMIT (last argument optional) |
| `setnum` | `setnum 65535` | Set-speed number on display: ms after a change, `65535` always (`0` = library does not send it) |
| `edrive` | `edrive save` | eDrive mode: `auto`, `max`, `save` |
| `aoff` | `aoff 1` | "A OFF" auto start-stop lamp |
| `epower` | `epower 1` | "ePower" message |
| `battery` | `battery 65` | High-voltage battery level 0–100 % |
| `chgbars` | `chgbars 2` | CHARGE bars 0–3 |
| `chgnudge` | `chgnudge 0` | 10 rpm nudge that refreshes the CHARGE bars (1 on, 0 off) |
| `chgscreen` | `chgscreen 1` | Charging screen (1 show, 0 hide — the gauge fades out) |
| `fla` | `fla 1` | High beam assistant icon |
| `belt` | `belt rl 1` | Rear seat belt `rl`/`rm`/`rr` fastened (1) or not (0) |
| `belts` | `belts 0 1 1`, `belts hide` | All rear belts (left middle right) or hide the rear icons |
| `clock` | `clock 2026-12-18 20:15:00` | Write date and time into the cluster |
| `timefmt` | `timefmt 24` | Clock format `12`, `24` or `keep` |
| `handbrake` | `handbrake 1` | Set parking brake |
| `trip reset` | `trip reset` | Reset simulated trip distance |
| `trip freeze` | `trip freeze 1` | Freeze/unfreeze simulated trip distance |
| `light` | `light lowBeam 1` | Set a lighting state |
| `blink` | `blink A` | Set indicators: `L`, `R`, `A` or `0` |
| `backlight` | `backlight 80` | Set cluster illumination, 0–100 |
| `coolant` | `coolant 90` | Set coolant temperature |
| `lang` | `lang en` | Set cluster language: `en`, `pl` or `de` |
| `fuel` | `fuel 35` | Set fuel percentage |
| `fuelmap` | `fuelmap stock` | Select `correction` or `stock` fuel map |
| `fuelraw` | `fuelraw 18 18` | Set raw left/right fuel values |
| `fuelpct` | `fuelpct` | Return to percentage-based fuel mode |
| `fuelfast` | `fuelfast` | Perform quick fuel update sequence |
| `fuelauto` | `fuelauto 1` | Enable/disable automatic ignition cycling after fuel changes |
| `ign` | `ign 1` | Set ignition state |
| `cycle` | `cycle 3000` | Timed ignition cycle in milliseconds |
| `cc` | `cc 34 1` | Switch any Check Control message by its code (0–1023) |
| `ccoff` | `ccoff` | Clear all active Check Control messages |
| `cclist` | `cclist` | Print active Check Control message codes |
| `door` | `door fl 1` | Set door/body opening warning (`fl`, `fr`, `rl`, `rr`, `hood`, `trunk`, `all`) |
| `abs` | `abs 1` | Set ABS fault simulation flag |
| `eps` | `eps 1` | Set EPS fault simulation flag |
| `tpms` | `tpms 1` | TPMS warning lamp (CC 336) |
| `c586` | `c586 1` | Enable/disable repeated CC 586/585 clearing |
| `onboardcomputer` | `onboardcomputer` | Send a timed BC button sequence |
| `bc_down` / `bc_up` | `bc_down` | Hold or release the BC button state |
| `scan cc` | `scan cc 1 999 1500` | Scan Check Control values |
| `scan rdc` | `scan rdc 1 0 255` | Scan a selected RDC byte |
| `scan pause` | `scan pause` | Pause scanner |
| `scan resume` | `scan resume` | Resume scanner |
| `scan next` / `scan prev` | `scan next` | Step scanner forward/backward |
| `scan stop` | `scan stop` | Stop scanner |
| `rx` | `rx 1` | Enable/disable RX monitoring |
| `report` | `report 500` | Set serial report interval; `0` disables reports |
| `fast` / `slow` | `fast 1` | Enable/disable periodic CAN frame group |
| `state` / `status` | `state` | Print state and active Check Control values |
| `ping` | `ping` | Connection test; replies `PONG` |
| `defaults` | `defaults` | Restore default simulated state |
| `help` | `help` | Print command help |

Check Control messages are switched by their number from the [catalog](#check-control-catalog), e.g. `cc 34 1`. The `warning NAME` command from 1.5 was removed: the names now live only in the app, which frees flash on the Nano.

</details>

---

## Known limitations

- **CC 586 "Drivetrain no restart"** comes back every minute or two on the bench. The cluster misses the hybrid control units that a real car has. The library keeps clearing it (`setClearCode586`), but it cannot stop it completely.
- **Not a full hybrid simulator.** The library drives the hybrid *displays* only. The boost side of the power meter and the electric range are not implemented.
- **Charging screen:** never send the "plugged in" state (`0x3B4` = 2) all the time yourself. The cluster then freezes the battery level and CHARGE bars. `setChargingScreen()` handles this correctly. If a cluster gets stuck anyway, see [Troubleshooting](#troubleshooting).
- **Speed limit signs, lane departure and "hands on the wheel" messages** come from the camera module (KAFAS) on its own frames, not as Check Control codes. They are not available.
- **Some Check Control codes show nothing** on the cluster. They are shown only on the central display (CID) or need a different coding.
- **Instant consumption needle:** the cluster counts the fuel in steps of about 0.2 ml, so the needle moves ±1 l/100km even at a constant value. The formula was fitted on the test cluster (see `FRAMES.txt`, frame `0x2C4`). Below about 8 km/h the cluster shows 0.
- **The cluster has its own fuel estimate.** It combines the fuel level (`0x349`) with the fuel it thinks was used (`0x2C4` counter × distance). A long drive with a high consumption and a constant fuel level drags its estimate down, and it can learn a correction that survives a 12 V cycle for a while. If the gauge drifts, set the fuel level again or use *Refuel now*; `fuel.clusterLitres()` shows what the cluster thinks.
- **One test cluster.** Everything was verified on one 2017 330e 6WA cluster. Other part numbers, software levels or codings may behave differently.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `MCP2515 initialization failed` | Check the SPI wiring (D10–D13), 5V/GND and the crystal setting (`MCP_8MHZ` / `MCP_16MHZ`) |
| App cannot connect | Wrong port, bridge not uploaded, or the port is used by another program (close the Serial Monitor) |
| App shows a firmware version warning | Upload the bridge from the same release as the app |
| Needles do not move | Check CAN-H / CAN-L, the 12 V supply and wait for `READY` |
| CHARGE bars do not change | Keep the bars refresh on (`setChargeBarsRpmNudge(true)`) and RPM above 100 |
| Battery level and CHARGE bars frozen, CC 586 keeps coming | The cluster is stuck in "plugged in". Disconnect the cluster's 12 V **and** the Arduino USB together for at least 1 minute |
| Date/time reminder on the display | Set the clock once: *Clock & date → Set from PC time* |
| Fuel needle reacts slowly | Normal cluster damping (about 20–30 s at standstill, much slower while driving). Use *Refuel now* (`fuel.quickUpdate()`) |
| Fuel needle does not react at all after power-on | 1.8.0 runs a start-up sequence that unlocks the gauge. If it still does not move, check `cfl=` in the bridge state (`state`): it is the cluster's own fuel estimate in litres |
| Hybrid features do nothing | They need a hybrid (330e) cluster |

---

## Tested

Release 1.8.0:

- All 7 examples build for Arduino Nano. The Serial Bridge uses about 28.7 kB of the 30 kB flash and 1092 bytes of RAM.
- Fuel gauge on the 330e test cluster: reacts to the first change after power-on; at standstill the cluster's own estimate (`0x330`) follows 25 % → 10 L and 75 % within about 20 s.
- Instant consumption needle (SPORT mode), set to 10 l/100km: 8, 10, 15, 20, 25, 30, 50, 100, 150 and 200 km/h all read 9–11; 15 and 20 l/100km at 100 km/h read 15 and 20.

Release 1.7.0:

- All 7 examples build for Arduino Nano with all compiler warnings enabled and no warnings from the library or the examples. The Serial Bridge uses about 28.4 kB of the 30 kB flash and 1087 bytes of RAM.
- Instant consumption needle on the 330e test cluster (SPORT mode): 5, 10 and 15 l/100km at 100 km/h and 10 l/100km at 50 km/h read correctly.

Release 1.6.0:

- On the 330e test cluster: gauges, gears and modes, lights, high beam assistant, turn signals, cruise control and limiter, seat belts, TPMS lamp, all 194 Check Control messages from the catalog (checked one by one), clock write and read-back, eDrive modes, A OFF, ePower, battery level, CHARGE bars and the charging screen.

**Changes in 1.8.0 (general fixes):**

- **Fuel gauge works right after power-on.** After a power-up the cluster ignored fuel level changes until it had seen several of them. The start-up sequence now toggles the level a few times (8 s) before `READY`.
- **Instant consumption needle re-calibrated.** Before, it never went above about 10–12 l/100km and read too low at low speed. Now it reads the set value from 8 km/h up to the end of the scale (20 l/100km).
- **Default fuel map is now the CarCluster map** (`FUEL_MAP_STOCK`: 0 % → 37, 50 % → 18, 100 % → 4). The correction map ends at 4 instead of 3, because values outside 4–37 can freeze the needle.
- **New: the cluster's own fuel estimate** from its frame `0x330`: `fuel.clusterLitres()`, `fuel.clusterRangeKm()`, bridge state fields `cfl=` and `crng=`.
- **App:** new *Warning lamps* page; *Check Control* page with a colour dot per message, a colour legend and *Expand all / Collapse all*.

**Changes in 1.7.0:**

- **Instant fuel consumption needle** works: `powertrain.setFuelConsumption(l/100km)`, bridge command `consumption`, slider on the app's *Engine & gears* page (0–20 l/100km, the end of the gauge scale). The cluster calculates the reading itself from the injected-fuel counter in frame `0x2C4` and the road speed.
- New file `FRAMES.txt`: every CAN frame the library sends and receives, byte by byte, with CRC, timing and order, and which library function uses which frame.

**Changes in 1.6.0:**

- **TPMS lamp** works: it is Check Control code 336 (lamp only). The old `0x369` method did nothing on this cluster and was removed together with the `tpmsset` command.
- New message **"Ignition on"** (CC 335): `warnings.starting.ignitionOn(on)`.
- **95 new Check Control messages** found on the cluster and added to the app and the catalog (hybrid / high voltage, driver assistance, AdBlue, roof, seats and more).
- `warnings.set(code, on)` now accepts **any code 0–1023** (before: 1–255 plus a short list).
- The bridge no longer stores message names. The app sends `cc CODE 0/1`, and the `warning NAME` command was removed. This saves about 2.5 kB of flash.
- The Serial Bridge attaches an optional BC button on **D7** (button to GND, internal pull-up).
- **The app is translated into Polish and German.** It always uses the language set on the cluster.
- Fixed: on some Linux desktops (IBus input method) the app froze at start and never connected.

**Changes in 1.5.0:** the lights frame is sent every 50 ms instead of 250 ms, so the high beam lamp reacts faster. The turn-signal buttons (D5/D6) were removed. The BC button is no longer attached by default, so the project needs no buttons.

---

## Disclaimer and license

For bench use only. This is not a diagnostic tool and must not be connected to a vehicle that is being driven. Wire and power the cluster at your own risk.

Licensed under the [GNU GPL v3](LICENSE).
