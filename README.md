# In-Car Dashboard

A standalone telemetry display for a car: a custom 4-layer STM32 board with a 2.8" TFT, a 6-axis IMU, an environmental sensor and a GPS module. It powers from the car's 12 V socket through an ordinary USB-C car charger, starts a fresh session on every power-on with no buttons, shows live driving numbers, and writes a summary of each drive to an SD card.

![Board, 3D view from the top](docs/3Dside.jpeg)

## What it shows and records

**Live, on the screen**
- A G-meter: a dot for the acceleration you feel, scaled so 0.75 g reaches the edge, its magnitude, and the session's hardest braking, acceleration and cornering each way around the ring
- Speed, session maximum and distance (GPS)
- Temperature, humidity and pressure (BME680), with the board's own heat taken off the temperature
- Air quality as an IAQ index (BME680 through Bosch's BSEC), coloured by the datasheet's air-quality bands, with BSEC's calibration progress next to it until it is done
- Local time, time since power-up, satellites and HDOP, position and altitude (GPS fused with the barometer); the GPS flag turns green, amber or red with the quality of the fix

**Per drive, on the SD card** — one file, `SESSIONS.JSON`, a single valid JSON document with one fixed-size block per drive:
- Start time (UTC and local), duration, moving time, distance, top speed
- Hardest acceleration, braking and cornering, worst lateral load against the car's rollover limit
- Peak pitch and roll and how close they came to the car's limits
- Temperature, pressure and humidity min/max/average; climb and descent
- Average IAQ, CO2 equivalent and breath-VOC equivalent, counting only the samples BSEC called calibrated
- A `faults` section with every init result and error counter, so a drive that went wrong says so in its own record

A second file, `GPSDIAG.CSV`, keeps one line per second for every drive (fix, satellites, HDOP, the receiver's speed against the trip's, coasting, distance, pitch and roll, GPS and fused altitude, pressure), so a drive can be replayed and checked afterwards.

The record is rewritten in place every 10 s, because the car cuts power without warning. A cut can only ever damage the current drive's block, and the two writes that move the closing bracket are ordered so an interrupted one repairs itself on the next boot.

## Hardware

| Part | Role | Interface |
|---|---|---|
| STMicroelectronics STM32F446RCT6 | Cortex-M4F MCU, 180 MHz part run at 168 MHz, 256 KB flash, 128 KB RAM | — |
| STMicroelectronics LSM6DSOTR | 6-axis accelerometer + gyroscope | I2C1, data-ready on INT1 |
| Bosch Sensortec BME680 | Temperature, pressure, humidity, gas; air quality through Bosch BSEC | I2C1 |
| Quectel L76L-M33 | GPS + GLONASS + Galileo receiver, 5 Hz NMEA (1 Hz fallback) | USART1, 115200 baud (boots at 9600) |
| GPS ANT-1 chip antenna | Passive GNSS antenna | RF_IN |
| KMRTM28028-SPI / MSP2807 | 2.8" 320×240 TFT, ILI9341 driver, full-size SD socket | SPI1 (display), SPI2 (SD) |
| Microchip MCP1825ST-3302E | 3.3 V LDO | — |
| GCT USB4930-00-A | USB-C: power, and a USB CDC debug console | USB OTG FS |
| Keystone 3003 | Coin-cell holder for the GPS backup supply | V_BCKP |

Protection on the 5 V input: a series Schottky against reverse polarity, a TVS diode and a 220 µF tantalum bulk capacitor. Five expansion headers (I2C, SPI3/I2S3, USART6, CAN1, two 32-bit timer channels) carry the protected 5 V rail for future add-on boards. Debugging goes through a 4-pin SWD header with an ST-Link; flashing works over that or over the USB-C port alone (see Building and flashing).

- **PCB:** 4-layer FR4, 1.6 mm, ENIG (two LGA sensors), 61.6 × 95.79 mm. Solid ground on In1, 3.3 V pour on In2. Made at JLCPCB.
- **Schematic:** three sheets, pictured below, or open the KiCad project.
- **Parts list:** [`docs/bom.csv`](docs/bom.csv), with manufacturer part numbers.

<p>
  <img src="docs/3Dtop.jpeg" width="49%" alt="Board, side view">
  <img src="docs/3Dbottom.jpeg" width="49%" alt="Board as made, bottom view, with the IMU on the underside">
</p>

**Display mounting.** The display module is not soldered to the board and does not appear in the renders: female 2.54 mm sockets are soldered into all 18 LCD1 positions (the 14-pin display and touch row and the 4-pin SD row), and male headers on the module's own PCB plug into them, so the screen stacks face-up on top of the main board and can be lifted off. The board's four M3 holes match the module's 44 × 76.08 mm hole pattern, so one set of screws through the lid clamps the display, printed spacer tubes and board together (see Case).

### Case

A two-part 3D-printed enclosure. The bottom tray holds the board on four bosses, with the USB-C opening on one side, intake vents at the BME680 end and exhaust vents at the far end. The lid carries the display window and a notch for the SD card. Four printed spacer tubes sit between the board and the display, and four 3 × 30 mm wood screws, their tips cut about 2.5 mm shorter (3 × 25 mm was too short), clamp the whole stack from the lid down into the bosses, so the only visible fasteners are flush in the lid. The lid stays clear of the lifted GPS antenna, and the GPS works practically the same with the case closed. All the parts are printed and the case is closed. In the car it is held on the dash with double-sided tape; there is no dedicated mount yet.

Sources (FreeCAD 1.1): [`bottom_tray.FCStd`](hardware/case/bottom_tray.FCStd), [`top_case.FCStd`](hardware/case/top_case.FCStd), [`spacer_tube.FCStd`](hardware/case/spacer_tube.FCStd), with a STEP export of each next to it for other CAD tools. Dimensions, load path and print settings are in [`docs/dash_case.md`](docs/dash_case.md).

![The case as modelled: lid on the tray, without the board or display](docs/case_assembly.jpeg)

![Board in the bottom tray](docs/case_pcb_side.jpeg)

### Schematic and layout

![Schematic sheet 1: MCU, power input, USB-C and SWD](docs/stm32_main_page.jpeg)

![Schematic sheet 2: IMU, environmental sensor, GPS, backup cell and expansion headers](docs/sensors.jpeg)

![Schematic sheet 3: display and SD card module](docs/display.jpeg)

![PCB layout, top view](docs/pcb.jpeg)

### Known issues on this revision

- **No copper keepout under the GPS antenna** *(fixed in the files)*. The antenna's datasheet asks for a copper-free corner on all layers; on the boards as made it was missed. With solid copper underneath, the module heard nothing, so on the assembled board the chip antenna is lifted about 1 cm above its pads on two wire stubs; it fixes with 9–16 satellites that way. The KiCad files here already carry the keepout, a 13.2 × 20 mm copper-free area on all four layers under the antenna, so the layout picture above shows the corrected board.
- **The display module never drives its SDO line,** so register reads return `0xFF`. The firmware treats the ID check as advisory; writes work normally.
- **The IMU sits on the underside of the board** *(moved in the files)*. On the boards as made it is on the underside, so the firmware's axis map flips two axes, which surprises anyone reading raw values. The KiCad files now put it and its two decoupling capacitors on the top side, leaving the bottom clear; a board made from them needs a different axis map (see `firmware/App/fusion/vehicle_axes.h`).
- **The backup-cell holder makes poor contact, and only suits a rechargeable cell as built.** The Keystone 3003 has no negative contact of its own: the cell sits on a bare pad that needs a dome of solder. The board also trickle-charges the cell through D3, so fit an ML2032, or remove D3 before fitting a CR2032. Without a working cell everything still runs, but every GPS start is a cold one (up to a few minutes to a fix).
- **A watchdog reset starts a new session record.** The firmware cannot tell a reset from a fresh power-on, so one drive would end up as two records. The reset cause is printed on the console at boot; the record block has no room left for a flag yet.
- **The USB bootloader needs the display plugged in.** Without the module on its sockets, `dfu` restarts the board but no DFU device appears, most likely because the bootloader takes the floating display SPI pins for another boot interface.
- **I2C can hang after a debugger reset.** An attach that resets the MCU mid-transfer can leave a sensor holding SDA low, which reads as both sensors failing at once. A full power cycle clears it; clocking the bus free before I2C init is not written yet.

## Firmware

C on STM32 HAL (CubeMX-generated init) and FreeRTOS through CMSIS-RTOS2, built with CMake and arm-none-eabi-gcc.

A boot task runs the whole init, then starts one task per job and ends. From highest priority to lowest:
- **watchdog** — reloads the hardware watchdog every 250 ms, but only while every other task keeps checking in on time
- **IMU** — woken by the IMU's own data-ready interrupt at about 105 Hz; each sample is mapped from sensor axes to vehicle axes (ISO 8855: X forward, Y left, Z up), run through the attitude filter, then handed to the trip statistics. It is the only task that touches the filter, the statistics and the altitude; GPS fixes and BME680 samples reach it through queues
- **GPS** — drains the UART ring buffer every 10 ms and parses NMEA sentences
- **environment** — runs the BME680 at the times and heater settings Bosch's BSEC asks for (every 3 s), sleeps while it measures, and hands BSEC's learned state to the logger every 10 minutes
- **display** — redraws at 20 Hz, band by band, with no framebuffer
- **console** — the once-a-second status block over USB
- **logger** — rewrites the session record on the SD card every 10 s, appends the per-second GPS log, and saves BSEC's state

Each task publishes what it knows into one shared snapshot behind a mutex, and the display, console and logger read copies of it. A card write can take up to 250 ms; with the logger at the bottom, it no longer delays a single IMU sample.

| Stack | Modules |
|---|---|
| Sensors | `i2c_bus` → vendor drivers (ST `lsm6dso`, Bosch `BME68x`) → platform glue → `imu`, `env`; `air` (Bosch BSEC: IAQ, eCO2, breath VOC, heat-compensated temperature and humidity) |
| GPS | `uart_bus` (interrupt-driven ring buffer, baud switched at runtime) → `nmea` (parser and PMTK command builder) → `gps` |
| Fusion and statistics | `attitude` (complementary filter, full Euler kinematics, mount rotation), `trip` (distance, peaks, lean, rollover margins, GPS-dropout coasting), `elevation` (GPS altitude fused with barometric pressure), `lever` (takes out the push the sensor feels from sitting away from the car's centre) |
| Display | `lcd` (ILI9341 over SPI) → `gfx` (band renderer, dirty rectangles) → `screen` |
| Storage | `sd_spi` (SD SPI mode, CRC on every command and block) → FatFs → `session_record` → `session_log`; `air_slot` → `air_store` (BSEC's learned state in `BSEC.BIN`, two CRC-checked slots written in turn); `diag_line` → `diag_log` (`GPSDIAG.CSV`) |
| Console | `usb_serial` (printf over USB CDC, and the `dfu` command) → `console`; `dfu_boot` (restart into the chip's USB bootloader) |
| RTOS | `app_tasks` (boot sequence and task loops), `app_state` (shared snapshot, queues, I2C mutex), `watchdog` (per-task check-ins) |

Everything with no hardware in it is host-testable and tested on a PC, 355 checks across ten modules: `nmea`, `attitude`, `trip`, `elevation`, `lever`, `gfx`, `sd_crc`, `session_record`, `air_slot`, `diag_line`. Expected values come from independent derivations rather than restatements of the code under test. Car- and mount-specific constants (axis map, calibration, wheelbase, track, centre-of-gravity height) live in one header, `firmware/App/fusion/vehicle_axes.h`, explained in [`docs/vehicle_info.md`](docs/vehicle_info.md).

Some decisions worth knowing before changing anything:
- **Pitch and roll come from accelerometer and gyroscope fused.** The car's own acceleration is subtracted first, using GPS speed and speed × yaw rate, so braking and cornering don't read as tilt.
- **Every GPS fix is graded before it is used.** A fix with fewer than 5 satellites, HDOP above 5 or no real position is refused and the speed coasts on the accelerometer instead; a usable one has its speed floored at 3 km/h on a good fix rising to 10 km/h at HDOP 2.5, because a poor fix wanders by several km/h at rest. Both are applied once, where the fix enters the trip statistics.
- **Climb and descent come from the barometer alone.** The GPS height after a cold start drifts by up to hundreds of metres over minutes, and counting that as climb was a real bug. The GPS height only corrects the displayed altitude on a good fix (HDOP 2.0 or better, 7 or more satellites).
- **The mount is calibrated in the car,** with the board's rest reading measured in both directions on the same spot and averaged, so a sloping parking space cancels out. This only works with a rigid mount: a case that moves shifts the zero, and the lever-arm correction then takes its wobble for the car turning and overstates the g peaks.

The reasoning behind these and most other choices, written down while I learned embedded from scratch, is in [`docs/notes.md`](docs/notes.md); code comments that say "see docs/notes.md" point there.

## Repository layout

```
firmware/            STM32 firmware (CMake, CubeMX project dashboard_firmware.ioc)
  App/               hand-written code, one folder per subsystem:
    sensors/         I2C bus, LSM6DSO and BME680
    gps/             UART ring, NMEA parser, GPS module
    fusion/          pitch/roll, trip stats, elevation, the car's constants
    display/         ILI9341 driver, band renderer, screen layout
    storage/         SD card over SPI, session record and log
    console/         USB serial console
    rtos/            FreeRTOS tasks, shared state, watchdog
    drivers/         vendor sensor drivers (ST, Bosch), unmodified; BSEC goes in drivers/bsec/
    fonts/           generated bitmap fonts
  Core/ Drivers/ FATFS/ Middlewares/ USB_DEVICE/   CubeMX- and ST-generated
  tests/             host tests, each file carries its own compile line
  tools/             font generator
hardware/
  pcb/               KiCad 10 project in_car_dashboard
  libraries/         custom symbols, footprints and 3D models used by the board
  case/              FreeCAD sources and STEP exports of the tray, lid and spacer tubes
docs/                case design note, the car's numbers and what each one is used for, my notes
                     from building it, schematic and board pictures, renders, BOM
```

## Building and flashing

Requirements: CMake ≥ 3.22, Ninja, and `arm-none-eabi-gcc` on the `PATH` (STM32CubeCLT provides all three).

```sh
cd firmware
cmake --preset Debug
cmake --build build/Debug
```

The output is `build/Debug/dashboard_firmware.elf`.

**Air quality needs Bosch's BSEC2 library, which is not in this repository** (it is closed source under Bosch's licence). Without it the firmware still builds and runs: the BME680 gives raw temperature, humidity, pressure and gas resistance, and the IAQ field stays empty. To add it, download **BSEC2 2.6.1.0** from Bosch Sensortec's BSEC page (a licence click-through), unzip it and copy the whole package to `firmware/App/drivers/bsec/`, so that `firmware/App/drivers/bsec/algo/bsec_IAQ/bin/gcc/Cortex_M4F/libalgobsec.a` exists. CMake finds it on the next configure (`BSEC found - air quality on`) and links the Cortex-M4F hard-float build with the `bme680_iaq_33v_3s_4d` config. The folder is in `.gitignore`.

Flash it over SWD with an ST-Link: from an IDE (CLion with the STM32 plugin, or STM32CubeIDE), or with STM32CubeProgrammer. Without a probe, the chip's own USB bootloader works over the same USB-C cable, case closed: open the serial console, type `dfu` and Enter, close the terminal, then run the commands below (the display module has to be plugged in for the bootloader to show up). If the firmware on the board is broken, hold BOOT0 high while plugging in instead.

```sh
cd firmware
arm-none-eabi-objcopy -O binary build/Debug/dashboard_firmware.elf firmware.bin
dfu-util -l
dfu-util -a 0 -s 0x08000000:leave -D firmware.bin
```

`dfu-util -l` should list `@Internal Flash`. The serial console is the USB-C port itself, at `/dev/cu.usbmodem*` on macOS; the baud rate is ignored.

Host tests build with any C11 compiler. For example:

```sh
cd firmware
cc -std=c11 -Wall -Wextra -I App/fusion -I App/gps tests/test_trip.c App/fusion/trip.c -lm -o /tmp/test_trip && /tmp/test_trip
```

Each file in `tests/` has its own line in its header.

Formatting is `clang-format` with `firmware/.clang-format`; the CubeMX-generated and vendor folders are listed in `firmware/.clang-format-ignore` and never reformatted.

## Opening the hardware

- **PCB:** open `hardware/pcb/in_car_dashboard.kicad_pro` in KiCad 10. The project's symbol and footprint paths are relative to the project, so the custom parts in `hardware/libraries/` resolve on any machine; everything else comes from KiCad's standard libraries. The 3D models of the custom parts are not included, since they come from third parties: the board opens, checks and exports normally, and those parts just show without a body in the 3D viewer. To get them back, download the STEP models from the manufacturers and put each in `hardware/libraries/<library>/<library>.3dshapes/` under the file name its footprint asks for.
- **Case:** open the `.FCStd` files in `hardware/case/` in FreeCAD 1.1, or the `.step` files in any CAD tool. The tray prints floor down, the lid top face down and the spacer tubes upright, all without supports.

## Datasheets

Not included in the repository; all are available from the manufacturers:
- STM32F446RC (STMicroelectronics)
- LSM6DSO (STMicroelectronics)
- BME680 (Bosch Sensortec)
- L76L-M33 datasheet and its GNSS protocol specification (Quectel)
- ILI9341 (Ilitek)
- MSP2807 / KMRTM28028-SPI module drawing
- MCP1825 (Microchip)
- USB4930 / USB4940 (GCT)
- 3003 coin-cell holder (Keystone)
- PMEG10020AELP and PMEG3050EP Schottky diodes (Nexperia)
- SMBJ5.0A TVS diode (SMBJ series)
- GPS ANT-1 chip antenna
- SD Physical Layer Simplified Specification v2.00 (SD Association)

## Status

Working on the bench and in the car, with about 800 km logged. All the hardware runs, the case is closed, and new firmware goes in over USB-C.

On the current build, 15 drives and 347 km: the trip distance was within 1% of the receiver's own speed added up on 11 of them, with 8–10 satellites on a typical drive, and no sensor, checksum or log write errors. An earlier 118.5 km drive matched the route distance on the map.

Not right yet: the case is held on with tape and moves, so pitch and roll have no steady zero and the g peaks read too high.

Still to do:
- A rigid mount for the car, in place of the double-sided tape
- Then a new calibration in the car, and measuring where the board sits for the lever-arm correction
- A backup cell that holds, for quick GPS starts
- Tuning the filters against the logged drives
- A second screen for pitch and roll off-road

## License

The hardware design, case, firmware and documentation in this repository are released under the [MIT License](LICENSE).

The custom symbols and footprints in `hardware/libraries/` were drawn from, or adapted from, manufacturer and EasyEDA / SnapEDA sources; their 3D models are not redistributed here.

Third-party code keeps its own licence:
- **CMSIS:** Apache 2.0, see `firmware/Drivers/CMSIS/LICENSE.txt`
- **STM32F4 HAL:** BSD-3-Clause, see `firmware/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt`
- **STM32 USB Device Library:** ST SLA0044, see `firmware/Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt`
- **FatFs R0.12c:** ChaN's FatFs licence, in its source header
- **Bosch BME68x SensorAPI:** BSD-3-Clause
- **ST LSM6DSO driver:** BSD-3-Clause, from ST's `lsm6dso-pid` repository
