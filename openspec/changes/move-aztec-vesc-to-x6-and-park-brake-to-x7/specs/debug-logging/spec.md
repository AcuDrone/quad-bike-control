## MODIFIED Requirements

### Requirement: USB-CDC Serial Console
The debug console SHALL be carried over the ESP32-S3 native USB CDC device on the board's USB-C
connector, not over UART0. UART0 (GPIO43/44, Prog header X1) SHALL be reserved on both vehicles: on
the quad bike it is shared copper with the CH9121T LAN chip, on the buggy it reaches the Prog header
X1 only; neither carries a firmware function.

#### Scenario: Console routed to native USB
- **WHEN** the firmware is built
- **THEN** `platformio.ini` SHALL define the build flag `ARDUINO_USB_CDC_ON_BOOT=1`
- **AND** `Serial` SHALL resolve to the native USB CDC device
- **AND** all `Debug::print` / `printf` / `println` output SHALL appear on the USB-C serial monitor

#### Scenario: Boot never waits for a USB host
- **WHEN** the board is powered with no USB host attached
- **THEN** the firmware SHALL complete `setup()` and enter `loop()` normally
- **AND** no `while (!Serial)` or equivalent host-wait SHALL be present anywhere in the firmware
- **AND** vehicle operation SHALL be unaffected by the absence of a console

#### Scenario: Early-boot output may be lost
- **WHEN** log output is produced before the host enumerates the CDC endpoint
- **THEN** that output MAY be lost and SHALL NOT be relied upon as a boot diagnostic
- **AND** no safety-relevant decision SHALL depend on early-boot console output being observed

#### Scenario: UART0 remains reserved
- **WHEN** the pin map is read
- **THEN** GPIO43 and GPIO44 SHALL carry no console, no UART and no firmware function on either
  vehicle (the steering VESC is on UART2 / X6)
- **AND** no `Serial0` / UART0 console SHALL be initialized by the firmware
- **AND** ESP-IDF `esp_log` output SHALL be redirected to the USB-CDC console at the start of
  `setup()`, before any subsystem can log, and the ROM putc output on UART0 SHALL be closed
- **AND** this SHALL be documented in `platformio.ini` and `Constants.h`

#### Scenario: Prog header usable for UART flashing
- **WHEN** a USB-UART adapter is connected to X1 (TxD/RxD/GND, RESET, BOOT) on a buggy with the
  VESC on X6 and R63/R64 removed
- **THEN** nothing driven by the firmware or by the VESC SHALL be on GPIO43/44, so the ROM
  bootloader's UART download mode on X1 SHALL be usable again
- **AND** flashing over USB-C SHALL remain the documented default
