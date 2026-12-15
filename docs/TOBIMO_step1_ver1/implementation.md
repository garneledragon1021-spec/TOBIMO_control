# PROT-4 firmware implementation plan

Build the requested NUCLEO-G474RE bench firmware for one actuator at a time. The selected DEC Module 50/5 uses voltage control. Keep the Isaac Sim motion program independent.

1. Test the portable bench controller and EL05 frame codec on Windows first. Exercise command expiry, the fixture interlock, Ready loss, direction settling, wheel movement at start, DAC caps, and CAN watchdog verification.
2. Configure STM32CubeG4 peripherals for two DEC DAC outputs, two servo PWM channels, two A/B encoders, EL05 CAN and the LSM9DS1 I²C sensor. Add a serial command interface with timed single-actuator commands, readable sensor data, and default-disabled outputs.
3. Build the ARM image from the STM32CubeIDE project sources and linker script. Verify clock and pin assignments against the Nucleo and actuator documentation. Record wiring, startup behavior and results. Upload and physical tests require a wired bench fixture.
