# PROT-4 firmware implementation plan

Build the requested NUCLEO-G474RE bench firmware for one actuator at a time. The selected DEC Module 50/5 uses voltage control. Keep the Isaac Sim motion program independent.

1. Test the portable bench controller and EL05 frame codec on Windows first. Exercise command expiry, the fixture interlock, maxon EC direction settling and DAC caps, QDD CAN verification, and servo return to neutral after a command.
2. Configure STM32CubeG4 peripherals for maxon EC voltage and A/B encoder signals, two continuous servo PWM channels, EL05 QDD CAN and the LSM9DS1 I²C sensor. Add a serial interface for timed single-actuator commands and sensor readings. Set the servos to 1500 µs at startup and leave both maxon EC and EL05 QDD drives disabled at idle.
3. Build the ARM image from the STM32CubeIDE project sources and linker script. Verify clock and pin assignments against the Nucleo and actuator documentation. Record wiring, startup behavior and results. Upload and physical tests require a wired bench fixture.
