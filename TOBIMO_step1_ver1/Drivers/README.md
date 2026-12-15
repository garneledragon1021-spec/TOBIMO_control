# STM32CubeG4 drivers

The bundled drivers come from [STM32CubeG4 v1.6.3](https://github.com/STMicroelectronics/STM32CubeG4/tree/v1.6.3). Their license files are in the respective component directories.

- STM32G4 HAL driver commit `f5929f431f9effe45fbe18f5337e4753ced9ac92`. [STM32G4 HAL](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/tree/f5929f431f9effe45fbe18f5337e4753ced9ac92)
- STM32G474 CMSIS device commit `25664ddc3a7624ae9627ae8c4c672073dc5b2539`. The device system and GCC startup files are also in `Core`. [CMSIS Device G4](https://github.com/STMicroelectronics/cmsis-device-g4/tree/25664ddc3a7624ae9627ae8c4c672073dc5b2539)
- Cortex-M4 CMSIS core headers from the CubeG4 package. [CMSIS core headers](https://github.com/STMicroelectronics/STM32CubeG4/tree/v1.6.3/Drivers/CMSIS)

The CubeIDE metadata and flash linker script are based on the [ST NUCLEO-G474RE template](https://github.com/STMicroelectronics/STM32CubeG4/tree/v1.6.3/Projects/NUCLEO-G474RE/Examples/TIM/TIM_PWMOutput/STM32CubeIDE). The STM32CubeIDE C runtime stubs in `Core/Src` are supplied by the same CubeG4 release.
