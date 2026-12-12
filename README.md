# SolarWork
STM32 firmware and PCB designs for a solar electric vehicle, including sensor interfacing, GPS, CAN communication and data acquisition.

## Repository contents

- `firmware/vehicle/main.c` — STM32 G4 sensor acquisition, timer-based RPM measurement, IMU interfacing, CAN FD transmission and SD-card test code.
- `firmware/gps/` — a separate GPS example using UART DMA and NMEA parsing, including its own `main.c`.
- `pcb/` — reserved for PCB design files.

These files are source excerpts rather than complete STM32Cube projects. HAL drivers, board configuration and other dependencies are not included. The vehicle firmware and GPS example are separate entry points; combining them requires integration. Some functionality is experimental or disabled and requires review and testing on the target hardware.
