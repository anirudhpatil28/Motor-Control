BLDC motor-control bench with the TI F28027F
This repository documents the hardware and development setup for a corporate thesis on three-phase brushless DC motor control. A TI C2000 controller generates PWM signals, a DRV8353RS evaluation board switches the motor phases, and the motor’s three Hall signals provide rotor-position feedback. A host computer connects to the controller over Mini-USB for programming and debugging in Code Composer Studio (CCS).
| Component | Model | Role and documentation |
| --- | --- | --- |
| Controller | TI ISO-F28027F daughtercard with TMS320F28027F MCU | Runs the control firmware and reads feedback. [MCU datasheet][mcu] |
| Inverter | TI DRV8353RS-EVM | Three-phase MOSFET bridge with an SPI-configurable gate driver and current sensing. [Gate-driver datasheet][drv] · [Board user guide][evm] |
| Motor | Rhino Motion Controls RMCS-1045 | NEMA 34 three-phase BLDC motor with Hall feedback. [Motor datasheet][motor] · [Supplier specifications][listing] |
| Bench equipment | Host PC, Mini-USB data cable, current-limited DC supply, external 5 V Hall supply | The inverter DC bus and Hall supply have separate connections. [Board connector diagram][evm] |


Motor voltage needs confirmation. The project notes identify a 24 V motor. Robokits lists the RMCS-1045 at 48 V nominal. Record the installed motor’s nameplate and confirm the winding variant before choosing a motor-drive voltage. The bench DC-bus voltage and current limit remain undocumented. Supplier specifications
Reproduce the hardware setup
1. With supplies off, seat the ISO-F28027F on the inverter’s J1 and J2 headers. Match pin 1 and board orientation to the hardware connection diagram. EVM user guide
2. Wire the current-limited DC supply to J5, observing the board’s supply and ground markings. J6 carries the three motor phases. Leave J6 disconnected for controller and debug bring-up. For a powered motor run, document the verified phase-to-terminal mapping and supply settings for the installed motor first. EVM user guide
3. For the project’s external 5 V Hall supply, connect the sensor supply lead to +5 V and the sensor return to both supply negative and EVM signal ground. Leave J3’s 3.3 V supply pin unused. Verify that each Hall signal presented to the controller uses 3.3 V logic before connecting it to J3. The bench firmware maps HALLA, HALLB and HALLC to GPIO19, GPIO12 and GPIO6 respectively. EVM connector and header tables · MCU electrical specifications
4. Once the board supply settings are confirmed, follow the EVM power-up procedure and connect the daughtercard to the host with the Mini-USB cable. In CCS, select the TMS320F28027F target and verify that the debugger can connect and halt the CPU with the motor phases disconnected. EVM user guide
Reproduce the firmware build
The repository includes [F28027F diagnostic source](firmware/hall-watch/F28027F_Hall_Watch.c). Building it currently requires an existing F2802x bitfield project. The original CCS project files and exact toolchain versions have yet to be archived.
1. On the working machine, record the CCS release, C2000 compiler version, TI device-support package and version, and active RAM or flash build configuration. Use those versions on the second machine. TI provides the F2802x bitfield headers, support sources and linker files through its device-support packages. TI software guide
2. Import a copy of the working CCS project into an empty workspace. To build the included source, use it as the project’s sole application entry point. Preserve the include paths for DSP28x_Project.h, device-support sources, linker command files and debug target configuration.
3. Clean and rebuild. Verify that the linker produces the target executable, then connect to the controller, load the executable and halt at main. This checks the build and debug path without requiring motor rotation.
4. To make the build repeatable from Git alone plus the documented TI dependencies, commit the CCS project metadata, target configuration and project-owned linked sources. Replace machine-specific paths with documented path variables. Repeat step 3 from a fresh clone on the second machine and tag the commit that passes.
Datasheets and references
- Texas Instruments. TMS320F2802x Microcontrollers — datasheet.
- Texas Instruments. DRV835x Three-Phase Smart Gate Driver — datasheet.
- Texas Instruments. DRV8353Rx-EVM User’s Guide — hardware connections, header tables and power-up procedure. The DRV8353RS-EVM product page also provides the board design files.
- Robokits India. RMCS-1045 motor datasheet and electrical specifications and wiring variants.
- Texas Instruments. C2000 Software Guide — F2802x bitfield support and legacy package coverage.



[mcu]: https://www.ti.com/lit/ds/symlink/tms320f28027f.pdf
[drv]: https://www.ti.com/lit/ds/symlink/drv8353r.pdf
[evm]: https://www.ti.com/lit/ug/slvub79/slvub79.pdf
[board]: https://www.ti.com/tool/DRV8353RS-EVM
[motor]: https://download.robokits.co.in/downloads/rmcs_1045-03.pdf
[listing]: https://robokits.co.in/motors/rhino-bldc-brushless-dc-motor/rhino-500w-48v-bldc-motors/rhino-nema34-500w-bldc-motor-with-hall-sensor
[software]: https://software-dl.ti.com/C2000/docs/software_guide/others.html

