# Dock X: electronics list and architecture

Taken from the KiCad architecture project (root block diagram plus eight sheets, ERC clean). The KiCad files and the electronics workbook are not in this repository.

## Architecture in one paragraph

The servicer (active) half carries four annular boards in the pedestal: **A1 power** (28 V input eFuse, 28 → 12 V buck, 5 V and 3.3 V bucks, four switched 12 V rails), **A2 controller** (STM32H743, two CAN FD transceivers, isolated RS-485, FRAM, IMU, microSD), **A3 motor drivers** (seven DRV8874 H-bridges for the six Stewart legs and the hook gang drive, three DRV8833 for the six latch motors) and **A4 fluid / sensor I/O** (four DRV8876 for the valves, coupling drive and burn-wire; three ADS1220 for the six leg load cells; MAX31865 RTD; IR illuminator driver). The client (passive) half has one board, **B1**, with an STM32G474 that runs the third isolation valve, the line-pressure sensor and the IR fiducials, and bridges the umbilical CAN to the client bus. Before capture B1 runs from the client bus; after hard capture the servicer can power it through the umbilical (three pogo pins on concentric pads), which also lets a dead client be serviced.

Propellant hazards have two independent inhibits: the servicer's `ARM_FLUID` discrete switches the fluid-rail eFuse, and the controller holds the valve drivers in sleep until the transfer is commanded.

## Electronics list

### Spacecraft bus and umbilical connectors (active half)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| J1 | 1 | MIL-DTL-83513 Micro-D, 31 pin | Servicer bus harness | - | 0 / 0 | 15 |
| J4 | 1 | Mill-Max 0906 x3 | Umbilical, active side (3 pogo pins) | - | 0 / 0 | 3 |

### A1 Power board (board A1, 14 g)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| U101 | 1 | TPS26630PWPR | Bus input protection | +28 V bus | 0.02 / 0.05 |  |
| U102 | 1 | INA226AIDGSR | 28 V input power monitor | +3V3 | 0.001 / 0.001 |  |
| U108 | 1 | TPS3823-33DBVR | MCU supervisor + watchdog | +3V3 | 0.0001 / 0.0001 |  |
| U103 | 1 | TPS54560BDDAR | 28 V -> 12 V main rail | +28 V |  |  |
| U104, U105 | 2 | TPS62133RGTR | 12 V -> 3.3 V (logic, sensors); 12 V -> 5 V (CAN, latch motors) | +12 V |  |  |
| U106, U107, U109, U110 | 4 | TPS25982 (RGE, adj. I-limit) | Hook drive rail ... (4 functions) | +12 V | 0.005 / 0.005 |  |

### A2 Controller board (board A2, 12 g)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| U201 | 1 | STM32H743ZIT6 | Dock controller | +3V3 | 0.35 / 0.55 |  |
| U202, U203 | 2 | TCAN1042VDRBRQ1 | Bus CAN FD (to the servicer OBC); Umbilical CAN FD (to the target) | +5V / +3V3 | 0.12 / 0.35 |  |
| U204 | 1 | ISO3082DWR | Isolated RS-485 (ground test / debug) | +3V3 / +5V_ISO | 0.05 / 0.3 |  |
| PS201 | 1 | R1SX-3.305 | RS-485 isolated supply | +3V3 | 0.1 / 0.25 |  |
| U205 | 1 | MB85RS4MTPF-G-BCERE1 | FRAM: event log, calibration | +3V3 | 0.005 / 0.01 |  |
| U206 | 1 | ICM-42688-P | Contact / shock IMU | +3V3 | 0.003 / 0.003 |  |
| J201 | 1 | Molex 5031821852 | Camera frames + high-rate log | +3V3 | 0.05 / 0.33 |  |
| J202 | 1 | TC2050-IDC-NL | SWD | - | 0 / 0 |  |
| U207, U208 | 2 | TCA6416ARTWR | Hall-switch inputs (12); Latch drive, ToF enables, rail enables | +3V3 | 0.0005 / 0.001 |  |
| R201, R202, R203, R204, R205 | 5 | 10k | Pull-up, DRV_nFAULT ... (5 functions) | +3V3 | 0 / 0 |  |

### A3 Motor-driver board (board A3, 16 g)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| U301, U302, U303, U304, U305, U306, U307 | 7 | DRV8874PWPR | Hook gang-drive gearmotor ... (7 functions) | +12V_LEG / +12V_MECH | 0.04 / 0.04 |  |
| U308, U309, U310 | 3 | DRV8833PWPR | Latch motors 1 and 2; Latch motors 3 and 4; Latch motors 5 and 6 | +5V | 0.01 / 0.01 |  |

### A4 Fluid and sensor I/O board (board A4, 10 g)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| U401, U402, U403, U404 | 4 | DRV8876PWPR | Burn-wire release ... (4 functions) | +12V_FLUID | 0.04 / 0.04 |  |
| U405, U406, U407 | 3 | ADS1220IPWR | Load cells LC1 + LC2; Load cells LC3 + LC4; Load cells LC5 + LC6 | +3V3 | 0.002 / 0.004 |  |
| U408 | 1 | MAX31865ATP+ | Propellant line temperature | +3V3 | 0.007 / 0.01 |  |
| U409 | 1 | AL8860MP-13 | IR illuminator driver (camera strobe) | +12V | 0.02 / 0.02 |  |

### Active half - mechanism field devices

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| ACT1, ACT2, ACT3, ACT4, ACT5, ACT6 | 6 | Actuonix L12-30-50-12-P | Stewart leg 1 ... (6 functions) | +12V_LEG | 0.8 / 2.2 | 204 |
| LC1, LC2, LC3, LC4, LC5, LC6 | 6 | FUTEK LCM100 (50 N) class | Leg 1 force ... (6 functions) | +3V3 excitation | 0.01 / 0.01 | 36 |
| M1, M2, M3, M4, M5, M6 | 6 | Pololu 1000:1 HPCB 6 V + encoder | Latch 1 release cam (M-L1) ... (6 functions) | +5V | 0 / 7.5 | 60 |
| M7 | 1 | Pololu 298:1 HPCB 12 V + encoder | Hook gang drive (M-H) | +12V_MECH | 0 / 7.5 | 25 |
| H1, H2, H3, H4, H5, H6, H7, H8, H9, H10, H11, H12 | 12 | DRV5032FBDBZR | Hook 1 closed (H-H1) ... (12 functions) | +3V3 | 2e-05 / 2e-05 | 6 |

### Active half - sensing and fluid field devices

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| CAM1 | 1 | OV9281 module, DVP | Pose camera, 45 deg | +3V3 | 0.3 / 0.35 | 18 |
| D1 | 1 | SFH 4715AS x2 | IR illuminators LED1, LED2 | LED driver | 0.3 / 3 | 2 |
| TOF1, TOF2, TOF3 | 3 | VL53L5CX-SATEL | Range / attitude, 135 deg; Range / attitude, 225 deg; Range / attitude, 315 deg | +3V3 | 0.25 / 0.32 | 6 |
| V1, V2 | 2 | Lee LHDA series, 12 V | Isolation valve 1; Isolation valve 2 | +12V_FLUID | 0.55 / 0.6 | 9 |
| ACT7 | 1 | Actuonix L12-10-50-12-P | Coupling probe drive (ACT-F) | +12V_FLUID | 0.8 / 2.2 | 28 |
| BW1 | 1 | NiCr 0.2 mm | Contingency hook release | +12V_FLUID | 0 / 18 | 0.5 |
| PT1 | 1 | TE M3200 (1-5 V) | Line pressure P1 | +12V | 0.06 / 0.06 | 12 |
| FS1 | 1 | Sensirion SLF3S-1300F | Transfer flow F1 | +3V3 | 0.015 / 0.02 | 8 |
| RT1 | 1 | PT1000 class A | Propellant temperature | MAX31865 | 0 / 0 | 0.5 |

### B1 Target controller and passive-half devices (board B1, 12 g)

| Refs | Qty | Part | Function | Supply | Typ / peak W | Mass g |
|---|---|---|---|---|---|---|
| J2 | 1 | MIL-DTL-83513 Micro-D, 31 pin | Client bus harness | - | 0 / 0 | 15 |
| J5 | 1 | Dock X pad board | Umbilical, passive side (3 pad rings) | - | 0 / 0 | 0 |
| U501 | 1 | TPS54560BDDAR | Client 28 V -> 12 V | +28 V |  |  |
| D501, D502 | 2 | SS34 | OR-ing: client bus; OR-ing: umbilical (dead client) | - | 0 / 0 |  |
| U502, U503 | 2 | TPS62133RGTR | 12 V -> 3.3 V; 12 V -> 5 V (CAN) | +12 V |  |  |
| J6 | 1 | TC2050-IDC-NL | SWD | - | 0 / 0 |  |
| U504 | 1 | STM32G474RET6 | Target controller | +3V3_TGT | 0.12 / 0.2 |  |
| U505, U506 | 2 | TCAN1042VDRBRQ1 | Client CAN FD (gateway); Umbilical CAN FD | +5V / +3V3 | 0.12 / 0.35 |  |
| U507 | 1 | DRV8876PWPR | Isolation valve V3 | +12V_FLUID | 0.04 / 0.04 |  |
| U508 | 1 | ADS1220IPWR | Line pressure P2 (1-5 V via divider) | +3V3 | 0.002 / 0.004 |  |
| U509 | 1 | AL8860MP-13 | Fiducial LED driver (from the client 28 V: 4 LEDs in series need ~13 V) | +28V_CLIENT | 0.02 / 0.02 |  |
| V3 | 1 | Lee LHDA series, 12 V | Target isolation valve | +12V_FLUID | 0.55 / 0.6 | 4.5 |
| PT2 | 1 | TE M3200 (1-5 V) | Line pressure P2 | +12V | 0.06 / 0.06 | 12 |
| D503 | 1 | SFH 4715AS x4 | IR fiducials FID1..4 (0/20/120/240 deg) | LED driver | 0.3 / 3 | 8 |
| R501, R502 | 2 | 10k | Pull-up, T_DRV_nFAULT; Pull-up, T_PG | +3V3 | 0 / 0 |  |

109 schematic parts; electronics, sensor and harness mass 536 g.

## Power budget (W)

| Load | Standby | Approach / ranging | Soft capture | Hard capture | Propellant transfer | Undock |
|---|---|---|---|---|---|---|
| Controller STM32H743 + FRAM + IMU | 0.36 | 0.36 | 0.36 | 0.36 | 0.36 | 0.36 |
| Bus CAN FD transceiver | 0.12 | 0.12 | 0.12 | 0.12 | 0.12 | 0.12 |
| Umbilical CAN FD (both ends) + target controller | 0 | 0 | 0 | 0.36 | 0.36 | 0.36 |
| microSD logging | 0 | 0.15 | 0.15 | 0.15 | 0.04 | 0.15 |
| Pose camera OV9281 | 0 | 0.3 | 0.3 | 0 | 0 | 0.3 |
| IR illuminators (10 % strobe) | 0 | 0.3 | 0.3 | 0 | 0 | 0 |
| 3x VL53L5CX ToF | 0 | 0.75 | 0.75 | 0 | 0 | 0.75 |
| Target fiducials (client powered) | 0 | 0 | 0 | 0 | 0 | 0 |
| 6x Stewart leg actuators (compliance, avg) | 0 | 1.2 | 4.8 | 0.96 | 0 | 4.8 |
| Latch gearmotors (one-two at a time, avg) | 0 | 0 | 0.45 | 0 | 0 | 0.75 |
| Hook gang drive (running / preload) | 0 | 0 | 0 | 3 | 0 | 3 |
| Coupling drive ACT-F | 0 | 0 | 0 | 0 | 0.4 | 0 |
| Isolation valves V1 + V2 (hold) | 0 | 0 | 0 | 0 | 1.1 | 0 |
| Leg load cells + ADCs + Hall + RTD + sensors | 0 | 0.15 | 0.15 | 0.15 | 0.15 | 0.15 |
| Motor / valve driver quiescent | 0 | 0.45 | 0.45 | 0.45 | 0.45 | 0.45 |
| **At the loads** | **0.48** | **3.78** | **7.83** | **5.55** | **2.98** | **11.19** |
| **From the 28 V bus (85%)** | **0.56** | **4.45** | **9.21** | **6.53** | **3.51** | **13.16** |

Worst-case stall peak 48.1 W from the bus, limited by the eFuses.

## MCU I/O (STM32H743ZIT6, 114 I/O)

| Function | Signals | Peripheral |
|---|---|---|
| Leg H-bridges IN1/IN2 (6 legs) | 12 | TIM2/TIM4 PWM |
| Hook H-bridge IN1/IN2 | 2 | TIM1 PWM |
| H-bridge current sense IPROPI (7) | 7 | ADC1/ADC2 |
| Leg + coupling position pots (7) | 7 | ADC1/ADC3 |
| Line pressure P1 (1-5 V, divided) | 1 | ADC3 |
| Latch encoders, channel A (one-way release cam, 6) | 6 | EXTI + timer capture |
| Hook encoder A/B | 2 | TIM encoder mode |
| Valve V1, V2, burn-wire EN (PH fixed) + coupling EN/PH | 5 | GPIO |
| Driver nSLEEP / nFAULT | 2 | GPIO / EXTI |
| PWR_FAULT, PWR_GOOD, WDI | 3 | EXTI / GPIO |
| I/O-expander interrupt (12 Hall switches) | 1 | EXTI |
| SPI1: 3x ADS1220, MAX31865, FRAM (SCK/MISO/MOSI + 5 CS) | 8 | SPI1 |
| ADC / RTD data-ready | 4 | EXTI |
| SPI2: IMU (+ CS, INT) | 5 | SPI2 |
| I2C1: INA226, 2x TCA6416A, SLF3S flow, camera SCCB | 2 | I2C1 |
| I2C2: 3x VL53L5CX (+ INT; LPn on the expander) | 3 | I2C2 |
| DCMI 8-bit + PIXCLK/HSYNC/VSYNC + XCLK | 12 | DCMI, MCO1 |
| SDMMC1 4-bit | 6 | SDMMC1 |
| FDCAN1 + FDCAN2 | 4 | FDCAN1/2 |
| USART1 TX/RX/DE (RS-485) | 3 | USART1 |
| IR illuminator strobe | 1 | TIM PWM |
| SWD + NRST | 3 | SWD |
| HSE crystal | 2 | OSC |
| **Total** | **101** | 13 spare |

Slow digital I/O sits on two TCA6416A expanders on I2C1:

- **U207 TCA6416A (0x20), inputs**: 12 Hall switches H-L1..6, H-H1..6; 4 spare
- **U208 TCA6416A (0x21), outputs**: 6 latch drives (DRV8833 IN1), 3 ToF LPn, EN_LEG / EN_MECH / EN_UMB; 4 spare. High-Z at reset, so the switched rails stay off


## J1 servicer bus connector (Micro-D 31)

| Pin | Signal | Notes |
|---|---|---|
| 1-4 | +28V | Servicer bus power (4 pins, 1 A each) |
| 5-8 | RTN | Bus power return |
| 9 | CAN_H | Bus CAN FD to the servicer OBC |
| 10 | CAN_L |  |
| 11 | CAN_SHLD | Shield / drain |
| 12 | RS485_A | Isolated RS-485 (ground test, debug) |
| 13 | RS485_B |  |
| 14 | RS485_GND | Isolated return |
| 15 | ARM_FLUID | Hazard inhibit 1: enables the fluid rail eFuse |
| 16 | ARM_RTN | Arm discrete return |
| 17-31 | spare | Reserved: redundant CAN, heater, thermistors |

## Umbilical (pogo pins on concentric pads)

| Contact | Net | Notes |
|---|---|---|
| Ring 1 (outer) | +12V_UMB | Umbilical power to the target, eFuse U110, 2 A |
| Ring 2 | UMB_CAN_H | Umbilical CAN FD |
| Ring 3 (inner) | UMB_CAN_L |  |
| Structure | GND | Return through the hard-capture hooks and strikers |

## Design notes

- The leg actuators are brushed-DC linear actuators with position potentiometers, so they are driven by DRV8874 H-bridges whose current mirror (IPROPI) gives motor force for the compliance loop and the load-cell fallback. (Earlier text listed TMC5160 stepper drivers, which do not match DC actuators.)
- Six load-cell bridges need six differential channels: three ADS1220 (two each).
- Open-drain fault, power-good and interrupt lines carry 10 k pull-ups to 3.3 V.
- Buses (SPI, I2C, DCMI, SDMMC, CAN TX/RX) are drawn as single nets; decoupling, shunts, dividers and TVS protection are left to the detailed board design.
