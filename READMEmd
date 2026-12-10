# Ultrasonic Synthetic Aperture Sonar (SAS) System on STM32-G431KB

### Project Overview

This project implements an ultrasonic **Synthetic Aperture Sonar (SAS)** imaging system powered by an **STM32-G431KB** microcontroller. By mounting a pair of ultrasonic transmitter (TX) and receiver (RX) transducers on a stepper-driven linear rail, the system synthesizes a virtual aperture to achieve high cross-range spatial resolution.

### Current Capabilities & Limitations

* Multi-Target Reconstruction (Up to 3 Targets): The system successfully acquires raw echo streams across 240 spatial steps (1 mm resolution) and reconstructs clear 2D spatial images for scenes containing **up to 3 distinct targets**.
* Known Limitations & Future Work: When scanning scenes with more than 3 targets, image reconstruction degrades due to multi-path interference, sidelobe overlap, and acoustic shadowing. Further optimization of the **Backprojection (BP) algorithm** (e.g., adaptive weighting, coherence factor filtering, and improved windowing) is planned to enhance multi-target separation and suppress artifacts.

## Author & Project Context

* **Author:** heyyo142
* **Context:** project developed for a Project Seminar during Master.
* **Contributions:** Responsible for full-stack embedded development, including STM32-G431KB peripheral configuration (TIM/ADC/DMA/UART...), deterministic real-time scheduling, Python serial data acquisition/verification, and Backprojection image reconstruction.

# Sequence of Operations

### Start Procedures

1. Without power, wire STM32, amplifier circuit board and TMC2130 motor controller as well as motor.
2. Connect STM32 to host PC (Power on MCU)
3. Provide ±5V to amplifier circuit and DC Offset circuit for STM32 (±12V for NI PCIe-6363)
4. Set breakpoint at HAL_Init();, **Set Motor Direction** and run the program
5. When the program breaks at HAL_Init(), provide +12V to TMC2130 (Power on motor controller and motor), rotate the motor shaft by hand, to verify the motor (shaft) is now held at standstill and cannot be turned manually
6. Execute Receive_SAS.py to open UART receiver console and wait for the input data from MCU (Update the file name to store new test)
7. Continue the program, motor runs, MCU sends data and host PC receives data
8. Receive_SAS.py will automatically stops when no input data and time out
9. Switch off the 12V output to motor
10. Manually stop the program on STM32
11. Execute backprojection3.py to get image reconstruction result

### Stop Procedures

1. Power off the 12V to motor controller and motor
2. Manually stop the program on STM32
3. Power off the ampifier circuit
4. Disconnect the STM32 from host PC to power off MCU

# Result

Result 1: 2 targets, File: raw_echo_stream.bin

<p align="center">
  <img src="assets/20261210_160909_image.png" width="48%" />
  <img src="assets/20261210_161400_image.png" width="48%" />
</p>

Result 2: 3 targets, File: raw_echo_stream2.bin

<p align="center">
  <img src="assets/20261210_161416_image.png" width="48%" />
  <img src="assets/20261210_161222_image.png" width="48%" />
</p>

# Hardware Configuration

### STM32 G431KB Configuration


| Pin  | Setting                                                                  | Function                                         |
| ---- | ------------------------------------------------------------------------ | ------------------------------------------------ |
| PA13 | T_SWDIO                                                                  | Communicate with host, default and cannot change |
| PA14 | T_SWCLK                                                                  | Communicate with host, default and cannot change |
| PA0  | ADC1_IN1 + TIM3 trigger out event +<br />DMA1_CH2 (Peripheral to Memory) | Receive echo                                     |
| X    | TIM3                                                                     | Update Event for Sampling (at PA0)               |
| PA15 | TIM2_CH1 + DMA1_CH4 (Memory to Peripheral)                               | Send Chirp to Ultrasound sender                  |
| PA9  | TIM1_CH2                                                                 | Send PWM to stepper motor, to TMC2130 STEP       |
| PA10 | GPIO_OUT                                                                 | Motor Dir, 1: toward motor, 0: away from motor   |
| PA12 | GPIO_OUT                                                                 | Connect to TMC2130 Enable                        |
| PA2  | USART2_TX + DMA1_CH1 (Memory to Peripheral)                              | Send recorded data from STM32 to host            |
| PA3  | USART2_RX                                                                |                                                  |
| PB8  | GPIO_OUT                                                                 | On-board LED (LD2) for debugging                 |

### TMC2130 Motor Driver

Datasheet: https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2130_datasheet_rev1.15.pdf, p.86

Mode: STEP/DIR, solder bridge the SPI pads, https://global.bttwiki.com/zh/TMC2130.html#_4


| Pin  | Connection                                                         |
| ---- | ------------------------------------------------------------------ |
| VM   | 12V, drive voltage for motor                                       |
| VIO  | 3.3V, logic voltage should be the same as MCU                      |
| M1A  | Motor A+ Red                                                       |
| M1B  | Motor A- Green                                                     |
| M2A  | Motor B+ Yellow                                                    |
| M2B  | Motor B- Blue                                                      |
| DIR  | STM32 PA10                                                         |
| STEP | STM32 PA9                                                          |
| EN   | STM32 PA12, low is enable                                          |
| SCK  | Open/floating (CFG2), for 16 microsteps                            |
| SDI  | Open/floating (CFG1), for 16 microsteps                            |
| CS   | Open/floating (CFG3), External reference voltage (Vref) on pin AIN |

Adjust (slightly and slowly rotate) the potentialmeter until Vref is about 0.8V

### Stepper Motor 42S48-1704A-023,  Lead Screw Linear Stage SFU1605

* Specification of Stepper Motor 42S48-1704A-023: Step Angle = 1.8°
* Specification of SFU1605: Lead = 5mm (1 revolution), Screw Diameter = 16mm

##### Calculation of the motor control parameter

* Full Steps per Revolution (Naive Steps): 360/1.8 = 200 Full Steps/rev
* Steps/Pulses per Revolution: 200(Full Steps/rev)*16(Microsteps) = 3200 Pulses/rev (PPR)
* Steps/Pulses per mm: 3200Steps/5mm = 640 Pulses/mm
* Tune motor velocity: 10cm/8s = 12.5 mm/s -> PWM: 8 kHz, higher velocity will cause stalling/losing steps

### Timer Configuration

System Clock is 170 MHz, Timer output = System Clock/((PSC+1)*(ARR+1))

##### Timer 1: 8kHz PWM for Stepper Motor

* Prescaler(PSC): 16
* Counter Period (ARR): 1249, 170 MHz/(17*1250) = 8 kHz
* PWM Pulse: 1250/2 = 625

##### Timer 2: 40kHz PWM as base for 38k-42k Chirp

* Prescaler(PSC): 0
* Counter Period (ARR): 4249, 170 MHz/(4249+1) = 40 kHz
* PWM Pulse: 4250/2 = 2125
* In order to adjust the chirp frequency from 38 kHz-42 kHz, create a LUT and install DMA to transfer ARR value for every cycle. DMA direction is from memory to pheriphal, so that it won't occupy CPU to update the ARR value. Refer to the function `Generate_Chirp_LUT_TIMER2`

##### Timer 3: 100kHz for sampling

* Prescaler(PSC): 0
* Counter Period (ARR): 1699, 170 MHz/(1699+1) = 100 kHz
* Trigger Event Selection: Update Event (-> ADC1)

# System Timing & Scheduling (Per 1 mm Step)

Each synthetic aperture step advances the transducer by **1 mm** within an **80 ms** cycle (12.5 Hz Ping Repetition Frequency). All real-time acquisition and data streaming tasks are handled via hardware timers and DMA, occupying only ~20.4% of the cycle budget.

* Set spatial sampling rate as 1 sample/mm, as well as every 640 pulse (80 ms) sample once
* Sound velocity: 340 m/s
* Set Chirp duration for each ping: 20 Cycle, 20*(1/40kHz) = 0.5 ms
* Set 512 samples for each ping: 512*(1/100kHz) = 5.12 ms
* From sampling duration to calculate the scanned distance: (5.12-0.5) (ms) * 340 (m/s)/2 = less than 78 cm
* The package size of 512 samples: 2byte Header+ 2byte Ping_index + 2byte*512 Samples + 2byte Tail = 1030 byte
* UART 8N1 baud rate: 921600 bps, 1 Start bit + 8 Data bit + 1 Stop bit, 1030byte*10bits/921600bps = about 12 ms

### Timing Budget Breakdown


| Phase                      | Time Window         | Duration    | Hardware / Interface     | Description                                                                         |
| :------------------------- | :------------------ | :---------- | :----------------------- | :---------------------------------------------------------------------------------- |
| **1. Step & Trigger**      | `0.00 ms`           | `~0 ms`     | Stepper + Timer ISR      | Motor completes 1 mm step and triggers simultaneous ultrasound TX/RX                |
| **2. TX Chirp + RX ADC**   | `0.00 – 5.12 ms`   | `5.12 ms`   | TIM2 PWM + TIM3/ADC1 DMA | Simultaneous Chirp emission (~0.5 ms) & 512 samples acquisition @ 100 kHz          |
| **3. Packet Packing**      | `5.12 – 5.15 ms`   | `< 0.05 ms` | CPU (`memcpy`)           | Wraps 512 samples with`0xAA55` header, `ping_index`, and `0x55AA` tail (1030 Bytes) |
| **4. UART Streaming**      | `5.15 – 16.33 ms`  | `11.18 ms`  | USART2 TX DMA            | Non-blocking transmission of 1030 Bytes @ 921,600 bps (10 bits/byte)                |
| **5. Acoustic Guard Time** | `16.33 – 80.00 ms` | `63.67 ms`  | Idle / Motor Stepping    | Reverberation decay window before the next 1 mm step                                |

### Execution Timeline (80 ms Cycle)

```text
Time (ms)  0.00       5.12                16.30                                              80.00
           |-----------|-------------------|---------------------------------------------------|
Step       [▲ 1mm Step Trigger]
TX (Chirp) [■ ~0.5ms]
RX (ADC)   [███████████] (512 pts @ 100kHz)
UART DMA               [███████████████████] (1030 Bytes @ 921600 bps, ~11.2 ms)
Guard/Idle                                 [············ Acoustic Decay & Next Step ···········]
           |<--Active: 16.30 ms (20.4%) -->|<---------- Idle Margin: 63.70 ms (79.6%) -------->|
```
