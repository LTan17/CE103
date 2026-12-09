# ESP32 PID Motor Speed Controller

<p align="center">
  <img src="https://img.shields.io/badge/MCU-ESP32-E7352C?style=flat-square&logo=espressif&logoColor=white" alt="ESP32" />
  <img src="https://img.shields.io/badge/Firmware-Embedded%20C-A8B9CC?style=flat-square&logo=c&logoColor=black" alt="Embedded C" />
  <img src="https://img.shields.io/badge/Framework-ESP--IDF-303030?style=flat-square" alt="ESP-IDF" />
  <img src="https://img.shields.io/badge/RTOS-FreeRTOS-69B43F?style=flat-square" alt="FreeRTOS" />
  <img src="https://img.shields.io/badge/Desktop-Python%20%7C%20PyQt6-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python and PyQt6" />
</p>

A closed-loop DC motor speed control system built on the **ESP32**, featuring encoder-based RPM feedback, PID auto-tuning, an onboard TFT interface, and a real-time desktop monitoring dashboard over Wi-Fi.

<p align="center">
  <img src="assets/full_hardware.jpg" width="570" alt="Assembled ESP32 motor controller prototype with L298N, TFT display, push buttons, DC motor and battery" />
  <br/><em>Assembled hardware prototype</em>
</p>

<p align="center">
  <a href="#key-features">Features</a> · <a href="#demonstration">Demo</a> · <a href="#system-architecture">Architecture</a> · <a href="#getting-started">Getting started</a> · <a href="#uart-command-reference">UART commands</a>
</p>

## Overview

The goal of this project is to regulate the rotational speed of a brushed DC motor by continuously comparing the requested speed with encoder measurements and adjusting the motor's PWM duty cycle. Instead of relying entirely on manual PID tuning, the firmware also identifies the motor's response to a PWM step and derives controller gains automatically.

The system integrates embedded firmware, motor driving, real-time task scheduling, local visualization, serial configuration, and network telemetry into a working hardware prototype.

## Key Features

- **Closed-loop speed regulation:** Discrete PID control with feedforward duty estimation, integral limiting, derivative filtering, and PWM saturation.
- **Automatic PID tuning:** Step-response identification using a First-Order Plus Dead Time (FOPDT) model and Internal Model Control (IMC) tuning.
- **Hardware-based speed measurement:** Quadrature Hall encoder decoded using the ESP32 Pulse Counter (PCNT) peripheral.
- **Real-time firmware:** Hardware-timer-triggered control loop with a nominal 50 ms period (20 Hz), using dual-core FreeRTOS tasks.
- **On-device interface:** TFT speedometer, target-versus-actual speed plot, and three physical buttons for local control.
- **Serial configuration:** UART commands for speed, PID gains, auto-tuning, and network settings.
- **Wireless monitoring:** TCP telemetry to a PyQt6 desktop dashboard supporting up to four devices identified by IP address.
- **Persistent settings:** Auto-tuned PID gains, Wi-Fi credentials, and dashboard server address stored in NVS flash.

## Demonstration

### Desktop dashboard and UART control

<p align="center">
  <img src="assets/demo_uart.png" width="950" alt="PyQt6 motor speed dashboard alongside Hercules serial terminal displaying auto-tuning results and speed commands" />
  <br/><em>Live Wi-Fi telemetry and serial command testing with Hercules</em>
</p>

The desktop application displays measured RPM, PID coefficients, and a rolling speed history. In the demonstration, the serial terminal sends `AT` to start auto-tuning and changes the target speed from `180` to `120` RPM. The dashboard shows the motor decelerating in response.

UART is used to send commands to the ESP32; the dashboard receives measurement data separately over Wi-Fi/TCP on port `9999`.

### Onboard TFT interface

<p align="center">
  <img src="assets/tft_clock.jpg" width="570" alt="TFT speedometer displaying current RPM, target RPM and PID gains" />
  <br/><em>Speedometer view: current RPM, target RPM, and PID gains</em>
</p>

### Observed behavior

The images show the onboard speedometer, automatic gain calculation, and communication between the embedded system and desktop software. The captured auto-tuning run reports approximately `Kp = 1.4857`, `Ki = 7.4271`, and `Kd = 0.0000`. These are values from the demo firmware; the current source implements full three-term IMC-based PID tuning.

The desktop screenshot captures a transient response, not a completed steady-state test. Settling time, overshoot, steady-state error, and disturbance rejection have not been quantified here.

## System Architecture

```mermaid
flowchart TD
    BTN[Physical buttons] --> PID[ESP32 control task / PID + feedforward]
    UART[UART serial terminal] --> PID
    PID -->|PWM + direction| DRV[L298N H-bridge]
    DRV --> MOTOR[DC motor]
    MOTOR --> ENC[Quadrature Hall encoder]
    ENC -->|PCNT / RPM feedback| PID
    PID --> TFT[TFT speedometer and response plot]
    PID --> NET[Wi-Fi / TCP client]
    NET -->|RPM and PID gains / port 9999| PC[Python / PyQt6 dashboard]
    PID <-->|Gain persistence| NVS[NVS flash]
    UART -->|Network configuration| NET
```

### Real-time task organization

| FreeRTOS task | CPU core | Responsibility |
| --- | :---: | --- |
| `ControllerTask` | 0 | Encoder processing, PID calculations, PWM updates, auto-tuning |
| `button_task` | 1 | Button events and local parameter editing |
| `uart_task` | 1 | Serial command parsing and Wi-Fi configuration |
| `TFTTask` | 1 | Speedometer and response graph rendering |
| `dashboard_task` | 1 | TCP connection and periodic telemetry |

The control task is notified by a GPTimer interrupt. Keeping the controller on a separate core from application UI and communication tasks helps isolate the timing-sensitive control loop. A mutex and semaphore are used in the task manager for shared parameters and button events.

## Control Algorithm

The controller calculates the speed error and combines a feedforward duty estimate with the PID correction:

```math
 e(t) = r(t) - y(t)
```

```math
 u(t) = u_{ff}(t) + K_p e(t) + K_i\int_0^t e(\tau)\,d\tau + K_d\frac{de(t)}{dt}
```

Where `r` is the target RPM, `y` is measured RPM, and `u_ff` is the nominal duty estimate based on the motor's rated no-load speed. The actual firmware uses discrete-time calculations, derivative low-pass filtering, integral limiting, and output saturation.

### Automatic tuning workflow

1. Run the motor at a baseline PWM duty and collect RPM samples.
2. Apply a PWM step and record the speed response using low-pass-filtered encoder feedback.
3. Estimate the FOPDT model parameters: process gain `K`, dead time `L`, and time constant `T`.
4. Calculate PID coefficients using IMC-based tuning.
5. Save the resulting gains to NVS and return to normal closed-loop regulation.

See [`Controller.c`](components/Controller/Controller.c) for the implementation.

## Hardware

| Component | Specification / role |
| --- | --- |
| ESP32 DevKit V1 | ESP32-WROOM-32, dual-core MCU |
| JGB37-520 DC geared motor | 12 V, nominal no-load speed 333 RPM, 30:1 gearbox |
| Quadrature Hall encoder | Firmware configuration: 1,320 counts per output-shaft revolution (11 × 30 × 4) |
| L298N | H-bridge motor driver |
| ILI9341 TFT | 2.8-inch, 320 × 240 color display, SPI |
| Buck converter | 12 V to 5 V logic supply |
| 3 push buttons | Parameter adjustment, mode switching, UART, auto-tuning |

### Firmware parameters

| Parameter | Configured value |
| --- | --- |
| Control period | 50 ms (nominal) |
| Motor PWM | 4 kHz, 10-bit LEDC |
| Encoder interface | PCNT, quadrature decoding |
| UART | 115200 baud, 8N1, no flow control |
| Dashboard transport | TCP, port 9999 |
| Telemetry task delay | 100 ms (nominal, excluding network overhead) |
| TFT interface | SPI |

### GPIO mapping

These pin assignments follow the current firmware headers, rather than a separate wiring revision.

| Peripheral | ESP32 GPIO |
| --- | --- |
| Motor ENA / IN1 / IN2 | 4 / 2 / 15 |
| Encoder A / B | 14 / 13 |
| TFT MOSI / SCLK | 23 / 18 |
| TFT CS / DC / RESET | 16 / 5 / 17 |
| BTN1 / BTN2 / BTN3 | 25 / 26 / 27 |

Verify the physical wiring, voltage levels, common ground, and motor supply before powering the prototype.

## Getting Started

### 1. Build and flash the firmware

Install [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/index.html) (a 5.x toolchain is recommended; the repository does not pin an exact version). Open an ESP-IDF terminal in the cloned repository root and run:

```bash
idf.py set-target esp32
idf.py build
idf.py -p COMx flash
```

Replace `COMx` with the actual serial port (for example, `COM10` on Windows or `/dev/ttyUSB0` on Linux). Use `idf.py -p COMx monitor` to inspect boot logs, then close the monitor before opening a separate serial terminal.

### 2. Launch the desktop dashboard

Install Python 3, then from the repository root:

```bash
python -m pip install -r requirements.txt
python dashboard.py
```

The dashboard listens for incoming TCP connections on port `9999`.

### 3. Configure the ESP32 network connection

Connect the PC and ESP32 to the same reachable Wi-Fi network. Open a serial terminal such as Hercules with the settings `115200, 8N1`, then hold **BTN1** to enable UART mode. Send each line separately, ending with LF or CR:

```text
SSID:YOUR_WIFI_SSID
PASS:YOUR_WIFI_PASSWORD
IP:192.168.1.100
WIFI
```

Replace the SSID, password, and example IP with your own network and the PC's local IPv4 address. `WIFI` saves the credentials and restarts the ESP32. The dashboard server IP is also stored in NVS. Make sure the computer firewall permits incoming TCP connections on port `9999` on the trusted local network.

After reboot, the device attempts to connect using the saved configuration. Hold BTN1 again to enable UART commands when needed.

### 4. Test the dashboard without hardware

With the dashboard running, open another terminal:

```bash
python dashboard_test.py --server localhost --port 9999
```

The simulator streams synthetic RPM and gain values to the dashboard. This tests the UI and TCP data path, not the physical PID response.

## UART Command Reference

| Command | Description |
| --- | --- |
| `GET` | Read measured RPM and PID gains |
| `S:120` | Set target speed to 120 RPM (UART accepts 0–333) |
| `S:0` | Set target speed to zero in normal control mode |
| `P:1.5` | Set proportional gain |
| `I:7.4` | Set integral gain |
| `D:0.1` | Set derivative gain |
| `AT` | Start automatic tuning |
| `SSID:<name>` | Set Wi-Fi network name |
| `PASS:<password>` | Set Wi-Fi password |
| `IP:<address>` | Set dashboard server IPv4 address |
| `WIFI` | Save network configuration and restart when configured |

The TCP telemetry protocol uses newline-terminated ASCII messages. Example:

```text
S108.20P1.486I7.427D0.000
```

This frame contains measured speed followed by the P, I, and D gains. The dashboard also recognizes `OF` and `ERR` error frames.

### Physical controls

| Input | Action |
| --- | --- |
| BTN1 / BTN2 short press | Increase / decrease selected parameter (local mode) |
| BTN3 short press | Cycle through speed, Kp, Ki, Kd (local mode) |
| BTN3 long press | Apply edited parameters (local mode) |
| BTN1 long press | Toggle UART mode |
| BTN2 long press | Toggle auto-tuning (local mode) |
| BTN1 + BTN2 long press | Switch TFT between speedometer and graph |

Auto-tuning drives the motor automatically. Secure the motor and keep clear of rotating parts during tests; use an appropriate physical power disconnect if needed.

## Repository Structure

```text
CE103/
├── main/
│   ├── CMakeLists.txt         # Main component build configuration
│   └── main.c                 # Application entry point
├── components/
│   ├── Controller/            # PID, RPM calculation and auto-tuning
│   ├── Encoder/               # PCNT quadrature encoder driver
│   ├── Motor/                 # LEDC PWM and H-bridge direction control
│   ├── Button/                # Button event handling
│   ├── TFT/                   # SPI display driver, graphics and UI
│   ├── TaskManager/           # FreeRTOS tasks and UART commands
│   ├── wifi_manager/          # Wi-Fi station and NVS configuration
│   └── dashboard_client/      # TCP telemetry client
├── dashboard.py               # PyQt6 desktop monitoring application
├── dashboard_test.py          # Synthetic telemetry simulator
├── requirements.txt           # Python dependencies
├── CMakeLists.txt             # ESP-IDF build configuration
├── sdkconfig                  # ESP-IDF project configuration
├── MotorControl.spec          # PyInstaller packaging configuration
├── information.txt            # Windows executable version metadata
├── motor_control.ico          # Dashboard executable icon
├── assets/                    # Prototype and demonstration images
└── README.md
```

## Engineering Skills Demonstrated

**Embedded firmware:** C, ESP-IDF, FreeRTOS, dual-core task organization, interrupt-driven timing, GPIO, PCNT, LEDC/PWM, SPI, UART, NVS.

**Control and signal processing:** Closed-loop PID, feedforward control, encoder-based speed estimation, low-pass filtering, step-response system identification, FOPDT and IMC tuning.

**Connectivity and desktop development:** Wi-Fi station configuration, TCP sockets, telemetry protocol design, Python, PyQt6, Qt Charts, hardware/software integration and simulated telemetry testing.

## Future Improvements

- Quantify tracking performance across different RPM targets and load conditions.
- Add automated control-loop tests, stronger command validation, and synchronization checks for shared parameters.
- Pin the ESP-IDF and Python dependency versions for reproducible builds.
- Add authenticated/encrypted telemetry and configuration for deployment outside a trusted lab network.

## Project Context

Developed as a **CE103 – Microprocessors and Microcontrollers** course project at the University of Information Technology, Vietnam National University Ho Chi Minh City (UIT – VNU-HCM).

### Technical documentation

- [Espressif ESP-IDF Programming Guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/)
- [FreeRTOS Documentation](https://www.freertos.org/Documentation/00-Overview)
