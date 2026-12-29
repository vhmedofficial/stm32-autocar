# STM32F103C8T6 Dual-Mode Autocar

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?style=flat&logo=stmicroelectronics)
![Language](https://img.shields.io/badge/Language-Embedded%20C-A8B9CC?style=flat&logo=c)
![Framework](https://img.shields.io/badge/Framework-STM32%20HAL-00599C?style=flat)
![License](https://img.shields.io/badge/License-MIT-green?style=flat)

An embedded robotics vehicle built on a custom-soldered protoboard featuring an **STM32F103C8T6 ("Blue Pill")**, an **L293D** dual H-bridge motor driver, an **LM324** 4-channel analog comparator array, an **HC-06** Bluetooth module, and a **servo actuator**. The car supports both **autonomous PD line-following** and **Bluetooth RC manual control**, switchable via onboard hardware push buttons or serial commands.

---

## Gallery

| Assembled Front View | Custom Soldered PCB |
| :---: | :---: |
| ![Autocar Front View](docs/autocar-front.jpeg) | ![PCB Top View](docs/pcb-top.jpeg) |
| **Powered-On Demo** | **Project Lineup** |
| ![Autocar Demo](docs/autocar-demo.jpeg) | ![Autocar Lineup](docs/autocar-lineup.jpeg) |

---

## Features

- **Autonomous Line-Following Mode:** 100 Hz weighted PD control loop reading 4 LM324 comparator channels with sharp-turn memory when the track is temporarily lost.
- **Bluetooth Manual RC Mode:** Interrupt-driven UART (`9600 baud`) control via HC-06 supporting directional driving, diagonal curves, 0–100% speed stepping, servo positioning, and live telemetry.
- **Hardware Mode & Safety Controls:** 3 hardware-debounced push buttons (2 Active-High mode switches + 1 Active-Low Emergency Stop) and 2 external status LEDs.
- **Isolated Power Architecture:** LM7805 5V logic regulator with 1N4007 reverse-polarity diode protection and an independent switch for the motor supply rail (`VSS`).
- **Timer & JTAG Optimization:** Shares `TIM4` at 50 Hz cleanly between Motor 2 PWM (`PB8`) and the Servo (`PB9`), and remaps SWJ (`__HAL_AFIO_REMAP_SWJ_NOJTAG()`) to unlock `PA15` for sensor input while keeping ST-Link SWD flashing active.

---

## System Architecture

### Hardware Block Diagram

```mermaid
flowchart LR
    PWR["Power Stage<br/>LM7805 (5V) + Isolated Motor Rail"] --> MCU["STM32F103C8T6<br/>72 MHz Blue Pill"]
    SENS["4x Line Sensors<br/>+ LM324 Comparator"] -->|PA11, PA12, PA15, PB12| MCU
    BT["HC-06 Bluetooth<br/>9600 baud"] <-->|USART1 PA9 / PA10| MCU
    BTN["3x Push Buttons<br/>AH1, AH2, AL"] -->|PA6, PA7, PB1| MCU
    MCU -->|TIM2 / TIM4 + GPIO| L293D["L293D Dual H-Bridge"] --> MOT["2x DC Motors"]
    MCU -->|TIM4_CH4 PB9| SRV["Servo Actuator"]
    MCU -->|PB13, PB14, PC13| LED["Status LEDs"]
```

### Operating Mode State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE : Power On / Reset
    IDLE --> AUTO_LINE : AH1 Button (PA6) or BT 'A'
    IDLE --> BLUETOOTH_RC : AH2 Button (PA7) or BT 'M'
    AUTO_LINE --> BLUETOOTH_RC : AH2 Button (PA7) or BT 'M'
    BLUETOOTH_RC --> AUTO_LINE : AH1 Button (PA6) or BT 'A'
    AUTO_LINE --> IDLE : AL E-Stop (PB1) or BT 'X'
    BLUETOOTH_RC --> IDLE : AL E-Stop (PB1) or BT 'X'
```

---

## Hardware & Schematic

- **Full Schematic:** [docs/schematic.pdf](docs/schematic.pdf)
- **MCU Clock:** 72 MHz (`8 MHz` HSE + PLL ×9)
- **PCB Construction:** Hand-soldered 9×15 cm perforated prototype board with socketed ICs

### Pinout Mapping

| Subsystem | Signal / Component | STM32 Pin | Peripheral / Mode | Description |
| :--- | :--- | :--- | :--- | :--- |
| **Motor 1 (Left)** | `EN1` (L293D Pin 1) | `PA2` | `TIM2_CH3` (1 kHz PWM) | Left motor speed |
| **Motor 1 (Left)** | `IN1` (L293D Pin 2) | `PA1` | GPIO Output | Left motor direction A |
| **Motor 1 (Left)** | `IN2` (L293D Pin 7) | `PA0` | GPIO Output | Left motor direction B |
| **Motor 2 (Right)** | `EN2` (L293D Pin 9) | `PB8` | `TIM4_CH3` (50 Hz PWM) | Right motor speed |
| **Motor 2 (Right)** | `IN3` (L293D Pin 10) | `PB7` | GPIO Output | Right motor direction A |
| **Motor 2 (Right)** | `IN4` (L293D Pin 15) | `PB6` | GPIO Output | Right motor direction B |
| **Servo** | Signal | `PB9` | `TIM4_CH4` (50 Hz PWM) | 500–2500 µs (0°–180°) |
| **Sensors (LM324)** | Outer-Left (`L2`, Yellow LED) | `PA12` | GPIO Input | LM324 Pin 1 |
| **Sensors (LM324)** | Inner-Left (`L1`, Green LED) | `PA15` | GPIO Input | LM324 Pin 7 (JTAG disabled) |
| **Sensors (LM324)** | Inner-Right (`R1`, Blue LED) | `PA11` | GPIO Input | LM324 Pin 8 |
| **Sensors (LM324)** | Outer-Right (`R2`, Red LED) | `PB12` | GPIO Input | LM324 Pin 14 |
| **Bluetooth (HC-06)** | `RXD` (MCU TX) | `PA9` | `USART1_TX` | 9600 baud, 8N1 |
| **Bluetooth (HC-06)** | `TXD` (MCU RX) | `PA10` | `USART1_RX` | Interrupt-driven RX |
| **Buttons** | `AH1` (Active-High) | `PA6` | GPIO Input | Enter Autonomous Mode |
| **Buttons** | `AH2` (Active-High) | `PA7` | GPIO Input | Enter Bluetooth RC Mode |
| **Buttons** | `AL` (Active-Low) | `PB1` | GPIO Input | Emergency Stop / Idle |
| **Status LEDs** | External Yellow LED 1 | `PB14` | GPIO Output | Solid ON in Auto Mode |
| **Status LEDs** | External Yellow LED 2 | `PB13` | GPIO Output | Solid ON in BT RC Mode |
| **Status LEDs** | Onboard LED | `PC13` | GPIO Output (Active-Low) | 1 Hz System Heartbeat |

### Bill of Materials (BOM)

| Component | Qty | Role |
| :--- | :---: | :--- |
| STM32F103C8T6 ("Blue Pill") | 1 | Main 32-bit ARM Cortex-M3 microcontroller |
| L293D (16-pin DIP) | 1 | Dual H-bridge DC motor driver |
| LM324 (14-pin DIP) | 1 | Quad op-amp comparator for 4 line sensors |
| HC-06 Bluetooth Module | 1 | Wireless UART serial control & telemetry |
| LM7805 Linear Regulator | 1 | 5V regulated supply for logic and sensors |
| 1N4007 Diode | 1 | Reverse-polarity protection on main power input |
| Electrolytic Capacitors | 2 | Input/output decoupling for the 7805 rail |
| Trimpot Potentiometers (`VR`) | 4 | Adjustable threshold tuning for each LM324 channel |
| Tactile Push Buttons + Ceramic Caps | 3 | Hardware-debounced mode & E-stop inputs (`AH1`, `AH2`, `AL`) |
| Slide Switches | 2 | Independent power isolation for logic vs. motor battery |
| Resistors (`330 Ω`, `4.7 kΩ`) | 14 | LED current limiting and button pull-up/pull-down networks |
| Indicator LEDs (5 mm) | 11 | Power rails (2), comparator channels (4), buttons (3), mode status (2) |
| DC Geared Motors + Servo | 2 + 1 | Differential drive chassis + auxiliary actuator |
| Prototype Board (9×15 cm) | 1 | Custom point-to-point soldered carrier board |

---

## Controls & Commands

### Onboard Buttons
- **AH1 (`PA6`):** Switch to **Autonomous Line-Following Mode** (Yellow LED 1 ON)
- **AH2 (`PA7`):** Switch to **Bluetooth RC Mode** (Yellow LED 2 ON)
- **AL (`PB1`):** **Emergency Stop** — stops motors, centers servo, enters **Idle Mode** (both external LEDs blink together)

### Bluetooth Serial Protocol (`9600 baud`)

| Command | Action |
| :--- | :--- |
| `A` | Switch to Autonomous Line-Following Mode |
| `M` | Switch to Bluetooth Manual RC Mode |
| `X` | Emergency Stop / Idle Mode |
| `?` | Print live telemetry (`MODE`, `SPD`, `SERVO`, 4-bit `SENS` mask) |
| `F` / `B` / `L` / `R` | Drive Forward / Backward / Spin Left / Spin Right |
| `G` / `I` / `H` / `J` | Diagonal curves (Fwd-Left, Fwd-Right, Back-Left, Back-Right) |
| `S` | Stop Motors |
| `0` – `9`, `q` | Set manual speed (`0%` – `90%`, `q` = `100%`) |
| `[` / `C` / `]` | Set Servo to `45°` / `90°` (Center) / `135°` |

---

## Engineering Highlights & Design Notes

- **Reclaiming `PA15` from JTAG:** On reset, `PA15` is reserved for `JTDI`. Calling `__HAL_AFIO_REMAP_SWJ_NOJTAG()` in `MX_GPIO_Init()` frees `PA15` as a digital sensor input while keeping SWD (`PA13`/`PA14`) enabled for ST-Link flashing and debugging.
- **Zero-Conflict Timer Sharing (`TIM4`):** Because `PB8` (`EN2`) and `PB9` (`Servo`) share `TIM4`, the timer runs at a 1 µs tick (`PSC = 71`, `ARR = 19999`, 50 Hz), allowing `CH4` to generate accurate 500–2500 µs servo pulses while `CH3` scales Motor 2 duty cycle cleanly from 0–100%.
- **UART Overrun Recovery:** Rapid button holds in mobile Bluetooth apps can trigger a `USART1` Overrun Error (`ORE`). The main loop detects and clears `UART_FLAG_ORE` and automatically re-arms `HAL_UART_Receive_IT()` so Bluetooth control never locks up.
- **3.3V GPIO Voltage Tolerance:** `PA6`, `PA7`, and `PB1` on the STM32F103C8T6 are **3.3V-only** (not 5V-tolerant). Power the push-button reference rail from the Blue Pill's `3.3V` pin rather than `5V` to prevent long-term over-voltage stress on those inputs.

---

## Repository Structure

```text
stm32-autocar/
├── README.md
├── LICENSE
├── docs/
│   ├── schematic.pdf
│   ├── pcb-top.jpeg
│   ├── autocar-front.jpeg
│   ├── autocar-demo.jpeg
│   └── autocar-lineup.jpeg
└── firmware/
    └── Core/
        └── Src/
            ├── main.c
            └── stm32f1xx_it.c
```

---

## Build, Flash & Calibration

### Build & Flash (STM32CubeIDE)
1. Open **STM32CubeIDE** and create a new STM32 Project targeting **`STM32F103C8Tx`**.
2. Replace `Core/Src/main.c` and `Core/Src/stm32f1xx_it.c` with the files from `firmware/Core/Src/`.
3. Connect an **ST-Link V2** programmer to the Blue Pill's SWD header (`SWDIO`, `SWCLK`, `GND`, `3.3V`).
4. Build (`Ctrl+B`) and flash (`Run` / `F11`).

### Calibration Before First Run
1. Turn the **Motor Power Switch OFF** and turn the **Logic Power Switch ON**.
2. Place the sensors over the track and adjust the 4 blue trimpots (`VR`) until the 4 LM324 LEDs toggle cleanly between the line and background surface.
3. Connect with a Bluetooth serial app and send `?` to verify live sensor bit transitions (`SENS:xxxx`).
4. Tune `SENSOR_ACTIVE_HIGH`, `INVERT_MOTOR_LEFT`, `INVERT_MOTOR_RIGHT`, `AUTO_KP`, and `AUTO_KD` at the top of `main.c` to match your chassis and track surface.

---

## Future Improvements

- Migrate the hand-soldered protoboard to a compact custom 2-layer KiCad PCB.
- Replace the bipolar L293D driver with a MOSFET H-bridge (such as TB6612FNG) to reduce voltage drop and heat dissipation.
- Add live Bluetooth commands to adjust `Kp`, `Kd`, and base speed on the fly without reflashing.
- Route the push-button rail directly to `3.3V` in hardware revision 2.

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
