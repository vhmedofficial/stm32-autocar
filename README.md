# STM32F103C8T6 Dual-Mode Autocar

An embedded robotics project built on a custom-soldered protoboard featuring an **STM32F103C8T6 ("Blue Pill")**, an **L293D** dual H-bridge motor driver, an **LM324** 4-channel analog comparator array, an **HC-06** Bluetooth module, and a **servo actuator**. The vehicle supports both **autonomous PD line-following** and **Bluetooth RC manual control**, switchable via onboard push buttons or serial commands.

---

## Gallery

| Assembled Front View | Custom Soldered PCB |
| :---: | :---: |
| ![Autocar Front View](docs/autocar-front.jpeg) | ![PCB Top View](docs/pcb-top.jpeg) |
| **Powered-On Demo** | **Project Lineup** |
| ![Autocar Demo](docs/autocar-demo.jpeg) | ![Autocar Lineup](docs/autocar-lineup.jpeg) |

---

## Features

- **Autonomous Line-Following Mode:** 100 Hz weighted PD control loop reading 4 LM324 comparator channels with sharp-turn recovery when the line is temporarily lost.
- **Bluetooth Manual RC Mode:** Interrupt-driven UART (`9600 baud`) control via HC-06 supporting directional driving, diagonal curves, 0–100% speed stepping, servo positioning, and live telemetry.
- **Hardware Mode & Safety Controls:** 3 hardware-debounced push buttons (2 Active-High mode switches + 1 Active-Low Emergency Stop) and 2 external status LEDs.
- **Isolated Power Architecture:** LM7805 5V logic regulator with 1N4007 reverse-polarity diode protection and an independent switch for the motor supply rail (`VSS`).
- **Timer & JTAG Optimization:** Shares `TIM4` at 50 Hz cleanly between Motor 2 PWM (`PB8`) and the Servo (`PB9`), and remaps SWJ (`__HAL_AFIO_REMAP_SWJ_NOJTAG()`) to free `PA15` for sensor input while keeping ST-Link SWD flashing active.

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

## Hardware & Schematic

- **Full Schematic:** [docs/schematic.pdf](docs/schematic.pdf)
- **MCU:** STM32F103C8T6 (72 MHz via 8 MHz HSE + PLL x9)
- **Motor Driver:** L293D Dual H-Bridge
- **Sensor Conditioning:** LM324 Quad Op-Amp Comparator + 4x Trimpots (`VR`) + 4x Indicator LEDs
- **Wireless:** HC-06 Bluetooth Serial Module
- **Power:** LM7805 5V Regulator, 1N4007 Protection Diode, Dual Power Switches (Logic / Motors)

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

> **Hardware Note:** `PA6`, `PA7`, and `PB1` are 3.3V-only pins on the STM32F103C8T6. Power the push-button reference rail from `3.3V` rather than `5V` to prevent over-voltage stress on those GPIOs.

---

## Controls & Commands

### Onboard Buttons
- **AH1 (`PA6`):** Switch to **Autonomous Line-Following Mode**
- **AH2 (`PA7`):** Switch to **Bluetooth RC Mode**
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

## Build & Flash Instructions

1. Open **STM32CubeIDE** and create a new STM32 Project targeting **`STM32F103C8Tx`**.
2. Replace `Core/Src/main.c` and `Core/Src/stm32f1xx_it.c` with the files from `firmware/Core/Src/`.
3. Connect an **ST-Link V2** programmer to the Blue Pill's SWD header (`SWDIO`, `SWCLK`, `GND`, `3.3V`).
4. Build (`Ctrl+B`) and flash (`Run` / `F11`).

### Calibration Before First Run
1. Turn the **Motor Power Switch OFF** and turn the **Logic Power Switch ON**.
2. Place the sensors over the track and adjust the 4 blue trimpots (`VR`) until the 4 LM324 LEDs toggle cleanly between the line and surface.
3. Connect with a Bluetooth serial app and send `?` to confirm live sensor bit changes (`SENS:xxxx`).
4. Adjust `SENSOR_ACTIVE_HIGH`, `INVERT_MOTOR_LEFT`, `INVERT_MOTOR_RIGHT`, `AUTO_KP`, and `AUTO_KD` at the top of `main.c` as needed.

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
