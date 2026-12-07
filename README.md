# 🚗 DGAS – Drowsy Guard Autopilot System

## 📌 Project Overview

**DGAS (Drowsy Guard Autopilot System)** is a graduation project developed to support safer driving through an embedded multi-ECU architecture.

The project is designed around multiple Electronic Control Units (ECUs), each responsible for a specific subsystem. These units work together to support vehicle control and communication.

This repository contains firmware, hardware-related files, design documentation, and simulation projects developed as part of the DGAS graduation project.

---

## 🏗️ System Architecture

The system is divided into five main ECUs:

| ECU | Main Responsibility |
|---|---|
| Gateway ECU | Central communication and coordination between system units |
| Steering ECU | Steering-related control and operations |
| Motion ECU | Vehicle motion-related control |
| Lighting ECU | Vehicle lighting control |
| Remote ECU | Remote communication and control using nRF24L01 |

### System Components

- Distributed ECU architecture.
- Embedded firmware development.
- Inter-ECU communication.
- Wireless communication.
- Hardware interfacing and control.
- Simulation and testing.

---

## 🔌 Electronic Control Units (ECUs)

### 1. Gateway ECU
Responsible for coordinating communication between the different ECUs and acting as a central communication point within the system.

### 2. Steering ECU
Handles steering-related operations and control signals.

### 3. Motion ECU
Responsible for motion-related control functions.

### 4. Lighting ECU
Handles vehicle lighting-related operations.

### 5. Remote ECU
Provides remote communication capabilities using the **nRF24L01 wireless transceiver**.

---

## 🛠️ Hardware Components

The repository includes projects and development files involving the following hardware:

- AVR Microcontrollers.
- ATmega32.
- STM32 Nucleo-F446RE.
- nRF24L01 Wireless Transceiver.
- SG90 Servo Motor.
- FT7135M Servo Motor.
- I2C communication modules.

*Note: The listed components represent hardware and development projects included in this repository; their allocation to the final system should be verified against the actual ECU schematics.*

---

## 💻 Software & Development Tools

### Programming Languages
- C
- Embedded C
- Python

### Development Environments
- Atmel Studio
- STM32CubeIDE
- Arduino IDE

### Simulation & Design
- Proteus
- Hardware design documentation
- Circuit simulation

### Communication Technologies
- SPI
- I2C
- nRF24L01 Wireless Communication

---

## 📡 Communication Interfaces

The project includes implementations and experiments involving different communication interfaces:

| Interface | Application |
|---|---|
| SPI | Peripheral communication and nRF24L01 interfacing |
| I2C | Master-Slave communication |
| RF Wireless | Remote ECU communication using nRF24L01 |

---

## 📂 Repository Structure

```text
DGAS-CODES/
│
├── DGAS_AVR_ECU/
│   │
│   ├── GateWay/
│   │
│   ├── I2C With Servo_SG90/
│   │
│   ├── I2C_Master_Slave_Nucleof446re/
│   │
│   ├── Lighting_ECU_atmega32/
│   │
│   ├── Motion ECU/
│   │
│   ├── NRF-Gateway/
│   │
│   ├── Script Python For Remote/
│   │
│   ├── Servo_PWM_FT7135M/
│   │
│   ├── Simulation/
│   │
│   ├── Steering Decoder With POT/
│   │
│   ├── desgin photo.png
│   │
│   └── desgin.pdf
│
└── README.md
```

---

## 📄 Documentation & Design

The repository includes design resources and technical documentation:

- System design images.
- PDF design documentation.
- ECU-related source code.
- Simulation files.
- Communication implementation projects.

---

## 🚀 Getting Started

### 1. Clone the Repository

```bash
git clone https://github.com/AhmedShawada/DGAS-CODES.git
```

### 2. Open the Project

Navigate to the required ECU folder.

### 3. Review the Source Code

Open the project using its corresponding development environment.

### 4. Hardware Simulation

For supported projects, open the available Proteus simulation files.

### 5. Build and Test

Compile the firmware using the appropriate IDE and test it using the required hardware or simulation environment.

---

## 🎯 Project Objectives

- Develop a distributed embedded system using multiple ECUs.
- Implement communication between independent controllers.
- Integrate wireless communication capabilities.
- Develop firmware for different embedded subsystems.
- Practice hardware interfacing and peripheral control.
- Apply embedded systems concepts in a practical graduation project.

---

## 👨‍💻 Project Information

**Project Name:** Drowsy Guard Autopilot System (DGAS)

**Project Type:** Graduation Project

**Field:** Embedded Systems & Automotive Electronics

**Architecture:** Multi-ECU Embedded System

**Repository:** [DGAS-CODES](https://github.com/AhmedShawada/DGAS-CODES)

---

## 🙏 Acknowledgements

Special thanks to everyone who contributed to supporting and developing this graduation project.

Thanks to our supervisors, colleagues, and everyone who provided technical guidance and assistance throughout the development process.

---

## 📬 Contact

**Ahmed Abdalla Shawada**

- GitHub: [AhmedShawada](https://github.com/AhmedShawada)
- LinkedIn: [Ahmed Shawada](https://linkedin.com/in/ahmed-shawada/)

---

⭐ If you find this project interesting, feel free to explore the repository and its different ECU implementations.

**Developed as part of the DGAS Graduation Project.**