# Drone Motor Testbench Platform

This project is a compact **motor and ESC testbench system** based on an STM32H7-class microcontroller and a custom PCB. It is designed to **control an ESC and simultaneously measure electrical and mechanical parameters** of an electric propulsion system during bench testing.

## Protocols Used

- **PWM (Timer-based)**
  - ESC throttle control using a servo-style PWM signal

- **UART / RS485**
  - RPM sensor communication (request/response)
  - Thrust / force sensor data reception
  - Voltage and current meter polling (Modbus-style framing)

- **CAN (FDCAN)**
  - High-rate power sensor communication
  - Measurement of current, voltage, power, temperature, charge, and energy

- **USB Device (CDC)**
  - Real-time telemetry streaming to a host PC as a virtual COM port

<img width="1922" height="1570" alt="Image" src="https://github.com/user-attachments/assets/face4506-2390-4b00-ab2e-a0f83d39de9d" />

<img width="3819" height="2124" alt="Image" src="https://github.com/user-attachments/assets/3e0d29b2-a5a3-4ecd-a90a-2eebd4ec2569" />

## MCU Peripherals Used

- **Advanced timers** for ESC PWM generation
- **Multiple UARTs** for concurrent serial instrument interfaces
- **FDCAN controller** for power and energy measurements
- **High-resolution ADC (differential mode)** with oversampling and DMA for analog current sensing
- **DMA controller** for low-latency data acquisition
- **GPIO and EXTI** for user input and status indication
- **USB device controller** for host communication

## Measurements Provided

- ESC command level (throttle)
- Motor speed (RPM)
- Thrust / load
- Bus voltage and current
- Power and temperature
- Integrated charge and energy
- Calibrated analog current (reference channel)

## Intended Use

- Motor and propeller performance characterization
- Thrust, RPM, and efficiency analysis
- Electrical power and energy profiling
- Sensor comparison and calibration on a controlled testbench
