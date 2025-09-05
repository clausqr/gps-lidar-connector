# GPS-LiDAR Connector

A robust embedded system for synchronizing GPS and LiDAR sensors on ESP32 platform using ESP-IDF framework. This project implements precise timing synchronization through PPS (Pulse Per Second) signals and provides modular UART communication interfaces.

## 📋 Table of Contents

- [Features](#features)
- [Hardware Requirements](#hardware-requirements)
- [Pin Configuration](#pin-configuration)
- [Software Architecture](#software-architecture)
- [Installation](#installation)
- [Usage](#usage)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)

## ✨ Features

### Core Functionality
- **PPS-Triggered GPS Processing**: GPS message capture synchronized to PPS rising edge
- **GPS Capture Window**: GPS messages captured for 500ms after PPS
- **LiDAR Communication**: LiDAR communication starts at 200ms, ends at 650ms
- **GPRMC Message Filtering**: Automatic detection and processing of GPS position messages
- **LiDAR Data Forwarding**: Time-synchronized data transmission to LiDAR systems
- **Dual UART Communication**: Independent GPS and LiDAR UART interfaces
- **PPS Filtering**: 5Hz PPS input filtered to 1Hz output
- **Modular Design**: Clean separation of concerns with dedicated modules

### Timing Protocol
The system implements a precise timing protocol based on PPS (Pulse Per Second) synchronization:

#### Phase 1: GPS Message Capture (0-500ms after PPS)
1. **PPS Rising Edge**: System starts listening for GPS messages
2. **Capture Window**: GPS messages captured for 500ms
3. **GPRMC Detection**: System identifies and extracts $GPRMC messages
4. **Buffer Management**: Messages are queued for processing

#### Phase 2: LiDAR Communication (200-650ms after PPS)
1. **Window Opening**: At 200ms, LiDAR communication window opens
2. **Message Transmission**: GPRMC messages are forwarded to LiDAR
3. **Window Closing**: Communication window closes at 650ms after PPS
4. **Cycle Reset**: System prepares for next PPS cycle

### Technical Features
- **ESP-IDF v5.1 Compatible**: Latest framework support
- **FreeRTOS Integration**: Multi-task architecture with priority management
- **Interrupt-Driven**: High-priority PPS interrupt handling
- **Memory Efficient**: Stack-based design, no heap usage
- **Deterministic**: Real-time capable embedded design

## 🔧 Hardware Requirements

### ESP32 Development Board
- **Board**: NodeMCU-32S or compatible ESP32 board
- **Flash**: Minimum 4MB (project uses ~19.2%)
- **RAM**: Minimum 320KB (project uses ~3.3%)
- **CPU**: 240MHz recommended

### External Components
- **GPS Module**: UART-capable GPS with PPS output
- **LiDAR Sensor**: UART-compatible LiDAR device
- **Connectors**: Appropriate connectors for sensors

## 📌 Pin Configuration

| Function | GPIO Pin | Direction | Description |
|----------|----------|-----------|-------------|
| GPS RX   | 18       | Input     | GPS UART Receive |
| LiDAR TX | 19       | Output    | LiDAR UART Transmit |
| PPS IN   | 21       | Input     | PPS Signal Input (5Hz) |
| PPS OUT  | 22       | Output    | PPS Filtered Output (1Hz) ~3μs delay |

### Pin Configuration in Code
```c
#define GPS_UART_RX_PIN  18  ///< GPS UART receive pin
#define LIDAR_UART_TX_PIN  19  ///< LiDAR UART transmit pin
#define PPS_PIN            21  ///< PPS signal input pin (rising edge interrupt)
#define PPS_FILTERED_PIN   22  ///< PPS filtered output pin (1Hz output, ~3μs delay)
```

## 🏗️ Software Architecture

### Module Structure
```
gps-lidar-connector/
├── include/
│   └── gps_lidar_connector.h    # Main header with all declarations
├── src/
│   ├── main.c                   # Application entry point
│   ├── gps_uart.c              # GPS UART implementation
│   ├── lidar_uart.c            # LiDAR UART implementation
│   ├── gps_capture.c           # GPS message capture task
│   ├── lidar_comm.c            # LiDAR communication task
│   ├── pps_timing.c            # PPS timing and interrupt handling
│   ├── shared_data.c           # Shared data structures and queues
│   └── utils.c                 # Utility functions
├── CMakeLists.txt              # Root CMake configuration
├── platformio.ini              # PlatformIO configuration
└── README.md                   # This documentation
```

### Design Principles
- **Modular**: Each component has clear responsibilities
- **Deterministic**: No dynamic memory allocation
- **Error-Safe**: Comprehensive error handling and cleanup
- **Documented**: Every function documented with purpose and behavior
- **Standards Compliant**: Follows ESP-IDF and embedded best practices

### Task Architecture
```
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│   Main Task     │    │   GPS Capture   │    │   LiDAR Comm    │
│   (Priority 1)  │    │   (Priority 5)  │    │   (Priority 4)  │
└─────────────────┘    └─────────────────┘    └─────────────────┘
         │                       │                       │
         └───────────────────────┼───────────────────────┘
                                 │
                    ┌─────────────────┐
                    │  PPS Interrupt  │
                    │   (Priority 6)  │
                    └─────────────────┘
```

## 🚀 Installation

### Prerequisites
- **PlatformIO**: Latest version with ESP32 support
- **ESP-IDF**: v5.1 or compatible
- **Python**: 3.8+ for build tools

### Build Instructions
```bash
# Clone the repository
git clone <repository-url>
cd gps-lidar-connector

# Build the project
platformio run

# Upload to device
platformio run --target upload

# Monitor serial output
platformio device monitor
```

### Build Configuration
The project uses the following build flags:
```ini
build_flags = 
    -DCONFIG_LOG_DEFAULT_LEVEL=0
    -DCONFIG_ESP32_DEFAULT_CPU_FREQ_240=y
```

## 📖 Usage

### Basic Operation
1. **Connect Hardware**: Wire GPS and LiDAR sensors according to pin configuration
2. **Power On**: ESP32 will initialize all interfaces automatically
3. **Monitor Serial**: Use serial monitor to observe system operation (9600 baud)
4. **PPS Detection**: System processes PPS events and timing windows

### System Behavior
- **PPS Input**: 5Hz PPS signal on GPIO 21 triggers timing protocol
- **PPS Output**: Filtered 1Hz PPS signal output on GPIO 22
- **GPS Capture**: Messages captured for 500ms after PPS rising edge
- **LiDAR Communication**: GPRMC messages forwarded during 200-650ms window
- **NMEA Compliance**: All NMEA sentences end with CRLF (\r\n) terminator

### Customization
To change pin assignments, modify the defines in `include/gps_lidar_connector.h`:
```c
#define GPS_UART_TX_PIN  17  // Change to desired pin
#define PPS_PIN          21  // Change to desired pin
```

## ⚙️ Configuration

### Key Configuration Parameters
```c
// UART Configuration
#define UART_BAUD_RATE    9600  // Standard baud rate for GPS/LiDAR
#define UART_RX_BUF_SIZE  256   // UART receive buffer size
#define UART_TX_BUF_SIZE  256   // UART transmit buffer size

// PPS Configuration
#define PPS_PIN            21   // PPS signal input pin (5Hz)
#define PPS_FILTERED_PIN   22   // PPS filtered output pin (1Hz)
#define PPS_SKIP_COUNT     4    // Skip 4, process 1 (5Hz -> 1Hz)

// Timing Windows
#define GPS_CAPTURE_WINDOW_MS    500  // GPS capture window (ms)
#define LIDAR_COMM_START_MS      200  // LiDAR communication start (ms)
#define LIDAR_COMM_END_MS        650  // LiDAR communication end (ms)

// Task Priorities
#define PPS_TASK_PRIORITY        6    // PPS interrupt task (highest)
#define GPS_TASK_PRIORITY        5    // GPS capture task
#define LIDAR_TASK_PRIORITY      4    // LiDAR communication task
```

## 🔍 Troubleshooting

### Common Issues

#### Compilation Errors
- **ESP-IDF Version**: Ensure ESP-IDF v5.1 compatibility
- **PlatformIO**: Update to latest version
- **Dependencies**: Check all required packages are installed

#### Runtime Issues
- **PPS Not Detected**: Check PPS pin connection and GPS module PPS output
- **UART Communication Failure**: Verify pin assignments and baud rate compatibility
- **Memory Issues**: Monitor available heap memory and buffer sizes

### Debugging Tips
1. **Monitor Serial Output**: Use PlatformIO device monitor (9600 baud)
2. **Check Pin States**: Use multimeter to verify signal levels
3. **Timing Analysis**: Monitor PPS timing accuracy
4. **Build Statistics**: Use `platformio run --target size` to monitor memory usage

---

**Author**: clausqr
**Date**: 2025  
**Framework**: ESP-IDF v5.1  
**Platform**: ESP32 (NodeMCU-32S)
