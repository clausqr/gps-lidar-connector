# GPS-LiDAR Connector

A robust embedded system for synchronizing GPS and LiDAR sensors on ESP32 platform using ESP-IDF framework. This project implements precise timing synchronization through PPS (Pulse Per Second) signals and provides modular UART communication interfaces.

## 📋 Table of Contents

- [Features](#features)
- [Hardware Requirements](#hardware-requirements)
- [Pin Configuration](#pin-configuration)
- [Software Architecture](#software-architecture)
- [Installation](#installation)
- [Usage](#usage)
- [API Reference](#api-reference)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)
- [Contributing](#contributing)
- [License](#license)

## ✨ Features

### Core Functionality
- **PPS-Triggered GPS Processing**: GPS message capture synchronized to PPS rising edge
- **Extended GPS Capture Window**: GPS messages captured for 500ms with early transmission capability
- **Early LiDAR Transmission**: LiDAR communication starts at 150ms, can transmit as soon as GPRMC is available
- **GPRMC Message Filtering**: Automatic detection and processing of GPS position messages
- **LiDAR Data Forwarding**: Time-synchronized data transmission to LiDAR systems
- **Dual UART Communication**: Independent GPS and LiDAR UART interfaces
- **Modular Design**: Clean separation of concerns with dedicated modules
- **Error Handling**: Comprehensive error handling with detailed logging
- **Resource Management**: Proper initialization and cleanup procedures

### Timing Protocol
The system implements a precise timing protocol based on PPS (Pulse Per Second) synchronization:

#### Phase 1: GPS Message Capture (0-500ms after PPS)
1. **PPS Rising Edge**: System starts listening for GPS messages
2. **Extended Capture Window**: GPS messages captured for 500ms (extended from 150ms)
3. **GPRMC Detection**: System identifies and extracts $GPRMC messages
4. **Buffer Management**: Messages are queued for processing

#### Phase 2: LiDAR Communication (150-650ms after PPS)
1. **Early Window Opening**: At 150ms, LiDAR communication window opens
2. **Immediate Transmission**: If valid GPRMC message exists, it's transmitted immediately
3. **Continuous Capture**: GPS capture continues until 500ms while LiDAR is active
4. **Window Closing**: Communication window closes at 650ms after PPS
5. **Cycle Reset**: System prepares for next PPS cycle

#### Key Benefits:
- **Extended GPS Capture**: More time to receive GPS messages (500ms vs 150ms)
- **Early Transmission**: Can start sending to LiDAR as soon as 150ms if message is ready
- **Overlapping Windows**: GPS capture and LiDAR transmission can overlap (150-500ms)

### Technical Features
- **ESP-IDF v5.1 Compatible**: Latest framework support
- **FreeRTOS Integration**: Multi-task architecture with priority management
- **Interrupt-Driven**: High-priority PPS interrupt handling
- **Memory Efficient**: Stack-based design, no heap usage
- **Deterministic**: Real-time capable embedded design
- **Precise Timing**: Microsecond-level timing accuracy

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
| GPS TX   | 17       | Output    | GPS UART Transmit |
| GPS RX   | 18       | Input     | GPS UART Receive |
| LiDAR TX | 19       | Output    | LiDAR UART Transmit |
| LiDAR RX | 20       | Input     | LiDAR UART Receive |
| PPS IN   | 21       | Input     | PPS Signal Input (5Hz) |
| PPS OUT  | 22       | Output    | PPS Filtered Output (1Hz) |

### Pin Configuration in Code
```c
#define GPS_UART_TX_PIN  17  ///< GPS UART transmit pin
#define GPS_UART_RX_PIN  18  ///< GPS UART receive pin
#define LIDAR_UART_TX_PIN  19  ///< LiDAR UART transmit pin
#define LIDAR_UART_RX_PIN  20  ///< LiDAR UART receive pin
#define PPS_PIN            21  ///< PPS signal input pin (rising edge interrupt)
#define PPS_FILTERED_PIN   22  ///< PPS filtered output pin (1Hz output)
```

## 🏗️ Software Architecture

### Module Structure
```
gps-lidar-connector/
├── include/
│   └── gps_lidar_connector.h    # Main header with all declarations
├── src/
│   ├── main.c                   # Application entry point
│   └── gps_uart.c              # GPS UART implementation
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
│   Main Task     │    │   PPS Task      │    │   UART Tasks    │
│   (Priority 1)  │    │   (Priority 5)  │    │   (Priority 3)  │
└─────────────────┘    └─────────────────┘    └─────────────────┘
         │                       │                       │
         └───────────────────────┼───────────────────────┘
                                 │
                    ┌─────────────────┐
                    │  PPS Interrupt  │
                    │   (ISR Level)   │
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
    -DCONFIG_LOG_DEFAULT_LEVEL=3
    -DCONFIG_ESP32_DEFAULT_CPU_FREQ_240=y
```

## 📖 Usage

### Basic Operation
1. **Connect Hardware**: Wire GPS and LiDAR sensors according to pin configuration
2. **Power On**: ESP32 will initialize all interfaces automatically
3. **Monitor Logs**: Use serial monitor to observe system operation
4. **PPS Detection**: System will log PPS events with timing information

### Expected Log Output
```
I (xxxx) GPS_LIDAR_CONNECTOR: GPS-LiDAR Connector starting...
I (xxxx) GPS_LIDAR_CONNECTOR: GPS UART initialized successfully on port 0
I (xxxx) GPS_LIDAR_CONNECTOR: LiDAR UART initialized successfully on port 2
I (xxxx) GPS_LIDAR_CONNECTOR: PPS GPIO interrupt initialized successfully on pin 21
I (xxxx) GPS_LIDAR_CONNECTOR: PPS interrupt task started
I (xxxx) GPS_LIDAR_CONNECTOR: GPS-LiDAR Connector initialized successfully
I (xxxx) GPS_LIDAR_CONNECTOR: PPS #1 received on GPIO 21, time since last: 1000 ms
```

### Customization
To change pin assignments, modify the defines in `include/gps_lidar_connector.h`:
```c
#define GPS_UART_TX_PIN  17  // Change to desired pin
#define PPS_PIN          21  // Change to desired pin
```

## 📚 API Reference

### UART Functions

#### GPS UART
```c
esp_err_t gps_uart_init(void);
esp_err_t gps_uart_read(uint8_t* data, size_t max_len, size_t* bytes_read);
esp_err_t gps_uart_write(const uint8_t* data, size_t len);
esp_err_t gps_uart_deinit(void);
```

#### LiDAR UART
```c
esp_err_t lidar_uart_init(void);
esp_err_t lidar_uart_read(uint8_t* data, size_t max_len, size_t* bytes_read);
esp_err_t lidar_uart_write(const uint8_t* data, size_t len);
esp_err_t lidar_uart_deinit(void);
```

### PPS Functions
```c
esp_err_t pps_gpio_init(void);
esp_err_t pps_gpio_deinit(void);
void pps_interrupt_task(void* pvParameters);
```

### Error Codes
All functions return `esp_err_t` with standard ESP-IDF error codes:
- `ESP_OK`: Success
- `ESP_ERR_INVALID_ARG`: Invalid parameters
- `ESP_ERR_NO_MEM`: Memory allocation failure
- `ESP_FAIL`: General failure

## ⚙️ Configuration

### UART Configuration
```c
#define UART_BAUD_RATE    9600  // Standard baud rate for GPS/LiDAR
#define UART_RX_BUF_SIZE  256   // UART receive buffer size
#define UART_TX_BUF_SIZE  256   // UART transmit buffer size
#define UART_QUEUE_SIZE   100   // UART queue size
```

### PPS Configuration
```c
#define PPS_PIN            21   // PPS signal input pin
#define PPS_QUEUE_SIZE     10   // PPS interrupt queue size
```

### Logging Configuration
```c
#define CONFIG_LOG_DEFAULT_LEVEL=3  // Info level logging
```

## 🔍 Troubleshooting

### Common Issues

#### Compilation Errors
- **ESP-IDF Version**: Ensure ESP-IDF v5.1 compatibility
- **PlatformIO**: Update to latest version
- **Dependencies**: Check all required packages are installed

#### Runtime Issues

##### PPS Not Detected
```
E (xxxx) GPS_LIDAR_CONNECTOR: PPS GPIO config failed
```
**Solutions:**
- Check PPS pin connection
- Verify GPS module PPS output
- Ensure proper pull-down configuration

##### UART Communication Failure
```
E (xxxx) GPS_LIDAR_CONNECTOR: GPS UART driver install failed
```
**Solutions:**
- Check pin assignments
- Verify baud rate compatibility
- Ensure proper wiring

##### Memory Issues
```
E (xxxx) GPS_LIDAR_CONNECTOR: Failed to create PPS interrupt queue
```
**Solutions:**
- Check available heap memory
- Reduce buffer sizes if necessary
- Monitor memory usage

### Debugging Tips
1. **Enable Verbose Logging**: Increase log level for detailed output
2. **Monitor Serial Output**: Use PlatformIO device monitor
3. **Check Pin States**: Use multimeter to verify signal levels
4. **Timing Analysis**: Monitor PPS timing accuracy

### Performance Monitoring
```bash
# Monitor memory usage
platformio run --target size

# Check build statistics
platformio run --verbose
```

## 🤝 Contributing

### Development Guidelines
- **Code Style**: Follow Allman bracket style
- **Documentation**: Document all functions with purpose and behavior
- **Error Handling**: Implement comprehensive error handling
- **Testing**: Test all changes thoroughly
- **Memory Safety**: Avoid heap allocation, use stack-based design

### Code Standards
- **Modular Design**: Keep functions focused and single-purpose
- **Error Propagation**: Return appropriate error codes
- **Resource Cleanup**: Always clean up resources on failure
- **Logging**: Use appropriate log levels (ERROR, WARN, INFO, DEBUG)

### Pull Request Process
1. Fork the repository
2. Create feature branch
3. Implement changes with tests
4. Update documentation
5. Submit pull request

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 📞 Support

For technical support and questions:
- **Issues**: Create GitHub issues for bugs and feature requests
- **Documentation**: Check this README and inline code documentation
- **Community**: Join ESP32 development communities

## 🔄 Version History

### v1.0.0 (2025-01-XX)
- Initial release
- GPS and LiDAR UART interfaces
- PPS synchronization support
- Comprehensive error handling
- Full documentation

---

**Author**: claus  
**Date**: 2025  
**Framework**: ESP-IDF v5.1  
**Platform**: ESP32 (NodeMCU-32S)
