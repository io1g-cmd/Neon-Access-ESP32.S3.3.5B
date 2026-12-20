# Neon-Access-ESP32.S3.3.5B
Neon-Access build for ESP32 S3 3.5B


====Gen by AI below====

# Neon-Access

ESP32-S3-based Completely offline access control system with touchscreen UI and GPIO forwarding capabilities.



## Features

- **Password-protected lock screen** (4-20 digit PIN)
- **Door control** via configurable GPIO (1-40s duration)
- **Multi-instance GPIO forwarding** (up to 8 instances, 8 forwarding modes)
- **SD card configuration** with security override mechanism
- **LVGL touchscreen UI** (320x480, Neon-style theme)
- **Audio alerts** via ES8311 codec




## Hardware

- **MCU**: ESP32-S3
- **Display**: 3.5" touchscreen (320x480)
- **Storage**: 16MB Flash + external SD card
- **Audio**: ES8311 codec
- **Available GPIOs**: 17, 18, 21, 33, 40, 41, 42, 43, 47, 48

## GPIO Forwarding Modes

1. **SAME**: Direct forward (high→high, low→low)
2. **INVERSE**: Inverted forward (high→low, low→high)
3. **ALWAYS_HIGH/LOW**: Force constant output
4. **TOGGLE**: Toggle on rising edge
5. **LATCH_HIGH/LOW**: Latch and hold state
6. **EDGE_PULSE**: Single pulse on rising edge

## Quick Start

### Build

```bash
# Using PlatformIO
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
```

### Configuration

**SD Card Setup**:
- Create `config.txt` in SD card root
- Format: `password=123456` (4-20 digits)

**Security Override**:
- If SD card password differs from device password, system plays 10s alarm
- Auto-updates device password after 30s countdown

### Usage

1. Enter PIN on lock screen
2. Access door control: Open (timed), Hold (continuous), or Settings
3. Configure GPIO forwarding cards in Settings
4. System auto-locks after 20s inactivity

## GPIO Configuration

- **GPIO Modes**: Pull-up (default), Open-drain, Floating
- **Duration**: 1-40 seconds configurable
- **Forwarding**: Up to 8 independent instances
- **Safety**: Main system has priority over forwarding control

## Project Structure

```
Neon-Access/
├── src/
│   └── main.cpp          # Main application
├── components/
│   ├── esp_bsp/          # Board support package
│   └── esp_lv_port/      # LVGL port
├── platformio.ini        # PlatformIO config
└── partitions.csv        # Partition table
```

## Requirements

- ESP-IDF v5.4.0
- PlatformIO 6.10.0
- LVGL 8.x

## License

No Claude

This software may be used by anyone for any purpose, but the following restrictions must be observed:

The source of this software's concepts must not be distorted;

You must not claim that you wrote the original software

