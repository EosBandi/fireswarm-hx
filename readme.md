# HX711 Weight Sensor MAVLink Bridge
### Version 1.1

Raspberry Pi program for DASA that reads weight from an HX711 load cell amplifier and transmits values via MAVLink to a flight controller.

## Hardware Connections

| HX711 Pin | Raspberry Pi GPIO |
|-----------|-------------------|
| DT (Data) | GPIO17            |
| SCK (Clock) | GPIO27          |
| VCC       | 3.3V or 5V        |
| GND       | GND               |

## Installation

### 1. Install the HX711 C library and Python binding

Pre-compiled binaries for Raspberry Pi (armhf/aarch64, Python 3.11) are included in the `lib/` directory.

```bash
sudo bash install_hx711_lib.sh
```

This installs:
- `libhx711.so` to `/usr/local/lib/` (the C library that handles timing-critical GPIO)
- `HX711.cpython-311-arm-linux-gnueabihf.so` to user site-packages (Python binding)

### 2. Install Python dependencies

```bash
sudo pip install -r requirements.txt --break-system-packages
```
if PIP is not installed use
```bash
sudo apt install python3-pip
```

## File Permissions

### Make script executable
```bash
chmod +x hx711_mavlink.py
```

### GPIO and Serial Access

Add your user to the required groups for GPIO and serial port access:
```bash
sudo usermod -aG gpio $USER
sudo usermod -aG dialout $USER
```
**Reboot for group changes to take effect!!!**

### Check serial port permissions
```bash
ls -la /dev/serial0
```
Should show `dialout` group. If not accessible, check if serial is enabled:
```bash
sudo raspi-config
# Navigate to: Interface Options -> Serial Port
# Disable login shell over serial, Enable serial port hardware
```

### Verify permissions
```bash
# Check group membership
groups

# Test HX711 library
python3 -c "from HX711 import SimpleHX711; print('HX711 library OK')"

# Test serial access, if you want to use serial connection
python3 -c "import serial; s=serial.Serial('/dev/serial0', 115200); print('Serial OK'); s.close()"
```

## Usage

```bash
python hx711_mavlink.py
```


## Configuration

Configuration is loaded from `hxmavbridge.conf` file. The program searches for this file in:
1. Current working directory (`./hxmavbridge.conf`)
2. System config directory (`/etc/hxmavbridge.conf`)

The first file found on the search order above is used. If no config file is found, default values are used.

### Config File Format

```ini
[hx711]
dt_pin = 17
sck_pin = 27

[mavlink]
connection_type = serial
serial_port = /dev/serial0
serial_baud = 115200
network_host = 127.0.0.1
network_port = 14550
system_id = 1
component_id = 158

[general]
update_rate_hz = 2
calibration_file = ~/.hx711_calibration.json
weight_divider = 1
```

### Connection Types

| Type | Description |
|------|-------------|
| `serial` | Serial port connection (default) |
| `udp` | UDP listener (receive incoming) |
| `udpout` | UDP sender (send outgoing) |
| `tcp` | TCP client (connect to server) |
| `tcpin` | TCP server (listen for clients) |

### Example Configurations

**Serial to flight controller (default):**
```ini
[mavlink]
connection_type = serial
serial_port = /dev/serial0
serial_baud = 115200
```

**UDP listener for GCS connection:**
```ini
[mavlink]
connection_type = udp
network_host = 0.0.0.0
network_port = 14550
```

**TCP client to SITL/autopilot:**
```ini
[mavlink]
connection_type = tcp
network_host = 192.168.1.10
network_port = 5760
```

### Installing Config System-Wide

To use a system-wide configuration:
```bash
sudo cp hxmavbridge.conf /etc/
```
Make sure you delete the hxmavbridge.conf file from the working directory or it will be used instead the system-wide file.

## MAVLink Messages

### Output: NAMED_VALUE_FLOAT

The program sends weight readings as `NAMED_VALUE_FLOAT` messages with:
- **Name**: `WGHT`
- **Value**: Weight in grams / weight_divider

### Input: DO_DIGICAM_CONTROL

Send `MAV_CMD_DO_DIGICAM_CONTROL` (203) commands to control the scale:

| param1 | Function    | param2                    |
|--------|-------------|---------------------------|
| 1      | Tare        | (not used)                |
| 2      | Calibrate   | Known weight in grams     |

## Keyboard Commands

While the program is running, use these keys:

| Key | Function                              |
|-----|---------------------------------------|
| `w` | Display current weight                |
| `t` | Tare (zero the scale)                 |
| `c` | Calibrate (prompts for known weight)  |
| `r` | Display raw ADC value and calibration |
| `h` | Show help                             |
| `q` | Quit                                  |

## Calibration Procedure

### Via Keyboard

1. Place nothing on the scale
2. Press `t` to tare
3. Place known weight on scale
4. Press `c` and enter the weight in grams
   
**Warning**

Use the sequence above, or your scale will be off


### Via MAVLink

1. Place nothing on the scale
2. Send tare command: `param1=1`
3. Place known weight on scale
4. Send calibration command: `param1=2, param2=<weight_in_grams>`

Calibration is saved to `~/.hx711_calibration.json` and automatically loaded on startup.

## Autostart on Boot (Raspberry Pi OS Bookworm)

1. Install the program to your home dir

2. Install the systemd service:
```bash
sudo cp hx711_mavlink.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable hx711_mavlink.service
sudo systemctl start hx711_mavlink.service
```

4. Check status:
```bash
sudo systemctl status hx711_mavlink.service
```

5. View logs:
```bash
journalctl -u hx711_mavlink.service -f
```

### Service Commands

| Command | Description |
|---------|-------------|
| `sudo systemctl start hx711_mavlink` | Start the service |
| `sudo systemctl stop hx711_mavlink` | Stop the service |
| `sudo systemctl restart hx711_mavlink` | Restart the service |
| `sudo systemctl disable hx711_mavlink` | Disable autostart |
| `sudo systemctl enable hx711_mavlink` | Enable autostart |

### Note on User

The service file assumes user `pi` and install path `/home/pi/hx711/`. Edit the service file if your setup differs:
```bash
sudo nano /etc/systemd/system/hx711_mavlink.service
```

## Using with MAVLink Router

When both `mavlink-router` and the HX711 bridge run on the same Raspberry Pi, the bridge cannot use the serial port directly (it is owned by mavlink-router). Instead, the bridge sends UDP packets to mavlink-router, which merges them into the MAVLink stream alongside the flight controller traffic.

### Setup Overview

```
  HX711 Bridge ──(UDP)──> mavlink-router ──(serial)──> Flight Controller
       :10024                  :               /dev/serial0
                               └──(UDP)──> GCS / Ground Station
```

### 1. Configure mavlink-router

Add a UDP endpoint to `/etc/mavlink-router/main.conf` that listens for messages from the HX711 bridge:

```ini
[UdpEndpoint hx711]
Mode = Server
Address = 0.0.0.0
Port = 10024
```

This tells mavlink-router to listen on UDP port 10024 for incoming MAVLink messages and merge them into the routing table.

Restart mavlink-router after editing:
```bash
sudo systemctl restart mavlink-router
```

### 2. Configure hxmavbridge.conf

Set the bridge to send via UDP to the same port:

```ini
[mavlink]
connection_type = udpout
network_host = 127.0.0.1
network_port = 10024
```

Using `127.0.0.1` (localhost) since both services run on the same Pi.

### 3. Verify

Check that mavlink-router is receiving the weight messages:
```bash
# Watch mavlink-router log for NAMED_VALUE_FLOAT
journalctl -u mavlink-router -f
```

The `WGHT` named float should now appear in your GCS (Mission Planner, QGroundControl) alongside normal telemetry data.
