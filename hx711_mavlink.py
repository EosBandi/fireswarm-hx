#!/usr/bin/env python3
"""
HX711 Weight Sensor to MAVLink Bridge for Raspberry Pi

Reads weight from HX711 amplifier and sends via MAVLink NAMED_VALUE_FLOAT messages.
Receives DO_DIGICAM_CONTROL commands for tare and calibration.

Hardware connections:
  - HX711 DT  -> GPIO17
  - HX711 SCK -> GPIO27

MAVLink DO_DIGICAM_CONTROL param1 functions:
  - 1: Tare (zero the scale)
  - 2: Calibration (param2 contains known weight in grams)

Keyboard commands:
  - 'w': Display current weight
  - 't': Tare (zero the scale)
  - 'c': Calibrate (prompts for weight)
  - 'r': Display raw ADC value
  - 'h': Show help
  - 'q': Quit
"""

import time
import threading
import json
import sys
import select
import configparser
from pathlib import Path

# Terminal handling for non-blocking keyboard input
try:
    import termios
    import tty
    HAS_TERMIOS = True
except ImportError:
    HAS_TERMIOS = False

try:
    from HX711 import SimpleHX711, Options, ReadType, Mass, Value
    HAS_HX711_LIB = True
except ImportError:
    print("WARNING: hx711-rpi-py not available, using mock HX711 driver")
    HAS_HX711_LIB = False

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2  # noqa: F401 - side effect: ensures MAVLink v2

# Configuration file name
CONFIG_FILENAME = "hxmavbridge.conf"


def load_config():
    """
    Load configuration from hxmavbridge.conf file.
    Search order: current directory, then /etc/
    Returns a dict with all configuration values.
    """
    config = configparser.ConfigParser()

    # Default values
    defaults = {
        'hx711': {
            'dt_pin': '17',
            'sck_pin': '27',
        },
        'mavlink': {
            'connection_type': 'serial',
            'serial_port': '/dev/serial0',
            'serial_baud': '115200',
            'network_host': '127.0.0.1',
            'network_port': '14550',
            'system_id': '1',
            'component_id': '158',  # MAV_COMP_ID_PERIPHERAL
        },
        'general': {
            'update_rate_hz': '2',
            'calibration_file': str(Path.home() / ".hx711_calibration.json"),
            'weight_divider': '1',  # 1=grams, 1000=kilograms
        }
    }

    # Set defaults
    for section, values in defaults.items():
        config[section] = values

    # Search for config file
    config_paths = [
        Path.cwd() / CONFIG_FILENAME,           # Current directory
        Path("/etc") / CONFIG_FILENAME,          # /etc directory
    ]

    config_file = None
    for path in config_paths:
        if path.exists():
            config_file = path
            break

    if config_file:
        print(f"Loading configuration from: {config_file}")
        config.read(config_file)
    else:
        print(f"No config file found, using defaults")
        print(f"  Searched: {', '.join(str(p) for p in config_paths)}")

    return config


# Load configuration
CONFIG = load_config()

try:
    # HX711 settings
    HX711_DT_PIN = CONFIG.getint('hx711', 'dt_pin')
    HX711_SCK_PIN = CONFIG.getint('hx711', 'sck_pin')

    # MAVLink connection settings
    CONNECTION_TYPE = CONFIG.get('mavlink', 'connection_type').strip().lower()
    SERIAL_PORT = CONFIG.get('mavlink', 'serial_port')
    SERIAL_BAUD = CONFIG.getint('mavlink', 'serial_baud')
    NETWORK_HOST = CONFIG.get('mavlink', 'network_host')
    NETWORK_PORT = CONFIG.getint('mavlink', 'network_port')
    SYSTEM_ID = CONFIG.getint('mavlink', 'system_id')
    COMPONENT_ID = CONFIG.getint('mavlink', 'component_id')

    # General settings
    UPDATE_RATE_HZ = max(1, CONFIG.getint('general', 'update_rate_hz'))
    CALIBRATION_FILE = Path(CONFIG.get('general', 'calibration_file')).expanduser()
    WEIGHT_DIVIDER = CONFIG.getfloat('general', 'weight_divider') or 1.0

    # Validate connection type
    VALID_CONNECTION_TYPES = {"serial", "udp", "udpout", "tcp", "tcpin"}
    if CONNECTION_TYPE not in VALID_CONNECTION_TYPES:
        print(f"Configuration error: invalid connection_type '{CONNECTION_TYPE}'")
        print(f"  Must be one of: {', '.join(sorted(VALID_CONNECTION_TYPES))}")
        sys.exit(1)

except (ValueError, configparser.Error) as e:
    print(f"Configuration error: {e}")
    sys.exit(1)

# DO_DIGICAM_CONTROL function codes (param1)
FUNC_TARE = 1
FUNC_CALIBRATE = 2


class HX711:
    """Driver for HX711 24-bit ADC for weight scales.

    Uses the hx711-rpi-py C library bindings for reliable timing.
    Falls back to mock values when the library is not available.
    """

    def __init__(self, dout_pin, sck_pin, gain=128):
        self.dout_pin = dout_pin
        self.sck_pin = sck_pin
        self._offset = 0
        self._scale = 1.0
        self._hx = None

        if HAS_HX711_LIB:
            self._hx = SimpleHX711(dout_pin, sck_pin, 1, 0)
            self._hx.setUnit(Mass.Unit.G)

    @property
    def offset(self):
        if self._hx is not None:
            return int(self._hx.getOffset())
        return self._offset

    @offset.setter
    def offset(self, value):
        self._offset = value
        if self._hx is not None:
            self._hx.setOffset(Value(int(value)))

    @property
    def scale(self):
        if self._hx is not None:
            return int(self._hx.getReferenceUnit())
        return self._scale

    @scale.setter
    def scale(self, value):
        self._scale = value
        if self._hx is not None:
            self._hx.setReferenceUnit(Value(int(value)))

    def _read_raw(self):
        """Read a single raw value from HX711."""
        if self._hx is None:
            return 8388608 + int((time.time() % 10) * 1000)
        try:
            return int(self._hx.read())
        except Exception as e:
            print(f"HX711 read error: {e}")
            return None

    def read_average(self, samples=10):
        """Read average of multiple samples."""
        if self._hx is None:
            values = [self._read_raw() for _ in range(samples)]
            values = [v for v in values if v is not None]
            if not values:
                return None
            return sum(values) / len(values)
        try:
            return int(self._hx.read(Options(samples, ReadType.Average)))
        except Exception as e:
            print(f"HX711 read_average error: {e}")
            return None

    def get_weight(self, samples=3):
        """Get weight in calibrated units (grams)."""
        if self._hx is None:
            raw = self.read_average(samples)
            if raw is None or self._scale == 0:
                return None
            return (raw - self._offset) / self._scale
        try:
            return float(self._hx.weight(samples))
        except Exception as e:
            print(f"HX711 get_weight error: {e}")
            return None

    def tare(self, samples=20):
        """Tare the scale (set current reading as zero)."""
        print("Taring scale...")
        if self._hx is None:
            raw = self.read_average(samples)
            if raw is not None:
                self._offset = raw
                print(f"Tare complete. Offset: {self._offset}")
                return True
            return False
        try:
            self._hx.zero(Options(samples, ReadType.Median))
            print(f"Tare complete. Offset: {int(self._hx.getOffset())}")
            return True
        except Exception as e:
            print(f"Tare error: {e}")
            return False

    def calibrate(self, known_weight, samples=20):
        """Calibrate the scale with a known weight.

        Args:
            known_weight: Weight in grams of the calibration object
        """
        print(f"Calibrating with {known_weight}g weight...")
        if self._hx is None:
            raw = self.read_average(samples)
            if raw is not None and known_weight != 0:
                new_scale = (raw - self._offset) / known_weight
                if new_scale == 0:
                    print("Calibration error: scale factor is zero")
                    return False
                self._scale = new_scale
                print(f"Calibration complete. Scale factor: {self._scale}")
                return True
            return False
        try:
            raw = int(self._hx.read(Options(samples, ReadType.Average)))
            current_offset = int(self._hx.getOffset())
            if known_weight == 0:
                return False
            new_ref_unit = int((raw - current_offset) / known_weight)
            if new_ref_unit == 0:
                print("Calibration error: reference unit is zero")
                return False
            self._hx.setReferenceUnit(Value(new_ref_unit))
            print(f"Calibration complete. Scale factor: {new_ref_unit}")
            return True
        except Exception as e:
            print(f"Calibration error: {e}")
            return False

    def save_calibration(self, filepath):
        """Save calibration data to file."""
        data = {
            "offset": self.offset,
            "scale": self.scale
        }
        try:
            with open(filepath, 'w') as f:
                json.dump(data, f)
            print(f"Calibration saved to {filepath}")
        except OSError as e:
            print(f"Error saving calibration: {e}")

    def load_calibration(self, filepath):
        """Load calibration data from file."""
        try:
            with open(filepath, 'r') as f:
                data = json.load(f)
            self.offset = data.get("offset", 0)
            self.scale = data.get("scale", 1.0) or 1.0
            print(f"Calibration loaded: offset={self.offset}, scale={self.scale}")
            return True
        except (FileNotFoundError, json.JSONDecodeError) as e:
            print(f"Could not load calibration: {e}")
            return False

    def cleanup(self):
        """Clean up resources."""
        if self._hx is not None:
            try:
                self._hx.disconnect()
            except Exception:
                pass
            self._hx = None


class MAVLinkBridge:
    """MAVLink communication handler."""

    def __init__(self, connection_type, system_id, component_id,
                 serial_port=None, serial_baud=115200,
                 network_host=None, network_port=14550):
        self.connection_type = connection_type.lower()
        self.serial_port = serial_port
        self.serial_baud = serial_baud
        self.network_host = network_host
        self.network_port = network_port
        self.system_id = system_id
        self.component_id = component_id
        self.connection = None
        self._running = False
        self._rx_thread = None
        self._command_callback = None
        self._connection_string = None

    def _build_connection_string(self):
        """Build the connection string based on connection type."""
        if self.connection_type == "serial":
            return self.serial_port
        elif self.connection_type == "udp":
            # udpin listens for incoming connections
            return f"udpin:{self.network_host}:{self.network_port}"
        elif self.connection_type == "udpout":
            # udpout sends to a specific address
            return f"udpout:{self.network_host}:{self.network_port}"
        elif self.connection_type == "tcp":
            # tcp connects as client
            return f"tcp:{self.network_host}:{self.network_port}"
        elif self.connection_type == "tcpin":
            # tcpin listens as server
            return f"tcpin:{self.network_host}:{self.network_port}"
        else:
            raise ValueError(f"Unknown connection type: {self.connection_type}")

    def connect(self):
        """Establish MAVLink connection."""
        try:
            self._connection_string = self._build_connection_string()

            # Build connection arguments
            conn_args = {
                'source_system': self.system_id,
                'source_component': self.component_id
            }

            # Add baud rate only for serial connections
            if self.connection_type == "serial":
                conn_args['baud'] = self.serial_baud

            self.connection = mavutil.mavlink_connection(
                self._connection_string,
                **conn_args
            )
            # Disable pymavlink log file creation
            if hasattr(self.connection, 'logfile'):
                self.connection.logfile = None
            if hasattr(self.connection, 'logfile_raw'):
                self.connection.logfile_raw = None
            print(f"MAVLink connected: {self._connection_string}")
            return True
        except Exception as e:
            print(f"MAVLink connection failed: {e}")
            return False

    def set_command_callback(self, callback):
        """Set callback for received commands."""
        self._command_callback = callback

    def start_receiver(self):
        """Start message receiver thread."""
        self._running = True
        self._rx_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._rx_thread.start()

    def stop_receiver(self):
        """Stop message receiver thread."""
        self._running = False
        if self._rx_thread:
            self._rx_thread.join(timeout=2.0)

    def _receive_loop(self):
        """Background thread for receiving MAVLink messages."""
        while self._running:
            if not self.connection:
                break
            try:
                msg = self.connection.recv_match(blocking=True, timeout=0.1)
                if msg:
                    self._handle_message(msg)
            except Exception as e:
                print(f"MAVLink receive error: {e}")
                time.sleep(0.1)

    def _handle_message(self, msg):
        """Process received MAVLink message."""
        msg_type = msg.get_type()

        if msg_type == "COMMAND_LONG":
            if msg.command == mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL:
                function = int(msg.param1)
                param2 = msg.param2

                print(f"Received DO_DIGICAM_CONTROL: function={function}, param2={param2}")

                if self._command_callback:
                    success = self._command_callback(function, param2)
                    self._send_command_ack(msg.command, success)

    def _send_command_ack(self, command, success):
        """Send command acknowledgment."""
        if self.connection:
            result = (mavutil.mavlink.MAV_RESULT_ACCEPTED if success
                     else mavutil.mavlink.MAV_RESULT_FAILED)
            self.connection.mav.command_ack_send(command, result)

    def send_named_float(self, name, value):
        """
        Send NAMED_VALUE_FLOAT message.

        Args:
            name: Name string (max 10 characters)
            value: Float value to send
        """
        if not self.connection:
            return False

        try:
            # Truncate name to 10 characters (MAVLink limit)
            name_bytes = name[:10].encode('utf-8')

            # Get time in milliseconds since boot (use system uptime)
            time_boot_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF

            self.connection.mav.named_value_float_send(
                time_boot_ms,
                name_bytes,
                float(value)
            )
            return True
        except Exception as e:
            print(f"Error sending NAMED_VALUE_FLOAT: {e}")
            return False

    def send_heartbeat(self):
        """Send heartbeat message."""
        if self.connection:
            try:
                self.connection.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GENERIC,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, 0
                )
            except Exception as e:
                print(f"Error sending heartbeat: {e}")

    def close(self):
        """Close MAVLink connection."""
        self.stop_receiver()
        if self.connection:
            self.connection.close()


class KeyboardHandler:
    """Non-blocking keyboard input handler."""

    def __init__(self):
        self._old_settings = None
        self._running = False

    def start(self):
        """Set terminal to raw mode for character-by-character input."""
        if HAS_TERMIOS and sys.stdin.isatty():
            self._old_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        self._running = True

    def stop(self):
        """Restore terminal settings."""
        self._running = False
        if HAS_TERMIOS and self._old_settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_settings)

    def get_key(self):
        """Get a keypress if available (non-blocking)."""
        if not self._running:
            return None

        if HAS_TERMIOS and sys.stdin.isatty():
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.read(1)
        return None

    @staticmethod
    def print_help():
        """Print keyboard command help."""
        print("\n" + "=" * 40)
        print("Keyboard Commands:")
        print("  w - Display current weight")
        print("  t - Tare (zero the scale)")
        print("  c - Calibrate with known weight")
        print("  r - Display raw ADC value")
        print("  h - Show this help")
        print("  q - Quit")
        print("=" * 40 + "\n")


class WeightSensorApp:
    """Main application class."""

    def __init__(self):
        self.hx711 = None
        self.mavlink = None
        self.keyboard = None
        self._running = False
        self._last_weight = None

    def initialize(self):
        """Initialize hardware and connections."""
        # Initialize HX711
        print("Initializing HX711...")
        self.hx711 = HX711(HX711_DT_PIN, HX711_SCK_PIN, gain=128)

        # Load saved calibration if available
        self.hx711.load_calibration(CALIBRATION_FILE)

        # Initialize MAVLink
        print("Initializing MAVLink...")
        self.mavlink = MAVLinkBridge(
            connection_type=CONNECTION_TYPE,
            system_id=SYSTEM_ID,
            component_id=COMPONENT_ID,
            serial_port=SERIAL_PORT,
            serial_baud=SERIAL_BAUD,
            network_host=NETWORK_HOST,
            network_port=NETWORK_PORT
        )

        if not self.mavlink.connect():
            print("Failed to connect MAVLink, retrying...")
            time.sleep(1)
            if not self.mavlink.connect():
                return False

        # Set command callback
        self.mavlink.set_command_callback(self._handle_command)

        return True

    def _handle_command(self, function, param2):
        """Handle DO_DIGICAM_CONTROL commands."""
        if function == FUNC_TARE:
            success = self.hx711.tare()
            if success:
                self.hx711.save_calibration(CALIBRATION_FILE)
            return success

        elif function == FUNC_CALIBRATE:
            if param2 <= 0:
                print(f"Invalid calibration weight: {param2}")
                return False
            success = self.hx711.calibrate(param2)
            if success:
                self.hx711.save_calibration(CALIBRATION_FILE)
            return success

        else:
            print(f"Unknown function: {function}")
            return False

    def _handle_keypress(self, key):
        """Handle keyboard input."""
        if key == 'w':
            # Display current weight
            if self._last_weight is not None:
                unit = "kg" if WEIGHT_DIVIDER == 1000 else "g"
                print(f"\n>>> Current weight: {self._last_weight / WEIGHT_DIVIDER:.2f} {unit}")
            else:
                print("\n>>> No weight reading available")

        elif key == 't':
            # Tare the scale
            print("\n>>> Initiating tare...")
            success = self.hx711.tare()
            if success:
                self.hx711.save_calibration(CALIBRATION_FILE)
                print(">>> Tare complete!")
            else:
                print(">>> Tare failed!")

        elif key == 'c':
            # Calibrate with known weight
            self._calibration_prompt()

        elif key == 'r':
            # Display raw ADC value
            raw = self.hx711.read_average(samples=5)
            if raw is not None:
                print(f"\n>>> Raw ADC value: {raw:.0f}")
                print(f">>> Offset: {self.hx711.offset:.0f}")
                print(f">>> Scale factor: {self.hx711.scale:.6f}")
            else:
                print("\n>>> Could not read raw value")

        elif key == 'h':
            KeyboardHandler.print_help()

        elif key == 'q':
            print("\n>>> Quit requested")
            self._running = False

    def _calibration_prompt(self):
        """Interactive calibration prompt."""
        # Temporarily restore terminal for input
        if self.keyboard:
            self.keyboard.stop()

        try:
            print("\n" + "=" * 40)
            print("CALIBRATION MODE")
            print("=" * 40)
            print("Place a known weight on the scale.")
            weight_str = input("Enter the weight in grams (or 'cancel'): ")

            if weight_str.lower() == 'cancel':
                print("Calibration cancelled.")
                return

            try:
                known_weight = float(weight_str)
                if known_weight <= 0:
                    print("Weight must be positive!")
                    return

                success = self.hx711.calibrate(known_weight)
                if success:
                    self.hx711.save_calibration(CALIBRATION_FILE)
                    print("Calibration complete!")
                else:
                    print("Calibration failed!")
            except ValueError:
                print("Invalid weight value!")
        finally:
            # Re-enable raw terminal mode
            if self.keyboard:
                self.keyboard.start()

    def run(self):
        """Main run loop."""
        self._running = True
        update_interval = 1.0 / UPDATE_RATE_HZ
        last_heartbeat = time.monotonic()
        heartbeat_interval = 1.0  # Send heartbeat every second

        # Start MAVLink receiver
        self.mavlink.start_receiver()

        # Start keyboard handler
        self.keyboard = KeyboardHandler()
        self.keyboard.start()

        print(f"Starting weight sensor loop (update rate: {UPDATE_RATE_HZ} Hz)")
        print("Press 'h' for help, 'q' to quit\n")

        try:
            while self._running:
                loop_start = time.time()

                # Check for keyboard input
                key = self.keyboard.get_key()
                if key:
                    self._handle_keypress(key.lower())

                # Read and send weight
                weight = self.hx711.get_weight()
                if weight is not None:
                    self._last_weight = weight
                    self.mavlink.send_named_float("WGHT", weight / WEIGHT_DIVIDER)

                # Send periodic heartbeat
                if time.monotonic() - last_heartbeat > heartbeat_interval:
                    self.mavlink.send_heartbeat()
                    last_heartbeat = time.monotonic()

                # Maintain update rate
                elapsed = time.time() - loop_start
                sleep_time = update_interval - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            self.shutdown()

    def shutdown(self):
        """Clean shutdown."""
        self._running = False
        if self.keyboard:
            self.keyboard.stop()
        if self.mavlink:
            self.mavlink.close()
        if self.hx711:
            self.hx711.cleanup()
        print("Shutdown complete")


def main():
    """Entry point."""
    print("=" * 50)
    print("HX711 Weight Sensor MAVLink Bridge V1.1")
    print("=" * 50)
    print(f"HX711 DT Pin:  GPIO{HX711_DT_PIN}")
    print(f"HX711 SCK Pin: GPIO{HX711_SCK_PIN}")
    print(f"Connection:    {CONNECTION_TYPE}")
    if CONNECTION_TYPE == "serial":
        print(f"  Serial Port: {SERIAL_PORT}")
        print(f"  Baud Rate:   {SERIAL_BAUD}")
    else:
        print(f"  Host:        {NETWORK_HOST}")
        print(f"  Port:        {NETWORK_PORT}")
    print(f"Update Rate:   {UPDATE_RATE_HZ} Hz")
    print("=" * 50)
    print()
    print(f"Calibration file: {CALIBRATION_FILE}")
    print(f"Weight divider:  {WEIGHT_DIVIDER} (1=grams, 1000=kilograms)")
    print()
    print("MAVLink Commands (DO_DIGICAM_CONTROL):")
    print(f"  param1={FUNC_TARE}: Tare (zero scale)")
    print(f"  param1={FUNC_CALIBRATE}: Calibrate (param2=weight in grams)")
    print()
    print("Keyboard Commands:")
    print("  w - Display current weight")
    print("  t - Tare (zero the scale)")
    print("  c - Calibrate with known weight")
    print("  r - Display raw ADC value")
    print("  h - Show help")
    print("  q - Quit")
    print("=" * 50)
    print()

    app = WeightSensorApp()

    if not app.initialize():
        print("Initialization failed!")
        return 1

    app.run()
    return 0


if __name__ == "__main__":
    exit(main())
