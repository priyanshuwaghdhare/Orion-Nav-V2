"""
Orion-Nav V2
ESP32 communication layer.

Responsibilities:
    - UDP socket management
    - Velocity command transmission
    - Stop command
    - Background UDP reception
    - Telemetry parsing
    - LiDAR packet reception
    - Packet routing
    - Communication status
    - Communication statistics

This module contains NO UI code.

Architecture:

    Laptop
       |
       | UDP
       v
    ESP32

Incoming packets are classified as:

    T     -> telemetry
    L     -> LiDAR
    D     -> diagnostic
    LOG   -> diagnostic/log message
"""


import socket
import threading
import time
from dataclasses import dataclass
from collections import deque


from config import (
    ESP32_IP,
    ESP32_PORT,
    LOCAL_PORT,
    TELEMETRY_TIMEOUT_SECONDS,
)

from lidar import LidarProcessor

# ============================================================
# TELEMETRY DATA
# ============================================================

@dataclass
class RobotTelemetry:
    """
    Latest telemetry state received from the ESP32.

    The field order matches the current ESP32 T packet.

    T,
    esp32_time_ms,
    linear,
    angular,
    target_left,
    target_right,
    commanded_left,
    commanded_right,
    actual_left,
    actual_right,
    pwm_left,
    pwm_right,
    left_ticks,
    right_ticks,
    yaw,
    target_heading,
    heading_error,
    gyro_z,
    heading_correction,
    heading_hold,
    battery_voltage
    """
    esp32_time_ms: int = 0
    
    linear_velocity: float = 0.0

    angular_velocity: float = 0.0

    target_left_rpm: float = 0.0

    target_right_rpm: float = 0.0

    commanded_left_rpm: float = 0.0

    commanded_right_rpm: float = 0.0

    actual_left_rpm: float = 0.0

    actual_right_rpm: float = 0.0

    left_pwm: float = 0.0

    right_pwm: float = 0.0

    left_ticks: int = 0

    right_ticks: int = 0

    yaw: float = 0.0

    target_heading: float = 0.0

    heading_error: float = 0.0

    gyro_z: float = 0.0

    heading_correction: float = 0.0

    heading_hold: bool = False

    battery_voltage: float = 0.0


# ============================================================
# DIAGNOSTIC DATA
# ============================================================

@dataclass
class DiagnosticLog:
    """
    Diagnostic message received from the ESP32.
    """

    level: str

    message: str


# ============================================================
# TELEMETRY PARSER
# ============================================================

class TelemetryParser:
    """
    Parses telemetry packets received from the ESP32.
    """

    # Current ESP32 telemetry packet contains:

    # T + 20 data fields = 21 total fields.

    EXPECTED_FIELDS = 21

    def parse(self, packet):
        """
        Parse one telemetry packet.

        Parameters:
            packet:
                String containing a T packet.

        Returns:
            RobotTelemetry if valid.
            None if invalid.
        """

        try:

            packet = packet.strip()

            if not packet:
                return None

            fields = packet.split(",")

            # ------------------------------------------------
            # Packet type
            # ------------------------------------------------

            if fields[0] != "T":
                return None

            # ------------------------------------------------
            # Field count
            # ------------------------------------------------

            if len(fields) != self.EXPECTED_FIELDS:
                return None

            # ------------------------------------------------
            # Convert telemetry
            # ------------------------------------------------

            telemetry = RobotTelemetry(

                esp32_time_ms=int(
                    fields[1]
                ),

                linear_velocity=float(
                    fields[2]
                ),

                angular_velocity=float(
                    fields[3]
                ),

                target_left_rpm=float(
                    fields[4]
                ),

                target_right_rpm=float(
                    fields[5]
                ),

                commanded_left_rpm=float(
                    fields[6]
                ),

                commanded_right_rpm=float(
                    fields[7]
                ),

                actual_left_rpm=float(
                    fields[8]
                ),

                actual_right_rpm=float(
                    fields[9]
                ),

                left_pwm=float(
                    fields[10]
                ),

                right_pwm=float(
                    fields[11]
                ),

                left_ticks=int(
                    fields[12]
                ),

                right_ticks=int(
                    fields[13]
                ),

                yaw=float(
                    fields[14]
                ),

                target_heading=float(
                    fields[15]
                ),

                heading_error=float(
                    fields[16]
                ),

                gyro_z=float(
                    fields[17]
                ),

                heading_correction=float(
                    fields[18]
                ),

                heading_hold=(
                    fields[19] == "1"
                ),

                battery_voltage=float(
                    fields[20]
                ),
            )

            return telemetry

        except (
            ValueError,
            TypeError,
            IndexError,
        ):

            return None


# ============================================================
# PACKET TYPE
# ============================================================

def parse_packet_type(packet):
    """
    Return the packet type.

    Examples:

        T,...   -> T
        L,...   -> L
        D,...   -> D
        LOG,... -> LOG

    Returns:
        Empty string for an empty packet.
    """

    packet = packet.strip()

    if not packet:
        return ""

    return packet.split(",", 1)[0]


# ============================================================
# ROBOT COMMUNICATOR
# ============================================================

class RobotCommunicator:
    """
    Handles all UDP communication with the ESP32.

    One UDP socket is used for both:

        Python -> ESP32

    and:

        ESP32 -> Python

    Incoming packets are processed in a background thread.

    The GUI never performs socket reception directly.
    """

    def __init__(
        self,
        esp32_ip=ESP32_IP,
        esp32_port=ESP32_PORT,
        local_port=LOCAL_PORT,
    ):

        # ====================================================
        # NETWORK CONFIGURATION
        # ====================================================

        self.esp32_ip = esp32_ip

        self.esp32_port = esp32_port

        self.local_port = local_port

        self.socket = None
        self.mapping_recorder = None


        # ====================================================
        # COMMAND STATE
        # ====================================================

        self.last_command_time = 0.0

        self.last_linear_velocity = 0.0

        self.last_angular_velocity = 0.0

        self.command_count = 0

        self.command_error_count = 0


        # ====================================================
        # TELEMETRY STATE
        # ====================================================

        self.telemetry_parser = TelemetryParser()

        self.latest_telemetry = RobotTelemetry()

        self.last_telemetry_time = 0.0

        self.telemetry_packet_count = 0

        # Raw telemetry packets are kept separately from the
        # latest parsed telemetry state so the UI can display
        # exactly what the ESP32 transmitted.
        self.telemetry_queue = deque(
            maxlen=2000
        )

        self.telemetry_lock = threading.Lock()

        # Timestamped parsed telemetry samples.
        #
        # These are consumed by Navigation so every
        # encoder/IMU sample is processed in chronological
        # order with its original ESP32 timestamp.

        self.telemetry_sample_queue = deque(
            maxlen=2000
        )

        self.telemetry_sample_lock = (
            threading.Lock()
        )

        # ====================================================
        # ESP32 / PYTHON CLOCK SYNCHRONIZATION
        # ====================================================

        self.clock_sync_samples = deque(
            maxlen=50
        )

        self.esp32_to_python_offset_s = None

        # ====================================================
        # LIDAR TIMING DIAGNOSTIC
        # ====================================================

        self.lidar_timing_debug_counter = 0

        self.last_lidar_debug_packet_id = None

        self.last_lidar_debug_esp32_time_ms = None

        self.last_lidar_debug_timestamp = None


        # ====================================================
        # LIDAR STATE
        # ====================================================

        # The communication layer receives the UDP L packets
        # and immediately passes them to LidarProcessor.
        #
        # lidar.py is responsible for:
        #   - packet parsing
        #   - point validation
        #   - angle handling
        #   - revolution detection
        #   - scan construction
        #   - coordinate conversion
        #
        # The UI will only read completed scans from this
        # processor.

        self.lidar_processor = LidarProcessor()

        self.lidar_packet_count = 0


        # ====================================================
        # DIAGNOSTIC STATE
        # ====================================================

        self.diagnostic_queue = deque(
            maxlen=200
        )

        self.diagnostic_lock = threading.Lock()


        # ====================================================
        # PACKET STATISTICS
        # ====================================================

        self.total_received_packets = 0

        self.invalid_packet_count = 0

        self.unknown_packet_count = 0


        # ====================================================
        # CONNECTION STATE
        # ====================================================

        self.esp32_seen = False

        self.last_packet_time = 0.0


        # ====================================================
        # RECEIVER THREAD
        # ====================================================

        self.receiver_thread = None

        self.receiver_running = False


        # ====================================================
        # CREATE SOCKET
        # ====================================================

        self.create_socket()

        # ----------------------------------------------------
        # Initial zero-velocity handshake.
        #
        # The ESP32 learns the Python client IP/port from the
        # first UDP packet it receives. It will not send T/L
        # telemetry until that happens.
        # ----------------------------------------------------

        if self.esp32_ip:
            self.send_velocity(0.0, 0.0)


    def set_target_ip(self, new_ip):
        """Change the destination only after stopping the receiver."""
        if self.receiver_running:
            raise RuntimeError("Close UDP reception before changing robot IP")

        self.esp32_ip = new_ip
        self.esp32_seen = False
        self.last_packet_time = 0.0
        self.last_telemetry_time = 0.0
        self.latest_telemetry = RobotTelemetry()
        self.esp32_to_python_offset_s = None
        self.clock_sync_samples.clear()

        with self.telemetry_lock:
            self.telemetry_queue.clear()
        with self.telemetry_sample_lock:
            self.telemetry_sample_queue.clear()
        with self.diagnostic_lock:
            self.diagnostic_queue.clear()


    # ========================================================
    # SOCKET
    # ========================================================

    def create_socket(self):
        """
        Create and bind the UDP socket.
        """

        if self.socket is not None:
            return

        self.socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )

        # ----------------------------------------------------
        # Allow quick restart.
        # ----------------------------------------------------

        self.socket.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1,
        )

        # ----------------------------------------------------
        # Large receive buffer.
        #
        # STL-19P can generate a high packet rate.
        # ----------------------------------------------------

        self.socket.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_RCVBUF,
            4 * 1024 * 1024,
        )

        # ----------------------------------------------------
        # Bind laptop UDP port.
        # ----------------------------------------------------

        self.socket.bind(
            (
                "",
                self.local_port,
            )
        )

        # ----------------------------------------------------
        # Use a short timeout.
        #
        # This allows the receiver thread to periodically
        # check whether it should stop.
        # ----------------------------------------------------

        self.socket.settimeout(0.1)


    # ========================================================
    # START RECEIVER
    # ========================================================

    def start_receiver(self):
        """
        Start the background UDP receiver.
        """

        if self.receiver_running:
            return

        self.receiver_running = True

        self.receiver_thread = threading.Thread(
            target=self._receiver_loop,
            name="OrionUDPReceiver",
            daemon=True,
        )

        self.receiver_thread.start()


    # ========================================================
    # RECEIVER LOOP
    # ========================================================

    def _receiver_loop(self):
        """
        Background UDP reception loop.

        IMPORTANT:

        This function must remain lightweight.

        It receives packets and routes them to the
        appropriate internal data structure.

        Heavy LiDAR processing belongs in lidar.py.
        """

        while self.receiver_running:

            try:

                data, address = self.socket.recvfrom(
                    65535
                )

            except socket.timeout:

                continue

            except OSError:

                if self.receiver_running:
                    self.invalid_packet_count += 1

                break

            except Exception:

                self.invalid_packet_count += 1

                continue


            # Ignore unexpected senders and all packets before IP setup.
            if not self.esp32_ip or address[0] != self.esp32_ip:
                continue

            # ------------------------------------------------
            # Decode packet
            # ------------------------------------------------

            try:

                packet = data.decode(
                    "ascii",
                    errors="ignore"
                ).strip()

            except Exception:

                self.invalid_packet_count += 1

                continue


            if not packet:
                self.invalid_packet_count += 1
                continue


            # ------------------------------------------------
            # Update communication state
            # ------------------------------------------------

            self.total_received_packets += 1

            self.last_packet_time = time.monotonic()

            self.esp32_seen = True


            # ------------------------------------------------
            # Route packet
            # ------------------------------------------------

            self._handle_packet(
                packet,
                address,
            )


    # ========================================================
    # PACKET ROUTER
    # ========================================================

    def _handle_packet(
        self,
        packet,
        address=None,
    ):
        """
        Route an incoming packet.

        Packet types currently supported:

            T
            L
            D
            LOG
        """

        packet_type = parse_packet_type(
            packet
        )


        # ----------------------------------------------------
        # Telemetry
        # ----------------------------------------------------

        if packet_type == "T":

            self._handle_telemetry(
                packet
            )

            return


        # ----------------------------------------------------
        # LiDAR
        # ----------------------------------------------------

        if packet_type == "L":

            self._handle_lidar(
                packet
            )

            return


        # ----------------------------------------------------
        # Diagnostic
        # ----------------------------------------------------

        if packet_type in (
            "D",
            "LOG",
        ):

            self._handle_diagnostic(
                packet
            )

            return


        # ----------------------------------------------------
        # Unknown packet
        # ----------------------------------------------------

        self.unknown_packet_count += 1


    # ========================================================
    # TELEMETRY HANDLER
    # ========================================================

    def _handle_telemetry(self, packet):
        """
        Parse and store telemetry.

        The packet receive time is captured once and is
        used for both:
            - UI/raw telemetry history
            - ESP32/Python clock synchronization
        """

        receive_time = time.monotonic()


        # ----------------------------------------------------
        # Preserve raw packet for the telemetry console.
        # ----------------------------------------------------

        with self.telemetry_lock:

            self.telemetry_queue.append(
                (
                    receive_time,
                    packet,
                )
            )


        # ----------------------------------------------------
        # Parse telemetry.
        # ----------------------------------------------------

        telemetry = (
            self.telemetry_parser.parse(
                packet
            )
        )


        if telemetry is None:

            self.invalid_packet_count += 1

            return


        # ----------------------------------------------------
        # Update ESP32/Python clock relationship.
        # ----------------------------------------------------

        self._update_clock_sync(
            telemetry.esp32_time_ms,
            receive_time,
        )


        # ----------------------------------------------------
        # Save latest telemetry.
        # ----------------------------------------------------

        recorder = self.mapping_recorder
        if recorder is not None:
            recorder.record(
                'telemetry', packet=packet, receive_time=receive_time,
                synchronized_time=self.esp32_time_to_monotonic(telemetry.esp32_time_ms),
            )

        self.latest_telemetry = (
            telemetry
        )

        self.last_telemetry_time = (
            receive_time
        )

        self.telemetry_packet_count += 1

        # ----------------------------------------------------
        # Preserve this parsed telemetry sample for
        # chronological Navigation processing.
        # ----------------------------------------------------

        with self.telemetry_sample_lock:

            self.telemetry_sample_queue.append(
                (
                    receive_time,
                    telemetry,
                )
            )


    # ========================================================
    # LIDAR HANDLER
    # ========================================================

    def _handle_lidar(self, packet):
        """
        Pass one incoming LiDAR packet to LidarProcessor.

        communication.py is responsible for receiving the UDP
        packet.

        lidar.py is responsible for:
            - packet parsing
            - point validation
            - angle processing
            - revolution detection
            - scan construction
            - coordinate conversion
        """

        try:

            # ------------------------------------------------
            # Extract the ESP32 receive timestamp from:
            #
            # L,esp32_time,lidar_time,...
            #
            # Field 0 = L
            # Field 1 = ESP32 receive time
            # ------------------------------------------------

            fields = packet.split(",")

            if len(fields) < 2:

                self.invalid_packet_count += 1

                return

            esp32_receive_time_ms = int(
                fields[1]
            )

            lidar_timestamp = int(
                fields[2]
            )

            packet_id = int(
                fields[3]
            )

            self.lidar_timing_debug_counter += 1

            if (
                self.last_lidar_debug_esp32_time_ms
                is not None
            ):

                delta_esp32_ms = (
                    esp32_receive_time_ms
                    -
                    self.last_lidar_debug_esp32_time_ms
                )

            else:

                delta_esp32_ms = None


            if (
                self.last_lidar_debug_timestamp
                is not None
            ):

                delta_lidar_ms = (
                    lidar_timestamp
                    -
                    self.last_lidar_debug_timestamp
                )

                # LiDAR timestamp rolls over after
                # approximately 30000 ms.

                if delta_lidar_ms < 0:

                    delta_lidar_ms += 30000

            else:

                delta_lidar_ms = None


            if False:

                print(
                    "[LIDAR-TIME] "
                    f"PKT={packet_id} | "
                    f"ESP_RX={esp32_receive_time_ms} ms | "
                    f"LIDAR_TS={lidar_timestamp} ms | "
                    f"dESP={delta_esp32_ms} ms | "
                    f"dLIDAR={delta_lidar_ms} ms | "
                    f"OFFSET={self.esp32_to_python_offset_s}"
                )


            self.last_lidar_debug_packet_id = packet_id

            self.last_lidar_debug_esp32_time_ms = (
                esp32_receive_time_ms
            )

            self.last_lidar_debug_timestamp = (
                lidar_timestamp
            )


            # ------------------------------------------------
            # Convert ESP32 time into Python monotonic time.
            # ------------------------------------------------

            synchronized_time = (
                self.esp32_time_to_monotonic(
                    esp32_receive_time_ms
                )
            )


            # ------------------------------------------------
            # Pass the synchronized timestamp into
            # LidarProcessor.
            #
            # If synchronization is not available yet,
            # lidar.py will automatically fall back to
            # time.monotonic().
            # ------------------------------------------------

            recorder = self.mapping_recorder
            if recorder is not None:
                recorder.record(
                    'lidar', packet=packet, synchronized_time=synchronized_time,
                )

            success = (
                self.lidar_processor.parse_packet(
                    packet.encode("ascii"),
                    synchronized_receive_time=(
                        synchronized_time
                    ),
                )
            )

        except (
            ValueError,
            TypeError,
            IndexError,
        ):

            self.invalid_packet_count += 1

            return

        except Exception:

            self.invalid_packet_count += 1

            return


        if success:

            self.lidar_packet_count += 1

    # ========================================================
    # DIAGNOSTIC HANDLER
    # ========================================================

    def _handle_diagnostic(self, packet):
        """
        Store a diagnostic/log packet.
        """

        fields = packet.split(",", 2)

        level = fields[0]

        if len(fields) >= 2:

            message = fields[-1]

        else:

            message = ""


        log = DiagnosticLog(
            level=level,
            message=message,
        )


        with self.diagnostic_lock:

            self.diagnostic_queue.append(
                (
                    time.monotonic(),
                    log,
                )
            )


    # ========================================================
    # SEND RAW
    # ========================================================

    def send_raw(self, command):
        """
        Send a raw command string to the ESP32.

        Parameters:
            command:
                String command without requiring a newline.

        Returns:
            True if sent successfully.
            False otherwise.
        """

        if not self.esp32_ip:
            return False

        if self.socket is None:

            self.create_socket()


        try:

            data = command.encode(
                "ascii"
            )

            self.socket.sendto(
                data,
                (
                    self.esp32_ip,
                    self.esp32_port,
                ),
            )

            self.last_command_time = time.monotonic()

            self.command_count += 1
            recorder = self.mapping_recorder
            if recorder is not None:
                recorder.record('command', command=command)

            return True


        except (
            OSError,
            socket.error,
        ):

            self.command_error_count += 1

            return False


    # ========================================================
    # SEND VELOCITY
    # ========================================================

    def send_velocity(
        self,
        linear_velocity,
        angular_velocity,
    ):
        """
        Send a velocity command to the ESP32.

        The exact command format used by the ESP32 is kept
        simple here:

            V linear angular

        Example:

            V 0.075 0.000

        The ESP32 command parser expects a space-separated
        velocity command. A trailing newline is included.
        

        Returns:
            True if transmitted successfully.
        """

        try:

            linear_velocity = float(
                linear_velocity
            )

            angular_velocity = float(
                angular_velocity
            )

        except (
            ValueError,
            TypeError,
        ):

            return False


        command = (
            f"V {linear_velocity:.3f} "
            f"{angular_velocity:.3f}\n"
        )


        success = self.send_raw(
            command
        )


        if success:

            self.last_linear_velocity = (
                linear_velocity
            )

            self.last_angular_velocity = (
                angular_velocity
            )


        return success


    # ========================================================
    # STOP
    # ========================================================

    def stop(self):
        """
        Immediately request zero velocity.
        """

        return self.send_velocity(
            0.0,
            0.0,
        )


    # ========================================================
    # CONNECT / HANDSHAKE
    # ========================================================

    def connect(self):
        """
        Re-send the zero-velocity handshake to the ESP32.

        This allows the user to start the ESP32 after the
        application is already running and connect without
        restarting Orion-Nav V2.
        """

        return self.send_velocity(
            0.0,
            0.0,
        )

    # ========================================================
    # ESP32 TIME -> PYTHON MONOTONIC TIME
    # ========================================================

    def esp32_time_to_monotonic(
        self,
        esp32_time_ms,
    ):
        """
        Convert an ESP32 millis() timestamp into the
        Python time.monotonic() clock.

        Returns:
            Python monotonic timestamp.

        Returns None if clock synchronization is not
        available yet.
        """

        if (
            self.esp32_to_python_offset_s
            is None
        ):
            return None


        return (
            float(esp32_time_ms)
            / 1000.0
            +
            self.esp32_to_python_offset_s
        )

    # ========================================================
    # UPDATE CLOCK SYNCHRONIZATION
    # ========================================================

    def _update_clock_sync(
        self,
        esp32_time_ms,
        python_receive_time,
    ):
        """
        Estimate the relationship between the ESP32
        millis() clock and Python monotonic().

        Each telemetry packet gives us one correspondence:

            ESP32 timestamp
                    ↕
            Python receive timestamp

        A median of recent samples is used so that one
        delayed UDP packet does not move the clock estimate
        dramatically.
        """

        try:

            esp32_seconds = (
                float(esp32_time_ms)
                / 1000.0
            )

            python_time = float(
                python_receive_time
            )

        except (
            ValueError,
            TypeError,
        ):

            return


        offset = (
            python_time
            -
            esp32_seconds
        )


        self.clock_sync_samples.append(
            offset
        )


        samples = list(
            self.clock_sync_samples
        )


        if samples:

            samples.sort()

            middle = (
                len(samples) // 2
            )

            if len(samples) % 2 == 1:

                self.esp32_to_python_offset_s = (
                    samples[middle]
                )

            else:

                self.esp32_to_python_offset_s = (
                    (
                        samples[middle - 1]
                        +
                        samples[middle]
                    )
                    / 2.0
                )

    # ========================================================
    # GET TELEMETRY
    # ========================================================

    def get_telemetry(self):
        """
        Return the latest telemetry object.

        The returned object represents the most recently
        received valid telemetry packet.
        """

        return self.latest_telemetry


    # ========================================================
    # GET TELEMETRY PACKET
    # ========================================================

    def get_telemetry_packet(self):
        """
        Remove and return the oldest raw telemetry packet.

        Returns:
            Tuple:
                (receive_time, packet)

            None if no packet is available.
        """

        with self.telemetry_lock:

            if not self.telemetry_queue:

                return None

            return self.telemetry_queue.popleft()

    # ========================================================
    # GET TIMESTAMPED TELEMETRY SAMPLE
    # ========================================================

    def get_telemetry_sample(self):
        """
        Remove and return the oldest parsed telemetry sample.

        Returns:
            Tuple:
                (
                    python_receive_time,
                    RobotTelemetry
                )

            None if no sample is available.

        The RobotTelemetry object contains the original
        ESP32 timestamp.
        """

        with self.telemetry_sample_lock:

            if not self.telemetry_sample_queue:

                return None

            return (
                self.telemetry_sample_queue.popleft()
            )

    # ========================================================
    # GET TIMESTAMPED TELEMETRY QUEUE SIZE
    # ========================================================

    def get_telemetry_sample_queue_size(self):

        with self.telemetry_sample_lock:

            return len(
                self.telemetry_sample_queue
            )

    # ========================================================
    # GET TELEMETRY QUEUE SIZE
    # ========================================================

    def get_telemetry_queue_size(self):
        """
        Return the number of waiting raw telemetry packets.
        """

        with self.telemetry_lock:

            return len(
                self.telemetry_queue
            )


    # ========================================================
    # GET DIAGNOSTIC
    # ========================================================

    def get_diagnostic(self):
        """
        Remove and return the oldest diagnostic message.

        Returns:
            Tuple:
                (receive_time, DiagnosticLog)

            None if no message is available.
        """

        with self.diagnostic_lock:

            if not self.diagnostic_queue:

                return None

            return self.diagnostic_queue.popleft()


    # ========================================================
    # CONNECTION STATUS
    # ========================================================

    def is_connected(self):
        """
        Determine whether telemetry has been received
        recently enough to consider the ESP32 connected.
        """

        if (not self.receiver_running or self.socket is None
                or not self.esp32_ip or self.last_telemetry_time <= 0.0):

            return False


        elapsed = (
            time.monotonic()
            - self.last_telemetry_time
        )


        return (
            elapsed
            <= TELEMETRY_TIMEOUT_SECONDS
        )


    # ========================================================
    # LAST TELEMETRY AGE
    # ========================================================

    def telemetry_age(self):
        """
        Return the age of the latest telemetry packet.

        Unit:
            seconds

        Returns:
            float
        """

        if self.last_telemetry_time <= 0.0:

            return float("inf")


        return (
            time.monotonic()
            - self.last_telemetry_time
        )


    # ========================================================
    # STATISTICS
    # ========================================================

    def get_statistics(self):
        """
        Return communication statistics.

        Useful for the UI, diagnostics, and debugging.
        """

        return {
            "connected": self.is_connected(),

            "esp32_seen": self.esp32_seen,

            "total_received_packets":
                self.total_received_packets,

            "telemetry_packets":
                self.telemetry_packet_count,

            "telemetry_queue":
                self.get_telemetry_queue_size(),

            "telemetry_sample_queue":
                self.get_telemetry_sample_queue_size(),

            "clock_sync":
                self.esp32_to_python_offset_s,

            "lidar_packets":
                self.lidar_packet_count,

            "invalid_packets":
                self.invalid_packet_count,

            "unknown_packets":
                self.unknown_packet_count,

            "commands_sent":
                self.command_count,

            "command_errors":
                self.command_error_count,

            "telemetry_age":
                self.telemetry_age(),
        }


    # ========================================================
    # CLOSE
    # ========================================================

    def close(self):
        """Stop the receiver thread and release its socket."""
        self.receiver_running = False

        if self.socket is not None:
            try:
                self.socket.close()
            except OSError:
                pass
            self.socket = None

        thread = self.receiver_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=0.4)
        self.receiver_thread = None


    # ========================================================
    # CONTEXT MANAGER
    # ========================================================

    def __enter__(self):

        return self


    def __exit__(
        self,
        exc_type,
        exc_value,
        traceback,
    ):

        self.close()

