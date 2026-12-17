# ==============================================================================
# @file    owl_md860_interface.py
# @brief   Python Interface for OWL MD-860 Camera (UART/UDP modes)
# @author  Ishan Karve for Scoripon Advance Systems
# @date    2025-04-29
# @version 1.0
#
# @details
# This module provides a structured interface for interacting with the OWL MD-860
# camera system over serial (UART) or network (UDP). It implements packet generation,
# command parsing, and data handling in accordance with the Analinear Software
# Command Protocol (ICD Rev 1.1). Refer to Table 1 (pg. 5) and Table 2 (pg. 6) for
# packet structure.
#
# @note
# Compatible with both serial and UDP configurations:
#   - UART: 115200 baud, 8N1, no parity
#   - UDP: Default port 8088
# ==============================================================================

import socket
import serial
import serial.tools.list_ports
import atexit
import time
import sys
import struct
import threading
import queue

from typing import Union, Tuple
from modules.ipc_channels import IPCChannel  # Make sure this import matches your folder structure
from modules.logger import console_debug_print, get_logger
from modules.telemetry_structs import TelemetryData

from . import owl_md860_interface  # to use UDPComm



# ==============================================================================
# Constants and Configuration
# ==============================================================================

HEADER_BYTE = 0xCC
CMD_READ = 0x52  # ASCII 'R'
CMD_WRITE = 0x57  # ASCII 'W'
MAX_DATA_LEN = 1024

# ==============================================================================
# Status Lookup
# ==============================================================================

STATUS_LOOKUP = {
    0x00: "OK",
    0x01: "TIMEOUT_ERROR",
    0x02: "BAD_HEADER",
    0x03: "CHECKSUM_ERROR",
    0x04: "BYTE_COUNT_ERROR",
    0x05: "BAD_RDWR",
    0x06: "BAD_CMD",
    0x07: "CMD_NOT_SUPPORTED",
    0x08: "NOT_VALID",
    0x09: "FAILED",
    0x0A: "INVALID_RANGE",
    0x0B: "INVALID_IP",
    0x0C: "INVALID_SUBNETMASK"
}

# ==============================================================================
# Base Communication Handler Class
# ==============================================================================

class CameraCommInterface:
    """
    Abstract Base Class for communication with OWL MD-860 camera.

    Refer Table 1 & 2, Pages 5-6, ICD Rev 1.1
    """
    def send_packet(self, packet: bytes) -> None:
        raise NotImplementedError

    def receive_packet(self) -> bytes:
        raise NotImplementedError

# ==============================================================================
# UART Communication
# ==============================================================================
serial_log = get_logger("camera_serial")
class SerialComm(CameraCommInterface):
    def __init__(self, port: str, baudrate: int = 115200):
        """
        Initialize serial communication with OWL MD-860 camera.

        Checks if the specified port exists before opening it.

        Args:
            port (str): COM port name (e.g., 'COM3' or '/dev/ttyUSB0')
            baudrate (int): Baud rate (default: 115200)

        Raises:
            SystemExit: If port does not exist or cannot be opened.

        ICD Reference: UART settings – Page 4
        """
        self.ser = None
        self.connected = False  # Track connection status
        available_ports = [p.device for p in serial.tools.list_ports.comports()]
        if port not in available_ports:
            serial_log.error(f"Serial port '{port}' not found. Available ports: {available_ports}")
            raise SystemExit(1)

        try:
            # Open the serial port with the specified baudrate
            self.ser = serial.Serial(port, baudrate=baudrate, timeout=1)
            self.connected = True
            serial_log.info(f"Connected to serial port '{port}' at {baudrate} baud.")
            atexit.register(self.close)
        except serial.SerialException as e:
            serial_log.error(f"Failed to open serial port '{port}': {e}")
            raise SystemExit(1)

    def is_connected(self) -> bool:
        """
        Check if the serial port was successfully opened.

        Returns:
            bool: True if connected, False otherwise
        """
        return self.connected

    def send_packet(self, packet: bytes) -> None:
        """
        Send a packet to the camera via serial.

        Args:
            packet (bytes): Fully formatted command packet
        """
        if not self.connected:
            log.warning("Attempted to send packet on unconnected serial port.")
            return
        try:
            self.ser.write(packet)
            serial_log.debug(f"Sent packet: {packet.hex()}")
        except Exception as e:
            serial_log.error(f"Error sending packet: {e}")


    def receive_packet(self) -> bytes:
        """
        Receive a packet from the camera via serial.

        Returns:
            bytes: Response packet (raw)
        """
        if not self.connected:
            log.warning("Attempted to receive packet on unconnected serial port.")
            return b''
        try:
            data = self.ser.read(1024)
            serial_log.debug(f"Received packet: {data.hex()}")
            return data
        except Exception as e:
            serial_log.error(f"Error receiving packet: {e}")
            return b''

    def close(self):
        """
        Close the serial port safely.
        """
        if self.ser and self.ser.is_open:
            self.ser.close()
            serial_log.info("Serial port closed cleanly.")
            self.connected = False

    def __del__(self):
        """
        Destructor to ensure cleanup.
        """
        self.close()
# ================================
# TCP Communication
# ================================
tcp_log = get_logger("tcp_comm")

class TCPComm(CameraCommInterface):
    """
    TCP communication handler for OWL MD-860 command channel.

    ICD Reference: Command Protocol – Page 10
    """

    def __init__(self, ip: str, port: int = 8088):
        self.ip = ip
        self.port = port
        self.socket = None
        self.connected = False
        self.telemetry_udp = None  # UDPComm for telemetry

        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.socket.settimeout(3)
            self.socket.connect((ip, port))
            self.connected = True
            tcp_log.info(f"TCP connected to {ip}:{port}")
            atexit.register(self.close)

            # ✅ Start telemetry listener using UDPComm
            self.telemetry_udp = owl_md860_interface.UDPComm(ip=ip, port=8005)
            tcp_log.info("Telemetry listener (UDP 8005) started.")

        except socket.error as e:
            tcp_log.error(f"TCP connection failed: {e}")
            raise SystemExit(1)

    def is_connected(self) -> bool:
        return self.connected

    def send_packet(self, packet: bytes) -> None:
        if not self.connected:
            tcp_log.warning("Attempted to send on disconnected TCP socket.")
            return False, None, None
        try:
            self.socket.sendall(packet)
            tcp_log.debug(f"Sent TCP packet: {packet.hex()}")
            console_debug_print(f"[TCP SEND] {packet.hex()}")
            # Receive respose to sent command and check CRC
            resp = self.receive_packet()
            if not resp or len(resp) < 4:
                tcp_log.error("Empty or invalid response received.")
                print("Invalid response.")
                return False, None, None
            # Extract and verify CRC from last 2 bytes
            resp_crc = int.from_bytes(resp[-2:], 'big')
            calc_crc = OwlProtocol.calculate_crc(resp[:-2])
            if resp_crc != calc_crc:
                tcp_log.error(f"CRC mismatch! Received: 0x{resp_crc:04X}, Calculated: 0x{calc_crc:04X}")
                console_debug_print(f"[TCP ERROR] CRC mismatch: recv=0x{resp_crc:04X}, calc=0x{calc_crc:04X}")
                return False, None, None
            # Parse header only if CRC is valid
            status = self.parse_response_header(resp)
            return True, status['status_text'],resp
            # if status['status_text'] != "OK":
            #     tcp_log.error(f"The camera responded with an error: {status['status_text']}")
            #     print(f"The camera responded with an error: {status['status_text']}")
            #     tcp_log.debug(f"Response TCP packet: {resp.hex()}")
            #     print(f"[TCP Response] {resp.hex()}")
            #     return False
            # else:
            #     tcp_log.info("The command was successfully executed.")
            #     print("The command was successfully executed.")
            #     return True
        except Exception as e:
            tcp_log.error(f"TCP send error: {e}")

    def receive_packet(self) -> bytes:
        if not self.connected:
            return b''
        try:
            # Read minimum expected header (6) + status + address + MSL (2) + CRC (2)
            header = self.socket.recv(8)
            if len(header) < 8:
                return b''
            msl = (header[5] << 8) | header[6]
            data_len = msl + 2  # include CRC
            payload = self.socket.recv(data_len)
            return header + payload
        except socket.timeout:
            tcp_log.warning("TCP receive timeout.")
            return b''
        except Exception as e:
            tcp_log.error(f"TCP receive error: {e}")
            return b''
    def parse_response_header(self,resp: bytes) -> dict:
        """
        Parse a response packet from the OWL-MD400 camera using ICD Table 2 + Table 3.

        Args:
            resp (bytes): Full raw response from camera.

        Returns:
            dict: Parsed fields (status, address, MSL, CRC) or error.
        """
        if len(resp) < 9:
            return {"error": "Incomplete packet"}

        header = resp[0]
        status = resp[1]
        interface_id = resp[2]
        address = (resp[3] << 8) | resp[4]
        msl = (resp[5] << 8) | resp[6]
        expected_len = 7 + msl + 2
        console_debug_print(resp.hex(),header, status, interface_id, address, msl, expected_len, len(resp))

        if len(resp) < expected_len:
            console_debug_print({"error": f"Packet too short. Expected {expected_len}, got {len(resp)}"})

        data = resp[7:7 + msl]
        crc = int.from_bytes(resp[7 + msl:7 + msl + 2], 'big')
        status_str = STATUS_LOOKUP.get(status, f"UNKNOWN_STATUS (0x{status:02X})")

        return {
            "header": header,
            "status": status,
            "status_text": status_str,
            "interface_id": interface_id,
            "address": address,
            "msl": msl,
            "data": data,
            "crc": crc
        }
    def close(self):
        if self.socket:
            try:
                self.socket.close()
                self.connected = False
                tcp_log.info("TCP socket closed.")
            except Exception as e:
                tcp_log.warning(f"Error closing TCP socket: {e}")

    def __del__(self):
        self.close()
# ==============================================================================
# UDP Communication
# ==============================================================================
udp_log = get_logger("udp_comm")
class UDPComm(CameraCommInterface):
    """
    UDP communication handler for OWL MD-860 camera.

    Automatically closes socket at exit and logs errors.

    Refer: UDP settings — Page 4 of ICD
    """

    def __init__(self, ip: str, port: int = 8088, local_port: int = 8088):
        self.socket = None
        self.target = (ip, port)
        self.connected = False

        self.receive_queue = queue.Queue()
        self._recv_thread = threading.Thread(target=self._background_receive, daemon=True)
        self._recv_thread.start()

        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.socket.bind(('192.168.8.1', local_port))  # ✅ Ensure bind BEFORE send
            self.socket.settimeout(3)

            local_ip, actual_port = self.socket.getsockname()
            udp_log.info(f"Bound to local IP {local_ip}, port {actual_port}")
            udp_log.info(f"UDP target set to {ip}:{port}")

            self.connected = True
            self._start_telemetry_listener()


            atexit.register(self.close)

        except socket.error as e:
            udp_log.error(f"Failed to initialize UDP socket: {e}")

    def _background_receive(self):
        while self.connected:
            try:
                data, addr = self.socket.recvfrom(2048)
                udp_log.debug(f"[Background] Received packet from {addr}: {data.hex()}")
                self.receive_queue.put(data)
            except socket.timeout:
                continue
            except Exception as e:
                udp_log.error(f"[Background] UDP receive error: {e}")

    def _start_telemetry_listener(self):
        """
        Start a background thread to receive and parse telemetry data from port 8005
        and publish it over ZeroMQ with topic 'camera_telemetry'.

        ICD Reference: Table 11, Page 22
        """
        def telemetry_listener():
            ipc = IPCChannel()
            pub_socket = ipc.create_publisher(port=5566)

            telemetry_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            telemetry_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            telemetry_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            telemetry_socket.bind(('0.0.0.0', 8005))
            telemetry_socket.settimeout(3)

            HEADER = b'\xCC\x00\x00\x00\x04\x00'
            FRAME_SIZE  = 176
            buffer = bytearray()

            local_ip, actual_port = telemetry_socket.getsockname()
            udp_log.info(f"Bound to local IP {local_ip}, port {actual_port}")
            console_debug_print(self.connected)
            while self.connected:
                try:
                    chunk, _ = telemetry_socket.recvfrom(2048)
                    buffer.extend(chunk)

                    while True:
                        header_index = buffer.find(HEADER)
                        if header_index == -1:
                            buffer.clear()  # no header found, discard garbage
                            break

                        if len(buffer) - header_index < FRAME_SIZE:
                            # incomplete frame, wait for more data
                            break

                        frame = buffer[header_index : header_index + FRAME_SIZE]
                        raw = frame[6:]  # 168 bytes after header
                        console_debug_print(f"[DEBUG] Day FOV Deg raw bytes: {raw[42:46].hex()}")

                        try:
                            data = TelemetryData(
                                telemetry_version = raw[1],

                                lrf_range_m = int.from_bytes(raw[12:14], 'big'),

                                thermal_reticle_x = int.from_bytes(raw[17:19], 'big'),
                                thermal_reticle_y = int.from_bytes(raw[19:21], 'big'),
                                thermal_fov_index = raw[21],
                                thermal_fov_deg = round(struct.unpack('<f', raw[22:26])[0], 3),
                                thermal_nuc_cap = bool(raw[26]),

                                day_reticle_x = int.from_bytes(raw[37:39], 'big'),
                                day_reticle_y = int.from_bytes(raw[39:41], 'big'),
                                day_fov_index = raw[41],
                                day_fov_deg = round(struct.unpack('<f', raw[42:46])[0], 3),


                                tracker_enabled = raw[77],
                                tracker_x = int.from_bytes(raw[78:80], 'big'),
                                tracker_y = int.from_bytes(raw[80:82], 'big'),
                                tracker_width = int.from_bytes(raw[82:84], 'big'),
                                tracker_height = int.from_bytes(raw[84:86], 'big'),
                                tracker_pan_error = int.from_bytes(raw[86:88], 'big', signed=True),
                                tracker_tilt_error = int.from_bytes(raw[88:90], 'big', signed=True),

                                system_temp_c = int.from_bytes(raw[117:119], 'big') / 100.0,

                                gps_latitude = round(struct.unpack('>d', raw[119:127])[0], 6),
                                gps_lat_dir = 'N' if raw[127] == 0x4E else 'S',
                                gps_longitude = round(struct.unpack('>d', raw[127:135])[0], 6),
                                gps_long_dir = 'E' if raw[135] == 0x45 else 'W',
                                gps_altitude_m = round(struct.unpack('>f', raw[136:140])[0], 2),
                                gps_satellites = raw[140],
                                gps_quality = raw[141],

                                power_day_cam = "ON" if raw[164] == 0x01 else "OFF",
                                power_thermal_cam = "ON" if raw[165] == 0x01 else "OFF",
                                power_plcb = "ON" if raw[166] == 0x01 else "OFF",
                                power_lrf = "ON" if raw[167] == 0x01 else "OFF",
                                total_power_w = raw[168],
                            )
                            IPCChannel.send_json(pub_socket, "camera_telemetry", data.as_dict())
                            udp_log.debug(f"[Telemetry] Parsed data: {data.as_dict()}")
                            console_debug_print(f"[Telemetry] Parsed data: {data.as_dict()}")
                        except Exception as parse_err:
                            udp_log.error(f"[Telemetry] Frame parse error: {parse_err}")

                        # Remove processed frame from buffer
                        del buffer[:header_index + FRAME_SIZE]

                except Exception as e:
                    udp_log.error(f"[Telemetry] Listener error: {e}")


        thread = threading.Thread(target=telemetry_listener, daemon=True)
        thread.start()
    def is_connected(self) -> bool:
        """
        Check if the UDP socket is valid and connected.

        Returns:
            bool: True if connection setup succeeded
        """
        return self.connected

    def send_packet(self, packet: bytes) -> None:
        if not self.connected:
            udp_log.warning("Attempted to send packet on closed UDP socket.")
            return
        try:
            local_ip, local_port = self.socket.getsockname()
            udp_log.info(f"Sending packet from local {local_ip}:{local_port} to {self.target}")
            self.socket.sendto(packet, self.target)
            udp_log.debug(f"Sent UDP packet: {packet.hex()}")
        except Exception as e:
            udp_log.error(f"UDP send error: {e}")

    def receive_packet(self) -> bytes:
        try:
            return self.receive_queue.get(timeout=3)
        except queue.Empty:
            udp_log.error("UDP receive timeout (queue empty).")
            return b''

    def close(self):
        if self.socket:
            try:
                self.socket.close()
                udp_log.info("UDP socket closed cleanly.")
                self.connected = False
            except Exception as e:
                udp_log.warning(f"Error closing UDP socket: {e}")

    def __del__(self):
        self.close()

# ==============================================================================
# OWL Camera Protocol Utilities
# ==============================================================================

class OwlProtocol:
    @staticmethod
    def build_packet(command_type: str, interface_id: int, address: int,
                     data: bytes = b'') -> bytes:
        """
        Build a complete command packet.

        Args:
            command_type (str): 'R' for read or 'W' for write
            interface_id (int): Interface category (e.g. 0x00 = control)
            address (int): 16-bit address of the command
            data (bytes): Optional data for write commands

        Returns:
            bytes: Full command packet with CRC

        Refer: Packet format in Table 1, Page 5
        """
        rw = CMD_READ if command_type.upper() == 'R' else CMD_WRITE
        message_length = len(data)

        # Build packet correctly
        packet = struct.pack('>B B B H H',
                            HEADER_BYTE,
                            rw,
                            interface_id,
                            address,
                            message_length)
        packet += data
        crc = OwlProtocol.calculate_crc(packet)
        packet += struct.pack('>H', crc)
        return packet

    @staticmethod
    def calculate_crc(data: bytes) -> int:
        """
        Calculate X-Modem CRC as per protocol.

        Refer CRC details in Table 1, Page 5
        """
        crc = 0
        for byte in data:
            crc ^= byte << 8
            for _ in range(8):
                if crc & 0x8000:
                    crc = (crc << 1) ^ 0x1021
                else:
                    crc <<= 1
                crc &= 0xFFFF
        return crc

# ==============================================================================
# High-Level Command Wrapper (To be expanded)
# ==============================================================================

class OwlMD860Controller:
    def __init__(self, mode: str = None, comm: CameraCommInterface = None, **kwargs):
        """
        Initialize communication based on mode or existing comm object.

        Args:
            mode (str): 'serial' or 'udp'
            comm (CameraCommInterface): Optional existing SerialComm or UDPComm instance
            **kwargs: Configuration for 'serial' or 'udp' mode
        """
        if comm is not None:
            self.comm = comm
        elif mode == 'serial':
            port = kwargs.get('port', '/dev/ttyUSB0')
            baudrate = kwargs.get('baudrate', 115200)
            self.comm = SerialComm(port=port, baudrate=baudrate)
        elif mode == 'udp':
            ip = kwargs.get('ip', '192.168.8.100')
            port = kwargs.get('port', 8088)
            self.comm = UDPComm(ip=ip, port=port)
        elif mode == 'tcp':
            ip = kwargs.get('ip', '192.168.8.100')
            port = kwargs.get('port', 8088)
            self.comm = TCPComm(ip=ip, port=port)
        else:
            raise ValueError("Unsupported communication mode. Use 'serial', 'udp', or provide 'comm' instance directly.")

    def check_liveliness(self) -> bool:
        """
        Check camera liveliness with retries.

        Tries 3 times to get a valid response within 1 second each attempt.
        Command ID: 0x0001 (Control Interface)

        Refer Table 4, Page 7 of ICD.
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x0001)

        MAX_RETRIES = 3
        TIMEOUT_PER_ATTEMPT = 1  # seconds

        for attempt in range(1, MAX_RETRIES + 1):
            start_time = time.time()
            self.comm.send_packet(pkt)
            while time.time() - start_time < TIMEOUT_PER_ATTEMPT:
                resp = self.comm.receive_packet()
                if resp and len(resp) >= 2 and resp[1] == 0x00:
                    udp_log.info(f"Liveliness check passed on attempt {attempt}.")
                    return True

            udp_log.warning(f"No valid liveliness response on attempt {attempt}.")

        udp_log.error("Camera did not respond after 3 attempts.")
        return False

    def get_datetime(self) -> str:
        """
        Query current date and time from the camera.

        Command ID: 0x000C (Control Configuration Interface)

        Returns:
            str: Date and time string in format 'YYYY-MM-DD;HH:MM:SS;' if successful,
                or error message if response is invalid.

        ICD Reference: Table 4, Page 7
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x000C)
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or len(resp) < 8:
            tcp_log.error("No or invalid response received for Date/Time query.")
            return "ERROR: No response"

        # Extract status
        status_byte = resp[1]
        if status_byte != 0x00:
            tcp_log.error(f"Camera returned error status {status_byte:#04x} for Date/Time query.")
            return f"ERROR: Status {status_byte:#04x}"

        # Extract data length from MSL
        msl = (resp[5] << 8) | resp[6]
        if msl == 0:
            tcp_log.warning("Date/Time response has zero-length data field.")
            return "ERROR: Empty date/time"

        # Extract ASCII date string
        raw_data = resp[7:7+msl]
        try:
            ascii_str = raw_data.decode('ascii')
            tcp_log.info(f"Camera date/time: {ascii_str}")
            return ascii_str
        except UnicodeDecodeError:
            tcp_log.error("Failed to decode date/time response.")
            return "ERROR: Decode failure"


    # ==============================================================================
    # LRF Control Functions as per Table 9 of ICD
    # ==============================================================================


    def lrf_single_measurement(self, mode: int = 0x01) -> None:
        """
        Trigger a single LRF measurement.

        Args:
            mode (int): 0x01=SMM, 0x02=CH1, 0x03=CH2

        ICD Reference: Table 9, Command ID 0x03, Address 0x0001
        """
        pkt = OwlProtocol.build_packet('W', 0x03, 0x0001, bytes([mode]))
        self.comm.send_packet(pkt)

    def lrf_start_continuous(self, rate: int = 0x01) -> None:
        """
        Start continuous LRF measurement at a given rate.

        Args:
            rate (int): 0x01=1Hz to 0x06=200Hz

        ICD Reference: Table 9, CMD 0x03, Addr 0x0002
        """
        pkt = OwlProtocol.build_packet('W', 0x03, 0x0002, bytes([rate]))
        self.comm.send_packet(pkt)

    def lrf_stop_continuous(self) -> None:
        """
        Stop continuous LRF measurement.

        ICD Reference: Table 9, CMD 0x03, Addr 0x0003
        """
        pkt = OwlProtocol.build_packet('W', 0x03, 0x0003, b'\x01')
        self.comm.send_packet(pkt)

    def lrf_align_pointer(self, enable: bool) -> None:
        """
        Align the LRF pointer.

        Args:
            enable (bool): True = align on, False = off

        ICD Reference: Table 9, CMD 0x03, Addr 0x0007
        """
        pkt = OwlProtocol.build_packet('W', 0x03, 0x0007, b'\x01' if enable else b'\x02')
        self.comm.send_packet(pkt)

    def lrf_read_range(self) -> Union[int, str]:
        """
        Read last measured LRF range in meters.

        Returns:
            int or str: Range in meters or error message.

        ICD Reference: Table 9, CMD 0x03, Addr 0x0008
        """
        pkt = OwlProtocol.build_packet('R', 0x03, 0x0008)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or len(resp) < 9:
            return "ERROR: No response or invalid"

        if resp[1] != 0x00:
            return f"ERROR: Status {resp[1]:#02x}"

        msl = (resp[5] << 8) | resp[6]
        if msl != 2:
            return "ERROR: Invalid range data size"

        range_m = int.from_bytes(resp[7:9], 'big')
        return range_m

    # ==============================================================================
    # Tracker Control Functions as per Table 10 of ICD
    # ==============================================================================

    def tracker_enable(self, cam_id: int, x: int, y: int, enable: bool) -> None:
        """
        Enable/Disable Tracker at given coordinates with box size.

        Args:
            cam_id (int): 0x01=Thermal, 0x02=Low Light, 0x03=Day
            x, y (int): Reticle coordinates
            enable (bool): True=Start, False=Stop

        ICD Ref: Table 10, Address 0x0001
        """
        mode = 0x01 if enable else 0x02
        data = bytes([cam_id]) + x.to_bytes(2, 'big') + y.to_bytes(2, 'big') + bytes([mode])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0001, data)
        self.comm.send_packet(pkt)

    def tracker_read_status(self) -> Union[dict, str]:
        """
        Read current tracker status including position, size, and error.

        ICD Ref: Table 10, Address 0x0001

        Returns:
            dict or str: Parsed tracker status or error message
        """
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0001)
        tcp_log.info("Sending tracker status read request")
        print("[CMD] Reading tracker status")
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        print(resp.hex())

        if not resp or resp[1] != 0x00:
            return "ERROR: No or invalid tracker status response"

        msl = (resp[5] << 8) | resp[6]
        if msl < 6:
            print(msl)
            return "ERROR: Tracker response too short"

        data = resp[7:7+msl]

        return {
        "cam_id": data[0],
        "x": int.from_bytes(data[1:3], 'big'),
        "y": int.from_bytes(data[3:5], 'big'),
        "mode": "Start" if data[5] == 0x01 else "Stop"
    }

    def tracker_set_box_size(self, cam_id: int, width: int, height: int) -> None:
        data = bytes([cam_id, width, height])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0002, data)
        self.comm.send_packet(pkt)

    def tracker_read_box_size(self) -> Union[Tuple[int, int, int], str]:
        """
        Read current tracker box size (Cam ID, width, height)

        ICD Ref: Table 10, Addr 0x0002
        """
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0002)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 10:
            return "ERROR: Failed to read"

        return resp[7], resp[8], resp[9]  # cam_id, width, height

    def tracker_set_mode(self, cam_id: int, mode: int) -> None:
        """
        Set tracking mode: 0x01-Person, 0x02-Vehicle, etc.
        """
        data = bytes([cam_id, mode])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0003, data)
        print(pkt.hex())
        self.comm.send_packet(pkt)

    def tracker_read_mode(self) -> Union[Tuple[int, int], str]:
        """
        Read current tracking mode.

        Returns: (cam_id, mode) or error
        """
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0003)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        print(pkt.hex(), resp.hex())

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR: Failed to read"
        return resp[7], resp[8]


    def tracker_set_lock(self, cam_id: int, mode: int) -> None:
        """
        Set lock mode: 0x01-Off, 0x02-Auto, 0x03-Reacquire
        """
        data = bytes([cam_id, mode])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0004, data)
        self.comm.send_packet(pkt)


    def tracker_read_lock_mode(self) -> Union[Tuple[int, int], str]:
        """
        Read target lock mode (cam_id, mode)
        """
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0004)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[7], resp[8]

    def tracker_auto_target_detection(self, cam_id: int, mode: int, detect_sens: int, class_sens: int) -> None:
        data = bytes([cam_id, mode, detect_sens, class_sens])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0008, data)
        self.comm.send_packet(pkt)

    def tracker_read_auto_detection(self) -> Union[Tuple[int, int, int, int], str]:
        """
        Read auto detection mode and sensitivities.
        Returns: (cam_id, mode, detect_sens, class_sens)
        """
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0008)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 11:
            return "ERROR"
        return resp[7], resp[8], resp[9], resp[10]

    def tracker_set_type(self, cam_id: int, ttype: int) -> None:
        """
        Tracking type: 0x01-Correlation, 0x02-Edge, 0x03-Centroid
        """
        data = bytes([cam_id, ttype])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x000F, data)
        self.comm.send_packet(pkt)

    def tracker_read_type(self) -> Union[Tuple[int, int], str]:
        pkt = OwlProtocol.build_packet('R', 0x07, 0x000F)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[7], resp[8]

    def tracker_set_search_area(self, cam_id: int, percent: int) -> None:
        data = bytes([cam_id, percent])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0010, data)
        self.comm.send_packet(pkt)

    def tracker_read_search_area(self) -> Union[Tuple[int, int], str]:
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0010)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[7], resp[8]  # cam_id, % area

    def tracker_set_confidence(self, cam_id: int, confidence: float) -> None:
        """
        Confidence: 0.0 to 1.0 → scaled as int(0–10)
        """
        scaled = int(confidence * 10)
        data = bytes([cam_id, scaled])
        pkt = OwlProtocol.build_packet('W', 0x07, 0x0011, data)
        self.comm.send_packet(pkt)

    def tracker_read_confidence(self) -> Union[Tuple[int, float], str]:
        pkt = OwlProtocol.build_packet('R', 0x07, 0x0011)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        raw = resp[8]
        return resp[7], raw / 10.0  # cam_id, float confidence

    # ==============================================================================
    # Day Camera Control Functions as per Table7 of ICD
    # ==============================================================================

    def read_icr_mode(self) -> Union[int, str]:
        """
        Read the ICR mode of the day camera.

        Returns:
            int: 0x01 = Auto, 0x02 = Manual
            str: Error message if failed

        ICD Ref: Table 7, Addr 0x0004
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0004)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR: No or invalid response"
        return resp[6]

    def write_icr_mode(self, mode: int) -> None:
        """
        Set the ICR mode of the day camera.

        Args:
            mode (int): 0x01 = Auto, 0x02 = Manual

        ICD Ref: Table 7, Addr 0x0004
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0004, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_ircut_filter(self) -> Union[int, str]:
        """
        Read IRCUT filter mode (valid only if ICR_Mode is Manual).

        Returns:
            int: 0x01 = On, 0x02 = Off
            str: Error message if failed

        ICD Ref: Table 7, Addr 0x0005
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0005)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_ircut_filter(self, mode: int) -> None:
        """
        Set IRCUT filter mode (valid only if ICR_Mode is Manual).

        Args:
            mode (int): 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x0005
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0005, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_video_orientation(self) -> Union[int, str]:
        """
        Read video orientation setting for day camera.

        Returns:
            int: 0x01 = Normal, 0x02 = Invert, 0x03 = Revert, 0x04 = Invert_Revert
            str: Error string if read failed

        ICD Ref: Table 7, Addr 0x0007
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0007)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_video_orientation(self, mode: int) -> None:
        """
        Set video orientation of day camera.

        Args:
            mode (int): 0x01 = Normal, 0x02 = Invert, 0x03 = Revert, 0x04 = Invert_Revert

        ICD Ref: Table 7, Addr 0x0007
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0007, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_black_light_comp(self) -> Union[int, str]:
        """
        Read black light compensation setting.

        Returns:
            int: 0x01 = On, 0x02 = Off
            str: Error message

        ICD Ref: Table 7, Addr 0x0009
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0009)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_black_light_comp(self, mode: int) -> None:
        """
        Enable or disable black light compensation.

        Args:
            mode (int): 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x0009
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0009, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_noise_reduction(self) -> Union[int, str]:
        """
        Read noise reduction level (0–5).

        ICD Ref: Table 7, Addr 0x0006
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0006)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_noise_reduction(self, level: int) -> None:
        """
        Set noise reduction level (0–5).

        ICD Ref: Table 7, Addr 0x0006
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0006, bytes([level]))
        self.comm.send_packet(pkt)

    def read_white_balance_mode(self) -> Union[int, str]:
        """
        Read white balance mode.

        Returns:
            int: 0x01 = Auto, 0x02 = Outdoor

        ICD Ref: Table 7, Addr 0x0008
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0008)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_white_balance_mode(self, mode: int) -> None:
        """
        Set white balance mode.

        Args:
            mode (int): 0x01 = Auto, 0x02 = Outdoor

        ICD Ref: Table 7, Addr 0x0008
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0008, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_wdr_mode(self) -> Union[int, str]:
        """
        Read Wide Dynamic Range (WDR) mode.

        Returns:
            int: 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x000A
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x000A)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_wdr_mode(self, mode: int) -> None:
        """
        Set WDR mode.

        Args:
            mode (int): 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x000A
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000A, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_auto_exposure(self) -> Union[int, str]:
        """
        Read auto exposure mode.

        Returns:
            int:
            0x01 = Auto, 0x02 = Manual, 0x03 = Shutter Priority,
            0x04 = Iris Priority, 0x05 = Bright

        ICD Ref: Table 7, Addr 0x000B
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x000B)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_auto_exposure(self, mode: int) -> None:
        """
        Set auto exposure mode.

        ICD Ref: Table 7, Addr 0x000B
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000B, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_defog(self) -> Union[int, str]:
        """
        Read defog mode.

        Returns:
            int: 0x01 = Low, 0x02 = Mid, 0x03 = High, 0x04 = Off

        ICD Ref: Table 7, Addr 0x000D
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x000D)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_defog(self, mode: int) -> None:
        """
        Set defog mode.

        ICD Ref: Table 7, Addr 0x000D
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000D, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_gamma_enable(self) -> Union[int, str]:
        """
        Read gamma enable status.

        Returns:
            int: 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x000E
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x000E)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        print(resp[1])
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_gamma_enable(self, mode: int) -> None:
        """
        Enable or disable gamma correction.

        ICD Ref: Table 7, Addr 0x000E
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000E, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_laser_enable(self) -> Union[int, str]:
        """
        Read laser ON/OFF status.

        Returns:
            int: 0x01 = On, 0x02 = Off

        ICD Ref: Table 7, Addr 0x000F
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x000F)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_laser_enable(self, mode: int) -> None:
        """
        Enable or disable laser.

        ICD Ref: Table 7, Addr 0x000F
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000F, bytes([mode]))
        self.comm.send_packet(pkt)

    def write_day_config_control(self) -> None:
        """
        Save current configuration as default for next power-on.

        This is a write-only command.

        Data:
            0x01 = Save current configuration

        ICD Ref: Table 7, Addr 0x0001
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0001, b'\x01')
        self.comm.send_packet(pkt)


    def write_exposure_compensation(self, enable: bool) -> None:
        """
        Enable or disable exposure compensation.

        Args:
            enable (bool): True = ON (0x01), False = OFF (0x02)

        ICD Ref: Table 7, Addr 0x0002
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0002, bytes([mode]))
        self.comm.send_packet(pkt)

    def write_exposure_compensation_level(self, level: int) -> None:
        """
        Adjust exposure compensation level.

        Args:
            level (int):
                0x01 = Up
                0x02 = Down
                0x03 = Reset

        NOTE: Valid only if Exposure Compensation is set to ON.

        ICD Ref: Table 7, Addr 0x0003
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0003, bytes([level]))
        self.comm.send_packet(pkt)

    def write_exposure_mode(self, exposure_type: int, direction: int) -> None:
        """
        Set Exposure Mode when Auto Exposure is set to Manual.

        Args:
            exposure_type (int):
                0x01 = Iris
                0x02 = Gain
                0x03 = Shutter

            direction (int):
                0x01 = Up
                0x02 = Down
                0x03 = Reset

        ICD Ref: Table 7, Addr 0x000C
        """
        data = bytes([exposure_type, direction])
        pkt = OwlProtocol.build_packet('W', 0x09, 0x000C, data)
        self.comm.send_packet(pkt)

    # ==============================================================================
    # Day Lens Control as per Table 8 of ICD
    # ==============================================================================
    def write_day_zoom(self, mode: int, direction: int, speed: int) -> None:
        """
        Control day lens zoom.

        Args:
            mode (int): 0x01 = Continuous, 0x02 = Manual
            direction (int): 0x01 = In, 0x02 = Out
            speed (int): 0–7 (speed step, 0 for manual)

        ICD Ref: Table 8, Addr 0x0100
        """
        data = bytes([mode, direction, speed])
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0100, data)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

    def write_day_focus(self, mode: int, direction: int, speed: int) -> None:
        """
        Control day lens focus.

        Args:
            mode (int): 0x01 = Continuous, 0x02 = Manual
            direction (int): 0x01 = Far, 0x02 = Near
            speed (int): 0–7 (0 for manual)

        ICD Ref: Table 8, Addr 0x0101
        """
        data = bytes([mode, direction, speed])
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0101, data)
        self.comm.send_packet(pkt)


    def write_day_lens_stop(self, stop_target: int) -> None:
        """
        Stop zoom or focus movement.

        Args:
            stop_target (int): 0x01 = Zoom, 0x02 = Focus

        ICD Ref: Table 8, Addr 0x0102
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0102, bytes([stop_target]))
        self.comm.send_packet(pkt)


    def write_day_auto_focus(self, enable: bool) -> None:
        """
        Enable or disable auto focus on the day lens.

        Args:
            enable (bool): True = enable (0x01), False = disable (0x02)

        ICD Ref: Table 8, Addr 0x0103
        """
        value = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0103, bytes([value]))
        self.comm.send_packet(pkt)



    def read_day_fov(self) -> Union[int, str]:
        """
        Read day lens FOV index (range 1–30).

        ICD Ref: Table 8, Addr 0x0104
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0104)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_day_fov(self, fov_index: int) -> None:
        """
        Set FOV index for day lens (range 1–30).

        ICD Ref: Table 8, Addr 0x0104
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0104, bytes([fov_index]))
        self.comm.send_packet(pkt)


    def write_day_focus_type(self, auto: bool) -> None:
        """
        Set the focus type for the day camera.

        Args:
            auto (bool): True = Auto (0x01), False = Manual (0x02)

        ICD Ref: Table 8, Addr 0x0105
        """
        value = 0x01 if auto else 0x02
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0105, bytes([value]))
        self.comm.send_packet(pkt)


    def read_day_focus_mode(self) -> Union[int, str]:
        """
        Read current focus mode setting.

        Returns:
            int: 0x01 = Normal, 0x02 = Interval, 0x03 = ZeroTrigger
            str: "ERROR" if response is invalid

        ICD Ref: Table 8, Addr 0x0106
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0106)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"

        return resp[6]

    def write_day_focus_mode(self, mode: int) -> None:
        """
        Set focus mode for the day camera.

        Args:
            mode (int):
                0x01 = Normal
                0x02 = Interval
                0x03 = ZeroTrigger

        ICD Ref: Table 8, Addr 0x0106
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0106, bytes([mode]))
        self.comm.send_packet(pkt)


    def read_day_focus_sensitivity(self) -> Union[int, str]:
        """
        Read the focus sensitivity setting.

        Returns:
            int: 0x01 = Low, 0x02 = High
            str: "ERROR" if response is invalid

        ICD Ref: Table 8, Addr 0x0107
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0107)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"

        return resp[6]

    def write_day_focus_sensitivity(self, high: bool) -> None:
        """
        Set the focus sensitivity for the day camera.

        Args:
            high (bool): True = High sensitivity (0x02), False = Low (0x01)

        ICD Ref: Table 8, Addr 0x0107
        """
        value = 0x02 if high else 0x01
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0107, bytes([value]))
        self.comm.send_packet(pkt)

    def read_day_dzoom_enable(self) -> Union[int, str]:
        """
        Read digital zoom enable status for the day camera.

        Returns:
            int: 0x01 = Enabled, 0x02 = Disabled
            str: "ERROR" if response is invalid

        ICD Ref: Table 8, Addr 0x0108
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x0108)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"

        return resp[6]

    def write_day_dzoom_enable(self, enable: bool) -> None:
        """
        Enable or disable digital zoom for the day camera.

        Args:
            enable (bool): True to enable (0x01), False to disable (0x02)

        ICD Ref: Table 8, Addr 0x0108
        """
        value = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0108, bytes([value]))
        self.comm.send_packet(pkt)

    def write_day_dzoom(self, mode: int, direction: int, speed: int) -> None:
        """
        Control digital zoom of the day camera.

        Args:
            mode (int):      0x01 = Continuous, 0x02 = Manual
            direction (int): 0x01 = Zoom In, 0x02 = Zoom Out
            speed (int):     1–7 for continuous mode, 0 for manual

        ICD Ref: Table 8, Addr 0x0109
        """
        data = bytes([mode, direction, speed])
        pkt = OwlProtocol.build_packet('W', 0x09, 0x0109, data)
        self.comm.send_packet(pkt)

    def write_day_dzoom_stop(self) -> None:
        """
        Stop the ongoing digital zoom operation.

        ICD Ref: Table 8, Addr 0x010A
        Data:
            0x01 = Stop Digital Zoom

        This is a write-only command.
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x010A, b'\x01')
        self.comm.send_packet(pkt)

    def read_day_dzoom_direct(self) -> Union[int, str]:
        """
        Read current digital zoom direct level (1–12).

        ICD Ref: Table 8, Addr 0x010B
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x010B)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"

        return resp[6]

    def write_day_dzoom_direct(self, level: int) -> None:
        """
        Set digital zoom directly (level 1–12).

        ICD Ref: Table 8, Addr 0x010B
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x010B, bytes([level]))
        self.comm.send_packet(pkt)

    def read_day_dzoom_mode(self) -> Union[int, str]:
        """
        Read digital zoom mode.

        Returns:
            int:
                0x01 = Combine
                0x02 = Separate

        ICD Ref: Table 8, Addr 0x010C
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x010C)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()

        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"

        return resp[6]

    def write_day_dzoom_mode(self, mode: int) -> None:
        """
        Set digital zoom mode.

        Args:
            mode (int):
                0x01 = Combine
                0x02 = Separate

        ICD Ref: Table 8, Addr 0x010C
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x010C, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_day_absolute_focus(self) -> Union[int, str]:
        """
        Read absolute focus value (2 bytes: 0x1000 to 0xF000).

        ICD Ref: Table 8, Addr 0x010D
        """
        pkt = OwlProtocol.build_packet('R', 0x09, 0x010D)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 10:
            return "ERROR"
        return int.from_bytes(resp[7:9], 'big')

    def write_day_absolute_focus(self, value: int) -> None:
        """
        Set absolute focus value (0x1000 to 0xF000).

        ICD Ref: Table 8, Addr 0x010D
        """
        pkt = OwlProtocol.build_packet('W', 0x09, 0x010D, value.to_bytes(2, 'big'))
        self.comm.send_packet(pkt)

    # ==============================================================================
    # Thermal Camera Lens Control Functions as per Table7 of ICD
    # ==============================================================================

    def write_thermal_zoom(self, mode: int,  direction: int, speed: int) -> None:
        """
        Perform thermal lens zoom.

        Args:
            direction (int): 0x01 = Zoom In, 0x02 = Zoom Out
            speed (int): Zoom speed (0–7)

        ICD Ref: Table 6, Addr 0x0008
        """
        data = bytes([mode, direction, speed])
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0100, data)
        self.comm.send_packet(pkt)

    def write_thermal_focus(self, mode: int, direction: int, speed: int) -> None:
        """
        Perform thermal lens focus.

        Args:
            direction (int): 0x01 = Far, 0x02 = Near
            speed (int): Focus speed (0–7)

        ICD Ref: Table 6, Addr 0x0101
        """
        data = bytes([mode, direction, speed])
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0101, data)
        self.comm.send_packet(pkt)

    def write_thermal_lens_stop(self, stop_target: int) -> None:
        """
        Stop thermal zoom or focus motor.

        Args:
            stop_target (int): 0x01 = Stop Zoom, 0x02 = Stop Focus

        ICD Ref: Table 6, Addr 0x0102
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0102, bytes([stop_target]))
        self.comm.send_packet(pkt)

    def write_thermal_autofocus(self) -> None:
        """
        Trigger autofocus on thermal lens.

        ICD Ref: Table 6, Addr 0x000B
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000B, b'\x01')
        self.comm.send_packet(pkt)

    def read_thermal_fov(self) -> Union[int, str]:
        """
        Read thermal camera field-of-view (FOV) index.

        Returns:
            int: FOV Index
            str: "ERROR" if invalid response

        ICD Ref: Table 6, Addr 0x0104
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0104)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_thermal_fov(self, fov_index: int) -> None:
        """
        Set FOV index for thermal camera.

        Args:
            fov_index (int): Index 1–3 depending on lens type

        ICD Ref: Table 6, Addr 0x0104
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0104, bytes([fov_index]))
        self.comm.send_packet(pkt)


    def read_thermal_lens_stepval(self) -> Union[int, str]:
        """
        Read thermal lens step value (position of focus mechanism).

        Returns:
            int: Step value (0–255)
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x0105
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0105)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_thermal_lens_stepval(self, step_value: int) -> None:
        """
        Set lens step value directly (position of focus mechanism).

        Args:
            step_value (int): 0–255

        ICD Ref: Table 6, Addr 0x0105
        """
        step_bytes = step_value.to_bytes(2, 'big')
        print(step_bytes.hex())
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0105, step_bytes)
        self.comm.send_packet(pkt)

    def read_thermal_fov_deg(self) -> Union[float, str]:
        """
        Read current thermal camera FOV in degrees.

        Returns:
            float: FOV in degrees
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x0106
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0106)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 11:
            return "ERROR"
        return round(struct.unpack('<f', resp[7:11])[0], 3)

    def read_thermal_abs_focus(self) -> Union[int, str]:
        """
        Read absolute focus value of thermal camera.

        Returns:
            int: Absolute focus (2-byte)
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x0107
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0107)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 10:
            return "ERROR"
        return int.from_bytes(resp[7:9], 'big')

    def write_thermal_abs_focus(self, value: int) -> None:
        """
        Set absolute focus value for thermal lens.

        Args:
            value (int): 2-byte unsigned value

        ICD Ref: Table 6, Addr 0x0107
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0107, value.to_bytes(2, 'big'))
        self.comm.send_packet(pkt)


    def read_thermal_lens_temp(self) -> Union[float, str]:
        """
        Read lens temperature of the thermal camera.

        Returns:
            float: Temperature in °C (from signed short, scaled by 100)
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x0108
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0108)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 10:
            return "ERROR"
        temp_raw = int.from_bytes(resp[7:9], 'big', signed=True)
        return round(temp_raw / 100.0, 2)

    def read_thermal_zoom_speed(self) -> Union[int, str]:
        """
        Read current thermal zoom motor speed setting.

        Returns:
            int: Speed (0–7)
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x0109
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0109)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_thermal_zoom_speed(self, speed: int) -> None:
        """
        Set zoom motor speed for thermal lens.

        Args:
            speed (int): 0–7

        ICD Ref: Table 6, Addr 0x0109
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0109, bytes([speed]))
        self.comm.send_packet(pkt)


    def read_thermal_focus_speed(self) -> Union[int, str]:
        """
        Read current thermal focus motor speed setting.

        Returns:
            int: Speed (0–7)
            str: "ERROR" if invalid

        ICD Ref: Table 6, Addr 0x010A
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x010A)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return resp[6]

    def write_thermal_focus_speed(self, speed: int) -> None:
        """
        Set focus motor speed for thermal lens.

        Args:
            speed (int): 0–7

        ICD Ref: Table 6, Addr 0x010A
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x010A, bytes([speed]))
        self.comm.send_packet(pkt)

    # ==============================================================================
    # Thermal Camera Control Functions as per Table5 of ICD
    # ==============================================================================

    def write_thermal_config_control(self) -> None:
        """Save current thermal configuration.
        CMD ID: 0x01, Address: 0x0002
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0002, b'\x01')
        self.comm.send_packet(pkt)

    def read_thermal_int_time(self) -> Union[int, str]:
        """
        Read value of Int Time.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0003
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0003)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_integration_time(self, value: int) -> None:
        """Set thermal integration time in microseconds (multiply ms by 1000).
        CMD ID: 0x01, Address: 0x0003
        ICD Ref: Table 5
        """
        data = value.to_bytes(2, 'big')
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0003, data)
        self.comm.send_packet(pkt)

    def read_thermal_video_orientation(self) -> Union[int, str]:
        """
        Read value of Video Orientation.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0004
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0004)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_video_orientation(self, mode: int) -> None:
        """Set thermal video orientation.
        Modes: 0x01-Normal, 0x02-Revert, 0x03-Invert, 0x04-Invert_Revert
        CMD ID: 0x01, Address: 0x0004
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0004, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_video_palette(self) -> Union[int, str]:
        """
        Read value of Video Palette.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0005
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0005)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_video_palette(self, palette: int) -> None:
        """Set video polarity: 0x01-White_Hot, 0x02-Black_Hot
        CMD ID: 0x01, Address: 0x0005
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0005, bytes([palette]))
        self.comm.send_packet(pkt)

    def read_thermal_sharpen(self) -> Union[int, str]:
        """
        Read value of Sharpen.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0006
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0006)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_sharpen(self, enable: bool) -> None:
        """Enable or disable image sharpening
        CMD ID: 0x01, Address: 0x0006
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0006, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_noise_filter(self) -> Union[int, str]:
        """
        Read value of Noise Filter.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0007
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0007)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_noise_filter(self, enable: bool) -> None:
        """Enable or disable noise smoothing
        CMD ID: 0x01, Address: 0x0007
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0007, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def write_thermal_do_1nuc(self) -> None:
        """Trigger 1-NUC operation
        CMD ID: 0x01, Address: 0x0008
        ICD Ref: Table 5
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0008, b'\x01')
        self.comm.send_packet(pkt)

    def read_thermal_agc_type(self) -> Union[int, str]:
        """
        Read value of AGC Type.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0009
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0009)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_agc_type(self, agc_type: int) -> None:
        """Set AGC type. Refer ICD Table 5 for values.
        CMD ID: 0x01, Address: 0x0009
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0009, bytes([agc_type]))
        self.comm.send_packet(pkt)

    def read_thermal_plateau_value(self) -> Union[int, str]:
        """
        Read value of Plateau Value.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x000A
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x000A)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_plateau_value(self, value: int) -> None:
        """Set plateau value for AGC (1-512)
        CMD ID: 0x01, Address: 0x000A
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000A, value.to_bytes(2, 'big'))
        self.comm.send_packet(pkt)

    def read_thermal_brightness(self) -> Union[int, str]:
        """
        Read value of Brightness.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x000B
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x000B)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_brightness(self, value: int) -> None:
        """Set brightness (1-255)
        CMD ID: 0x01, Address: 0x000B
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000B, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_contrast(self) -> Union[int, str]:
        """
        Read value of Contrast.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x000C
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x000C)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_contrast(self, value: int) -> None:
        """Set contrast (1-255)
        CMD ID: 0x01, Address: 0x000C
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000C, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_reticle_cord(self) -> Union[int, str]:
        """
        Read value of Reticle Cord.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x000D
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x000D)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_reticle(self, enable: bool, reticle_type: int, color: int) -> None:
        """Set reticle display on thermal feed.
        CMD ID: 0x01, Address: 0x000E
        """
        data = bytes([0x01 if enable else 0x02, reticle_type, color])
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000E, data)
        self.comm.send_packet(pkt)

    def read_thermal_enable_1nuc(self) -> Union[int, str]:
        """
        Read value of Enable 1NUC.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x000F
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x000F)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_enable_1nuc(self, enable: bool) -> None:
        """Enable or disable 1NUC.
        CMD ID: 0x01, Address: 0x000F
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x000F, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_gain_limits(self) -> Union[int, str]:
        """
        Read value of Gain Limits.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0010
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0010)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_gain_limits(self, value: int) -> None:
        """Set gain limits (1-255)
        CMD ID: 0x01, Address: 0x0010
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0010, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_bpr(self) -> Union[int, str]:
        """
        Read value of BPR.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0011
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0011)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_bpr(self, enable: bool) -> None:
        """Enable or disable BPR
        CMD ID: 0x01, Address: 0x0011
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0011, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_nuc_gain(self) -> Union[int, str]:
        """
        Read value of NUC Gain.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0012
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0012)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_nuc_gain(self, enable: bool) -> None:
        """Enable or disable NUC Gain
        CMD ID: 0x01, Address: 0x0012
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0012, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_nuc_offset(self) -> Union[int, str]:
        """
        Read value of NUC Offset.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0013
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0013)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_nuc_offset(self, enable: bool) -> None:
        """Enable or disable NUC Offset
        CMD ID: 0x01, Address: 0x0013
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0013, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_fps(self) -> Union[int, str]:
        """
        Read value of FPS.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0014
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0014)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_fps(self, mode: int) -> None:
        """Set thermal camera FPS
        0x01 = 25Hz, 0x02 = 50Hz, 0x03 = 100Hz
        CMD ID: 0x01, Address: 0x0014
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0014, bytes([mode]))
        self.comm.send_packet(pkt)

    def write_thermal_nuc_routine(self) -> None:
        """Trigger full NUC routine
        CMD ID: 0x01, Address: 0x0015
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0015, b'\x01')
        self.comm.send_packet(pkt)

    def read_thermal_roi(self) -> Union[int, str]:
        """
        Read value of ROI.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0016
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0016)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_roi(self, enable: bool) -> None:
        """Enable or disable ROI
        CMD ID: 0x01, Address: 0x0016
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0016, bytes([0x01 if enable else 0x02]))
        self.comm.send_packet(pkt)

    def read_thermal_focal_length(self) -> Union[int, str]:
        """
        Read value of Focal Length.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0017
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0017)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def read_thermal_tail_min(self) -> Union[int, str]:
        """
        Read value of Tail Min.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0018
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0018)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_tail_min(self, value: int) -> None:
        """Set AGC Linear Min Tail
        CMD ID: 0x01, Address: 0x0018
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0018, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_tail_max(self) -> Union[int, str]:
        """
        Read value of Tail Max.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0019
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0019)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_tail_max(self, value: int) -> None:
        """Set AGC Linear Max Tail
        CMD ID: 0x01, Address: 0x0019
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0019, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_gain(self) -> Union[int, str]:
        """
        Read value of Gain.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001A
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001A)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_gain(self, value: int) -> None:
        """
        Set thermal gain level.
        ICD Ref: Table 5, Addr 0x001A
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001A, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_itt_mean(self) -> Union[int, str]:
        """
        Read value of ITT Mean.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001B
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001B)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_itt_mean(self, enable: bool) -> None:
        """
        Enable/Disable ITT_Mean.
        ICD Ref: Table 5, Addr 0x001B
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001B, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_unsharpmask(self) -> Union[int, str]:
        """
        Read value of UnSharpMask.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001C
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001C)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_unsharp_mask(self, enable: bool) -> None:
        """
        Enable/Disable UnSharpMask.
        ICD Ref: Table 5, Addr 0x001C
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001C, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_unsharpmask_weight(self) -> Union[int, str]:
        """
        Read value of UnSharpMask Weight.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001D
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001D)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_unsharp_mask_weight(self, value: int) -> None:
        """
        Set UnSharpMask weight.
        ICD Ref: Table 5, Addr 0x001D
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001D, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_manual_brightness(self) -> Union[int, str]:
        """
        Read value of Manual Brightness.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001E
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001E)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_manual_brightness(self, value: int) -> None:
        """
        Set AGC Manual Brightness.
        ICD Ref: Table 5, Addr 0x001E
        """
        data = value.to_bytes(2, 'big')
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001E, data)
        self.comm.send_packet(pkt)

    def read_thermal_brightness_bias(self) -> Union[int, str]:
        """
        Read value of Brightness Bias.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x001F
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x001F)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_brightness_bias(self, value: int) -> None:
        """
        Set Brightness Bias.
        ICD Ref: Table 5, Addr 0x001F
        """
        data = value.to_bytes(2, 'big', signed=True)
        pkt = OwlProtocol.build_packet('W', 0x01, 0x001F, data)
        self.comm.send_packet(pkt)

    def read_thermal_agcfiltermode(self) -> Union[int, str]:
        """
        Read value of AGCFilterMode.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0020
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0020)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_agc_filter_mode(self, enable: bool) -> None:
        """
        Enable/Disable AGC Filter Mode.
        ICD Ref: Table 5, Addr 0x0020
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0020, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_agcfiltervalue(self) -> Union[int, str]:
        """
        Read value of AGCFilterValue.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0021
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0021)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_agc_filter_value(self, value: int) -> None:
        """
        Set AGC Filter Value.
        ICD Ref: Table 5, Addr 0x0021
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0021, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_normal_mode_th(self) -> Union[int, str]:
        """
        Read value of NormalModeTh.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0022
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0022)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_normal_mode_th(self, value: int) -> None:
        """
        Set Normal Mode Threshold.
        ICD Ref: Table 5, Addr 0x0022
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0022, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_digital_zoom(self) -> Union[int, str]:
        """
        Read value of DigitalZoom.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0023
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0023)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_digital_zoom(self, mode: int) -> None:
        """
        Set Digital Zoom mode (1x, 2x, 4x, 8x).
        ICD Ref: Table 5, Addr 0x0023
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0023, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_roi_enhancemode(self) -> Union[int, str]:
        """
        Read value of ROI EnhanceMode.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0024
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0024)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_roi_enhance_mode(self, top_x: int, top_y: int, bottom_x: int, bottom_y: int) -> None:
        """
        Set ROI Enhance Mode.
        ICD Ref: Table 5, Addr 0x0024
        """
        data = (top_x.to_bytes(2, 'big') +
                top_y.to_bytes(2, 'big') +
                bottom_x.to_bytes(2, 'big') +
                bottom_y.to_bytes(2, 'big'))
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0024, data)
        self.comm.send_packet(pkt)

    def read_thermal_sleepmodeen(self) -> Union[int, str]:
        """
        Read value of SleepModeEn.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0025
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0025)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_sleep_mode_en(self, enable: bool) -> None:
        """
        Enable/Disable Sleep Mode.
        ICD Ref: Table 5, Addr 0x0025
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0025, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_systemp(self) -> Union[int, str]:
        """
        Read value of SysTemp.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0026
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0026)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def read_thermal_fpatemp(self) -> Union[int, str]:
        """
        Read value of FpaTemp.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0027
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0027)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def read_thermal_hdsdien(self) -> Union[int, str]:
        """
        Read value of HDSDIEn.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0028
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0028)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_hdsdi_en(self, enable: bool) -> None:
        """
        Enable/Disable HD-SDI.
        ICD Ref: Table 5, Addr 0x0028
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0028, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_digitalzoom_cont(self) -> Union[int, str]:
        """
        Read value of DigitalZoom Cont.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0029
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0029)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_digital_zoom_cont(self, zoom: float) -> None:
        """
        Set Continuous Digital Zoom (Range: 1.0 to 8.0).
        ICD Ref: Table 5, Addr 0x0029
        """
        val = int(zoom * 10)
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0029, bytes([val]))
        self.comm.send_packet(pkt)

    def read_thermal_columnfactor(self) -> Union[int, str]:
        """
        Read value of ColumnFactor.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002A
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002A)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_column_factor(self, value: int) -> None:
        """
        Set Column Factor.
        ICD Ref: Table 5, Addr 0x002A
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002A, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_rowfactor(self) -> Union[int, str]:
        """
        Read value of RowFactor.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002B
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002B)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_row_factor(self, value: int) -> None:
        """
        Set Row Factor.
        ICD Ref: Table 5, Addr 0x002B
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002B, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_strengthen_global(self) -> Union[int, str]:
        """
        Read value of Strengthen Global.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002C
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002C)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_strengthen_global(self, enable: bool) -> None:
        """
        Enable/Disable Strengthen Global.
        ICD Ref: Table 5, Addr 0x002C
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002C, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_strengthen_en(self) -> Union[int, str]:
        """
        Read value of Strengthen En.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002D
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002D)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_strengthen_en(self, enable: bool) -> None:
        """
        Enable/Disable Strengthen.
        ICD Ref: Table 5, Addr 0x002D
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002D, bytes([mode]))
        self.comm.send_packet(pkt)


    def read_thermal_strengthen_factor(self) -> Union[int, str]:
        """
        Read value of Strengthen Factor.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002E
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002E)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_strengthen_factor(self, value: int) -> None:
        """
        Set Strengthen Factor.
        ICD Ref: Table 5, Addr 0x002E
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002E, bytes([value]))
        self.comm.send_packet(pkt)

    def read_thermal_shutter_en(self) -> Union[int, str]:
        """
        Read value of Shutter En.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x002F
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x002F)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_shutter_en(self, enable: bool) -> None:
        """
        Enable/Disable Shutter.
        ICD Ref: Table 5, Addr 0x002F
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x002F, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_shutter_type(self) -> Union[int, str]:
        """
        Read value of Shutter Type.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0030
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0030)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_shutter_type(self, mode: int) -> None:
        """
        Set Shutter Type.
        ICD Ref: Table 5, Addr 0x0030
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0030, bytes([mode]))
        self.comm.send_packet(pkt)

    def read_thermal_shutter_operation(self) -> Union[int, str]:
        """
        Read value of Shutter Operation.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0031
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0031)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_shutter_operation(self, operation: int) -> None:
        """
        Set Shutter Operation.
        ICD Ref: Table 5, Addr 0x0031
        """
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0031, bytes([operation]))
        self.comm.send_packet(pkt)

    def read_thermal_tnr_filter(self) -> Union[int, str]:
        """
        Read value of TNR Filter.

        Returns:
            int: Value from camera
            str: "ERROR" if invalid

        ICD Ref: Table 5, Addr 0x0032
        """
        pkt = OwlProtocol.build_packet('R', 0x01, 0x0032)
        self.comm.send_packet(pkt)
        resp = self.comm.receive_packet()
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_thermal_tnr_filter(self, enable: bool) -> None:
        """
        Enable/Disable TNR Filter.
        ICD Ref: Table 5, Addr 0x0032
        """
        mode = 0x01 if enable else 0x02
        pkt = OwlProtocol.build_packet('W', 0x01, 0x0032, bytes([mode]))
        self.comm.send_packet(pkt)

    # ==============================================================================
    # Control and Configuration Commands
    # ==============================================================================

    def write_restart(self, mode: int) -> None:
        """
        Restart the payload/service.

        ICD Ref: Table 4, Addr 0x000B
        Mode: 0x01 = Reboot, 0x02 = Service Restart, 0x03 = Shutdown
        """
        pkt = OwlProtocol.build_packet('W', 0x00, 0x000B, bytes([mode]))
        status, cmd_status, resp = self.comm.send_packet(pkt)
        return status, cmd_status,resp

    def read_bist(self) -> Union[int, str]:
        """
        Read Built-In Self Test (BIST) result.
        ICD Ref: Table 4, Addr 0x000E
        Returns: Byte value indicating 0x01 = Success, 0x02 = Failure
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x000E)
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def read_pwr_ctrls_day(self) -> Union[int, str]:
        """
        Read Day Camera power control state.
        ICD Ref: Table 4, Addr 0x0019
        Returns: 0x01 = ON, 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x0019)
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')


    def write_pwr_ctrls_day(self, mode: int) -> None:
        """
        Control Day Camera power.

        ICD Ref: Table 4, Addr 0x0019
        Mode: 0x01 = ON, 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('W', 0x00, 0x0019, bytes([mode]))
        status, cmd_status, resp = self.comm.send_packet(pkt)

    def read_pwr_ctrls_thermal(self) -> int:
        """
        Read Thermal Camera power control state.

        ICD Ref: Table 4, Addr 0x001A
        Returns: 0x01 = ON, 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x001A, b'')
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')
    
    def read_pwr_ctrls_thermal(self) -> Union[int, str]:
        """
        Read Thermal Camera power control state.
        ICD Ref: Table 4, Addr 0x001A
        Returns: 0x01 = ON, 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x001A)
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def read_pwr_ctrls_lrf(self) -> Union[int, str]:
        """
        Read LRF power control state.
        ICD Ref: Table 4, Addr 0x001C
        Returns: 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('R', 0x00, 0x001C)
        status, cmd_status, resp = self.comm.send_packet(pkt)
        if not resp or resp[1] != 0x00 or len(resp) < 9:
            return "ERROR"
        return int.from_bytes(resp[7:7 + len(resp) - 9], 'big')

    def write_pwr_ctrls_lrf(self, mode: int) -> None:
        """
        Control LRF power.

        ICD Ref: Table 4, Addr 0x001C
        Mode: 0x02 = OFF, 0x03 = Reboot
        """
        pkt = OwlProtocol.build_packet('W', 0x00, 0x001C, bytes([mode]))
        status, cmd_status, resp = self.comm.send_packet(pkt)



    # Add more commands (zoom, power control, telemetry enable, etc.)

# ==============================================================================
# Example usage (not run when imported as module)
# ==============================================================================
if __name__ == "__main__":
    comm = SerialComm('COM5')  # Or use UDPComm('192.168.0.84')
    cam = OwlMD860Controller(comm)
    if cam.check_liveliness():
        print("Camera is responsive.")
    else:
        print("No response from camera.")
