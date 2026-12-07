#!/usr/bin/env python3
"""
rtk_driver — NMEA 0183 GNSS driver for NTRIP high-precision GNSS.

Reads from /dev/ttyS2 @ 460800 bps, parses $GxGGA and $GxRMC
(multi-talker: $GPGGA/$GNGGA/$BDGGA etc.), publishes
sensor_msgs/NavSatFix to /fix and status JSON to /gps/status.

Optional NTRIP client (ntrip_enable:=true): connects to an NTRIP caster
over the network (WiFi/4G), receives RTCM3 differential corrections and
injects them into the same serial line (module UART RX), enabling RTK
fixed solutions even when the module has no SIM card of its own.

Sim mode: simulate:=true — publishes fixed coordinates, no serial read.
"""

import base64
import json
from pathlib import Path
import socket
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

try:
    from cleaning_robot_common.config import (
        FRAME_GPS_LINK,
        RTK_SIM_LAT,
        RTK_SIM_LON,
        TOPIC_FIX,
        TOPIC_GPS_STATUS,
    )
except ImportError:  # pragma: no cover - standalone fallback
    FRAME_GPS_LINK = "gps_link"
    RTK_SIM_LAT = 31.2304
    RTK_SIM_LON = 121.4737
    TOPIC_FIX = "/fix"
    TOPIC_GPS_STATUS = "/gps/status"

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False


STATUS_STATE_DIR = Path("/tmp/rtk_web")


def nmea_checksum(sentence: str) -> bool:
    """Validate NMEA checksum (*XX at end)."""
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    payload, checksum = sentence[1:].split("*", 1)
    calc = 0
    for ch in payload:
        calc ^= ord(ch)
    try:
        return calc == int(checksum, 16)
    except ValueError:
        return False


def _checksum_hex(payload: str) -> str:
    """XOR checksum of a NMEA payload (chars between $ and *)."""
    calc = 0
    for ch in payload:
        calc ^= ord(ch)
    return f"{calc:02X}"


def parse_ddmm_mmmm(raw: str, direction: str) -> float:
    """Convert NMEA ddmm.mmmm format to decimal degrees."""
    raw = "".join(ch for ch in (raw or "") if ch.isdigit() or ch == ".")
    direction = (direction or "").strip().upper()
    if not raw or direction not in ("N", "S", "E", "W"):
        return 0.0
    deg_len = 3 if direction in ("E", "W") else 2
    if len(raw) <= deg_len:
        return 0.0
    try:
        deg = float(raw[:deg_len])
        minutes = float(raw[deg_len:])
    except ValueError:
        return 0.0
    result = deg + minutes / 60.0
    if direction in ("S", "W"):
        result = -result
    return result


def to_ddmm_mmmm(dec: float, is_lat: bool) -> str:
    """Convert decimal degrees to NMEA ddmm.mmmm (lat 2-digit, lon 3-digit deg)."""
    dec = abs(dec)
    deg = int(dec)
    minutes = (dec - deg) * 60.0
    return f"{deg:0{2 if is_lat else 3}d}{minutes:07.4f}"


def build_gga(lat: float, lon: float, utc: str = "000000.00") -> bytes:
    """Build a minimal valid GGA sentence (for NTRIP/VRS positioning)."""
    lat_s = to_ddmm_mmmm(lat, True)
    lon_s = to_ddmm_mmmm(lon, False)
    lat_dir = "S" if lat < 0 else "N"
    lon_dir = "W" if lon < 0 else "E"
    payload = (
        f"GPGGA,{utc},{lat_s},{lat_dir},{lon_s},{lon_dir},"
        f"1,08,1.0,10.0,M,0.0,M,,"
    )
    return f"${payload}*{_checksum_hex(payload)}\r\n".encode()


def build_ntrip_request(mount: str, host: str, port: int, user: str, pwd: str) -> bytes:
    """Build NTRIP 1.0 HTTP GET request with Basic auth."""
    if not mount.startswith("/"):
        mount = "/" + mount
    token = base64.b64encode(f"{user}:{pwd}".encode()).decode()
    return (
        f"GET {mount} HTTP/1.0\r\n"
        f"Host: {host}:{port}\r\n"
        f"User-Agent: rtk_driver/1.0\r\n"
        f"Authorization: Basic {token}\r\n"
        f"\r\n"
    ).encode()


def split_ntrip_header(buffer: bytes) -> Optional[Tuple[bytes, bytes]]:
    """Split an NTRIP caster response header from trailing RTCM3 bytes.

    Supports both HTTP responses terminated by ``\\r\\n\\r\\n`` (or ``\\n\\n``)
    and NTRIP 1.0 ``ICY 200 OK\\r\\n`` single-line headers.
    """
    if b"\r\n\r\n" in buffer:
        header, rest = buffer.split(b"\r\n\r\n", 1)
        return header, rest
    if b"\n\n" in buffer:
        header, rest = buffer.split(b"\n\n", 1)
        return header, rest
    if buffer.startswith(b"ICY ") and b"\r\n" in buffer:
        header, rest = buffer.split(b"\r\n", 1)
        return header, rest
    if buffer.startswith(b"ICY ") and b"\n" in buffer:
        header, rest = buffer.split(b"\n", 1)
        return header, rest
    return None


class RtkDriverNode(Node):
    """ROS2 node: NMEA 0183 GNSS driver (optionally with NTRIP client)."""

    def __init__(self) -> None:
        super().__init__("rtk_driver")

        self.declare_parameter("device", "/dev/ttyS2")
        self.declare_parameter("baudrate", 460800)
        self.declare_parameter("frame_id", FRAME_GPS_LINK)
        self.declare_parameter("simulate", False)
        self.declare_parameter("sim_lat", RTK_SIM_LAT)
        self.declare_parameter("sim_lon", RTK_SIM_LON)
        # NTRIP client params (WiFi/4G differential injection, no module SIM needed)
        self.declare_parameter("ntrip_enable", True)
        self.declare_parameter("ntrip_host", "203.107.45.154")
        self.declare_parameter("ntrip_port", 8002)
        self.declare_parameter("ntrip_mount", "AUTO")
        self.declare_parameter("ntrip_user", "REDACTED")
        self.declare_parameter("ntrip_pwd", "")
        self.declare_parameter("ntrip_gga_interval", 10)
        self.declare_parameter("ntrip_fallback_lat", RTK_SIM_LAT)
        self.declare_parameter("ntrip_fallback_lon", RTK_SIM_LON)

        self._device = self.get_parameter("device").get_parameter_value().string_value
        self._baudrate = self.get_parameter("baudrate").get_parameter_value().integer_value
        self._frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self._simulate = self.get_parameter("simulate").get_parameter_value().bool_value
        self._sim_lat = self.get_parameter("sim_lat").get_parameter_value().double_value
        self._sim_lon = self.get_parameter("sim_lon").get_parameter_value().double_value
        self._ntrip_enable = self.get_parameter("ntrip_enable").get_parameter_value().bool_value
        self._ntrip_host = self.get_parameter("ntrip_host").get_parameter_value().string_value
        self._ntrip_port = self.get_parameter("ntrip_port").get_parameter_value().integer_value
        self._ntrip_mount = self.get_parameter("ntrip_mount").get_parameter_value().string_value
        self._ntrip_user = self.get_parameter("ntrip_user").get_parameter_value().string_value
        self._ntrip_pwd = self.get_parameter("ntrip_pwd").get_parameter_value().string_value
        self._ntrip_gga_interval = self.get_parameter("ntrip_gga_interval").get_parameter_value().integer_value
        self._ntrip_fallback_lat = self.get_parameter("ntrip_fallback_lat").get_parameter_value().double_value
        self._ntrip_fallback_lon = self.get_parameter("ntrip_fallback_lon").get_parameter_value().double_value

        self._pub_fix = self.create_publisher(NavSatFix, TOPIC_FIX, 10)
        self._pub_status = self.create_publisher(String, TOPIC_GPS_STATUS, 10)
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._ntrip_thread: Optional[threading.Thread] = None
        self._ser: Optional[serial.Serial] = None
        self._ser_lock = threading.Lock()
        self._last_lat: Optional[float] = None
        self._last_lon: Optional[float] = None
        self._last_gga_raw: Optional[str] = None

        if self._simulate:
            self.get_logger().info(f"[SIM] rtk_driver: lat={self._sim_lat}, lon={self._sim_lon}")
            self._sim_timer = self.create_timer(1.0, self._publish_sim)
            return

        if not HAS_SERIAL:
            self.get_logger().error("pyserial not installed. Falling back to sim mode.")
            self._simulate = True
            self._sim_timer = self.create_timer(1.0, self._publish_sim)
            return

        try:
            self._ser = serial.Serial(self._device, self._baudrate, timeout=1.0)
        except serial.SerialException as exc:
            self.get_logger().error(f"Cannot open {self._device}: {exc}")
            return

        self.get_logger().info(f"rtk_driver: reading from {self._device} @ {self._baudrate}")
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        if self._ntrip_enable:
            if not self._ntrip_user or not self._ntrip_pwd:
                self.get_logger().warn(
                    "NTRIP enabled without full credentials; check ntrip_secure.yaml"
                )
            self._ntrip_thread = threading.Thread(target=self._ntrip_loop, daemon=True)
            self._ntrip_thread.start()

    def _write_serial(self, data: bytes) -> None:
        with self._ser_lock:
            if self._ser is None or not self._ser.is_open:
                raise serial.SerialException("serial port closed")
            self._ser.write(data)

    def _read_loop(self) -> None:
        lat = lon = alt = 0.0
        quality = 0
        sats = 0
        hdop = 99.99
        while self._running and rclpy.ok():
            try:
                raw_line = self._ser.readline()
            except (serial.SerialException, OSError, ValueError):
                break
            line = raw_line.replace(b"\x00", b"").decode("ascii", errors="ignore").strip()
            if not line:
                continue

            if line.startswith("$") and line[3:6] == "GGA" and nmea_checksum(line):
                fields = line.split(",")
                if len(fields) >= 15:
                    try:
                        quality = int(fields[6]) if fields[6] else 0
                    except ValueError:
                        quality = 0
                    try:
                        sats = int(fields[7]) if fields[7] else 0
                    except ValueError:
                        sats = 0
                    try:
                        hdop = float(fields[8]) if fields[8] else 99.99
                    except ValueError:
                        hdop = 99.99

                    lat2 = parse_ddmm_mmmm(fields[2], fields[3])
                    lon2 = parse_ddmm_mmmm(fields[4], fields[5])
                    if quality > 0 and lat2 != 0.0 and lon2 != 0.0:
                        lat, lon = lat2, lon2
                        try:
                            alt = float(fields[9]) if fields[9] else alt
                        except ValueError:
                            pass
                        self._last_lat = lat
                        self._last_lon = lon
                        self._last_gga_raw = line
                    elif quality <= 0:
                        lat = lon = alt = 0.0

                    self._publish_fix(lat, lon, alt, quality)
                    self._publish_status(quality, sats, hdop, lat, lon, alt)

            elif line.startswith("$") and line[3:6] == "RMC" and nmea_checksum(line):
                fields = line.split(",")
                if len(fields) >= 10 and fields[2] == "A":
                    lat2 = parse_ddmm_mmmm(fields[3], fields[4])
                    lon2 = parse_ddmm_mmmm(fields[5], fields[6])
                    if lat2 != 0.0 and lon2 != 0.0:
                        lat, lon = lat2, lon2
                        self._publish_fix(lat, lon, alt, quality)
                        self._publish_status(quality, sats, hdop, lat, lon, alt)

    def _ntrip_loop(self) -> None:
        """NTRIP client: pull RTCM3 corrections over network, inject to module UART."""
        host, port = self._ntrip_host, self._ntrip_port
        request = build_ntrip_request(
            self._ntrip_mount, host, port, self._ntrip_user, self._ntrip_pwd
        )
        retry_delay = 5.0
        total = 0
        prev_8k = 0
        self.get_logger().info(
            f"NTRIP: client {host}:{port} mount={self._ntrip_mount} "
            f"(user={self._ntrip_user})"
        )
        while self._running and rclpy.ok():
            sock = None
            try:
                sock = socket.create_connection((host, port), timeout=10.0)
                sock.settimeout(10.0)
                sock.sendall(request)
                raw_buf = b""
                split_res = None
                while len(raw_buf) < 8192:
                    chunk = sock.recv(4096)
                    if not chunk:
                        break
                    raw_buf += chunk
                    split_res = split_ntrip_header(raw_buf)
                    if split_res is not None:
                        break
                if split_res is None:
                    header, rest = raw_buf, b""
                else:
                    header, rest = split_res

                if b"200 OK" not in header:
                    self.get_logger().error(
                        f"NTRIP: caster rejected — {header[:120]!r}. "
                        "Check account/mountpoint."
                    )
                    sock.close()
                    sock = None
                    time.sleep(retry_delay)
                    continue

                self.get_logger().info("NTRIP: connected — ICY 200 OK")
                if rest:
                    self._write_serial(rest)
                    total += len(rest)
                self._send_gga(sock)
                last_gga = time.monotonic()
                while self._running and rclpy.ok():
                    now = time.monotonic()
                    if (
                        self._ntrip_gga_interval > 0
                        and now - last_gga >= self._ntrip_gga_interval
                    ):
                        self._send_gga(sock)
                        last_gga = now
                    try:
                        chunk = sock.recv(65536)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError("caster closed connection")
                    self._write_serial(chunk)
                    total += len(chunk)
                    if total // 8192 != prev_8k:
                        prev_8k = total // 8192
                        self.get_logger().info(f"NTRIP: {total} RTCM bytes injected")
            except (socket.error, ConnectionError, serial.SerialException, OSError) as exc:
                self.get_logger().warn(f"NTRIP: {exc} — retrying in {retry_delay:.0f}s")
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
            if self._running and rclpy.ok():
                time.sleep(retry_delay)

    def _send_gga(self, sock: socket.socket) -> None:
        """Send the module's current position (or fallback) to the caster for VRS."""
        if self._last_gga_raw:
            gga = self._last_gga_raw.encode("ascii", errors="ignore") + b"\r\n"
        else:
            gga = build_gga(self._ntrip_fallback_lat, self._ntrip_fallback_lon)
        try:
            sock.sendall(gga)
        except socket.error as exc:
            self.get_logger().warn(f"NTRIP: GGA send failed: {exc}")

    def _publish_fix(self, lat: float, lon: float, alt: float, quality: int) -> None:
        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self._frame_id
        fix.latitude = lat
        fix.longitude = lon
        fix.altitude = alt

        if quality == 4:
            cov = 0.01   # RTK fixed: ~1cm
        elif quality == 5:
            cov = 0.25   # RTK float: decimeter-scale until fixed
        elif quality >= 2:
            cov = 1.0    # DGPS: ~1m
        else:
            cov = 25.0   # Autonomous/invalid: ~5m

        fix.position_covariance[0] = cov
        fix.position_covariance[4] = cov
        fix.position_covariance[8] = cov * 4.0
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        fix.status.status = quality
        fix.status.service = NavSatStatus.SERVICE_GPS
        self._pub_fix.publish(fix)

    def _publish_status(
        self,
        quality: int,
        sats: int,
        hdop: float,
        lat: float,
        lon: float,
        alt: float,
    ) -> None:
        msg = String()
        payload = {
            "quality": quality,
            "satellites": sats,
            "hdop": round(hdop, 2),
            "fix_type": (
                "rtk_fixed" if quality == 4
                else "rtk_float" if quality == 5
                else "dgps" if quality >= 2
                else "autonomous" if quality == 1
                else "invalid"
            ),
            "valid": quality > 0,
            "latitude": round(lat, 10),
            "longitude": round(lon, 10),
            "altitude": round(alt, 3),
        }
        msg.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        try:
            STATUS_STATE_DIR.mkdir(parents=True, exist_ok=True)
            (STATUS_STATE_DIR / "gps_status.json").write_text(msg.data, encoding="utf-8")
        except Exception:
            pass
        self._pub_status.publish(msg)

    def _publish_sim(self) -> None:
        self._publish_fix(self._sim_lat, self._sim_lon, 10.0, 4)
        self._publish_status(4, 12, 0.6, self._sim_lat, self._sim_lon, 10.0)

    def destroy_node(self) -> None:
        self._running = False
        if self._ser is not None:
            with self._ser_lock:
                try:
                    self._ser.close()
                except Exception:
                    pass
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        if self._ntrip_thread and self._ntrip_thread.is_alive():
            self._ntrip_thread.join(timeout=1.5)
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RtkDriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
