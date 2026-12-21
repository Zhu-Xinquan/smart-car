"""SCF1 telemetry framing and lossless image decoding (standard library only)."""

from __future__ import annotations

from dataclasses import dataclass
import struct
import zlib


MAGIC = b"SCF1"
VERSION = 1
HEADER = struct.Struct("<4sBBHIIHHBBH")
VALUES = struct.Struct("<hhhHhhhHH")
ROW = struct.Struct("<hhhB")
CRC = struct.Struct("<I")
MAX_WIDTH = 640
MAX_HEIGHT = 480
MAX_PAYLOAD = 65535
STATE_NAMES = {
    0: "NORMAL", 1: "L_DET", 2: "R_DET", 3: "L_RISE", 4: "R_RISE",
    5: "L_IN", 6: "R_IN", 7: "R_FOUND", 8: "L_FOUND", 9: "CROSS",
}


class PacketError(ValueError):
    """A packet has an invalid header, image, row table or checksum."""


@dataclass
class Frame:
    sequence: int
    timestamp_ms: int
    width: int
    height: int
    state: int
    flags: int
    deviation: float
    raw_deviation: float
    bias: float
    servo_pwm: int
    pd_output: int
    left_pwm: int
    right_pwm: int
    look_row: int
    image_encoding: int
    binary: bytes
    rows: list[tuple[int, int, int, int]]
    raw_packet: bytes
    received_ns: int | None = None

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"STATE_{self.state}")

    @property
    def wheel_diff(self) -> int:
        """Signed motor command difference: left PWM minus right PWM."""
        return self.left_pwm - self.right_pwm


def _read_header(data: bytes | bytearray, offset: int = 0) -> tuple:
    if len(data) - offset < HEADER.size:
        raise PacketError("incomplete header")
    header = HEADER.unpack_from(data, offset)
    magic, version, header_size, payload_length = header[:4]
    width, height, encoding = header[6:9]
    if magic != MAGIC or version != VERSION or header_size != HEADER.size:
        raise PacketError("unsupported packet header")
    if not (1 <= width <= MAX_WIDTH and 1 <= height <= MAX_HEIGHT):
        raise PacketError("invalid image dimensions")
    if encoding not in (0, 1):
        raise PacketError("unsupported image encoding")
    if payload_length < VALUES.size + height * ROW.size + 1:
        raise PacketError("payload too short for image and rows")
    return header


def _decode_image(encoded: bytes, width: int, height: int, encoding: int) -> bytes:
    pixels = width * height
    if encoding == 0:
        if len(encoded) != (pixels + 7) // 8:
            raise PacketError("invalid packed image length")
        return bytes(255 if encoded[i >> 3] & (0x80 >> (i & 7)) else 0
                     for i in range(pixels))

    image = bytearray()
    position = 0
    for _ in range(height):
        if position >= len(encoded) or encoded[position] not in (0, 1):
            raise PacketError("invalid RLE row color")
        color = encoded[position]
        position += 1
        row_width = 0
        while row_width < width:
            if position >= len(encoded):
                raise PacketError("truncated RLE row")
            run = encoded[position]
            position += 1
            if run == 0 or row_width + run > width:
                raise PacketError("invalid RLE run length")
            image.extend(bytes((255 if color else 0,)) * run)
            row_width += run
            color ^= 1
    if position != len(encoded):
        raise PacketError("unexpected RLE trailing data")
    return bytes(image)


def decode_packet(packet: bytes, *, received_ns: int | None = None) -> Frame:
    """Decode exactly one SCF1 packet; no serial port or GUI is required."""
    packet = bytes(packet)
    header = _read_header(packet)
    _, _, _, payload_length, sequence, timestamp, width, height, encoding, state, flags = header
    total = HEADER.size + payload_length + CRC.size
    if len(packet) != total:
        raise PacketError("packet length does not match header")
    expected_crc = CRC.unpack_from(packet, total - CRC.size)[0]
    if zlib.crc32(packet[:-CRC.size]) & 0xFFFFFFFF != expected_crc:
        raise PacketError("CRC32 mismatch")
    values = VALUES.unpack_from(packet, HEADER.size)
    dev, raw_dev, bias, servo, pd, left, right, look_row, image_length = values
    if look_row >= height:
        raise PacketError("lookahead row is outside the image")
    if payload_length != VALUES.size + image_length + height * ROW.size:
        raise PacketError("image and row lengths do not match payload")
    image_start = HEADER.size + VALUES.size
    binary = _decode_image(packet[image_start:image_start + image_length],
                           width, height, encoding)
    rows_start = image_start + image_length
    rows = [ROW.unpack_from(packet, rows_start + row * ROW.size)
            for row in range(height)]
    if any(row[3] & ~3 for row in rows):
        raise PacketError("unsupported real-edge flags")
    return Frame(sequence, timestamp, width, height, state, flags,
                 dev / 10.0, raw_dev / 10.0, bias / 10.0, servo, pd,
                 left, right, look_row, encoding, binary, rows, packet, received_ns)


class FrameStreamParser:
    """Incremental parser that recovers after noise, truncation and corrupt packets.

    Counters are cumulative. A corrupt length cannot hold later complete valid
    packets indefinitely: while awaiting a packet, later valid packet headers
    and checksums are used to recover the stream.
    """

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.crc_errors = 0
        self.decode_errors = 0
        self.discarded_bytes = 0

    def _discard(self, count: int) -> None:
        del self._buffer[:count]
        self.discarded_bytes += count

    def _later_complete_packet(self) -> int | None:
        offset = self._buffer.find(MAGIC, 1)
        while offset >= 0:
            if len(self._buffer) - offset < HEADER.size:
                return None
            try:
                header = _read_header(self._buffer, offset)
            except PacketError:
                offset = self._buffer.find(MAGIC, offset + 1)
                continue
            size = HEADER.size + header[3] + CRC.size
            if len(self._buffer) - offset >= size:
                try:
                    decode_packet(bytes(self._buffer[offset:offset + size]))
                except PacketError:
                    pass
                else:
                    return offset
            offset = self._buffer.find(MAGIC, offset + 1)
        return None

    def feed(self, data: bytes) -> list[Frame]:
        self._buffer.extend(data)
        frames = []
        while self._buffer:
            offset = self._buffer.find(MAGIC)
            if offset < 0:
                # Retain a possible partial magic prefix between read() calls.
                self._discard(max(0, len(self._buffer) - len(MAGIC) + 1))
                break
            if offset:
                self._discard(offset)
            if len(self._buffer) < HEADER.size:
                break
            try:
                header = _read_header(self._buffer)
            except PacketError:
                self.decode_errors += 1
                self._discard(1)
                continue
            size = HEADER.size + header[3] + CRC.size
            if len(self._buffer) < size:
                later = self._later_complete_packet()
                if later is None:
                    break
                self.decode_errors += 1
                self._discard(later)
                continue
            packet = bytes(self._buffer[:size])
            if zlib.crc32(packet[:-CRC.size]) & 0xFFFFFFFF != CRC.unpack_from(packet, size - CRC.size)[0]:
                self.crc_errors += 1
                self._discard(1)
                continue
            try:
                frame = decode_packet(packet)
            except PacketError:
                self.decode_errors += 1
                self._discard(1)
                continue
            del self._buffer[:size]
            frames.append(frame)
        return frames
