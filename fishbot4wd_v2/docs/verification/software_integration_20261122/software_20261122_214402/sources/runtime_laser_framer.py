"""Bounded X2K stream framing, independent of TCP chunk boundaries."""
import struct


class X2KStreamFramer:
    HEADER = b"\xaa\x55"
    MAX_PACKET_BYTES = 10 + 2 * 255

    def __init__(self):
        self.buffer = bytearray()

    @staticmethod
    def valid_packet(packet):
        if len(packet) < 12 or packet[:2] != X2KStreamFramer.HEADER:
            return False
        count = packet[3]
        if count == 0 or len(packet) != 10 + count * 2:
            return False
        if packet[2] & 1 and count != 1:
            return False
        checksum = 0
        for offset in range(0, len(packet), 2):
            if offset != 8:
                checksum ^= struct.unpack_from("<H", packet, offset)[0]
        return checksum == struct.unpack_from("<H", packet, 8)[0]

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while True:
            start = self.buffer.find(self.HEADER)
            if start == -1:
                self.buffer[:] = b"\xaa" if self.buffer[-1:] == b"\xaa" else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            count = self.buffer[3]
            if count == 0 or (self.buffer[2] & 1 and count != 1):
                del self.buffer[0]
                continue
            length = 10 + count * 2
            if len(self.buffer) < length:
                # If a corrupt count precedes a complete valid packet, recover
                # immediately instead of waiting for the advertised length.
                recovered = False
                next_header = self.buffer.find(self.HEADER, 2)
                while next_header != -1:
                    if len(self.buffer) >= next_header + 4:
                        next_size = 10 + self.buffer[next_header + 3] * 2
                        candidate = self.buffer[next_header:next_header + next_size]
                        if self.valid_packet(candidate):
                            del self.buffer[:next_header]
                            recovered = True
                            break
                    next_header = self.buffer.find(self.HEADER, next_header + 2)
                if recovered:
                    continue
                break
            packet = bytes(self.buffer[:length])
            if self.valid_packet(packet):
                del self.buffer[:length]
                packets.append(packet)
            else:
                del self.buffer[0]
        return packets
