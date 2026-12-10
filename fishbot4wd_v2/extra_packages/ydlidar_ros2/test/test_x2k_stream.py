"""Regression cases for corrupted and fragmented TCP streams."""
import struct

from ydlidar.x2k_stream import X2KStreamFramer


def packet(samples=(4000, 8000), ct=0):
    data = bytearray(struct.pack("<2sBBHHH", b"\xaa\x55", ct, len(samples), 1, 129, 0))
    data.extend(struct.pack("<" + "H" * len(samples), *samples))
    checksum = 0
    for i in range(0, len(data), 2):
        checksum ^= struct.unpack_from("<H", data, i)[0]
    struct.pack_into("<H", data, 8, checksum)
    return bytes(data)


def test_packet_survives_every_tcp_split_and_embedded_header():
    expected = packet((0x55AA, 4000, 8000))
    for split in range(len(expected) + 1):
        parser = X2KStreamFramer()
        frames = parser.feed(expected[:split]) + parser.feed(expected[split:])
        assert frames == [expected]
        assert not parser.buffer


def test_corrupted_count_checksum_and_junk_recover():
    good = packet()
    corrupt_count = bytearray(good)
    corrupt_count[3] = 255
    corrupt_checksum = bytearray(good)
    corrupt_checksum[8] ^= 1
    parser = X2KStreamFramer()
    assert parser.feed(b"junk" + corrupt_count + corrupt_checksum + good + good) == [good, good]


def test_truncated_packets_rejected_and_buffer_bounded():
    good = packet()
    assert not X2KStreamFramer.valid_packet(good[:-2])
    parser = X2KStreamFramer()
    for _ in range(100):
        parser.feed(b"\xaa\x55\x00\xff" + b"\x00" * 1000)
        assert len(parser.buffer) < parser.MAX_PACKET_BYTES
    assert parser.feed(good) == [good]
