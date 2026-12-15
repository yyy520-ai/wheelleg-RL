"""CRC and sequence helpers shared by the current binary protocol."""
import binascii


def crc16(data):
    """CRC-16/CCITT-FALSE, poly 0x1021 and initial value 0xffff."""
    return binascii.crc_hqx(data, 0xFFFF)


def newer(seq, previous):
    return previous is None or 0 < ((seq - previous) & 0xFFFFFFFF) < 0x80000000
