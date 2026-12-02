import struct
import zlib
from dataclasses import dataclass, field

T_BEACON, T_CUST, T_ACK = 1, 2, 3
K_REPORT, K_CHUNK = 0, 1
CHUNK_BYTES = 64
MAX_CHUNKS = 255
REPORT_BYTES = 11


_CRC_TABLE = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = ((_c << 1) ^ 0x1021) & 0xFFFF if _c & 0x8000 else (_c << 1) & 0xFFFF
    _CRC_TABLE.append(_c)


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_TABLE[((crc >> 8) ^ b) & 0xFF]
    return crc


def _ham_encode(n):
    d = [(n >> 3) & 1, (n >> 2) & 1, (n >> 1) & 1, n & 1]
    p1 = d[0] ^ d[1] ^ d[3]
    p2 = d[0] ^ d[2] ^ d[3]
    p3 = d[1] ^ d[2] ^ d[3]
    bits = [p1, p2, d[0], p3, d[1], d[2], d[3]]
    out = 0
    for b in bits:
        out = (out << 1) | b
    return out


_ENC4 = [_ham_encode(n) for n in range(16)]
_DEC7 = [0] * 128
_ERR7 = [0] * 128
for _w in range(128):
    _b = [(_w >> (6 - k)) & 1 for k in range(7)]
    _s = (_b[0] ^ _b[2] ^ _b[4] ^ _b[6]) | ((_b[1] ^ _b[2] ^ _b[5] ^ _b[6]) << 1) | ((_b[3] ^ _b[4] ^ _b[5] ^ _b[6]) << 2)
    if _s:
        _b[_s - 1] ^= 1
        _ERR7[_w] = 1
    _DEC7[_w] = (_b[2] << 3) | (_b[4] << 2) | (_b[5] << 1) | _b[6]
_ENC8 = [(_ENC4[b >> 4] << 7) | _ENC4[b & 15] for b in range(256)]
_DEC14 = [(_DEC7[w >> 7] << 4) | _DEC7[w & 127] for w in range(16384)]
_ERR14 = [_ERR7[w >> 7] + _ERR7[w & 127] for w in range(16384)]


def _hamming_encode(data):
    acc = 0
    for b in data:
        acc = (acc << 14) | _ENC8[b]
    nbits = 14 * len(data)
    pad = (-nbits) % 8
    return (acc << pad).to_bytes((nbits + pad) // 8, "big")


def _hamming_decode(coded):
    n = (len(coded) * 8) // 14
    acc = int.from_bytes(coded, "big") >> (len(coded) * 8 - 14 * n)
    out = bytearray(n)
    errs = 0
    for k in range(n - 1, -1, -1):
        w = acc & 16383
        acc >>= 14
        out[k] = _DEC14[w]
        errs += _ERR14[w]
    return bytes(out), errs


def encode_frame(body, rep=1):
    framed = struct.pack(">BH", rep, len(body)) + body
    inner = _hamming_encode(framed + struct.pack(">I", zlib.crc32(framed)))
    return inner * rep


def decode_frame(data):
    total = len(data)
    for rep in (5, 3, 1):
        if total % rep:
            continue
        seg = total // rep
        if seg < 9:
            continue
        flips = 0
        if rep == 1:
            inner = data
        else:
            parts = [int.from_bytes(data[k * seg:(k + 1) * seg], "big") for k in range(rep)]
            if rep == 3:
                a, b, c = parts
                maj = (a & b) | (a & c) | (b & c)
            else:
                a, b, c, d, e = parts
                s1 = a ^ b ^ c
                c1 = (a & b) | (a & c) | (b & c)
                s2 = s1 ^ d ^ e
                c2 = (s1 & d) | (s1 & e) | (d & e)
                maj = (c1 & c2) | ((c1 ^ c2) & s2)
            flips = sum(bin(p ^ maj).count("1") for p in parts)
            inner = maj.to_bytes(seg, "big")
        framed, errs = _hamming_decode(inner)
        if len(framed) < 8:
            continue
        if framed[0] != rep or struct.unpack(">H", framed[1:3])[0] != len(framed) - 7:
            continue
        if zlib.crc32(framed[:-4]) == struct.unpack(">I", framed[-4:])[0]:
            est = (flips + errs * (1 if rep == 1 else 0)) / float(total * 8)
            return framed[3:-4], rep, est
    return None


@dataclass
class Plan:
    epoch: int = 0
    seq: int = 0
    u: float = 0.0
    v: float = 0.0
    off: bool = False
    ended: bool = False
    joiner: int = 0
    leaving: int = 0
    land: int = 0
    members: tuple = ()
    holds: tuple = (0, 0, 0, 0, 0, 0)
    delivered: int = 0
    images: int = 0
    acks: tuple = ()
    age: float = 0.0
    swap: int = 0

    def key(self):
        return (self.epoch, self.seq)


def pack_plan(p):
    flags = (1 if p.off else 0) | (2 if p.ended else 0) | ((p.swap & 31) << 3)
    holds = tuple(p.holds) + (0,) * (6 - len(p.holds))
    out = struct.pack("<HHHbBBBBHHH", p.epoch & 0xFFFF, p.seq & 0xFFFF, int(round(p.u * 10)) & 0xFFFF, max(-127, min(127, int(round(p.v * 10)))), flags, p.joiner, p.leaving, p.land, min(65535, int(p.age * 100)), p.delivered, p.images)
    out += bytes(holds[:6])
    out += bytes([len(p.members)]) + bytes(p.members)
    out += bytes([len(p.acks)])
    for marker, cap, bitmap in p.acks:
        out += struct.pack("<BBI", marker, cap, bitmap & 0xFFFFFFFF)
    return out


def unpack_plan(buf, pos):
    epoch, seq, u, v, flags, joiner, leaving, land, age, delivered, images = struct.unpack_from("<HHHbBBBBHHH", buf, pos)
    pos += struct.calcsize("<HHHbBBBBHHH")
    holds = tuple(buf[pos:pos + 6])
    pos += 6
    n = buf[pos]
    members = tuple(buf[pos + 1:pos + 1 + n])
    pos += 1 + n
    n = buf[pos]
    pos += 1
    acks = []
    for _ in range(n):
        acks.append(struct.unpack_from("<BBI", buf, pos))
        pos += 6
    plan = Plan(epoch=epoch, seq=seq, u=u / 10.0, v=v / 10.0, off=bool(flags & 1), ended=bool(flags & 2), joiner=joiner, leaving=leaving, land=land, members=members, holds=holds, delivered=delivered, images=images, acks=tuple(acks), age=age / 100.0, swap=flags >> 3)
    return plan, pos


@dataclass
class Beacon:
    src: int = 0
    seq: int = 0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    state: int = 0
    batt: float = 0.0
    hops: int = 255
    tomb: int = 0
    tomb_epoch: int = 0
    gossip: list = field(default_factory=list)
    plan: Plan = None
    kind: int = T_BEACON


def pack_beacon(b):
    out = struct.pack("<BBHhhHBHBIH", T_BEACON, b.src, b.seq & 0xFFFF, int(round(b.x * 10)), int(round(b.y * 10)), max(0, int(round(b.z * 10))), b.state, max(0, min(65535, int(b.batt))), b.hops, b.tomb, b.tomb_epoch & 0xFFFF)
    out += bytes([len(b.gossip)])
    for node, x, y, z, state, batt, age in b.gossip:
        out += struct.pack("<BhhBBBB", node, int(round(x)), int(round(y)), max(0, min(255, int(round(z)))), state, max(0, min(255, int(batt / 8))), max(0, min(255, int(age * 5) + 1)))
    if b.plan is None:
        out += b"\x00"
    else:
        out += b"\x01" + pack_plan(b.plan)
    return out


def unpack_beacon(buf):
    head = "<BBHhhHBHBIH"
    _, src, seq, x, y, z, state, batt, hops, tomb, tomb_epoch = struct.unpack_from(head, buf, 0)
    pos = struct.calcsize(head)
    n = buf[pos]
    pos += 1
    gossip = []
    for _ in range(n):
        node, gx, gy, gz, gstate, gbatt, gage = struct.unpack_from("<BhhBBBB", buf, pos)
        gossip.append((node, float(gx), float(gy), float(gz), gstate, gbatt * 8.0, gage / 5.0))
        pos += struct.calcsize("<BhhBBBB")
    plan = None
    if buf[pos]:
        plan, pos = unpack_plan(buf, pos + 1)
    return Beacon(src=src, seq=seq, x=x / 10.0, y=y / 10.0, z=z / 10.0, state=state, batt=float(batt), hops=hops, tomb=tomb, tomb_epoch=tomb_epoch, gossip=gossip, plan=plan)


@dataclass
class Cust:
    src: int = 0
    hops: int = 255
    ckind: int = 0
    marker: int = 0
    idx: int = 0
    total: int = 0
    payload: bytes = b""
    cap: int = 0
    kind: int = T_CUST


def pack_cust(c):
    return struct.pack("<BBBBBBB", T_CUST, c.src, c.hops, c.ckind | (c.cap << 1), c.marker, c.idx, c.total) + c.payload


def unpack_cust(buf):
    _, src, hops, tag, marker, idx, total = struct.unpack_from("<BBBBBBB", buf, 0)
    return Cust(src=src, hops=hops, ckind=tag & 1, cap=tag >> 1, marker=marker, idx=idx, total=total, payload=bytes(buf[7:]))


@dataclass
class Ack:
    src: int = 0
    hops: int = 255
    ckind: int = 0
    marker: int = 0
    idx: int = 0
    cap: int = 0
    kind: int = T_ACK


def pack_ack(a):
    return struct.pack("<BBBBBB", T_ACK, a.src, a.hops, a.ckind | (a.cap << 1), a.marker, a.idx)


def unpack_ack(buf):
    _, src, hops, tag, marker, idx = struct.unpack_from("<BBBBBB", buf, 0)
    return Ack(src=src, hops=hops, ckind=tag & 1, cap=tag >> 1, marker=marker, idx=idx)


def pack_report(marker, x, y, t_detect, total, detector):
    return struct.pack("<BhhIBB", marker, int(round(x * 10)), int(round(y * 10)), max(0, int(round(t_detect * 100))), total, detector)


def unpack_report(payload):
    marker, x, y, t_detect, total, detector = struct.unpack("<BhhIBB", payload[:11])
    return marker, x / 10.0, y / 10.0, t_detect / 100.0, total, detector


def valid_custody(c, n_sites):
    if not 0 <= c.marker < n_sites:
        return False
    if c.ckind == K_REPORT:
        return len(c.payload) >= REPORT_BYTES and c.payload[0] == c.marker and c.idx == 0
    return c.ckind == K_CHUNK and 0 < c.total <= MAX_CHUNKS and 0 <= c.idx < c.total and 0 < len(c.payload) <= CHUNK_BYTES and c.cap > 0


def pack_message(msg):
    if msg.kind == T_BEACON:
        return pack_beacon(msg)
    if msg.kind == T_CUST:
        return pack_cust(msg)
    return pack_ack(msg)


def unpack_message(body):
    kind = body[0]
    if kind == T_BEACON:
        return unpack_beacon(body)
    if kind == T_CUST:
        return unpack_cust(body)
    if kind == T_ACK:
        return unpack_ack(body)
    return None
