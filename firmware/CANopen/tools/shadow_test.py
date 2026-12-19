"""T12 deterministic synthetic legacy trajectory. No motor reference generated."""
import struct

class ShadowFault(ValueError):
    """Semantic validation failure; not an RPC/framing failure."""


REPORT = struct.Struct("<4B7I")
SHORT = struct.Struct("<BBII")
POINT = struct.Struct("<7iH")
TOTAL = 900
PREFILL = 32
HIGH_WATER = 60
HASH_INIT = 2166136261


def point(index):
    # small synthetic cdeg values, including negatives, distinct J1..J7,
    # and a gripper marker. Not a trajectory to execute on hardware.
    q = [(index % 41 - 20) * (j + 1) for j in range(7)]
    return POINT.pack(*q, 1800 if index % 37 == 0 else 0)


def digest(count):
    h = HASH_INIT
    for index in range(count):
        for b in point(index):
            h = ((h ^ b) * 16777619) & 0xffffffff
    return h


def decode(payload):
    return dict(zip("state error dt prefill accepted played ticks hold peak_fill min_fill hash".split(),
                    REPORT.unpack(payload)))


def push(rpc, first, count):
    response = SHORT.unpack(rpc(0x35, struct.pack("<I", first) +
                                b"".join(point(i) for i in range(first, first+count))))
    if (response[0] not in (1, 2) or response[2] != first+count or response[3] > response[2]
            or response[1] != response[2]-response[3] or response[1] > 64):
        raise ShadowFault("T12 invalid acknowledgement")
    return response[2]


def prepare(rpc, log):
    initial = log["shadow_initial"] = decode(rpc(0x3c))
    if initial["state"] != 0 or initial["accepted"] or initial["played"]:
        raise ShadowFault("T12 needs fresh shadow build")
    if rpc(0x34, struct.pack("<HBHBBB", 10, PREFILL, 0, 3, 0, 60)) != bytes([64, 3]):
        raise ShadowFault("T12 unexpected capacity")
    first = 0
    while first < HIGH_WATER:
        first = push(rpc, first, min(3, HIGH_WATER-first))


def service(rpc, log, r, ended):
    """Refill bounded ring while the independent 10 ms PDO epoch runs."""
    previous = log.get("shadow")
    s = log["shadow"] = decode(rpc(0x3c))
    if s["error"] or s["state"] == 5 or r["error"]:
        raise ShadowFault(f"T12 shadow/CAN fault: shadow={s}, probe_error={r['error']}")
    if s["state"] not in (1, 2, 4) or s["dt"] != 10 or s["prefill"] != PREFILL:
        raise ShadowFault("T12 invalid state/configuration")
    if previous and any(s[k] < previous[k] for k in ("accepted", "played", "ticks")):
        raise ShadowFault("T12 counters regressed")
    if s["ticks"] > 1000 or s["played"] > s["ticks"]:
        raise ShadowFault("T12 invalid epoch counters")
    first = s["accepted"]
    if not 0 <= s["played"] <= first <= TOTAL or first-s["played"] > 64:
        raise ShadowFault("T12 invalid ring counters")
    if r["state"] == 3 and first < TOTAL:
        # At most ten point RPCs each iteration. All slots are bounded;
        # consumption between report and reply can only free capacity.
        budget = min(HIGH_WATER-(first-s["played"]), TOTAL-first, 30)
        while budget > 0:
            count = min(3, budget)
            first = push(rpc, first, count)
            budget -= count
    if first == TOTAL and not ended:
        st, fill, nxt, played = SHORT.unpack(rpc(0x36))
        if nxt != TOTAL or played > TOTAL or fill != nxt-played:
            raise ShadowFault("T12 END mismatch")
        ended = True
    return ended


def passed(s):
    return (s["state"] == 4 and s["error"] == 0 and s["dt"] == 10
            and s["prefill"] == PREFILL and s["accepted"] == s["played"] == TOTAL
            and s["ticks"] == 1000 and s["hold"] == 1000-TOTAL
            and s["peak_fill"] == HIGH_WATER and s["min_fill"] == 0
            and s["hash"] == digest(TOTAL))

MODEL = struct.Struct("<4B4I6i")


def model_raw(index):
    return [1000 + 100*j + (1 if j % 2 == 0 else -1)*(10+j)*(index % 41 - 20)*(j+1)
            for j in range(6)]


def model_digest():
    h = HASH_INIT
    for tick in range(1000):
        for b in struct.pack("<6i", *model_raw(min(tick, TOTAL-1))):
            h = ((h ^ b) * 16777619) & 0xffffffff
    return h


def model_decode(payload):
    values = MODEL.unpack(payload)
    r = dict(zip("state reason axis synthetic ticks samples hold hash".split(), values))
    r["last_raw"] = list(values[8:])
    return r


def model_passed(m):
    return (m["state"] == 1 and m["reason"] == m["axis"] == 0 and m["synthetic"] == 1
            and m["ticks"] == 1000 and m["samples"] == TOTAL and m["hold"] == 100
            and m["hash"] == model_digest() and m["last_raw"] == model_raw(TOTAL-1))
