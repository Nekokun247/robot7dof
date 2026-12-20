"""T20 terminal pages. Read only after the PDO probe has terminated."""
import struct

HEADER = struct.Struct("<6B6HI")
ROW = struct.Struct("<2B8I")
FIELDS = ("abi", "page", "queued", "confirmed", "replies", "state", "epoch",
          "index", "max_tx_us", "max_rx_us", "max_roundtrip_us", "max_drift", "abort_code")
OBJECTS = ("6040", "6060", "6061", "6098", "6081", "6083", "6084", "603F")


def read_wire(rpc, log, final):
    raw = rpc(0x39, b"\0")
    h = log["home_wire"] = dict(zip(FIELDS, HEADER.unpack(raw)))
    rows = log["wire_values_raw"] = []
    for node in range(1, 7):
        abi, page, *values = ROW.unpack(rpc(0x39, bytes([node])))
        if abi != 1 or page != node:
            raise ValueError("T20 invalid page")
        rows.append(dict(zip(OBJECTS, values)))
    if raw != rpc(0x39, b"\0") or h["abi"] != 1 or h["page"] or h["state"] != 6:
        raise ValueError(f"T20 failed or unstable report {h}")
    if (not h["queued"] == h["confirmed"] == h["replies"] == 48
            or h["epoch"] != 941 or h["index"] != 0x603f or h["abort_code"]
            or h["max_drift"] > 4 or not 0 < h["max_tx_us"] < 6000
            or not h["max_tx_us"] < h["max_rx_us"] < 7800
            or not 0 < h["max_roundtrip_us"] < h["max_rx_us"]):
        raise ValueError("Incomplete or late T20 transaction")
    for j, row in enumerate(rows, 1):
        if (row["6040"] or row["603F"] or row["6060"] != 8 or row["6061"] != 8
                or row["6098"] != 252 or not all(row[k] for k in ("6081","6083","6084"))):
            raise ValueError(f"T20 invalid driver state J{j}")
    if final["tx_idle"] != 1 or any(final[k] for k in
            ("permit", "configured_node", "motion_enabled", "stage", "error")):
        raise ValueError("T20 terminal interlock failed")
