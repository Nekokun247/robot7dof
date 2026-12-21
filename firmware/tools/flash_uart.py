#!/usr/bin/env python3
"""
flash_uart.py - nạp firmware STM32G474 qua USART1 (PA9/PA10), không cần SWD, CubeProgrammer hay BOOT0.

    pip install pyserial
    python flash_uart.py COM5 ../build/Debug/Control_My_Robot.elf          # cách thường dùng
    python flash_uart.py COM5 firmware.bin                                  # file .bin (nạp từ 0x08000000)
    python flash_uart.py COM5 firmware.elf --boot0                          # chip đã ở bootloader (BOOT0 = 3.3 V)

Các bước:
  1. Gửi lệnh PC_CMD_BOOTLOADER (0x30, "BOOT") ở 460800 (firmware >= v0.24), không trả lời thì thử 921600 -> firmware dừng motor, nhảy vào bootloader ROM.
     (Bỏ qua bước này với --boot0, hoặc tự bỏ qua nếu firmware không trả lời.)
  2. Nói chuyện với bootloader ROM theo giao thức ST AN3155 (8E1, mặc định 115200):
     đồng bộ 0x7F -> xoá đúng các trang cần dùng -> ghi -> đọc lại so sánh -> "Go" 0x08000000.
  3. Firmware mới chạy luôn. Không phải gạt BOOT0, không cần mở cổng COM nào khác.

Lần đầu tiên (firmware đang chạy chưa có lệnh 0x30): nối BOOT0 lên 3.3 V, cấp nguồn lại, chạy với --boot0.
Đóng mọi chương trình đang mở cổng COM (pc_tool, robot_gui, homing_tool) trước khi nạp.
"""
from __future__ import annotations

import argparse
import struct
import sys
import time

import serial

FLASH_BASE = 0x08000000
FLASH_SIZE = 512 * 1024
PAGE_SIZE = 2048                 # G474 chế độ dual-bank: trang 2 KB
BANK_SIZE = 256 * 1024
ACK, NACK = 0x79, 0x1F
APP_BAUD = 460800                 # firmware >= v0.24 (PC_UART_BAUD)
APP_BAUDS_AUTO = (460800, 921600)  # --app-baud không đặt: thử lần lượt (firmware cũ chạy 921600)
PC_CMD_BOOTLOADER = 0x30


class FlashError(Exception):
    pass


# ----------------------------------------------------------------- đọc file firmware
def load_image(path: str) -> tuple[int, bytes]:
    """Trả về (địa chỉ bắt đầu, dữ liệu). ELF: ghép các đoạn PT_LOAD theo địa chỉ nạp (LMA) trong flash."""
    data = open(path, "rb").read()
    if not data.startswith(b"\x7fELF"):
        return FLASH_BASE, data
    if data[4] != 1 or data[5] != 1:
        raise FlashError("Chỉ hỗ trợ ELF 32-bit little-endian")
    e_phoff, = struct.unpack_from("<I", data, 0x1C)
    e_phentsize, e_phnum = struct.unpack_from("<HH", data, 0x2A)
    segs = []
    for i in range(e_phnum):
        p_type, p_off, _vaddr, p_paddr, p_filesz, _memsz, _flags, _align = struct.unpack_from(
            "<IIIIIIII", data, e_phoff + i * e_phentsize)
        if p_type == 1 and p_filesz and FLASH_BASE <= p_paddr < FLASH_BASE + FLASH_SIZE:
            segs.append((p_paddr, data[p_off:p_off + p_filesz]))
    if not segs:
        raise FlashError("Không tìm thấy đoạn nào nằm trong flash trong file ELF")
    start = min(a for a, _ in segs)
    end = max(a + len(d) for a, d in segs)
    img = bytearray(b"\xff" * (end - start))
    for a, d in segs:
        img[a - start:a - start + len(d)] = d
    return start, bytes(img)


# ----------------------------------------------------------------- bước 1: yêu cầu firmware vào bootloader
def crc16_ccitt(b: bytes) -> int:
    crc = 0xFFFF
    for x in b:
        crc ^= x << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def request_bootloader(port: str, baud: int = APP_BAUD) -> bool:
    """Gửi PC_CMD_BOOTLOADER theo giao thức PC (AA 55 LEN CMD SEQ PAYLOAD CRC). True nếu firmware trả OK."""
    payload = b"BOOT"
    body = bytes([len(payload), PC_CMD_BOOTLOADER, 0x5A]) + payload
    frame = b"\xAA\x55" + body + struct.pack("<H", crc16_ccitt(body))
    with serial.Serial(port, baud, timeout=0.05) as s:
        s.reset_input_buffer()
        s.write(frame)
        buf = bytearray()
        t_end = time.time() + 1.0
        while time.time() < t_end:
            buf += s.read(256)
            i = buf.find(b"\xAA\x55")
            while i >= 0 and len(buf) >= i + 7:
                n = buf[i + 2]
                if len(buf) < i + 7 + n:
                    break
                if buf[i + 3] == (PC_CMD_BOOTLOADER | 0x80) and buf[i + 4] == 0x5A:
                    return n >= 1 and buf[i + 5] == 0
                i = buf.find(b"\xAA\x55", i + 2)
    return False


# ----------------------------------------------------------------- bước 2: giao thức bootloader ROM (AN3155)
class RomBootloader:
    def __init__(self, port: str, baud: int = 115200):
        self.s = serial.Serial(port, baud, bytesize=8, parity=serial.PARITY_EVEN, stopbits=1, timeout=1.0)

    def close(self):
        self.s.close()

    def _ack(self, what: str, timeout: float = 1.0):
        self.s.timeout = timeout
        r = self.s.read(1)
        if not r:
            raise FlashError(f"{what}: bootloader không trả lời")
        if r[0] != ACK:
            raise FlashError(f"{what}: bootloader từ chối (0x{r[0]:02X})")

    def _cmd(self, code: int, what: str):
        self.s.write(bytes([code, code ^ 0xFF]))
        self._ack(what)

    @staticmethod
    def _xor(b: bytes) -> int:
        x = 0
        for v in b:
            x ^= v
        return x

    def _addr(self, addr: int, what: str):
        a = struct.pack(">I", addr)
        self.s.write(a + bytes([self._xor(a)]))
        self._ack(what)

    def sync(self, tries: int = 10):
        for _ in range(tries):
            self.s.reset_input_buffer()
            self.s.write(b"\x7f")
            self.s.timeout = 0.3
            r = self.s.read(1)
            if r and r[0] in (ACK, NACK):        # NACK = đã đồng bộ từ trước
                return
            time.sleep(0.1)
        raise FlashError("Không đồng bộ được với bootloader (0x7F). Chip chưa vào bootloader? Sai cổng COM?")

    def get_id(self) -> int:
        self._cmd(0x02, "GET_ID")
        n = self.s.read(1)[0]
        pid = self.s.read(n + 1)
        self._ack("GET_ID")
        return int.from_bytes(pid, "big")

    def erase_pages(self, pages: list[int]):
        self._cmd(0x44, "ERASE")
        for k in range(0, len(pages), 64):           # tối đa vài chục trang mỗi lệnh cho chắc
            chunk = pages[k:k + 64]
            if k:
                self._cmd(0x44, "ERASE")
            body = struct.pack(">H", len(chunk) - 1) + b"".join(struct.pack(">H", p) for p in chunk)
            self.s.write(body + bytes([self._xor(body)]))
            self._ack("ERASE", timeout=5.0 + 0.1 * len(chunk))

    def mass_erase(self):
        self._cmd(0x44, "ERASE")
        body = b"\xff\xff"
        self.s.write(body + bytes([self._xor(body)]))
        self._ack("MASS_ERASE", timeout=30.0)

    def write(self, addr: int, data: bytes):
        self._cmd(0x31, "WRITE")
        self._addr(addr, "WRITE addr")
        body = bytes([len(data) - 1]) + data
        self.s.write(body + bytes([self._xor(body)]))
        self._ack("WRITE data", timeout=2.0)

    def read(self, addr: int, n: int) -> bytes:
        self._cmd(0x11, "READ")
        self._addr(addr, "READ addr")
        self.s.write(bytes([n - 1, (n - 1) ^ 0xFF]))
        self._ack("READ len")
        self.s.timeout = 2.0
        d = self.s.read(n)
        if len(d) != n:
            raise FlashError("READ: thiếu dữ liệu")
        return d

    def go(self, addr: int):
        self._cmd(0x21, "GO")
        self._addr(addr, "GO addr")


def pages_for(start: int, size: int) -> list[int]:
    """Số trang (theo cách đánh số của bootloader) phủ vùng [start, start+size)."""
    first = (start - FLASH_BASE) // PAGE_SIZE
    last = (start + size - 1 - FLASH_BASE) // PAGE_SIZE
    pages = []
    for p in range(first, last + 1):
        bank, idx = divmod(p, BANK_SIZE // PAGE_SIZE)
        pages.append(idx if bank == 0 else 256 + idx)     # bank 2 đánh số từ 256 (dual-bank G4)
    return pages


_last_pct = [-1]


def bar(done: int, total: int, label: str):
    pct = 100 * min(done, total) // max(total, 1)
    if pct == _last_pct[0]:
        return
    _last_pct[0] = pct
    w = 30
    k = int(w * min(done, total) / total) if total else w
    sys.stdout.write(f"\r  {label:<8} [{'#' * k}{'.' * (w - k)}] {pct:3d}%")
    sys.stdout.flush()


def flash(port: str, path: str, baud: int = 115200, boot0: bool = False, verify: bool = True,
          app_baud: int | None = None, run: bool = True):
    start, img = load_image(path)
    if len(img) % 4:
        img += b"\xff" * (4 - len(img) % 4)
    print(f"Firmware: {path}  ({len(img)} byte, 0x{start:08X}..0x{start + len(img) - 1:08X})")
    if start < FLASH_BASE or start + len(img) > FLASH_BASE + FLASH_SIZE:
        raise FlashError("Ảnh firmware nằm ngoài flash")

    if not boot0:
        print("1. Yêu cầu firmware vào bootloader...", end=" ")
        ok = False
        for b in ((app_baud,) if app_baud else APP_BAUDS_AUTO):
            try:
                ok = request_bootloader(port, b)
            except serial.SerialException as e:
                raise FlashError(f"Không mở được {port}: {e}") from e
            if ok:
                print(f"[{b}]", end=" ")
                break
        print("OK" if ok else "không có trả lời (có thể chip đã ở bootloader) -> thử đồng bộ luôn")
        time.sleep(0.4)
    else:
        print("1. Bỏ qua (--boot0: chip đã ở bootloader)")

    bl = RomBootloader(port, baud)
    try:
        bl.sync()
        pid = bl.get_id()
        print(f"2. Bootloader ROM: PID 0x{pid:03X}" + ("" if pid == 0x469 else "  (không phải G47x/G48x?)"))
        pages = pages_for(start, len(img))
        print(f"   Xoá {len(pages)} trang ({len(pages) * PAGE_SIZE // 1024} KB)...", end=" ", flush=True)
        try:
            bl.erase_pages(pages)
        except FlashError:
            print("xoá theo trang không được, xoá toàn bộ...", end=" ", flush=True)
            bl.sync()
            bl.mass_erase()
        print("OK")
        t0 = time.time()
        _last_pct[0] = -1
        for off in range(0, len(img), 256):
            bl.write(start + off, img[off:off + 256])
            bar(off + 256, len(img), "Ghi")
        print(f"  {time.time() - t0:.1f} s")
        if verify:
            t0 = time.time()
            _last_pct[0] = -1
            for off in range(0, len(img), 256):
                n = min(256, len(img) - off)
                if bl.read(start + off, n) != img[off:off + n]:
                    print()
                    raise FlashError(f"Kiểm tra lại SAI tại 0x{start + off:08X}")
                bar(off + n, len(img), "Kiểm tra")
            print(f"  {time.time() - t0:.1f} s")
        if run:
            bl.go(FLASH_BASE)
            print("3. Đã chạy firmware mới.")
    finally:
        bl.close()


def main():
    ap = argparse.ArgumentParser(description="Nạp firmware STM32G474 qua USART1 (bootloader ROM)")
    ap.add_argument("port", help="cổng COM nối USART1 (PA9/PA10), ví dụ COM5")
    ap.add_argument("file", help="file .elf hoặc .bin")
    ap.add_argument("--baud", type=int, default=115200, help="baud khi nói chuyện với bootloader (mặc định 115200)")
    ap.add_argument("--app-baud", type=int, default=None,
                    help="baud của firmware đang chạy; mặc định thử 460800 (v0.24+) rồi 921600 (v0.23 trở về trước)")
    ap.add_argument("--boot0", action="store_true", help="chip đã ở bootloader (BOOT0 = 3.3 V), bỏ qua bước 1")
    ap.add_argument("--no-verify", action="store_true", help="không đọc lại để kiểm tra")
    ap.add_argument("--no-run", action="store_true", help="nạp xong không chạy")
    a = ap.parse_args()
    try:
        flash(a.port, a.file, a.baud, a.boot0, not a.no_verify, a.app_baud, not a.no_run)
    except (FlashError, OSError) as e:
        print(f"\nLỖI: {e}")
        print("Nếu firmware bị treo: nối BOOT0 lên 3.3 V, cấp nguồn lại, chạy lại với --boot0.")
        sys.exit(1)


if __name__ == "__main__":
    main()
