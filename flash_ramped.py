#!/usr/bin/env python3
"""Flash the Ram HD ramped WP application image. Does not rewrite the bootstub."""
import argparse
import hashlib
import os
import sys
import time

import usb1

try:
    import libusb_package  # noqa: F401
except ImportError:
    libusb_package = None

REQ_IN = usb1.ENDPOINT_IN | usb1.TYPE_VENDOR | usb1.RECIPIENT_DEVICE  # 0xC0
REPO = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FW = os.path.join(REPO, "firmware", "ram_hd_wp_ramped80_panda.bin")
KNOWN = {
    "ram_hd_wp_ramped80_panda.bin": (
        45368,
        "70397fba0a7a2f1c6d88543582ab2c6b7998560b6c96f19c0ba4a151ec9a26d5",
    ),
}


def devices():
    ctx = usb1.USBContext()
    out = []
    for d in ctx.getDeviceList(skip_on_error=True):
        if d.getVendorID() == 0xBBAA and d.getProductID() in (0xDDCC, 0xDDEE):
            out.append((d.getProductID(), d))
    return ctx, out


def wait_for(pid, timeout=20):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            ctx, ds = devices()
            for p, d in ds:
                if p == pid:
                    return d
        except Exception as e:
            print("enum error", repr(e))
        time.sleep(0.5)
    return None


def open_dev(d):
    h = d.open()
    h.claimInterface(0)
    return h


def rd(h, req, val, ln):
    return bytes(h.controlRead(REQ_IN, req, val, 0, ln, timeout=3000))


def parse_args():
    parser = argparse.ArgumentParser(description="Flash Ram HD WP ramped firmware to a panda.")
    parser.add_argument(
        "firmware",
        nargs="?",
        default=DEFAULT_FW,
        help="signed application image (default: firmware/ram_hd_wp_ramped80_panda.bin)",
    )
    parser.add_argument(
        "--serial",
        default=None,
        help="expected USB serial of the panda to flash; omitted means do not check serial",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    fw_path = args.firmware
    fw_name = os.path.basename(fw_path)
    if fw_name not in KNOWN:
        print("ABORT: unknown firmware", fw_name)
        sys.exit(1)
    expected_len, expected_sha = KNOWN[fw_name]
    code = open(fw_path, "rb").read()
    if len(code) != expected_len:
        print("ABORT: firmware length", len(code))
        sys.exit(1)
    digest = hashlib.sha256(code).hexdigest()
    if digest != expected_sha:
        print("ABORT: firmware sha256", digest)
        sys.exit(1)
    print("firmware file:", fw_path)
    expected_sig = code[-128:]
    print("firmware ok", len(code))

    ctx, ds = devices()
    pids = [hex(p) for p, _ in ds]
    print("present:", pids)
    if len(ds) != 1:
        print("ABORT: expected exactly one panda")
        sys.exit(2)
    pid, d = ds[0]
    serial = d.getSerialNumber()  # read before any handle is opened
    print("usb serial:", serial)
    if args.serial is not None and (serial or "").lower() != args.serial.lower():
        print("ABORT: serial mismatch")
        sys.exit(9)

    if pid == 0xDDCC:
        h = open_dev(d)
        print("app version before:", rd(h, 0xD6, 0, 0x40).decode("utf8", "replace"))
        print("entering bootstub (0xd1 wValue=1)")
        try:
            h.controlWrite(REQ_IN, 0xD1, 1, 0, b"", timeout=3000)
        except Exception as e:
            print("enter bootstub transfer ended with:", repr(e), "(expected on reset)")
        try:
            h.releaseInterface(0)
            h.close()
        except Exception:
            pass
        time.sleep(1.0)

    bd = wait_for(0xDDEE, 20)
    if bd is None:
        print("BOOTSTUB 0xDDEE NOT FOUND")
        ctx, ds = devices()
        print("present now:", [hex(p) for p, _ in ds])
        sys.exit(3)
    print("bootstub present: pid=0x%04x" % bd.getProductID())
    try:
        bh = open_dev(bd)
    except Exception as e:
        print("BOOTSTUB OPEN/CLAIM FAILED:", repr(e))
        sys.exit(4)

    try:
        print("bootstub version:", rd(bh, 0xD6, 0, 0x40).decode("utf8", "replace"))
    except Exception as e:
        print("bootstub version error:", repr(e))

    fr = rd(bh, 0xB0, 0, 0xC)
    print("flasher echo:", fr.hex())
    if fr[4:8] != b"\xde\xad\xd0\x0d":
        print("ABORT: flasher magic mismatch; not erasing")
        sys.exit(5)

    print("flash: unlocking")
    bh.controlWrite(REQ_IN, 0xB1, 0, 0, b"", timeout=5000)
    # app starts at 0x08004000 (sector 1); sectors 1-3 are 16 KB each = 49152 bytes
    if len(code) > 3 * 16384:
        print("ABORT: firmware larger than app sectors", len(code))
        sys.exit(1)
    print("flash: erasing sectors 1-3 (bootstub sector 0 untouched)")
    for i in range(1, 4):
        bh.controlWrite(REQ_IN, 0xB2, i, 0, b"", timeout=15000)
    print("flash: writing", len(code), "bytes over EP2")
    step = 0x10
    n = 0
    for i in range(0, len(code), step):
        chunk = code[i : i + step]
        for attempt in range(3):
            try:
                w = bh.bulkWrite(2, chunk, timeout=5000)
                break
            except Exception as e:
                print("bulk write error at", i, repr(e))
                if attempt == 2:
                    raise
                time.sleep(0.2)
        if w != len(chunk):
            print("SHORT WRITE at", i, w)
            sys.exit(6)
        n += w
    print("flash: wrote", n, "bytes")
    print("flash: resetting")
    try:
        bh.controlWrite(REQ_IN, 0xD8, 0, 0, b"", timeout=3000)
    except Exception as e:
        print("reset transfer ended with:", repr(e), "(expected)")
    try:
        bh.releaseInterface(0)
        bh.close()
    except Exception:
        pass

    time.sleep(1.5)
    ad = wait_for(0xDDCC, 25)
    if ad is None:
        print("APP 0xDDCC DID NOT RETURN")
        ctx, ds = devices()
        print("present now:", [hex(p) for p, _ in ds])
        sys.exit(7)
    time.sleep(1.0)
    ah = None
    for attempt in range(5):
        try:
            ad = wait_for(0xDDCC, 10)
            ah = open_dev(ad)
            break
        except Exception as e:
            print("app open retry", attempt, repr(e))
            time.sleep(1.0)
    if ah is None:
        print("could not open app")
        sys.exit(8)
    ver = rd(ah, 0xD6, 0, 0x40).decode("utf8", "replace")
    typ = rd(ah, 0xC1, 0, 0x40).hex()
    sig = rd(ah, 0xD3, 0, 0x40) + rd(ah, 0xD4, 0, 0x40)
    print("post pid: 0xddcc (app mode)")
    print("post version:", ver)
    print("post type:", typ)
    print("post signature:", sig.hex())
    print("expected signature:", expected_sig.hex())
    print("SIGNATURE MATCH:", sig == expected_sig)
    ah.releaseInterface(0)
    ah.close()
    if sig != expected_sig:
        sys.exit(10)


if __name__ == "__main__":
    main()
