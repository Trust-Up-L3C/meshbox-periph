#!/usr/bin/env python3
"""signfw.py - turn a meshbox-periph firmware.bin into a signed pod update file.

A pod update file is firmware.bin with a 101-byte trailer:
    product tag (16) | build number (4, low byte first) | signature length (1)
    | signature (72, zero padded) | "PODSIG01" (8)
The signature is ECDSA P-256 over SHA-256 of everything before the signature-length
byte. It is made by openssl with the PRIVATE key, which this script only ever passes
to openssl by file name: it is never read, printed or copied by this script.

Usual use, from the repository folder:
    python tools/signfw.py --out ~/Downloads/pod-update.bin

Bench test set (one good file and five that a pod must refuse):
    python tools/signfw.py --test-set ~/Downloads/pod-w2-tests

Options:
    --in PATH       firmware to sign   (default .pio/build/seeed_xiao_esp32s3/firmware.bin)
    --key PATH      private key        (default ~/pod-signing/pod-update-private.pem)
    --src PATH      source to read FW_BUILD and the public key from (default src/main.cpp)
    --build N       TEST ONLY: sign with this build number instead of FW_BUILD
    --product TAG   TEST ONLY: sign with this product tag instead of TU-POD-PERIPH
    --allow-test-build   TEST ONLY: sign a deliberately bad build (env test_crash / test_freeze)
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

PRODUCT = "TU-POD-PERIPH"
MARKER = b"PODSIG01"
TRAILER = 101


def die(msg):
    print("signfw: STOP - " + msg)
    sys.exit(1)


def openssl(args, data=None):
    try:
        r = subprocess.run(["openssl"] + args, input=data, capture_output=True)
    except FileNotFoundError:
        die("openssl was not found. Run this from Git Bash.")
    return r


def norm_pem(text):
    return "".join(l.strip() for l in text.strip().splitlines() if l.strip() and "-----" not in l)


def read_source(src):
    try:
        text = open(src, encoding="utf-8", errors="replace").read()
    except OSError:
        die("cannot read " + src)
    m = re.search(r"^#define\s+FW_BUILD\s+(\d+)", text, re.M)
    if not m:
        die("no '#define FW_BUILD <number>' in " + src)
    k = re.search(r"WW_PUBKEY\[\]\s*=\s*((?:\s*\"[^\"]*\"\s*)+);", text)
    if not k:
        die("no WW_PUBKEY in " + src)
    pem = "".join(re.findall(r"\"([^\"]*)\"", k.group(1))).replace("\\n", "\n")
    return int(m.group(1)), norm_pem(pem)


def sign(fw, key, product, build):
    tag = product.encode("ascii")
    if len(tag) > 15:
        die("product tag is longer than 15 characters")
    signed = fw + tag.ljust(16, b"\0") + build.to_bytes(4, "little")
    fd, tmp = tempfile.mkstemp(suffix=".bin")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(signed)
        r = openssl(["dgst", "-sha256", "-sign", key, tmp])
    finally:
        os.remove(tmp)
    if r.returncode != 0 or not r.stdout:
        die("openssl could not sign: " + r.stderr.decode(errors="replace").strip())
    sig = r.stdout
    if not 8 <= len(sig) <= 72:
        die("unexpected signature length %d" % len(sig))
    out = signed + bytes([len(sig)]) + sig.ljust(72, b"\0") + MARKER
    assert len(out) == len(fw) + TRAILER
    return out


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("--in", dest="inp", default=os.path.join(".pio", "build", "seeed_xiao_esp32s3", "firmware.bin"))
    ap.add_argument("--key", default=os.path.join(os.path.expanduser("~"), "pod-signing", "pod-update-private.pem"))
    ap.add_argument("--src", default=os.path.join("src", "main.cpp"))
    ap.add_argument("--out")
    ap.add_argument("--test-set")
    ap.add_argument("--build", type=int)
    ap.add_argument("--product")
    ap.add_argument("--allow-test-build", action="store_true")
    a = ap.parse_args()
    if bool(a.out) == bool(a.test_set):
        die("give exactly one of --out FILE or --test-set FOLDER")

    try:
        fw = open(a.inp, "rb").read()
    except OSError:
        die("cannot read firmware " + a.inp)
    if len(fw) < 1024 or fw[0] != 0xE9:
        die(a.inp + " does not look like ESP32 firmware")
    if fw[-8:] == MARKER:
        die(a.inp + " is already a signed update file")
    if b"POD-TEST-BAD-BUILD" in fw:
        if not a.allow_test_build:
            die(a.inp + " is a deliberately BAD test build. It is only signed with --allow-test-build.")
        print("signfw: ** WARNING: this is a deliberately BAD test build. Bench only. Delete the file after the test. **")
    elif a.allow_test_build:
        die("--allow-test-build was given but " + a.inp + " is not a test build")
    if not os.path.isfile(a.key):
        die("private key not found at " + a.key)

    src_build, src_pub = read_source(a.src)

    # The key we sign with must be the partner of the public key compiled into the firmware.
    r = openssl(["ec", "-in", a.key, "-pubout"])
    if r.returncode != 0:
        die("openssl could not read the private key file")
    if norm_pem(r.stdout.decode()) != src_pub:
        die("the private key does not match the public key in " + a.src + ". A pod would refuse this file.")
    print("signfw: private key matches the public key in " + a.src)
    print("signfw: firmware %s, %d bytes, FW_BUILD %d" % (a.inp, len(fw), src_build))

    if a.out:
        build = src_build if a.build is None else a.build
        product = a.product or PRODUCT
        if a.build is not None or a.product:
            print("signfw: ** TEST FILE: build %d, product %s **" % (build, product))
        data = sign(fw, a.key, product, build)
        out = os.path.expanduser(a.out)
        open(out, "wb").write(data)
        print("signfw: wrote %s, %d bytes (product %s, build %d)" % (out, len(data), product, build))
        return

    if src_build < 1:
        die("FW_BUILD must be 1 or more to make the older-build test file")
    folder = os.path.expanduser(a.test_set)
    os.makedirs(folder, exist_ok=True)
    good = sign(fw, a.key, PRODUCT, src_build)
    mid = len(fw) // 2
    tampered = bytearray(good)
    tampered[mid] ^= 0x01
    files = [
        ("1-unsigned.bin", fw, "refused: not a signed pod update file"),
        ("2-tampered.bin", bytes(tampered), "refused: signature does not match"),
        ("3-cut-short.bin", good[: len(good) - 5000], "refused: not a signed pod update file"),
        ("4-wrong-product.bin", sign(fw, a.key, "TU-OTHER-THING", src_build), "refused: signed for a different product"),
        ("5-older-build.bin", sign(fw, a.key, PRODUCT, src_build - 1), "refused: older build"),
        ("6-good.bin", good, "accepted, pod restarts"),
    ]
    for name, data, expect in files:
        open(os.path.join(folder, name), "wb").write(data)
        print("signfw: %-22s %8d bytes   expect: %s" % (name, len(data), expect))
    print("signfw: test set written to " + folder)


if __name__ == "__main__":
    main()
