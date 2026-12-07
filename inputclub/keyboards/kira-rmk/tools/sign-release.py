#!/usr/bin/env python3
"""Package a Kira RMK release for the Rust signed bootloader."""

import argparse
from hashlib import sha256
from pathlib import Path
import os
import re
import struct
import subprocess

# DER OBJECT IDENTIFIER for prime256v1 in an OpenSSL SubjectPublicKeyInfo.
P256_OID = bytes.fromhex("06082a8648ce3d030107")


def raw_p256_signature(der):
    if len(der) < 8 or der[0] != 0x30 or der[1] != len(der) - 2:
        raise ValueError("invalid ECDSA signature sequence")
    offset = 2
    scalars = []
    for _ in range(2):
        if offset + 2 > len(der) or der[offset] != 0x02:
            raise ValueError("missing ECDSA scalar")
        length = der[offset + 1]
        scalar = der[offset + 2:offset + 2 + length]
        if len(scalar) != length or not scalar or scalar[0] & 0x80:
            raise ValueError("invalid ECDSA scalar")
        value = int.from_bytes(scalar, "big")
        if value == 0 or value.bit_length() > 256:
            raise ValueError("ECDSA scalar does not fit P-256")
        scalars.append(value.to_bytes(32, "big"))
        offset += 2 + length
    if offset != len(der):
        raise ValueError("trailing bytes after ECDSA signature")
    return b"".join(scalars)


def signed_update(image, pem, version, expected_public_key):
    if not 8 <= len(image) <= 472 * 1024:
        raise ValueError("application size is outside the Kira application slot")
    public_key = subprocess.check_output(
        ["openssl", "ec", "-in", str(pem), "-pubout", "-conv_form", "uncompressed", "-outform", "DER"]
    )
    if P256_OID not in public_key[:32]:
        raise ValueError("signing key must use P-256 (prime256v1)")
    if len(expected_public_key) != 65 or public_key[-65:] != expected_public_key:
        raise ValueError("signing key does not match the bootloader release public key")
    body = (
        b"KIIBLD01"
        + struct.pack("<IIII", 0x4B495241, version, 0x00404000, len(image))
        + sha256(image).digest()
    )
    der = subprocess.check_output(["openssl", "dgst", "-sha256", "-sign", str(pem)], input=body)
    return body + raw_p256_signature(der) + image


def version_from_tag(tag):
    match = re.fullmatch(r"kira-rmk-v(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)", tag)
    if match is None:
        raise ValueError("expected a kira-rmk-vMAJOR.MINOR.PATCH tag")
    major, minor, patch = map(int, match.groups())
    version = major * 1_000_000 + minor * 1_000 + patch
    if minor >= 1_000 or patch >= 1_000 or not 0 < version <= 0xFFFFFFFF:
        raise ValueError("tag version is outside the signed release version range")
    return version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--key", required=True, type=Path)
    parser.add_argument("--tag", required=True)
    parser.add_argument("application", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        result = signed_update(
            args.application.read_bytes(),
            args.key,
            version_from_tag(args.tag),
            bytes.fromhex(os.environ.get("KIRA_RELEASE_PUBLIC_KEY_HEX", "")),
        )
        with args.output.open("xb") as output:
            output.write(result)
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Signing failed: {error}\n")


if __name__ == "__main__":
    main()
