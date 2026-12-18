# SPDX-License-Identifier: MIT AND GPL-2.0-only
"""Check the TPM wire data and replay Aura's log independently of the C code."""
import json
import struct
import sys
from hashlib import sha256

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils


def digest(data):
    return sha256(data).digest()


def replay(log):
    assert len(log) >= 65
    assert struct.unpack_from("<II20sI", log) == (0, 3, bytes(20), 33)
    assert struct.unpack_from("<16sIBBBBIHHB", log, 32) == (
        b"Spec ID Event03\0", 0, 0, 2, 0, 2, 1, 11, 32, 0)
    pos = 65
    pcrs = [bytes(32)] * 24
    while pos < len(log):
        index, kind, count, alg, value, size, tag, length = struct.unpack_from(
            "<IIIH32sIII", log, pos)
        assert index < 24 and (kind, count, alg) == (6, 1, 11)
        assert size == length + 8 and 0 < length <= 36
        pos += 58
        label = log[pos:pos + length]
        assert len(label) == length and tag in (1, 2, 3, 4, 5, 6, 8)
        if tag == 8:
            assert index == 7 and label in (b"secboot=off", b"secboot=audit", b"secboot=enforce")
            assert value == digest(label)
        pcrs[index] = digest(pcrs[index] + value)
        pos += length
    assert pos == len(log)
    return pcrs


def verify(data):
    spki, public, nonce = data["ak_spki"], data["public"], data["nonce"]
    quote, sig = data["tpms"], data["sig"]
    assert len(spki) == 91 and len(public) == 88 and len(nonce) == 32
    key = serialization.load_der_public_key(spki)
    assert isinstance(key.curve, ec.SECP256R1)
    point = key.public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)
    assert point == b"\x04" + public[22:54] + public[56:88]
    assert len(quote) == 145 and quote[:8] == bytes.fromhex("ff54434780180022")
    assert quote[8:42] == b"\x00\x0b" + digest(public)
    assert quote[42:76] == b"\x00\x20" + nonce
    assert quote[101:113] == bytes.fromhex("00000001000b03ff5e000020")
    pcrs = replay(data["log"])
    composite = digest(b"".join(pcrs[i] for i in range(24) if 0x5eff & (1 << i)))
    assert quote[113:] == data["pcr_digest"] == composite
    assert data["binding_digest"] == digest(
        b"Aurora/EL2/AK-Binding/v1\0" + nonce + digest(spki) + composite)
    assert len(sig) == 72 and sig[:6] == bytes.fromhex("0018000b0020") and sig[38:40] == b"\0 "
    der = utils.encode_dss_signature(int.from_bytes(sig[6:38], "big"), int.from_bytes(sig[40:], "big"))
    key.verify(der, quote, ec.ECDSA(hashes.SHA256()))

    child, sig = data["sign_pub"], data["signature"]
    assert len(child) == 88 and child != public and len(sig) == 72
    point = b"\x04" + child[22:54] + child[56:88]
    signer = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), point)
    der = utils.encode_dss_signature(int.from_bytes(sig[6:38], "big"), int.from_bytes(sig[40:], "big"))
    signer.verify(der, b"sso-oidc-token-2026", ec.ECDSA(hashes.SHA256()))


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("run without -O to enable validation")
    verify({k: bytes.fromhex(v) for k, v in json.load(sys.stdin).items()})
    print("GL2 fTPM signature, AK name, binding and boot log replay passed")
