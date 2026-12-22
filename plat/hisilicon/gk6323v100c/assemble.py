#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Two-pass assembler for the MCS-51 instructions used by standby.asm."""

import os
import re
import sys
from pathlib import Path

# Operand codes: byte, wide (big endian), relative to the next instruction.
# Keep this a closed instruction set. In particular never eval source text.
OPS = {
    "mov dptr,#w": 0x90,
    "mov a,#b": 0x74,
    "mov a,b": 0xE5,
    "mov b,a": 0xF5,
    "mov b,#b": 0x75,
    "movx a,@dptr": 0xE0,
    "movx @dptr,a": 0xF0,
    "inc dptr": 0xA3,
    "anl a,#b": 0x54,
    "anl a,b": 0x55,
    "orl a,#b": 0x44,
    "xrl a,#b": 0x64,
    "cjne a,b,r": 0xB5,
    "djnz b,r": 0xD5,
    "jz r": 0x60,
    "jnz r": 0x70,
    "sjmp r": 0x80,
    "ljmp w": 0x02,
    "lcall w": 0x12,
    "ret": 0x22,
}
NAME = r"[a-z_]\w*"
VALUE = rf"({NAME}|0x[0-9a-f]+|[0-9]+)"


def instruction(line, pc, symbols, labels):
    """Encode one instruction, resolving forward branches on the second pass."""
    op, _, args = line.partition(" ")
    # Expand a 32-bit bridge address or value into four MOV direct,#imm.
    if op in ("address", "data"):
        base = 0x93 if op == "address" else 0x9A
        value = symbols[args] if args in symbols else int(args, 0)
        word = value.to_bytes(4, "little")
        return b"".join(bytes((0x75, base + i, v)) for i, v in enumerate(word))

    for pattern, opcode in OPS.items():
        match = re.fullmatch(re.sub(r"\b[bwr]\b", lambda _: VALUE, pattern), line)
        if not match:
            continue
        out = bytearray([opcode])
        for kind, token in zip(re.findall(r"\b[bwr]\b", pattern), match.groups()):
            if kind == "r" or op in ("ljmp", "lcall"):
                value = labels[token] if labels is not None else 0
                if kind == "r":
                    delta = value - (pc + len(out) + 1) if labels is not None else 0
                    out.extend(delta.to_bytes(1, "big", signed=True))
                    continue
            else:
                value = symbols[token] if token in symbols else int(token, 0)
            out.extend(value.to_bytes(2 if kind == "w" else 1, "big"))
        return bytes(out)
    raise ValueError("unsupported instruction")


# CM311-5 legacy defaults, in IR_DATAL order with command complement.
CM311_KEYS = (
    0x23DCFF00, 0xA857FF00, 0xA8579F00, 0x23DCDD22,
    0xE7181420, 0x23DC4CB3, 0x23DC4DB2, 0x23DC1608,
)


def board_config(env):
    """A key override opts out of CM311 LED wiring unless explicitly enabled."""
    keys = CM311_KEYS
    if "HISTB_PMOC_KEYS" in env:
        raw = env["HISTB_PMOC_KEYS"].strip()
        keys = tuple(int(v, 0) for v in re.split(r"\s*,\s*|\s+", raw))
    if not 1 <= len(keys) <= 8 or len(set(keys)) != len(keys):
        raise ValueError("expected one to eight distinct NEC power keys")
    for key in keys:
        if not 0 <= key <= 0xFFFFFFFF or (key >> 24) ^ ((key >> 16) & 255) != 255:
            raise ValueError("invalid 32-bit NEC word or command complement")
    mode = env.get("HISTB_PMOC_LED_MODE", "0" if "HISTB_PMOC_KEYS" in env else "1")
    if mode == "0":
        return keys, {}
    if mode != "1":
        raise ValueError("HISTB_PMOC_LED_MODE must be 0 or 1")
    bank = int(env.get("HISTB_PMOC_LED_BANK", "5"), 0)
    if bank != 5:
        raise ValueError("GK6323 standby LED control supports only AON GPIO bank 5")
    mask = int(env.get("HISTB_PMOC_LED_MASK", "0x11"), 0)
    standby = int(env.get("HISTB_PMOC_LED_STANDBY", "0x01"), 0)
    wake = int(env.get("HISTB_PMOC_LED_WAKE", "0x10"), 0)
    if not 1 <= mask <= 255 or (standby | wake) & ~mask:
        raise ValueError("LED states must fit the nonzero GPIO5 byte mask")
    return keys, dict(led_port=0xF8004000 + 4 * mask, led_mask=mask,
                      led_standby=standby, led_wake=wake)


def assemble(source, config=None):
    """Reject unknown operands, duplicate names and crossing into parameter RAM."""
    keys, leds = board_config({}) if config is None else config
    symbols, labels = dict(leds, key_count=len(keys)), {}
    # Strip both masked writes and the GPIO5 direction change in retain mode.
    source = re.sub(r"(?ms)^ *if_leds *\n(.*?)^ *endif_leds *$",
                    r"\1" if leds else "", source)
    for resolve in (False, True):
        code = bytearray()
        for number, raw in enumerate(source.splitlines(), 1):
            line = " ".join(raw.partition(";")[0].lower().split())
            line = re.sub(r" *, *", ",", line)
            if not line:
                continue
            try:
                if line.endswith(":") or " equ " in line:
                    if resolve:
                        continue
                    name, _, value = line.rstrip(":").partition(" equ ")
                    if (
                        not re.fullmatch(NAME, name)
                        or name in symbols
                        or name in labels
                    ):
                        raise ValueError("bad or duplicate name")
                    if line.endswith(":"):
                        labels[name] = len(code)
                    else:
                        symbols[name] = int(value, 0)
                    continue
                code.extend(
                    instruction(line, len(code), symbols, labels if resolve else None)
                )
            except (ValueError, OverflowError, KeyError) as error:
                raise ValueError(f"line {number}: {line}: {error}") from error
    if (
        not code
        or len(code) > 0x7000
        or any(pos >= len(code) for pos in labels.values())
    ):
        raise ValueError("invalid code extent")
    return bytes(code)


def board_include(source, env):
    config = board_config(env)
    keys, _ = config
    binary = assemble(source, config)
    # The AP has a word port to code RAM. Zero-pad only the last word.
    words = [
        int.from_bytes(binary[i : i + 4], "little") for i in range(0, len(binary), 4)
    ]
    return (
        "static const uint32_t standby_code[] = {\n"
        + "".join(f"0x{x:08x}U,\n" for x in words)
        + "};\nstatic const uint32_t power_keys[] = {\n"
        + "".join(f"0x{x:08x}U,\n" for x in keys)
        + "};\n"
    )


if __name__ == "__main__":
    result = board_include(Path(sys.argv[1]).read_text(encoding="ascii"), os.environ)
    output = Path(sys.argv[2])
    if not output.exists() or output.read_text(encoding="ascii") != result:
        output.write_text(result, encoding="ascii")
