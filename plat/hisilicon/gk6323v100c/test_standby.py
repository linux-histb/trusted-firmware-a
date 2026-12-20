# SPDX-License-Identifier: BSD-3-Clause
"""Run with python3 test_standby.py. All APB and XRAM accesses are simulated."""

import unittest
from pathlib import Path

from assemble import CM311_KEYS, assemble, board_config

SOURCE = Path(__file__).with_name("standby.asm").read_text(encoding="ascii")
SIX = tuple(((255 - i) << 24) | (i << 16) | 0x1234 for i in range(1, 7))
CUSTOM = {"HISTB_PMOC_KEYS": ",".join(map(hex, SIX))}


def simulate(env, frame, count=None, event=1):
    """Execute the assembled MCS-51 subset up to a reset request or idle."""
    config = board_config(env)
    keys, _ = config
    data = assemble(SOURCE, config)
    ram = bytearray(256)
    xram = bytearray(0x8000)
    xram[0x7004] = len(keys) if count is None else count
    for i, key in enumerate(keys):
        pos = 0x7008 + 4 * i
        xram[pos : pos + 4] = key.to_bytes(4, "little")
    apb = {0xF8004400: 0x80}
    accesses = []
    pc = dptr = acc = 0
    armed = False

    def byte():
        nonlocal pc
        pc += 1
        return data[pc - 1]

    def branch(taken):
        nonlocal pc
        delta = byte()
        if taken:
            pc += delta if delta < 128 else delta - 256

    def bridge(cmd):
        addr = int.from_bytes(ram[0x93:0x97], "little")
        accesses.append(addr)
        if cmd == 1:
            ram[0xA1:0xA5] = apb.get(addr, 0).to_bytes(4, "little")
            ram[0x91] = 2
        elif cmd == 3:
            apb[addr] = int.from_bytes(ram[0x9A:0x9E], "little")
            ram[0x91] = 0
            if addr == 0xF8001030:
                apb[0xF800102C] = 0

    for _ in range(3000):
        op = byte()
        if op == 0x75:
            addr, val = byte(), byte()
            ram[addr] = val
            if addr == 0x92 and val:
                bridge(val)
        elif op == 0x74:
            acc = byte()
        elif op == 0xE5:
            acc = ram[byte()]
        elif op == 0xF5:
            ram[byte()] = acc
        elif op == 0x90:
            dptr = byte() * 256 + byte()
        elif op == 0xA3:
            dptr += 1
        elif op == 0xE0:
            acc = xram[dptr]
        elif op == 0xF0:
            xram[dptr] = acc
            if dptr == 0x7000 and acc == 0xA5:
                armed = True
                apb[0xF800102C] = event << 16
                apb[0xF8001024] = frame
        elif op == 0x54:
            acc &= byte()
        elif op == 0x44:
            acc |= byte()
        elif op == 0x64:
            acc ^= byte()
        elif op in (0x60, 0x70, 0x80):
            branch(op == 0x80 or (acc == 0) == (op == 0x60))
        elif op == 0xB5:
            branch(acc != ram[byte()])
        elif op == 0xD5:
            addr = byte()
            ram[addr] = (ram[addr] - 1) & 255
            branch(ram[addr] != 0)
        elif op in (0x02, 0x12):
            target = byte() * 256 + byte()
            if op == 0x12:
                sp = ram[0x81]
                ram[sp + 1 : sp + 3] = pc.to_bytes(2, "little")
                ram[0x81] += 2
            pc = target
        elif op == 0x22:
            sp = ram[0x81]
            pc = int.from_bytes(ram[sp - 1 : sp + 1], "little")
            ram[0x81] -= 2
        else:
            raise AssertionError(f"unexpected opcode {op:#x} at {pc-1:#x}")
        if apb.get(0xF8A2C008) == 3:
            break
    if not armed:
        raise AssertionError("firmware never armed")
    return apb, accesses


class StandbyTests(unittest.TestCase):
    def test_legacy(self):
        for key in CM311_KEYS:
            apb, _ = simulate({}, key)
            self.assertEqual(apb[0xF8004044], 0x10)
            self.assertEqual(apb[0xF8004400], 0x91)
            self.assertEqual(apb[0xF8A2C008], 3)

    def test_retain(self):
        for env in (CUSTOM, dict(CUSTOM, HISTB_PMOC_LED_MODE="0")):
            for key in SIX:
                apb, accesses = simulate(env, key)
                self.assertFalse(any(0xF8004000 <= x < 0xF8005000 for x in accesses))
                self.assertEqual(apb[0xF8A2C008], 3)

    def test_wrong_frame(self):
        for frame in CM311_KEYS:
            self.assertNotIn(0xF8A2C008, simulate(CUSTOM, frame)[0])
        self.assertNotIn(0xF8A2C008, simulate(CUSTOM, SIX[0], count=8)[0])
        self.assertNotIn(0xF8A2C008, simulate(CUSTOM, SIX[0], event=2)[0])

    def test_led_bank(self):
        env = dict(HISTB_PMOC_LED_MODE="1", HISTB_PMOC_LED_BANK="5")
        self.assertEqual(board_config(env), board_config({}))
        env["HISTB_PMOC_LED_BANK"] = "4"
        with self.assertRaisesRegex(ValueError, "only AON GPIO bank 5"):
            board_config(env)

    def test_led_override(self):
        env = dict(CUSTOM, HISTB_PMOC_LED_MODE="1", HISTB_PMOC_LED_MASK="6",
                   HISTB_PMOC_LED_WAKE="4", HISTB_PMOC_LED_STANDBY="2")
        self.assertEqual(simulate(env, 0)[0][0xF8004018], 2)
        apb, _ = simulate(env, SIX[-1])
        self.assertEqual(apb[0xF8004018], 4)
        self.assertEqual(apb[0xF8004400], 0x86)

    def test_invalid(self):
        for keys in ("", "0", "0x1ff000000", "0xff000000,0xff000000",
                     " ".join(map(str, SIX + CM311_KEYS))):
            with self.assertRaises(ValueError):
                board_config({"HISTB_PMOC_KEYS": keys})
        for mask in ("0", "1", "256", "-1"):
            with self.assertRaises(ValueError):
                board_config({"HISTB_PMOC_LED_MASK": mask})
        with self.assertRaises(ValueError):
            board_config({"HISTB_PMOC_LED_MODE": "2"})


if __name__ == "__main__":
    unittest.main()
