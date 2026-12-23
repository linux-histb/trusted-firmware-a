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
        elif op == 0x55:
            acc &= ram[byte()]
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


def simulate_s3(
    env,
    frame=None,
    wake_sec=0,
    timer_ticks=0,
    allow_watchdog=False,
    fail_once_addr=None,
    mode=1,
    wfi_stat=0xF0,
    wfi_mask=None,
    power_stat=0x60,
    require_armed=True,
    budget=200000,
    wake_flags=0,
    cec_frames=None,
    ir_after_ticks=0,
    cec_after_ticks=0,
    stale_mailboxes=False,
    return_ram=False,
    gpio_wake=0,
    sfr_bc_wake=0,
    gpio5_mis=0,
    keyled_key=None,
):
    """Execute the 8051 firmware in S3 mode up to core power-on or WDT fallback."""
    config = board_config(env)
    keys, _ = config
    data = assemble(SOURCE, config)
    ram = bytearray(256)
    xram = bytearray(0x8000)
    xram[0x7001] = mode
    xram[0x7002] = 1 if wake_sec else 0
    xram[0x7040:0x7044] = wake_sec.to_bytes(4, "little")
    xram[0x704C:0x7050] = wake_flags.to_bytes(4, "little")
    xram[0x7050:0x7054] = gpio_wake.to_bytes(4, "little")
    if wfi_mask is not None:
        xram[0x7048] = wfi_mask
    if stale_mailboxes:
        for off in range(0x7FF0, 0x8000, 4):
            xram[off : off + 4] = (0xDEADBEEF).to_bytes(4, "little")
    xram[0x7004] = len(keys)
    for i, key in enumerate(keys):
        pos = 0x7008 + 4 * i
        xram[pos : pos + 4] = key.to_bytes(4, "little")
    apb = {
        0xF8004400: 0x80,
        0xF8000048: 0x01900020,
        0xF80000BC: 0x80510001,
        0xF8A230BC: 0x0,
        0xF8000000: 0x5,
        0xF50400D8: wfi_stat,
        0xF8000040: power_stat,
        0xF8000094: 0x02,
        0xF8A22178: 0x10,
        0xF8CE4808: 0x00010400,
    }
    writes = []
    cec_fifo = []
    cec_pending = list(cec_frames) if cec_frames else []
    pc = dptr = acc = 0
    armed = False
    ticks_left = timer_ticks
    ticks_done = 0
    ir_injected = False
    cec_injected = False

    def inject_pending():
        nonlocal ir_injected, cec_injected
        if not armed:
            return
        if frame is not None and not ir_injected and ticks_done >= ir_after_ticks:
            apb[0xF800102C] = 1 << 16
            apb[0xF8001024] = frame
            ir_injected = True
        if cec_pending and not cec_injected and ticks_done >= cec_after_ticks:
            cec_fifo.extend(cec_pending)
            apb[0xF8CE4034] = apb.get(0xF8CE4034, 0) | 0x1000
            cec_injected = True
        if sfr_bc_wake:
            ram[0xBC] |= sfr_bc_wake
        if gpio5_mis:
            apb[0xF8004418] = gpio5_mis
        if keyled_key is not None:
            apb[0xF8003008] = 1
            apb[0xF800300C] = keyled_key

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
        nonlocal ticks_left, ticks_done, fail_once_addr
        addr = int.from_bytes(ram[0x93:0x97], "little")
        if fail_once_addr is not None and addr == fail_once_addr:
            fail_once_addr = None
            ram[0x91] = 0 if cmd == 1 else 1
            return
        if cmd == 1:
            if addr == 0xF8002010 and (apb.get(0xF8002008, 0) & 0x80) and ticks_left > 0:
                apb[0xF8002010] = 1
            if addr == 0xF8CE480C:
                if cec_fifo:
                    depth = min(len(cec_fifo), 3)
                    val = (cec_fifo[0][0] & ~0x30) | (depth << 4)
                else:
                    val = 0
                ram[0xA1:0xA5] = val.to_bytes(4, "little")
            elif addr == 0xF8CE4838:
                val = cec_fifo[0][1] if cec_fifo else 0
                ram[0xA1:0xA5] = val.to_bytes(4, "little")
            else:
                ram[0xA1:0xA5] = apb.get(addr, 0).to_bytes(4, "little")
            ram[0x91] = 2
        elif cmd == 3:
            val = int.from_bytes(ram[0x9A:0x9E], "little")
            writes.append((addr, val))
            ram[0x91] = 0
            if addr == 0xF8CE4034:
                apb[addr] = apb.get(addr, 0) & ~val
            elif addr == 0xF8CE4808:
                if val & (1 << 30):
                    cec_fifo.clear()
                if (val & (1 << 29)) and cec_fifo:
                    cec_fifo.pop(0)
                apb[addr] = val & ~((1 << 30) | (1 << 29))
            else:
                apb[addr] = val
                if addr == 0xF8001030:
                    apb[0xF800102C] = 0
                elif addr == 0xF800200C:
                    if apb.get(0xF8002010, 0) & 1:
                        ticks_left = max(0, ticks_left - 1)
                        ticks_done += 1
                    apb[0xF8002010] = 0
                    inject_pending()

    for _ in range(budget):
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
                inject_pending()
        elif op == 0x54:
            acc &= byte()
        elif op == 0x55:
            acc &= ram[byte()]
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
        if not allow_watchdog and apb.get(0xF8000008) == 1:
            break
        if allow_watchdog and apb.get(0xF8A2C008) == 3:
            break
    if require_armed and not armed:
        raise AssertionError("S3 firmware never armed")
    if return_ram:
        return apb, xram, writes, ram
    return apb, xram, writes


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

    def test_s3_ir_wake(self):
        apb, xram, writes = simulate_s3({}, frame=CM311_KEYS[0])
        self.assertEqual(apb[0xF80000BC], 0)
        self.assertEqual(apb[0xF8A230BC], 0x200)
        self.assertEqual(apb[0xF8000000], 0x4)
        self.assertEqual(apb[0xF8000038], 0x00124F80)
        self.assertEqual(apb[0xF8000080], 0x66031013)
        self.assertEqual(apb[0xF8000094], 0x0)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(apb[0xF8001000], 0)
        self.assertEqual(apb[0xF8000048] & 0x30, 0x20)
        self.assertEqual(xram[0x7003], 0x06)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[0])
        self.assertEqual(int.from_bytes(xram[0x7FF4:0x7FF8], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)
        self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 0)
        self.assertNotIn(0xF8A2C008, apb)
        self.assertIn((0xF8000008, 0), writes)
        self.assertIn((0xF8000008, 1), writes)
        self.assertLess(writes.index((0xF8001000, 0)), writes.index((0xF8000008, 1)))
        self.assertFalse(any(0xF8CE0000 <= a < 0xF8CF0000 for a, _ in writes))

    def test_s3_timer_wake(self):
        apb, xram, _ = simulate_s3({}, frame=None, wake_sec=3, timer_ticks=3)
        self.assertEqual(apb[0xF8000080], 0x66031013)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(xram[0x7003], 0x06)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF4:0x7FF8], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 2)
        self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 3)

    def test_s3_timer_wake_over_255_and_carry_borrow(self):
        """Full 32-bit countdown exceeds 255 s and handles byte0<->byte1 borrow/carry."""
        apb, xram, _ = simulate_s3(
            {}, frame=None, wake_sec=260, timer_ticks=260, budget=500000
        )
        self.assertEqual(apb[0xF8000080], 0x66031013)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF4:0x7FF8], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 2)
        self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 260)

    def test_s3_timer_32bit_multibyte_borrow(self):
        """Multi-byte borrow across bytes 0->1->2->3 in dec_sec."""
        for start, expected in (
            (0x00010001, 0x0000FFFF),
            (0x01000001, 0x00FFFFFF),
            (0x10000000, 0x0FFFFFFE),
        ):
            with self.subTest(start=hex(start)):
                apb, xram, _, ram = simulate_s3(
                    {},
                    frame=CM311_KEYS[1],
                    wake_sec=start,
                    timer_ticks=2,
                    ir_after_ticks=2,
                    return_ram=True,
                )
                self.assertEqual(apb[0xF8000008], 1)
                self.assertEqual(int.from_bytes(ram[0x2E:0x32], "little"), expected)
                self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[1])
                self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)
                self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 2)

    def test_s3_ir_wake_elapsed_seconds_and_stale_mailbox_clear(self):
        """Elapsed standby seconds increment without a wake alarm and stale mailboxes clear."""
        apb, xram, _ = simulate_s3(
            {},
            frame=CM311_KEYS[2],
            wake_sec=0,
            timer_ticks=5,
            ir_after_ticks=5,
            stale_mailboxes=True,
        )
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[2])
        self.assertEqual(int.from_bytes(xram[0x7FF4:0x7FF8], "little"), 0)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)
        self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 5)

    def test_s3_hdmi_cec_wake_opcodes(self):
        """HDMI CEC standby wake matches vendor opcodes in S3 and deep-off modes."""
        cases = (
            ("image_view_on", 0x0400, 0x00000004),
            ("text_view_on", 0x0400, 0x0000000D),
            ("ucp_power", 0x0401, 0x00004044),
            ("ucp_power_on", 0x0401, 0x00006D44),
        )
        for mode in (1, 2):
            for name, status, word0 in cases:
                with self.subTest(mode=mode, name=name):
                    apb, xram, writes = simulate_s3(
                        {},
                        frame=None,
                        mode=mode,
                        wake_flags=1,
                        timer_ticks=4,
                        cec_after_ticks=4,
                        cec_frames=[(status, word0)],
                    )
                    self.assertEqual(apb[0xF8000008], 1)
                    self.assertEqual(
                        apb[0xF8000080], 0x66031013 if mode == 1 else 0
                    )
                    self.assertIn((0xF8CE4824, 0x00000010), writes)
                    self.assertIn((0xF8CE4030, 0x00001000), writes)
                    self.assertIn((0xF8CE4824, 0x00000000), writes)
                    self.assertIn((0xF8CE4030, 0x00000000), writes)
                    self.assertEqual(apb[0xF8CE4824], 0)
                    self.assertEqual(apb[0xF8CE4030], 0)
                    # HDMI AON clocks gated off and resets re-asserted on cec_disable.
                    self.assertEqual(apb[0xF8000048] & 0x01F80000, 0x01900000)
                    self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), 0)
                    self.assertEqual(int.from_bytes(xram[0x7FF4:0x7FF8], "little"), 0)
                    self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 3)
                    self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 4)

    def test_s3_hdmi_cec_ignores_non_wake_and_error_frames(self):
        """Non-wake, malformed, and error CEC frames are drained without false wakeup."""
        frames = [
            (0x0480, 0x00000004),  # RX_ERROR set on Image View On -> ignore
            (0x0400, 0x00004044),  # RX_COUNT=0 malformed UCP with stale 0x40 -> ignore
            (0x0401, 0x00004144),  # UCP Volume Up (0x41) -> ignore
        ]
        # Verify those 3 alone do NOT wake: wait for Timer0 wake after 2 ticks.
        apb, xram, _ = simulate_s3(
            {},
            frame=None,
            wake_sec=2,
            timer_ticks=2,
            wake_flags=1,
            cec_frames=frames,
        )
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 2)
        self.assertEqual(int.from_bytes(xram[0x7FFC:0x8000], "little"), 2)

        # Now queue 2 non-wake frames followed by Image View On in the 3-deep FIFO.
        apb, xram, _ = simulate_s3(
            {},
            frame=None,
            wake_flags=1,
            cec_frames=[
                (0x0400, 0x0000008F),  # Give Device Power Status -> ignore
                (0x0400, 0x00000036),  # Standby -> ignore
                (0x0400, 0x00000004),  # Image View On -> wake
            ],
        )
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 3)

    def test_s3_hdmi_cec_apb_timeout_degrades_safely(self):
        """An APB timeout on HDMI CEC disables CEC cleanly without breaking IR wake."""
        apb, xram, _ = simulate_s3(
            {},
            frame=CM311_KEYS[0],
            wake_flags=1,
            fail_once_addr=0xF8CE4034,
        )
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[0])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)

    def test_s3_resume_watchdog_fallback(self):
        apb, xram, writes = simulate_s3(
            {}, frame=CM311_KEYS[0], timer_ticks=30, allow_watchdog=True
        )
        self.assertEqual(xram[0x7003], 0xEE)
        self.assertEqual(apb[0xF8000080], 0)
        self.assertEqual(apb[0xF8A22178], 0x01)
        self.assertEqual(apb[0xF8A2C008], 3)
        # Verify Timer0 LOAD double-write, Always-On core power-cycle, and WDT0 fallback.
        load_writes = [w for w in writes if w == (0xF8002000, 0x016E3600)]
        self.assertGreaterEqual(len(load_writes), 2)
        pwr_seq = [v for a, v in writes if a == 0xF8000008]
        self.assertEqual(pwr_seq, [0, 1, 0, 1])
        self.assertIn((0xF8000080, 0x66031013), writes)
        self.assertIn((0xF8000080, 0), writes)

    def test_s3_watchdog_apb_timeout_recovers(self):
        apb, xram, writes = simulate_s3(
            {}, frame=CM311_KEYS[0], timer_ticks=15, allow_watchdog=True,
            fail_once_addr=0xF8002010,
        )
        self.assertEqual(xram[0x7003], 0xEE)
        self.assertEqual(apb[0xF8000080], 0)
        pwr_seq = [v for a, v in writes if a == 0xF8000008]
        self.assertEqual(pwr_seq, [0, 1, 0, 1])
        self.assertEqual(apb[0xF8A2C008], 3)

    def test_s3_post_handoff_apb_timeout_no_deadlock(self):
        apb, xram, _ = simulate_s3(
            {}, frame=CM311_KEYS[0], fail_once_addr=0xF50400D8
        )
        self.assertEqual(apb[0xF8000080], 0x66031013)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(xram[0x7003], 0x06)

    def test_s3_stage7_wdt_apb_timeout_preserves_gate(self):
        apb, xram, _ = simulate_s3(
            {}, frame=CM311_KEYS[0], timer_ticks=30, allow_watchdog=True,
            fail_once_addr=0xF8A22178,
        )
        self.assertEqual(xram[0x7003], 0xEE)
        self.assertEqual(apb[0xF8A22178], 0x01)
        self.assertEqual(apb[0xF8A2C008], 3)

    def test_deep_off_ir_wake(self):
        apb, xram, writes = simulate_s3({}, frame=CM311_KEYS[0], mode=2)
        self.assertEqual(apb[0xF80000BC], 0)
        self.assertEqual(apb[0xF8A230BC], 0x200)
        self.assertEqual(apb[0xF8000000], 0x4)
        self.assertEqual(apb[0xF8000038], 0x00124F80)
        self.assertEqual(apb[0xF8000080], 0)
        self.assertEqual(apb[0xF8000094], 0)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(apb[0xF8001000], 0)
        self.assertEqual(apb[0xF8000048] & 0x30, 0x20)
        self.assertEqual(xram[0x7003], 0x06)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[0])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)
        self.assertNotIn(0xF8A2C008, apb)
        self.assertEqual([v for a, v in writes if a == 0xF8000008], [0, 1])
        self.assertLess(writes.index((0xF8001000, 0)), writes.index((0xF8000008, 1)))

    def test_deep_off_cold_boot_watchdog_fallback(self):
        apb, xram, writes = simulate_s3(
            {}, frame=CM311_KEYS[0], timer_ticks=15, allow_watchdog=True, mode=2
        )
        self.assertEqual(apb[0xF8000080], 0)
        self.assertEqual(apb[0xF8A22178], 0x01)
        self.assertEqual(apb[0xF8A2C008], 3)
        self.assertEqual([v for a, v in writes if a == 0xF8000008], [0, 1])
        self.assertEqual(xram[0x7003], 0x06)

    def test_deep_off_retain_leds(self):
        env = dict(CUSTOM, HISTB_PMOC_LED_MODE="0")
        apb, xram, writes = simulate_s3(env, frame=SIX[0], mode=2)
        self.assertEqual(apb[0xF8000080], 0)
        self.assertEqual(apb[0xF8000008], 1)
        self.assertEqual(xram[0x7003], 0x06)
        self.assertFalse(any(0xF8004000 <= a < 0xF8005000 for a, _ in writes))

    def test_s3_wfi_timeout_wdt_recovery(self):
        for mode in (1, 2):
            with self.subTest(mode=mode):
                apb, xram, writes = simulate_s3(
                    {},
                    allow_watchdog=True,
                    mode=mode,
                    wfi_stat=0x70,
                    require_armed=False,
                    budget=2000000,
                )
                self.assertEqual(
                    int.from_bytes(xram[0x7FEC:0x7FF0], "little"), 0x8051E001
                )
                self.assertEqual(xram[0x7003], 0xE1)
                self.assertNotEqual(xram[0x7000], 0xA5)
                self.assertNotIn((0xF8000008, 0), writes)
                self.assertEqual(apb[0xF8000080], 0)
                self.assertEqual(apb[0xF8A22178], 0x01)
                self.assertEqual(apb[0xF8A2CC00], 0x1ACCE551)
                self.assertEqual(apb[0xF8A2C000], 0x100)
                self.assertEqual(apb[0xF8A2C008], 3)

    def test_s3_power_stat_timeout_wdt_recovery(self):
        for mode in (1, 2):
            with self.subTest(mode=mode):
                apb, xram, writes = simulate_s3(
                    {},
                    allow_watchdog=True,
                    mode=mode,
                    power_stat=0x20,
                    require_armed=False,
                    budget=2000000,
                )
                self.assertEqual(
                    int.from_bytes(xram[0x7FEC:0x7FF0], "little"), 0x8051E002
                )
                self.assertEqual(xram[0x7003], 0xE2)
                self.assertNotEqual(xram[0x7000], 0xA5)
                self.assertEqual(apb[0xF8000080], 0)
                self.assertEqual(
                    [v for a, v in writes if a == 0xF8000008], [0, 1]
                )
                self.assertLess(
                    writes.index((0xF8000080, 0)),
                    writes.index((0xF8000008, 1)),
                )
                self.assertEqual(apb[0xF8A22178], 0x01)
                self.assertEqual(apb[0xF8A2CC00], 0x1ACCE551)
                self.assertEqual(apb[0xF8A2C000], 0x100)
                self.assertEqual(apb[0xF8A2C008], 3)

    def test_s3_custom_wfi_mask_offlined_peers(self):
        """Offlined/reset peer cores excluded via XDATA 0x7048 do not false-timeout."""
        keys, _ = board_config({})
        for mode in (1, 2):
            with self.subTest(mode=mode):
                apb, xram, _ = simulate_s3(
                    {}, frame=keys[0], mode=mode, wfi_stat=0x10, wfi_mask=0x10
                )
                self.assertEqual(xram[0x7003], 0x06)
                self.assertEqual(apb[0xF8000008], 1)
                self.assertEqual(
                    apb[0xF8000080], 0x66031013 if mode == 1 else 0
                )
                self.assertEqual(int.from_bytes(xram[0x7FEC:0x7FF0], "little"), 0)

    def test_s3_wfi_timeout_wdt_apb_retry(self):
        apb, xram, _ = simulate_s3(
            {},
            allow_watchdog=True,
            wfi_stat=0x70,
            fail_once_addr=0xF8A2C008,
            require_armed=False,
            budget=2000000,
        )
        self.assertEqual(
            int.from_bytes(xram[0x7FEC:0x7FF0], "little"), 0x8051E001
        )
        self.assertEqual(xram[0x7003], 0xE1)
        self.assertNotEqual(xram[0x7000], 0xA5)
        self.assertEqual(apb[0xF8A2C008], 3)



    def test_s3_eth_wol_keeps_core_on_and_pulses_on_wake(self):
        """S3 ETH WoL keeps main core power ON during standby, then pulses OFF->ON on wake."""
        apb, xram, writes, ram = simulate_s3(
            {},
            mode=1,
            wake_flags=0x02,
            sfr_bc_wake=0x10,
            return_ram=True,
        )
        # Verify IRQ router armed with 0xb2=0xff, 0xb5=0x10 during standby and disarmed on wake
        self.assertEqual(ram[0xB2], 0xFF)
        self.assertEqual(ram[0xB5], 0x00)
        # Core power writes MUST happen AFTER magic=0x66031013 (pulse OFF=0 then ON=1)
        pwr_writes = [(i, a, v) for i, (a, v) in enumerate(writes) if a in (0xF8000080, 0xF8000008)]
        self.assertEqual([(a, v) for _, a, v in pwr_writes], [
            (0xF8000080, 0x66031013),
            (0xF8000008, 0),
            (0xF8000008, 1),
        ])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 4)

    def test_s3_usb_wake_keeps_core_on_and_pulses_on_wake(self):
        """S3 USB wake keeps main core power ON during standby, then pulses OFF->ON on wake."""
        apb, xram, writes, ram = simulate_s3(
            {},
            mode=1,
            wake_flags=0x04,
            sfr_bc_wake=0x01,
            return_ram=True,
        )
        self.assertEqual(ram[0xB2], 0xFF)
        self.assertEqual(ram[0xB5], 0x00)
        pwr_writes = [(a, v) for a, v in writes if a in (0xF8000080, 0xF8000008)]
        self.assertEqual(pwr_writes, [
            (0xF8000080, 0x66031013),
            (0xF8000008, 0),
            (0xF8000008, 1),
        ])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 5)

    def test_s3_eth_wol_ir_override_pulses_core_off_on(self):
        """IR wake while ETH WoL kept core ON still pulses core OFF->ON for clean S3 resume."""
        apb, xram, writes = simulate_s3(
            {},
            frame=CM311_KEYS[0],
            mode=1,
            wake_flags=0x02,
            sfr_bc_wake=0,
        )
        pwr_writes = [(a, v) for a, v in writes if a in (0xF8000080, 0xF8000008)]
        self.assertEqual(pwr_writes, [
            (0xF8000080, 0x66031013),
            (0xF8000008, 0),
            (0xF8000008, 1),
        ])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 1)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), CM311_KEYS[0])

    def test_s3_gpio5_wake_programs_pl061_and_reports_pin(self):
        """GPIO5 Always-On wake cuts core power normally, configures PL061, and reports matched pin."""
        # Pin bit 2 (mask 0x04), active-high (pol 0x04), edge-triggered (lvl 0x00)
        gpio_cfg = 0x00000404
        apb, xram, writes = simulate_s3(
            {},
            mode=1,
            wake_flags=0x08,
            gpio_wake=gpio_cfg,
            gpio5_mis=0x04,
        )
        # Core power OFF happened BEFORE magic=0x66031013, then ON=1
        pwr_writes = [(a, v) for a, v in writes if a in (0xF8000080, 0xF8000008)]
        self.assertEqual(pwr_writes, [
            (0xF8000008, 0),
            (0xF8000080, 0x66031013),
            (0xF8000008, 1),
        ])
        # PL061 IE was enabled during standby and cleared on wake
        self.assertEqual(apb[0xF8004410] & 0x04, 0)
        self.assertEqual(apb[0xF800440C] & 0x04, 0x04)
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 6)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), 0x04)

    def test_s3_keyled_wake_reports_key(self):
        """KeyLED Always-On wake cuts core power, acks status, and reports latched key word."""
        apb, xram, writes = simulate_s3(
            {},
            mode=1,
            wake_flags=0x10,
            keyled_key=0x00000020,
        )
        pwr_writes = [(a, v) for a, v in writes if a in (0xF8000080, 0xF8000008)]
        self.assertEqual(pwr_writes, [
            (0xF8000008, 0),
            (0xF8000080, 0x66031013),
            (0xF8000008, 1),
        ])
        self.assertEqual(int.from_bytes(xram[0x7FF8:0x7FFC], "little"), 7)
        self.assertEqual(int.from_bytes(xram[0x7FF0:0x7FF4], "little"), 0x20)

    def test_deep_off_ignores_eth_usb_keepcore(self):
        """Mode 2 (deep power-off) always cuts core power even if ETH/USB bits are set."""
        apb, xram, writes = simulate_s3(
            {},
            frame=CM311_KEYS[0],
            mode=2,
            wake_flags=0x06,
        )
        pwr_writes = [(a, v) for a, v in writes if a in (0xF8000080, 0xF8000008)]
        self.assertEqual(pwr_writes, [
            (0xF8000008, 0),
            (0xF8000080, 0),
            (0xF8000008, 1),
        ])

if __name__ == "__main__":
    unittest.main()
