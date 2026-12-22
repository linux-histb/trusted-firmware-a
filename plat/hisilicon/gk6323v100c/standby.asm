; SPDX-License-Identifier: BSD-3-Clause
; GK6323V100C. Interrupts stay disabled. Only the low 32 bits of a
; hardware-decoded NEC frame are meaningful. Do not handle repeat codes.
;
; MOVX addresses local RAM. The APB bridge uses four consecutive SFRs
; for each little-endian word. ADDRESS and DATA expand to four MOVs.
; XDATA 0x7000..0x7003:
;   0x7000 ready (0xa5 when armed)
;   0x7001 mode  (0 = legacy cold standby, 1 = S3 suspend-to-RAM, 2 = deep power-off)
;   0x7002 wake_sec (0 = IR-only, 1..255 = optional Timer0 wake seconds)
;   0x7003 breadcrumb (S3 stage marker; 0xe1 = WFI timeout, 0xe2 = power-off
;          timeout, 0xee = resume watchdog cold recovery)
; XDATA 0x7fec..0x7fef (AP 0xf8407fec):
;   little-endian diagnostic word (0x8051e001 = WFI timeout, matching stock
;   g_c51_code 0x4ad7..0x4aeb; 0x8051e002 = SC_POWER_STAT power-off timeout)
;
; s3stage values:
;   0 = cold standby
;   1 = S3 waiting for SRAM handoff (0xf80000bc == 0x80510001)
;   2 = S3 handoff acked, powering off main SoC core domain
;   3 = S3 core domain powered off, polling IR + optional wake timer
;   4 = S3 wake requested, powering core domain on
;   5 = S3 resume watchdog waiting for BL31 to halt 8051
;   6 = S3 recovery: clear S3 magic and power-cycle core domain
;   7 = S3 recovery wait for cold-boot BL31 (bounded fallback to WDT0)
status  equ 0x91
command equ 0x92
write0  equ 0x9a
write1  equ 0x9b
read0   equ 0xa1
read1   equ 0xa2
read2   equ 0xa3
read3   equ 0xa4
sp      equ 0x81
budget  equ 0x20
busy    equ 0x21
left    equ 0x22
outer   equ 0x23
inner   equ 0x24
matched equ 0x25
s3stage equ 0x26
seclft  equ 0x27
wfilo   equ 0x28
wfihi   equ 0x29
wdlo    equ 0x2a
wdmid   equ 0x2b
wdhi    equ 0x2c
wfimsk  equ 0x2d

        mov matched, #0
        mov s3stage, #0
        mov seclft, #0
        mov dptr, #0x7001
        movx a, @dptr
        jz restart
        mov s3stage, #1

restart:
        ; Discard interrupted transfers and any pending call frames.
        mov sp, #0x3f
        mov command, #0
        mov a, s3stage
        jz cold_dispatch
        xrl a, #7
        jz s3_wdt_jmp
        mov a, s3stage
        xrl a, #6
        jz s3_recover_jmp
        mov a, s3stage
        xrl a, #5
        jz s3_recover_jmp
        mov a, s3stage
        xrl a, #4
        jz s3_wake_jmp
        mov a, matched
        jnz s3_wake_jmp
        mov a, s3stage
        xrl a, #2
        jz s3_pwr_jmp
        mov a, s3stage
        xrl a, #1
        jnz lights
        ljmp s3_enter
s3_pwr_jmp:
        ljmp s3_pwrdown_aon
s3_wake_jmp:
        ljmp s3_wake
s3_recover_jmp:
        ljmp s3_recover
s3_wdt_jmp:
        ljmp s3_wdt_fallback
cold_dispatch:
        mov a, matched
        jz lights
        ljmp wake

lights:
        ; PL061 masked data and direction for the selected GPIO5 pins.
        if_leds
        address led_port
        data led_standby
        lcall write
        address 0xf8004400
        lcall read
        data 0
        mov a, read0
        orl a, #led_mask
        mov write0, a
        lcall write
        endif_leds

        ; Reset the previous raw receiver and preserve other AO gates.
        address 0xf8000048
        lcall read
        lcall copy_word
        mov a, read0
        orl a, #0x30
        mov write0, a
        lcall write
        mov a, write0
        anl a, #0xdf
        mov write0, a
        lcall write
        address 0xf8001000
        data 1
        lcall write
        address 0xf800101c
        mov busy, #0
wait_idle:
        lcall read
        mov a, read0
        jz setup
        djnz busy, wait_idle
        ljmp restart

setup:
        ; 24 MHz input, NEC Simple, 32 bits. Windows in 10 us units.
        address 0xf8001004
        data 0x00001f17
        lcall write
        address 0xf8001008
        data 0x033c03cc
        lcall write
        address 0xf800100c
        data 0x019e01e6
        lcall write
        address 0xf8001010
        data 0x00b4010e
        lcall write
        address 0xf8001014
        data 0x00270054
        lcall write
        address 0xf8001018
        data 0x008700cb
        lcall write
        address 0xf8001028
        data 0x0007000e
        lcall write
        ; Discard the old latch before accepting any new key.
        address 0xf8001024
        lcall read
        lcall ack
        address 0xf8001034
        data 1
        lcall write
        mov busy, #0
drain:
        lcall events
        jz ready
        address 0xf8001024
        lcall read
        lcall ack
        djnz busy, drain
        ljmp restart
ready:
        mov dptr, #0x7000
        mov a, #0xa5
        movx @dptr, a
        mov a, s3stage
        jz poll
        mov dptr, #0x7003
        mov a, #0x04
        movx @dptr, a
        mov dptr, #0x7002
        movx a, @dptr
        mov seclft, a
        jz poll
        lcall timer0_start
poll:
        lcall events
        jnz have_event
        mov a, seclft
        jz poll
        address 0xf8002010
        lcall read
        mov a, read0
        anl a, #1
        jz poll
        address 0xf800200c
        data 1
        lcall write
        djnz seclft, poll
        mov matched, #1
        ljmp s3_wake
have_event:
        xrl a, #1
        jnz discard
        address 0xf8001024
        lcall read
        ; Reject a count different from the compiled-in table size.
        ; Each record has four bytes in DATAL order and no padding.
        mov dptr, #0x7004
        movx a, @dptr
        mov left, a
        mov dptr, #0x7007
        xrl a, #key_count
        jnz reject
next:
        inc dptr
        movx a, @dptr
        cjne a, read0, skip3
        inc dptr
        movx a, @dptr
        cjne a, read1, skip2
        inc dptr
        movx a, @dptr
        cjne a, read2, skip1
        inc dptr
        movx a, @dptr
        cjne a, read3, skip0
        mov matched, #1
        lcall ack
        mov a, s3stage
        jnz s3_wake_hit
        ljmp wake
s3_wake_hit:
        ljmp s3_wake
skip3:
        inc dptr
skip2:
        inc dptr
skip1:
        inc dptr
skip0:
        djnz left, next
        sjmp reject
discard:
        address 0xf8001024
        lcall read
reject:
        lcall ack
        mov busy, #0
        ljmp drain

events:
        address 0xf800102c
        lcall read
        mov a, read2
        anl a, #0x0f
        ret
ack:
        address 0xf8001030
        data 0x0f
        lcall write
        ret

timer0_start:
        ; Always-on SP804 Timer0 at 24 MHz: 1.0 s periodic ticks.
        ; Double-write LOAD in 32-bit mode before enabling (GK6323 SP804 quirk).
        address 0xf8002008
        data 0x00000002
        lcall write
        address 0xf8002000
        data 0x016e3600
        lcall write
        lcall write
        address 0xf800200c
        data 1
        lcall write
        address 0xf8002008
        data 0x000000e2
        lcall write
        ret

timer0_stop:
        address 0xf8002008
        data 0x00000002
        lcall write
        address 0xf800200c
        data 1
        lcall write
        ret

ir_disable:
        ; Match stock g_c51_code 0x6146: stop IR and assert IR reset before
        ; powering the main SoC core domain back on.
        address 0xf8001000
        data 0
        lcall write
        address 0xf8000048
        lcall read
        lcall copy_word
        mov a, read0
        orl a, #0x20
        anl a, #0xef
        mov write0, a
        lcall write
        ret

s3_enter:
        ; Wait for the SRAM helper to publish 0x80510001 at 0xf80000bc.
s3_wait_handoff:
        address 0xf80000bc
        lcall read
        mov a, read0
        xrl a, #0x01
        jnz s3_wait_handoff
        mov a, read1
        jnz s3_wait_handoff
        mov a, read2
        xrl a, #0x51
        jnz s3_wait_handoff
        mov a, read3
        xrl a, #0x80
        jnz s3_wait_handoff
        data 0
        lcall write
        ; Advance stage before touching core-domain registers so an APB
        ; timeout cannot loop back into s3_wait_handoff.
        mov s3stage, #2
        mov dptr, #0x7003
        mov a, #0x01
        movx @dptr, a

        ; Prepare PMC and wait for all four Cortex-A55 cores to report WFI.
        address 0xf8a230bc
        lcall read
        lcall copy_word
        mov a, read1
        orl a, #0x02
        mov write1, a
        lcall write

        mov dptr, #0x7048
        movx a, @dptr
        anl a, #0xf0
        jnz s3_wfi_mask_ok
        mov a, #0xf0
s3_wfi_mask_ok:
        mov wfimsk, a
        mov wfilo, #0
        mov wfihi, #0
s3_wait_wfi:
        address 0xf50400d8
        lcall read
        mov a, read0
        anl a, wfimsk
        cjne a, wfimsk, s3_wfi_retry
        sjmp s3_pwrdown_aon
s3_wfi_retry:
        djnz wfilo, s3_wait_wfi
        djnz wfihi, s3_wait_wfi
        ljmp s3_wfi_timeout

s3_pwrdown_aon:
        ; Always-on domain only from here: switch SC_CTRL and power off core.
        address 0xf8000000
        lcall read
        lcall copy_word
        mov a, read0
        anl a, #0xfc
        mov write0, a
        lcall write

        mov dptr, #0x7003
        mov a, #0x02
        movx @dptr, a
        address 0xf8000038
        data 0x00124f80
        lcall write
        address 0xf8000008
        data 0
        lcall write

        ; Wait until SC_POWER_STAT bits 7:4 report 0x6 (core domain off).
        mov wfilo, #0
        mov wfihi, #0
s3_wait_off:
        address 0xf8000040
        lcall read
        mov a, read0
        anl a, #0xf0
        xrl a, #0x60
        jz s3_off_done
        djnz wfilo, s3_wait_off
        djnz wfihi, s3_wait_off
        ljmp s3_off_timeout

s3_off_done:
        mov s3stage, #3
        mov dptr, #0x7003
        mov a, #0x03
        movx @dptr, a
        ljmp lights

s3_wake:
        mov s3stage, #4
        lcall timer0_stop
        lcall ir_disable
        mov dptr, #0x7003
        mov a, #0x05
        movx @dptr, a
        if_leds
        address led_port
        data led_wake
        lcall write
        endif_leds
        ; Publish S3 resume magic (mode 1) or zero for cold boot (mode 2),
        ; matching stock g_c51_code 0x5415/0x542e.
        address 0xf8000080
        mov dptr, #0x7001
        movx a, @dptr
        xrl a, #2
        jz s3_wake_cold_magic
        data 0x66031013
        sjmp s3_wake_write_magic
s3_wake_cold_magic:
        data 0
s3_wake_write_magic:
        lcall write
        address 0xf8000094
        lcall read
        lcall copy_word
        mov a, read0
        anl a, #0xfd
        mov write0, a
        lcall write
        mov dptr, #0x7003
        mov a, #0x06
        movx @dptr, a
        ; Power main SoC core domain ON. BL31 warm resume or cold boot halts 8051.
        address 0xf8000008
        data 1
        lcall write

        ; Deep power-off (mode 2) enters cold boot directly into stage 7 wait.
        mov dptr, #0x7001
        movx a, @dptr
        xrl a, #2
        jnz s3_warm_watchdog
        ljmp s3_cold_boot_wait

s3_warm_watchdog:
        ; Safety watchdog: if BL31 does not halt the 8051 within 15 s (or if
        ; Timer0 fails to tick / APB times out), recover via always-on core
        ; power-cycle into a clean cold boot.
        mov s3stage, #5
        mov seclft, #15
        mov wdlo, #0
        mov wdmid, #0
        mov wdhi, #200
        lcall timer0_start
s3_watchdog:
        address 0xf8002010
        lcall read
        mov a, read0
        anl a, #1
        jnz s3_wd_tick
        djnz wdlo, s3_watchdog
        djnz wdmid, s3_watchdog
        djnz wdhi, s3_watchdog
        sjmp s3_recover
s3_wd_tick:
        address 0xf800200c
        data 1
        lcall write
        djnz seclft, s3_watchdog

s3_recover:
        ; Always-on recovery: clear S3 magic and power-cycle main SoC core
        ; domain without touching the potentially wedged core APB bus.
        mov s3stage, #6
        lcall timer0_stop
        mov dptr, #0x7003
        mov a, #0xee
        movx @dptr, a
        address 0xf8000080
        data 0
        lcall write
        address 0xf8000008
        data 0
        lcall write
        mov wfilo, #0
        mov wfihi, #0
s3_rec_wait_off:
        address 0xf8000040
        lcall read
        mov a, read0
        anl a, #0xf0
        xrl a, #0x60
        jz s3_rec_power_on
        djnz wfilo, s3_rec_wait_off
        djnz wfihi, s3_rec_wait_off
s3_rec_power_on:
        mov outer, #64
s3_rec_settle:
        mov inner, #0
s3_rec_delay:
        djnz inner, s3_rec_delay
        djnz outer, s3_rec_settle
        address 0xf8000008
        data 1
        lcall write

s3_cold_boot_wait:
        ; Give cold-boot BL31 up to 15 s to halt 8051 before WDT0 fallback.
        ; Keep a bounded software loop in case U-Boot reprograms Timer0.
        mov s3stage, #7
        mov seclft, #15
        mov wdlo, #0
        mov wdmid, #0
        mov wdhi, #200
        lcall timer0_start
s3_rec_wait_boot:
        address 0xf8002010
        lcall read
        mov a, read0
        anl a, #1
        jnz s3_rec_tick
        djnz wdlo, s3_rec_wait_boot
        djnz wdmid, s3_rec_wait_boot
        djnz wdhi, s3_rec_wait_boot
        sjmp s3_wdt_fallback
s3_rec_tick:
        address 0xf800200c
        data 1
        lcall write
        djnz seclft, s3_rec_wait_boot

s3_wdt_fallback:
        mov matched, #1
        lcall timer0_stop
        address 0xf8a22178
        lcall read
        lcall copy_word
        mov a, read0
        anl a, #0xef
        orl a, #0x01
        mov write0, a
        lcall write
        mov s3stage, #0
        ljmp wake

wake:
        ; The AP already enabled and stopped WDT0. Give reset time to
        ; propagate before retrying. Never reload it in a tight loop.
        if_leds
        address led_port
        data led_wake
        lcall write
        endif_leds
        address 0xf8a2cc00
        data 0x1acce551
        lcall write
        address 0xf8a2c000
        data 0x100
        lcall write
        address 0xf8a2c008
        data 3
        lcall write
        mov outer, #0
settle:
        mov inner, #0
delay:
        djnz inner, delay
        djnz outer, settle
        ljmp wake

s3_wfi_timeout:
        ; Match stock g_c51_code 0x4ad7..0x4aeb: publish 0x8051e001 at
        ; 0xf8407fec, clear S3 resume magic, and recover via WDT0 reset.
        mov a, #0x01
        lcall write_diag
        mov dptr, #0x7003
        mov a, #0xe1
        movx @dptr, a
        mov s3stage, #7
        mov matched, #1
        address 0xf8000080
        data 0
        lcall write
        ljmp s3_wdt_fallback

s3_off_timeout:
        ; Core domain failed to report off (SC_POWER_STAT[7:4] == 6): publish
        ; 0x8051e002 at 0xf8407fec, clear S3 magic, release power-off request,
        ; and recover via WDT0 reset instead of claiming S3 power-off succeeded.
        mov a, #0x02
        lcall write_diag
        mov dptr, #0x7003
        mov a, #0xe2
        movx @dptr, a
        mov s3stage, #7
        mov matched, #1
        address 0xf8000080
        data 0
        lcall write
        address 0xf8000008
        data 1
        lcall write
        ; Let the main core domain power rail settle before accessing WDT0 APB.
        mov outer, #64
s3_off_to_settle:
        mov inner, #0
s3_off_to_delay:
        djnz inner, s3_off_to_delay
        djnz outer, s3_off_to_settle
        ljmp s3_wdt_fallback

write_diag:
        mov dptr, #0x7fec
        movx @dptr, a
        inc dptr
        mov a, #0xe0
        movx @dptr, a
        inc dptr
        mov a, #0x51
        movx @dptr, a
        inc dptr
        mov a, #0x80
        movx @dptr, a
        ret

copy_word:
        mov a, read0
        mov 0x9a, a
        mov a, read1
        mov 0x9b, a
        mov a, read2
        mov 0x9c, a
        mov a, read3
        mov 0x9d, a
        ret
read:
        mov budget, #0
        mov command, #1
reading:
        mov a, status
        anl a, #2
        jnz done
        djnz budget, reading
        ljmp restart
write:
        mov budget, #0
        mov command, #3
writing:
        mov a, status
        anl a, #1
        jz done
        djnz budget, writing
        ljmp restart
done:
        mov command, #0
        ret
