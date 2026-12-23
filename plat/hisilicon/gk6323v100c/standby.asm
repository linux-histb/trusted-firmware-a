; SPDX-License-Identifier: BSD-3-Clause
; GK6323V100C. Interrupts stay disabled. Only the low 32 bits of a
; hardware-decoded NEC frame are meaningful. Do not handle repeat codes.
;
; MOVX addresses local RAM. The APB bridge uses four consecutive SFRs
; for each little-endian word. ADDRESS and DATA expand to four MOVs.
; XDATA 0x7000..0x704f (AP 0xf8407000..0xf840704f):
;   0x7000 ready (0xa5 when armed)
;   0x7001 mode  (0 = legacy cold standby, 1 = S3 suspend-to-RAM, 2 = deep power-off)
;   0x7002 timer_active mirror flag (0 = IR/CEC-only, 1 = 32-bit wake_sec armed)
;   0x7003 breadcrumb (S3 stage marker; 0xe1 = WFI timeout, 0xe2 = power-off
;          timeout, 0xee = resume watchdog cold recovery)
;   0x7004 count (1..8 NEC wake keys)
;   0x7008..0x7027 power_keys (up to 8 little-endian 32-bit NEC IR frames)
;   0x7040..0x7043 wake_sec (full 32-bit little-endian Timer0 countdown seconds)
;   0x7044..0x7047 trace (BL31 S3 trace marker)
;   0x7048..0x704b wfi_mask (bits 7:4 = CPU3..CPU0 WFI mask; default 0xf0)
;   0x704c..0x704f wake_flags (bit 0 = HDMI AON CEC, bit 1 = ETH WoL [S3],
;                  bit 2 = USB [S3], bit 3 = GPIO5 AON, bit 4 = KeyLED AON)
;   0x7050..0x7053 gpio_wake  (byte 0 = GPIO5 pin mask, byte 1 = active-high
;                  mask, byte 2 = level-sense mask, byte 3 = reserved)
; XDATA 0x7fec..0x7fff (AP 0xf8407fec..0xf8407fff):
;   0x7fec..0x7fef diag (0x8051e001 = WFI timeout, matching stock g_c51_code
;                  0x4ad7..0x4aeb; 0x8051e002 = SC_POWER_STAT power-off timeout)
;   0x7ff0..0x7ff3 wake_key_lo (matched IR frame, GPIO5 pin mask, or KeyLED code)
;   0x7ff4..0x7ff7 wake_key_hi (0)
;   0x7ff8..0x7ffb wake_reason (0 = none, 1 = IR, 2 = Timer, 3 = HDMI_CEC,
;                  4 = ETH_WoL, 5 = USB, 6 = GPIO5, 7 = KeyLED)
;   0x7ffc..0x7fff standby_sec (32-bit LE elapsed standby seconds)
;
; s3stage values:
;   0 = cold standby
;   1 = S3 waiting for SRAM handoff (0xf80000bc == 0x80510001)
;   2 = S3 handoff acked, powering off main SoC core domain
;   3 = S3 core domain powered off, polling IR + optional CEC + 32-bit Timer0
;   4 = S3 wake requested, powering core domain on
;   5 = S3 resume watchdog waiting for BL31 to halt 8051
;   6 = S3 recovery: clear S3 magic and power-cycle core domain
;   7 = S3 recovery wait for cold-boot BL31 (bounded fallback to WDT0)
status  equ 0x91
command equ 0x92
write0  equ 0x9a
write1  equ 0x9b
write2  equ 0x9c
write3  equ 0x9d
read0   equ 0xa1
read1   equ 0xa2
read2   equ 0xa3
read3   equ 0xa4
sp      equ 0x81
irqpol  equ 0xb2
irqen2  equ 0xb5
irqst2  equ 0xbc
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
sec0    equ 0x2e
sec1    equ 0x2f
sec2    equ 0x30
sec3    equ 0x31
timact  equ 0x32
elap0   equ 0x33
elap1   equ 0x34
elap2   equ 0x35
elap3   equ 0x36
cecen   equ 0x37
wakersn equ 0x38
wakek0  equ 0x39
wakek1  equ 0x3a
wakek2  equ 0x3b
wakek3  equ 0x3c
tmp     equ 0x3d
tmp2    equ 0x3e
s3armed equ 0x3f
coreoff equ 0x40
ethusb  equ 0x41
gpiomsk equ 0x42
gpiopol equ 0x43
gpiolvl equ 0x44
keyen   equ 0x45

        mov matched, #0
        mov s3stage, #0
        mov seclft, #0
        mov sec0, #0
        mov sec1, #0
        mov sec2, #0
        mov sec3, #0
        mov timact, #0
        mov elap0, #0
        mov elap1, #0
        mov elap2, #0
        mov elap3, #0
        mov cecen, #0
        mov wakersn, #0
        mov wakek0, #0
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov s3armed, #0
        mov coreoff, #1
        mov ethusb, #0
        mov gpiomsk, #0
        mov gpiopol, #0
        mov gpiolvl, #0
        mov keyen, #0
        mov sp, #0x47
        lcall publish_wake_info
        mov dptr, #0x7001
        movx a, @dptr
        jz restart
        mov s3stage, #1

restart:
        ; Discard interrupted transfers and any pending call frames.
        mov sp, #0x47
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
        mov a, s3stage
        jz ready_arm
        mov a, s3armed
        jnz ready_rearm
        mov s3armed, #1
        ; Load full 32-bit little-endian wake_sec from XDATA 0x7040..0x7043.
        mov dptr, #0x7040
        movx a, @dptr
        mov sec0, a
        inc dptr
        movx a, @dptr
        mov sec1, a
        inc dptr
        movx a, @dptr
        mov sec2, a
        inc dptr
        movx a, @dptr
        mov sec3, a
        mov timact, #0
        mov a, sec0
        jnz ready_has_timer
        mov a, sec1
        jnz ready_has_timer
        mov a, sec2
        jnz ready_has_timer
        mov a, sec3
        jz ready_check_cec
ready_has_timer:
        mov timact, #1
ready_check_cec:
        ; Decode MCU_WAKE_FLAGS (0x704c): CEC[0], ETH[1], USB[2], GPIO5[3], KeyLED[4].
        mov dptr, #0x704c
        movx a, @dptr
        mov tmp, a
        anl a, #1
        mov cecen, a
        mov a, tmp
        anl a, #0x10
        mov keyen, a
        mov gpiomsk, #0
        mov a, tmp
        anl a, #0x08
        jz ready_no_gpio
        mov dptr, #0x7050
        movx a, @dptr
        mov gpiomsk, a
        inc dptr
        movx a, @dptr
        mov gpiopol, a
        inc dptr
        movx a, @dptr
        mov gpiolvl, a
ready_no_gpio:
        lcall timer0_start
ready_rearm:
        lcall cec_init
        lcall gpio_wake_init
        mov dptr, #0x7003
        mov a, #0x04
        movx @dptr, a
ready_arm:
        mov dptr, #0x7000
        mov a, #0xa5
        movx @dptr, a
poll:
        lcall events
        jz poll_no_ir
        ljmp have_event
poll_no_ir:
        mov a, s3stage
        jz poll
        lcall cec_poll
        jz poll_no_cec
        ljmp poll_cec_wake
poll_no_cec:
        mov a, ethusb
        jz poll_check_gpio
        anl a, #0x02
        jz poll_check_usb
        mov a, irqst2
        anl a, #0x10
        jz poll_check_usb
        ljmp poll_eth_wake
poll_check_usb:
        mov a, ethusb
        anl a, #0x04
        jz poll_check_gpio
        mov a, irqst2
        anl a, #0x01
        jz poll_check_gpio
        ljmp poll_usb_wake
poll_check_gpio:
        lcall gpio_wake_poll
        jz poll_no_gpio
        ljmp poll_gpio_wake
poll_no_gpio:
        lcall keyled_wake_poll
        jz poll_no_keyled
        ljmp poll_keyled_wake
poll_no_keyled:
        address 0xf8002010
        lcall read
        mov a, read0
        anl a, #1
        jz poll_again
        address 0xf800200c
        data 1
        lcall write
        lcall inc_elap
        lcall publish_standby_sec
        mov a, timact
        jz poll_again
        lcall dec_sec
        jnz poll_timer_wake
poll_again:
        ljmp poll
poll_timer_wake:
        mov wakek0, #0
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov wakersn, #2
        mov matched, #1
        ljmp s3_wake
poll_cec_wake:
        mov wakek0, #0
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov wakersn, #3
        mov matched, #1
        ljmp s3_wake
poll_eth_wake:
        mov wakek0, #0
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov wakersn, #4
        mov matched, #1
        ljmp s3_wake
poll_usb_wake:
        mov wakek0, #0
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov wakersn, #5
        mov matched, #1
        ljmp s3_wake
poll_gpio_wake:
        mov wakek0, a
        mov wakek1, #0
        mov wakek2, #0
        mov wakek3, #0
        mov wakersn, #6
        mov matched, #1
        ljmp s3_wake
poll_keyled_wake:
        mov a, read0
        mov wakek0, a
        mov a, read1
        mov wakek1, a
        mov a, read2
        mov wakek2, a
        mov a, read3
        mov wakek3, a
        mov wakersn, #7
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
        mov a, read0
        mov wakek0, a
        mov a, read1
        mov wakek1, a
        mov a, read2
        mov wakek2, a
        mov a, read3
        mov wakek3, a
        mov wakersn, #1
        mov matched, #1
        lcall ack
        mov a, s3stage
        jnz s3_wake_hit
        lcall publish_wake_info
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

inc_a:
        ; Return (A + 1) & 0xff using only the closed assembler opcode subset.
        xrl a, #0xff
        mov tmp, a
        djnz tmp, inc_a_done
inc_a_done:
        mov a, tmp
        xrl a, #0xff
        ret

inc_elap:
        ; Increment 32-bit little-endian elapsed standby seconds (elap0..elap3).
        mov a, elap0
        lcall inc_a
        mov elap0, a
        jnz inc_elap_done
        mov a, elap1
        lcall inc_a
        mov elap1, a
        jnz inc_elap_done
        mov a, elap2
        lcall inc_a
        mov elap2, a
        jnz inc_elap_done
        mov a, elap3
        lcall inc_a
        mov elap3, a
inc_elap_done:
        ret

dec_sec:
        ; Decrement nonzero 32-bit little-endian countdown (sec0..sec3).
        ; Return A = 1 when the counter reaches 0, A = 0 otherwise.
        mov a, sec0
        jnz dec_b0
        mov sec0, #0xff
        mov a, sec1
        jnz dec_b1
        mov sec1, #0xff
        mov a, sec2
        jnz dec_b2
        mov sec2, #0xff
        djnz sec3, dec_nonzero
        sjmp dec_nonzero
dec_b2:
        djnz sec2, dec_nonzero
        sjmp dec_nonzero
dec_b1:
        djnz sec1, dec_nonzero
        sjmp dec_nonzero
dec_b0:
        djnz sec0, dec_nonzero
        mov a, sec1
        jnz dec_nonzero
        mov a, sec2
        jnz dec_nonzero
        mov a, sec3
        jnz dec_nonzero
        mov a, #1
        ret
dec_nonzero:
        mov a, #0
        ret

publish_standby_sec:
        mov dptr, #0x7ffc
        mov a, elap0
        movx @dptr, a
        inc dptr
        mov a, elap1
        movx @dptr, a
        inc dptr
        mov a, elap2
        movx @dptr, a
        inc dptr
        mov a, elap3
        movx @dptr, a
        ret

publish_wake_info:
        mov dptr, #0x7ff0
        mov a, wakek0
        movx @dptr, a
        inc dptr
        mov a, wakek1
        movx @dptr, a
        inc dptr
        mov a, wakek2
        movx @dptr, a
        inc dptr
        mov a, wakek3
        movx @dptr, a
        inc dptr
        mov a, #0
        movx @dptr, a
        inc dptr
        movx @dptr, a
        inc dptr
        movx @dptr, a
        inc dptr
        movx @dptr, a
        inc dptr
        mov a, wakersn
        movx @dptr, a
        inc dptr
        mov a, #0
        movx @dptr, a
        inc dptr
        movx @dptr, a
        inc dptr
        movx @dptr, a
        ljmp publish_standby_sec

cec_init:
        mov a, cecen
        jnz cec_init_run
        ret
cec_init_run:
        ; Enable HDMI AON clocks (bits 19,21,22) and pulse AON resets
        ; (bits 20,23,24) in SC_CLKGATE_SRST_CTRL (0xf8000048) while
        ; preserving IR and other AON bits.
        address 0xf8000048
        lcall read
        lcall copy_word
        mov a, read2
        orl a, #0xf8
        mov write2, a
        mov a, read3
        orl a, #0x01
        mov write3, a
        lcall write
        mov busy, #32
cec_rst_wait:
        djnz busy, cec_rst_wait
        mov a, write2
        anl a, #0x6f
        mov write2, a
        mov a, write3
        anl a, #0xfe
        mov write3, a
        lcall write
        mov busy, #32
cec_unrst_wait:
        djnz busy, cec_unrst_wait
        ; Configure hisiv100 HDMI AON CEC (0xf8ce4808/4824/4034/4030),
        ; matching android.g_c51_code 0x2386 / 0x57b3:
        ; clear SNOOP(8), NACK_HDR(9), PASSTHRU(18), SEND(19); set RX_CLEAR(30).
        address 0xf8ce4808
        lcall cec_read
        mov a, cecen
        jz cec_init_done
        lcall copy_word
        mov a, read1
        anl a, #0xfc
        mov write1, a
        mov a, read2
        anl a, #0xf3
        mov write2, a
        mov a, read3
        orl a, #0x40
        mov write3, a
        lcall cec_write
        mov a, cecen
        jz cec_init_done
        ; Capture Playback Device 1 logical address (LA 4 = BIT(4)).
        address 0xf8ce4824
        data 0x00000010
        lcall cec_write
        mov a, cecen
        jz cec_init_done
        ; Clear pending CEC AON interrupts (bits 13:4) and unmask RX (bit 12).
        address 0xf8ce4034
        data 0x00003ff0
        lcall cec_write
        mov a, cecen
        jz cec_init_done
        address 0xf8ce4030
        data 0x00001000
        lcall cec_write
cec_init_done:
        ret

cec_poll:
        mov a, cecen
        jnz cec_poll_chk
        ret
cec_poll_ret0:
        mov a, #0
        ret
cec_poll_chk:
        address 0xf8ce4034
        lcall cec_read
        mov a, cecen
        jz cec_poll_ret0
        mov a, read1
        anl a, #0x10
        jz cec_poll_ret0
        ; Clear CEC RX interrupt (bit 12, W1C).
        address 0xf8ce4034
        data 0x00001000
        lcall cec_write
        mov a, cecen
        jz cec_poll_ret0
        mov left, #3
cec_rx_loop:
        address 0xf8ce480c
        lcall cec_read
        mov a, cecen
        jz cec_poll_none_jmp
        mov a, read0
        mov busy, a
        mov a, left
        xrl a, #3
        jz cec_rx_first
        mov a, busy
        anl a, #0x30
        jz cec_poll_none_jmp
cec_rx_first:
        mov a, busy
        anl a, #0x80
        jnz cec_pop_next
        address 0xf8ce4838
        lcall cec_read
        mov a, cecen
        jz cec_poll_none_jmp
        mov a, read0
        mov tmp, a
        mov a, read1
        mov tmp2, a
        lcall cec_rx_pop
        ; Match vendor standby wakeup opcodes (android.g_c51_code 0x1a7e..0x1b3d):
        ;   0x04 = Image View On, 0x0d = Text View On,
        ;   0x44 = User Control Pressed with 0x40 (Power) or 0x6d (Power On).
        mov a, tmp
        xrl a, #0x04
        jz cec_wake_hit
        mov a, tmp
        xrl a, #0x0d
        jz cec_wake_hit
        mov a, tmp
        xrl a, #0x44
        jnz cec_next_slot
        mov a, busy
        anl a, #0x0f
        jz cec_next_slot
        mov a, tmp2
        xrl a, #0x40
        jz cec_wake_hit
        mov a, tmp2
        xrl a, #0x6d
        jz cec_wake_hit
        sjmp cec_next_slot
cec_pop_next:
        lcall cec_rx_pop
cec_next_slot:
        djnz left, cec_rx_loop_jmp
cec_poll_none_jmp:
        mov a, #0
        ret
cec_rx_loop_jmp:
        ljmp cec_rx_loop
cec_wake_hit:
        mov a, #1
        ret

cec_rx_pop:
        address 0xf8ce4808
        lcall cec_read
        mov a, cecen
        jz cec_rx_pop_done
        lcall copy_word
        mov a, read3
        orl a, #0x20
        mov write3, a
        lcall cec_write
cec_rx_pop_done:
        ret

cec_disable:
        mov a, cecen
        jnz cec_dis_run
        ret
cec_dis_run:
        ; Match android.g_c51_code 0x248c..0x25a2: clear/mask CEC AON IRQs,
        ; clear capture ID, set RX_CLEAR|RX_POP|PASSTHRU|NACK_HDR, and park
        ; HDMI AON clocks/resets in 0xf8000048.
        address 0xf8ce4034
        data 0x00003ff0
        lcall cec_write
        address 0xf8ce4030
        data 0x00000000
        lcall cec_write
        address 0xf8ce4824
        data 0x00000000
        lcall cec_write
        address 0xf8ce4808
        data 0x60040200
        lcall cec_write
        address 0xf8000048
        lcall read
        lcall copy_word
        mov a, read2
        anl a, #0x97
        orl a, #0x90
        mov write2, a
        mov a, read3
        orl a, #0x01
        mov write3, a
        lcall write
        mov cecen, #0
cec_dis_done:
        ret

cec_read:
        mov budget, #0
        mov command, #1
cec_reading:
        mov a, status
        anl a, #2
        jnz cec_io_done
        djnz budget, cec_reading
        mov command, #0
        mov cecen, #0
        ret
cec_write:
        mov budget, #0
        mov command, #3
cec_writing:
        mov a, status
        anl a, #1
        jz cec_io_done
        djnz budget, cec_writing
        mov command, #0
        mov cecen, #0
        ret
cec_io_done:
        mov command, #0
        ret

gpio_wake_init:
        mov a, gpiomsk
        jnz gpio_init_run
        ret
gpio_init_run:
        ; Match android.g_c51_code 0x37d8..0x3968: PL061 GPIO5 input, IS, IBE=0, IEV, IC, IE.
        mov a, gpiomsk
        xrl a, #0xff
        mov tmp2, a
        address 0xf8004400
        lcall read
        lcall copy_word
        mov a, read0
        anl a, tmp2
        mov write0, a
        lcall write
        ; IS (0x404): (read0 & ~gpiomsk) | (gpiolvl & gpiomsk)
        address 0xf8004404
        lcall read
        lcall copy_word
        mov a, read0
        anl a, tmp2
        xrl a, #0xff
        mov tmp, a
        mov a, gpiolvl
        anl a, gpiomsk
        xrl a, #0xff
        anl a, tmp
        xrl a, #0xff
        mov write0, a
        lcall write
        ; IBE (0x408): single-edge/level (clear gpiomsk bits)
        address 0xf8004408
        lcall read
        lcall copy_word
        mov a, read0
        anl a, tmp2
        mov write0, a
        lcall write
        ; IEV (0x40c): (read0 & ~gpiomsk) | (gpiopol & gpiomsk)
        address 0xf800440c
        lcall read
        lcall copy_word
        mov a, read0
        anl a, tmp2
        xrl a, #0xff
        mov tmp, a
        mov a, gpiopol
        anl a, gpiomsk
        xrl a, #0xff
        anl a, tmp
        xrl a, #0xff
        mov write0, a
        lcall write
        ; IC (0x41c): clear pending latched interrupts on gpiomsk pins
        address 0xf800441c
        data 0
        mov a, gpiomsk
        mov write0, a
        lcall write
        ; IE (0x410): unmask gpiomsk pins (read0 | gpiomsk)
        address 0xf8004410
        lcall read
        lcall copy_word
        mov a, read0
        xrl a, #0xff
        anl a, tmp2
        xrl a, #0xff
        mov write0, a
        lcall write
        ret

gpio_wake_poll:
        mov a, gpiomsk
        jnz gpio_poll_run
        ret
gpio_poll_run:
        address 0xf8004418
        lcall read
        mov a, read0
        anl a, gpiomsk
        ret

gpio_wake_disable:
        mov a, gpiomsk
        jnz gpio_dis_run
        ret
gpio_dis_run:
        mov a, gpiomsk
        xrl a, #0xff
        mov tmp2, a
        address 0xf8004410
        lcall read
        lcall copy_word
        mov a, read0
        anl a, tmp2
        mov write0, a
        lcall write
        address 0xf800441c
        data 0
        mov a, gpiomsk
        mov write0, a
        lcall write
        mov gpiomsk, #0
        ret

keyled_wake_poll:
        mov a, keyen
        jnz keyled_poll_run
        ret
keyled_poll_run:
        address 0xf8003008
        lcall read
        mov a, read0
        anl a, #0x03
        jz keyled_poll_none
        mov tmp, a
        address 0xf800300c
        lcall read
        address 0xf8003008
        data 0
        mov a, tmp
        mov write0, a
        lcall write
        mov a, #1
        ret
keyled_poll_none:
        mov a, #0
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
        ; Always-on domain only from here: switch SC_CTRL.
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
        ; Match android.g_c51_code 0x6085: ETH WoL and USB wake live in the
        ; main core domain, so in S3 (mode == 1) keep core power ON and arm
        ; the 8051 wakeup IRQ router (SFR 0xb2/0xb5, status 0xbc).
        mov ethusb, #0
        mov coreoff, #1
        mov dptr, #0x7001
        movx a, @dptr
        xrl a, #1
        jnz s3_do_core_off
        mov dptr, #0x704c
        movx a, @dptr
        anl a, #0x06
        jz s3_do_core_off
        mov ethusb, a
        mov coreoff, #0
        mov irqpol, #0xff
        mov tmp, #0
        anl a, #0x02
        jz s3_arm_usb_sfr
        mov tmp, #0x10
s3_arm_usb_sfr:
        mov a, ethusb
        anl a, #0x04
        jz s3_write_irqen2
        mov a, tmp
        orl a, #0x01
        mov tmp, a
s3_write_irqen2:
        mov a, tmp
        mov irqen2, a
        ljmp s3_off_done
s3_do_core_off:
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
        mov irqen2, #0
        mov ethusb, #0
        lcall timer0_stop
        lcall ir_disable
        lcall cec_disable
        lcall gpio_wake_disable
        lcall publish_wake_info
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
        ; Match android.g_c51_code 0x5fd2: if core domain stayed ON for ETH/USB
        ; wake, pulse it OFF first so BootROM executes a clean S3 LPDS resume.
        mov a, coreoff
        jnz s3_wake_power_on
        address 0xf8000038
        data 0x00124f80
        lcall write
        address 0xf8000008
        data 0
        lcall write
        mov wfilo, #0
        mov wfihi, #0
s3_wake_wait_off:
        address 0xf8000040
        lcall read
        mov a, read0
        anl a, #0xf0
        xrl a, #0x60
        jz s3_wake_settle
        djnz wfilo, s3_wake_wait_off
        djnz wfihi, s3_wake_wait_off
s3_wake_settle:
        mov outer, #64
s3_wake_settle_o:
        mov inner, #0
s3_wake_settle_i:
        djnz inner, s3_wake_settle_i
        djnz outer, s3_wake_settle_o
        mov coreoff, #1
s3_wake_power_on:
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
