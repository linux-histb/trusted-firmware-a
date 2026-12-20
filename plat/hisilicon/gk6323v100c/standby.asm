; SPDX-License-Identifier: BSD-3-Clause
; GK6323V100C. Interrupts stay disabled. Only the low 32 bits of a
; hardware-decoded NEC frame are meaningful. Do not handle repeat codes.
;
; MOVX addresses local RAM. The APB bridge uses four consecutive SFRs
; for each little-endian word. ADDRESS and DATA expand to four MOVs.
status  equ 0x91
command equ 0x92
write0  equ 0x9a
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

        mov matched, #0

restart:
        ; Discard interrupted transfers and any pending call frames.
        mov sp, #0x3f
        mov command, #0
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
poll:
        lcall events
        jz poll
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
        ljmp wake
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
