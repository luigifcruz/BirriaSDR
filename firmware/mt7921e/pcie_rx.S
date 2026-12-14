/*
MIT License

Copyright (c) 2026 Luigi C.
Copyright (c) 2026 unstablerobotgf
Copyright (c) 2026 m8n6

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/
/* SPDX-License-Identifier: MIT
 * PCIe diagnostic derived from BirriaSDR firmware/iq_stream.S
 * and the PCIe event transport documented by unstablerobotgf/mt7922-sdr.
 * Only for the MT7961 digital die, ROM handoff, isolated non-WLAN operation.
 * MT7961 ROM power-up, then leased ICAP reception after a host identity check.
 */
.equ DR, 0x02040000
.equ HEADER, 0x02040100
.equ BUFFER, 0x02041000
.equ TX0, 0x54000300
.equ TAG, 0x51550001
    .section .text.entry,"ax"
    .global _start
    .type _start,@function
    .macro load32 reg,value
    sethi \reg, ((\value) >> 12)
    ori \reg, \reg, ((\value) & 0xfff)
    .endm
_start:
    load32 $r2, 0x00837142
    jral5 $r2
    addi $fp, $r0, 0
    load32 $r6, TX0
    load32 $r7, DR
    load32 $r8, HEADER
    load32 $r9, BUFFER
    lwi $r0, [$r6 - 248]
    andi $r1, $r0, 10
    bnez $r1, park
    bitci $r0, $r0, 5
    bclr $r0, $r0, 30
    swi $r0, [$r6 - 248]
    movi $r0, 0
    swi $r0, [$r6 - 252]
    addi $r1, $r7, 0
    movi $r2, 16
1:
    swi.bi $r0, [$r1], 4
    addi $r2, $r2, -1
    bnez $r2, 1b
    addi $r1, $r8, 0
    movi $r2, 16
2:
    swi.bi $r0, [$r1], 4
    addi $r2, $r2, -1
    bnez $r2, 2b
    dsb
    swi $r7, [$r6]
    movi $r0, 4
    swi $r0, [$r6 + 4]
    movi $r0, 1
    swi $r0, [$r6 - 244]
    movi $r0, 0
    swi $r0, [$r6 + 8]
    lwi $r0, [$r6 - 248]
    ori $r0, $r0, 1
    swi $r0, [$r6 - 248]
    dsb
    movi $r4, 0
    movi $r5, 0
    movi $r0, 0xed
    swi $r0, [$r8 + 28]
    movi $r0, 0xf4
    swi $r0, [$r8 + 32]
    load32 $r0, TAG
    swi $r0, [$r8 + 40]
    swi $fp, [$r8 + 8]
    load32 $r1, 0x02004600
    lwi $r0, [$r1]
    swi $r0, [$r8 + 12]
/* Leased MT7961 RX capture, no transmit. On initial event the host checks
 * the A-die and crystal, then acknowledges via the high half of DUMMY_CR.
 * ICAP register profile derived from BirriaSDR mt7921_capture.c. */
    movi $r4, 0
    movi $r10, 64
    addi $r1, $r9, 0
    movi $r2, 32
    movi $r0, 0
6:
    swi.bi $r0, [$r1], 4
    addi $r2, $r2, -1
    bnez $r2, 6b
    jal send_frame
    bnez $fp, park
    lwi $r0, [$r8 + 12]
    load32 $r1, 40000000
    bne $r0, $r1, park
    movi $r0, 0
    swi $r0, [$r8 + 8]
    swi $r0, [$r8 + 12]
    load32 $r0, 0x89020068
    lwi $r3, [$r0]
    load32 $r2, 2500000
wait_go:
    lwi $r1, [$r6 - 480]
    srli $r1, $r1, 16
    movi $r0, 0x514f
    beq $r1, $r0, setup_rx
    load32 $r0, 0x89020068
    lwi $r0, [$r0]
    sub $r0, $r0, $r3
    slt $r0, $r0, $r2
    bnez $r0, wait_go
    j park
    .macro write_ctrl address,value
    load32 $r1,\address
    load32 $r0,\value
    swi $r0, [$r1]
    dsb
    .endm
    .macro set_ctrl address,keep,bits
    load32 $r1,\address
    lwi $r0, [$r1]
    load32 $r2,\keep
    and $r0, $r0, $r2
    load32 $r2,\bits
    or $r0, $r0, $r2
    swi $r0, [$r1]
    dsb
    .endm
    .macro report address,offset
    load32 $r1,\address
    lwi $r0, [$r1]
    swi $r0, [$r9 + \offset]
    .endm
setup_rx:
    load32 $r1, 0x88009004
    lwi $r0, [$r1]
    swi $r0, [$r9 + 20]
    srli $r0, $r0, 24
    andi $r0, $r0, 15
    bnez $r0, park
    set_ctrl   0x820e3000,0xfffffdff,0x100
    set_ctrl   0x83080004,0xffffffff,0x3840
    set_ctrl   0x83080008,0xffffffff,0x3840
    set_ctrl   0x830a3008,0xff9fffff,0
    write_ctrl 0x830a1000,0x04090100
    set_ctrl   0x830a1004,0xffffff00,0x10
    write_ctrl 0x830a1008,0
    set_ctrl   0x83090004,0xffffffff,0x3840
    set_ctrl   0x83090008,0xffffffff,0x3840
    set_ctrl   0x83081000,0xf0ffffff,0x01000000
    set_ctrl   0x83091000,0xf0ffffff,0x01000000
    write_ctrl 0x80021090,0xf1
    write_ctrl 0x80021098,0
    write_ctrl 0x8002109c,0xfffc
    set_ctrl   0x800210b8,0xfff0ffff,0x9c000000
    set_ctrl   0x830ad440,0xffffff00,0x80000013
    set_ctrl   0x830ad448,0xf0000000,0x008c0400
    report 0x830ad440,12
    report 0x830ad448,16
    report 0x80021098,32
    report 0x8002109c,36
    report 0x800210b8,40
    set_ctrl   0x88009004,0xffffffff,0x0f000000
    report 0x88009004,24
    /* U: Renew only with a draining host. On stop re-read the last 24 from
     * frozen ICAP. Restrict every DMA source to the 256 KiB ICAP window.
     * F5=live, F7=frozen repeat, F6=128 byte status. No host parameters. */
    load32 $fp, BUFFER
    movi $r4,0
    movi $r0,11
    swi $r0,[$fp+60]
    lwi $r0,[$fp+32]
    bnez $r0,release
    lwi $r0,[$fp+36]
    movi $r1,0xfffc
    bne $r0,$r1,release
    movi $r0,0xf5
    swi $r0,[$r8+32]
    movi $r10,8192
    write_ctrl 0x80021090,0x4f1
    load32 $r1,0x89020068
    lwi $r3,[$r1]
    swi $r3,[$fp+76]
    swi $r3,[$fp+84]
    swi $r3,[$fp+104]
    movi $r0,0x514f
    swi $r0,[$fp+108]
    write_ctrl 0x80021090,0x24f3
    report 0x800210b4,44
    lwi $r0,[$fp+44]
    slti $r0,$r0,2048
    beqz $r0,freeze
wait_source:
    jal watch
    /* r0 = produced minus completed. Allow one extra hardware beat. */
    slti $r1,$r0,2056
    bnez $r1,wait_source
    andi $r0,$r4,31
    slli $r0,$r0,13
    load32 $r9,0xe0200000
    add $r9,$r9,$r0
    load32 $r0,0x89020068
    lwi $r3,[$r0]
    jal send_frame
    load32 $r0,0x89020068
    lwi $r0,[$r0]
    sub $r0,$r0,$r3
    lwi $r1,[$fp+96]
    add $r1,$r1,$r0
    swi $r1,[$fp+96]
    lwi $r1,[$fp+100]
    slt $r1,$r1,$r0
    beqz $r1,10f
    swi $r0,[$fp+100]
10:
    addi $r1,$r4,1
    swi $r1,[$fp+88]
    /* Count the just-served block as in flight at the end-of-DMA check. */
    jal watch
    addi $r4,$r4,1
    /* Every ICAP wrap (about 1.64 ms), accept exactly two alternating
     * renewals or a clean stop. The host never supplies an address/count.
     * Totals may wrap: only compare pending pairs by modular subtraction. */
    andi $r0,$r4,31
    bnez $r0,wait_source
    lwi $r0,[$r6 - 480]
    srli $r0,$r0,16
    movi $r1,0x5153
    beq $r0,$r1,host_stop
    lwi $r1,[$fp+108]
    beq $r0,$r1,wait_source
    movi $r1,0x5151
    beq $r0,$r1,renew_lease
    movi $r1,0x5152
    bne $r0,$r1,expired
renew_lease:
    swi $r0,[$fp+108]
    lwi $r0,[$fp+76]
    swi $r0,[$fp+104]
    lwi $r0,[$fp+112]
    addi $r0,$r0,1
    swi $r0,[$fp+112]
    j wait_source
host_stop:
    movi $r0,2
    swi $r0,[$fp+60]
    j freeze
watch:
    load32 $r0,0x89020068
    lwi $r0,[$r0]
    lwi $r1,[$fp+76]
    swi $r0,[$fp+76]
    sub $r1,$r0,$r1
    lwi $r3,[$fp+80]
    slt $r3,$r3,$r1
    beqz $r3,12f
    swi $r1,[$fp+80]
12:
    slti $r3,$r1,750
    beqz $r3,ambiguous
    lwi $r1,[$fp+104]
    sub $r0,$r0,$r1
    load32 $r1,1500000
    slt $r0,$r0,$r1
    beqz $r0,expired
    load32 $r0,0x800210b4
    lwi $r0,[$r0]
    zeh33 $r0,$r0
    lwi $r1,[$fp+72]
    swi $r0,[$fp+72]
    sub $r1,$r0,$r1
    zeh33 $r1,$r1
    lwi $r0,[$fp+64]
    add $r0,$r0,$r1
    swi $r0,[$fp+64]
    slli $r1,$r4,11
    sub $r0,$r0,$r1
    lwi $r3,[$fp+68]
    slt $r3,$r3,$r0
    beqz $r3,13f
    swi $r0,[$fp+68]
13:
    movi $r1,61440
    slt $r1,$r0,$r1
    beqz $r1,overrun
    ret
ambiguous:
    movi $r0,8
    j abort_run
expired:
    movi $r0,10
    j abort_run
overrun:
    movi $r0,9
abort_run:
    swi $r0,[$fp+60]
freeze:
    write_ctrl 0x80021090,0x24f1
    load32 $r9,BUFFER
    load32 $r0,0x89020068
    lwi $r0,[$r0]
    lwi $r3,[$fp+84]
    sub $r0,$r0,$r3
    swi $r0,[$r9+8]
    movi $r2,1024
7:
    addi $r2,$r2,-1
    bnez $r2,7b
    report 0x80021090,0
    report 0x800210b4,4
    lwi $r0,[$fp+60]
    movi $r1,2
    bne $r0,$r1,release
    movi $r0,12
    swi $r0,[$fp+60]
    lwi $r0,[$fp]
    andi $r0,$r0,3
    movi $r1,1
    bne $r0,$r1,release
    lwi $r0,[$fp+4]
    movi $r1,15360
    slt $r1,$r0,$r1
    beqz $r1,release
    load32 $r1,0x800210b4
    lwi $r1,[$r1]
    bne $r0,$r1,release
    /* 32 blocks completed per wrap. At most 7.5 new blocks may have
     * landed, leaving the last 24 intact, irrespective of counter wrap. */
    lwi $r1,[$fp+64]
    zeh33 $r1,$r1
    movi $r0,15360
    slt $r0,$r1,$r0
    beqz $r0,release
    movi $r0,0xf7
    swi $r0,[$r8+32]
    addi $r4,$r4,-24
    movi $r10,8192
    load32 $r9,0xe0210000
    load32 $r1,0x89020068
    lwi $r3,[$r1]
collect:
    jal send_frame
    addi $r4,$r4,1
    movi $r0,8192
    add $r9,$r9,$r0
    andi $r0,$r4,31
    bnez $r0,collect
    load32 $r0,0x89020068
    lwi $r0,[$r0]
    sub $r0,$r0,$r3
    swi $r0,[$fp+56]
    movi $r0,2
    swi $r0,[$fp+60]
    load32 $r9,BUFFER
release:
    /* All completed. No host or MCU read of ICAP data after this point. */
    dsb
    set_ctrl 0x88009004,0xf0ffffff,0
    report 0x88009004,28
    report 0x54000110,48
    report 0x800210b4,52
    movi $r0, 0xf6
    swi $r0, [$r8 + 32]
    movi $r10,128
    jal send_frame
    j park
/* One submission. The ring entries and source are not touched until
 * hardware reports completion. No CPU-side access to any host address. */
send_frame:
    load32 $r0, 0x3800002c
    add $r0, $r0, $r10
    swi $r0, [$r8]
    load32 $r0, 0x38000014
    add $r0, $r0, $r10
    swi $r0, [$r8 + 24]
    swi $r4, [$r8 + 36]
    slli $r0, $r5, 4
    add $r0, $r0, $r7
    swi $r8, [$r0]
    swi $r9, [$r0 + 8]
    movi $r1, 0
    swi $r1, [$r0 + 12]
    load32 $r1, ((48 << 16) | (1 << 14))
    or $r1, $r1, $r10
    swi $r1, [$r0 + 4]
    dsb
    addi $r5, $r5, 1
    andi $r5, $r5, 3
    swi $r5, [$r6 + 8]
    dsb
    load32 $r2, 1000000
4:
    lwi $r0, [$r6 + 12]
    beq $r0, $r5, 5f
    addi $r2, $r2, -1
    bnez $r2, 4b
    write_ctrl 0x80021090,0x24f1
    j park
5:
    dsb
    ret
park:
    j park
    .size _start, .-_start
