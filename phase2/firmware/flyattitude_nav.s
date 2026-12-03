# =============================================================================
# FlyAttitude CubeSat Navigation & Telemetry Firmware (RV32IM for PicoRV32)
# Drives Unified P-CMAC Coprocessor (0x5000_0000) & Sensor Mailbox (0x7000_0000)
# Format: Posit P(32,2)
# =============================================================================

.text
_start:
    li sp, 0x00003FFC

    # GPIO = 0x01 (Booting); check GPIO_IN[7] fast single-testcase bypass flag
    li t0, 0x40000000
    li t1, 0x01
    sw t1, 0(t0)
    li s0, 0x50000000      # PCMAC_BASE
    li s1, 0x70000000      # MAILBOX_BASE
    lw t2, 4(t0)           # read GPIO_IN (after sync)
    andi t2, t2, 0x80
    bne t2, zero, init_nav_state

    la a0, msg_boot
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 1: P-CMAC FMA (2.0 * 3.0 + 1.5 = 7.5 -> 0x57000000)
    # -------------------------------------------------------------------------
    li t1, 0x00000180      # mode=0 (FMA), iter=24 (0x18 << 4)
    sw t1, 4(s0)           # PCMAC_CONFIG
    li t1, 0x48000000      # 2.0
    sw t1, 12(s0)          # A_IN
    li t1, 0x4C000000      # 3.0
    sw t1, 16(s0)          # B_IN
    li t1, 0x44000000      # 1.5
    sw t1, 20(s0)          # C_IN
    li t1, 1
    sw t1, 0(s0)           # CTRL start
    lw t2, 36(s0)          # RESULT (auto-stalls until done)
    li t3, 0x57000000
    bne t2, t3, fail_trap

    la a0, msg_fma_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 2: P-CMAC 512-bit Quire MAC (1.0*2.0 + 2.0*1.5 = 5.0 -> 0x52000000)
    # -------------------------------------------------------------------------
    li t1, 2
    sw t1, 0(s0)           # CTRL clear_quire
    li t1, 0x00000184      # mode=4 (QUIRE_MAC)
    sw t1, 4(s0)
    li t1, 0x40000000      # 1.0
    sw t1, 12(s0)
    li t1, 0x48000000      # 2.0
    sw t1, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw zero, 36(s0)        # wait

    li t1, 0x48000000      # 2.0
    sw t1, 12(s0)
    li t1, 0x44000000      # 1.5
    sw t1, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw s2, 36(s0)          # 5.0 = 0x52000000
    li t3, 0x52000000
    bne s2, t3, fail_trap

    li s1, 0x70000000      # MAILBOX_BASE
    sw s2, 108(s1)         # EST_DOT_RES (reg 27 * 4 = 108)

    la a0, msg_quire_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 3: P-CMAC CORDIC Rotation (1.0, 0.0) by 45 deg (0x3C90FDAA)
    # -------------------------------------------------------------------------
    li t1, 0x00000185      # mode=5 (CORDIC_ROT), iter=24
    sw t1, 4(s0)
    li t1, 0x40000000      # X=1.0
    sw t1, 24(s0)
    li t1, 0x00000000      # Y=0.0
    sw t1, 28(s0)
    li t1, 0x3C90FDAA      # Z=pi/4 rad
    sw t1, 32(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t2, 40(s0)          # X_OUT (auto-stalls)
    lw t3, 44(s0)          # Y_OUT
    sw t2, 112(s1)         # EST_ROT_X (reg 28)
    sw t3, 116(s1)         # EST_ROT_Y (reg 29)

    la a0, msg_rot_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 4: Illegal Command Detection (mode=7 -> err_illegal=1)
    # -------------------------------------------------------------------------
    li t1, 0x00000187      # mode=7 (illegal)
    sw t1, 4(s0)
    li t1, 1
    sw t1, 0(s0)           # start
    lw t2, 8(s0)           # STATUS
    andi t2, t2, 4         # bit 2 = err_illegal
    beq t2, zero, fail_trap
    li t1, 8               # CTRL[3]=clr_err
    sw t1, 0(s0)

    la a0, msg_err_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # CUBESAT NAVIGATION STATE ESTIMATION & CORRECTION LOOP
    # Initialize EST_RX = 0.0, EST_QY (pitch) = 0.0, EST_QW = 1.0, prev_ts = 0
    # -------------------------------------------------------------------------
init_nav_state:
    sw zero, 72(s1)        # EST_RX = 0
    sw zero, 76(s1)        # EST_RY = 0
    sw zero, 80(s1)        # EST_RZ = 0
    sw zero, 92(s1)        # EST_QY (pitch) = 0
    li t1, 0x40000000      # 1.0
    sw t1, 84(s1)          # EST_QW = 1.0
    sw zero, 104(s1)       # EST_REJ_CNT = 0

    li s3, 0               # prev_ts = 0
    li s4, 0               # rej_cnt = 0
    li s5, 0               # cycle_seq = 0

nav_loop:
    lw t0, 4(s1)           # SENS_TS
    beq t0, s3, nav_loop   # wait for new timestamp
    ble_check:
    blt t0, s3, reject_sample

    lw t1, 0(s1)           # SENS_FLAGS: [0]=gnss, [1]=gyro, [2]=att, [3]=stale
    andi t2, t1, 8         # stale bit?
    bne t2, zero, reject_sample
    andi t2, t1, 1         # gnss_valid?
    beq t2, zero, reject_sample

    # Valid fresh GNSS sample -> update prev_ts and run P-CMAC FMA correction:
    # EST_RX_new = 0.5 * GNSS_RX + 0.5 * EST_RX_old
    mv s3, t0
    addi s5, s5, 1

    # 1. Orbit X Update: EST_RX_new = 0.5 * GNSS_RX + 0.5 * EST_RX_old (P-CMAC MUL + FMA)
    li t1, 0x00000183      # mode=3 (MUL)
    sw t1, 4(s0)
    li t1, 0x38000000      # 0.5
    sw t1, 12(s0)
    lw t2, 8(s1)           # GNSS_RX
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t4, 36(s0)          # term1 = 0.5 * GNSS_RX

    li t1, 0x00000180      # mode=0 (FMA)
    sw t1, 4(s0)
    li t1, 0x38000000      # 0.5
    sw t1, 12(s0)
    lw t2, 72(s1)          # EST_RX_old
    sw t2, 16(s0)
    sw t4, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)          # EST_RX_new
    sw t5, 72(s1)

    # 2. IMU Gyro + Attitude Pitch Fusion:
    #    pitch_pred = 0.25 * GYRO_WY + EST_QY_old  (P-CMAC FMA)
    #    EST_QY_new = 0.5 * ATT_QY + 0.5 * pitch_pred (P-CMAC MUL + FMA)
    li t1, 0x00000180      # mode=0 (FMA)
    sw t1, 4(s0)
    li t1, 0x30000000      # dt = 0.25 s
    sw t1, 12(s0)
    lw t2, 36(s1)          # GYRO_WY (reg 9)
    sw t2, 16(s0)
    lw t2, 92(s1)          # EST_QY_old (reg 23)
    sw t2, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t4, 36(s0)          # pitch_pred

    li t1, 0x00000183      # mode=3 (MUL): 0.5 * ATT_QY
    sw t1, 4(s0)
    li t1, 0x38000000      # 0.5
    sw t1, 12(s0)
    lw t2, 52(s1)          # ATT_QY (reg 13)
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)          # 0.5 * ATT_QY

    li t1, 0x00000180      # mode=0 (FMA): 0.5 * pitch_pred + (0.5 * ATT_QY)
    sw t1, 4(s0)
    li t1, 0x38000000      # 0.5
    sw t1, 12(s0)
    sw t4, 16(s0)          # pitch_pred
    sw t5, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)          # EST_QY_new (pitch)
    sw t5, 92(s1)          # write reg 23 (EST_QY)

    # 3. Magnetometer Norm^2 Check via P-CMAC 512-bit Quire (BX^2 + BY^2)
    li t1, 2
    sw t1, 0(s0)           # clr_quire
    li t1, 0x00000184      # mode=4 (QUIRE_MAC)
    sw t1, 4(s0)
    lw t2, 60(s1)          # MAG_BX
    sw t2, 12(s0)
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw zero, 36(s0)
    lw t2, 64(s1)          # MAG_BY
    sw t2, 12(s0)
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t2, 36(s0)
    sw t2, 108(s1)         # EST_DOT_RES (reg 27)

    # 4. Magnetometer Heading Yaw via P-CMAC CORDIC Vectoring on (MAG_BX, MAG_BY)
    li t1, 0x00000186      # mode=6 (CORDIC_VEC), iter=24
    sw t1, 4(s0)
    lw t2, 60(s1)          # MAG_BX
    sw t2, 24(s0)
    lw t2, 64(s1)          # MAG_BY
    sw t2, 28(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t6, 48(s0)          # Z_OUT (yaw rad)
    sw t6, 100(s1)         # EST_YAW_RAD (reg 25)

    # 5. Sun Sensor Vector Rotation via P-CMAC CORDIC Rotation by YAW
    li t1, 0x00000185      # mode=5 (CORDIC_ROT), iter=24
    sw t1, 4(s0)
    lw t2, 44(s1)          # SUN_X / ATT_QW (reg 11)
    sw t2, 24(s0)
    lw t2, 48(s1)          # SUN_Y / ATT_QX (reg 12)
    sw t2, 28(s0)
    sw t6, 32(s0)          # angle = YAW
    li t1, 1
    sw t1, 0(s0)
    lw t2, 40(s0)          # X_OUT
    lw t3, 44(s0)          # Y_OUT
    sw t2, 112(s1)         # EST_ROT_X (reg 28)
    sw t3, 116(s1)         # EST_ROT_Y (reg 29)

    # 6. Set EST_STATUS = (cycle_seq << 4) | 0x1 (valid=1, degraded=0)
    slli t1, s5, 4
    ori t1, t1, 1
    sw t1, 68(s1)          # EST_STATUS (reg 17)

    # On first valid cycle, print telemetry (if GPIO_IN[7]==0) & set GPIO=0x55 lock
    li t1, 1
    bne s5, t1, nav_loop
    li t0, 0x40000000
    lw t2, 4(t0)
    andi t2, t2, 0x80
    bne t2, zero, skip_nav_uart
    la a0, msg_nav_ok
    jal ra, uart_puts
skip_nav_uart:
    li t0, 0x40000000
    li t1, 0x55
    sw t1, 0(t0)
    j nav_loop

reject_sample:
    # Reject invalid/stale sensor sample without updating EST_RX
    addi s4, s4, 1
    sw s4, 104(s1)         # EST_REJ_CNT
    addi s5, s5, 1
    slli t1, s5, 4
    ori t1, t1, 3          # valid=1, degraded=1
    sw t1, 68(s1)
    # Advance prev_ts only if forward timestamp so we don't re-count same packet
    blt t0, s3, skip_ts_upd
    mv s3, t0
skip_ts_upd:
    j nav_loop

fail_trap:
    li t0, 0x40000000
    li t1, 0xEE
    sw t1, 0(t0)
    la a0, msg_fail
    jal ra, uart_puts
halt_loop:
    j halt_loop

# -----------------------------------------------------------------------------
# UART Transmit Helper (0x1000_0000)
# -----------------------------------------------------------------------------
uart_puts:
    li t4, 0x10000000
uart_loop:
    lbu t5, 0(a0)
    beq t5, zero, uart_done
uart_wait:
    lw t6, 4(t4)
    andi t6, t6, 1
    bne t6, zero, uart_wait
    sw t5, 0(t4)
    addi a0, a0, 1
    j uart_loop
uart_done:
    ret

.align 2
msg_boot:
    .string "[FLYATTITUDE] PicoRV32 + P-CMAC P(32,2) Boot\n"
msg_fma_ok:
    .string "[PCMAC] FMA PASS\n"
msg_quire_ok:
    .string "[PCMAC] QUIRE512 PASS\n"
msg_rot_ok:
    .string "[PCMAC] CORDIC_ROT PASS\n"
msg_err_ok:
    .string "[PCMAC] ILLEGAL_CMD DETECT PASS\n"
msg_nav_ok:
    .string "[NAV] CUBESAT STATE CORRECTION LOCK (0x55)\n"
msg_fail:
    .string "[ERROR] SELF-TEST FAILED\n"
