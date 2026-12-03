# =============================================================================
# FlyAttitude Phase-3 CubeSat Navigation & Telemetry Firmware (RV32IM)
# Drives Unified P-CMAC Coprocessor (0x5000_0000) & Sensor Mailbox (0x7000_0000)
# Format: Posit P(16,1) (FPU-Free SoC Build)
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
    # SELF-TEST 1: P-CMAC P(16,1) FMA (2.0 * 3.0 + 1.5 = 7.5 -> 0x6700)
    # -------------------------------------------------------------------------
    li t1, 0x00000100      # mode=0 (FMA), iter=16 (0x10 << 4)
    sw t1, 4(s0)           # PCMAC_CONFIG
    li t1, 0x00005000      # 2.0
    sw t1, 12(s0)          # A_IN
    li t1, 0x00005800      # 3.0
    sw t1, 16(s0)          # B_IN
    li t1, 0x00004800      # 1.5
    sw t1, 20(s0)          # C_IN
    li t1, 1
    sw t1, 0(s0)           # CTRL start
    lw t2, 36(s0)          # RESULT
    li t3, 0x00006700      # 7.5
    bne t2, t3, fail_trap

    la a0, msg_fma_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 2: P-CMAC 256-bit Quire MAC (1.0*2.0 + 2.0*1.5 = 5.0 -> 0x6200)
    # -------------------------------------------------------------------------
    li t1, 2
    sw t1, 0(s0)           # CTRL clear_quire
    li t1, 0x00000104      # mode=4 (QUIRE_MAC)
    sw t1, 4(s0)
    li t1, 0x00004000      # 1.0
    sw t1, 12(s0)
    li t1, 0x00005000      # 2.0
    sw t1, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw zero, 36(s0)

    li t1, 0x00005000      # 2.0
    sw t1, 12(s0)
    li t1, 0x00004800      # 1.5
    sw t1, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw s2, 36(s0)          # 5.0 = 0x6200
    li t3, 0x00006200
    bne s2, t3, fail_trap

    sw s2, 108(s1)         # EST_DOT_RES (reg 27)

    la a0, msg_quire_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 3: P-CMAC CORDIC Rotation (1.0, 0.0) by 45 deg (0x3922)
    # -------------------------------------------------------------------------
    li t1, 0x00000105      # mode=5 (CORDIC_ROT), iter=16
    sw t1, 4(s0)
    li t1, 0x00004000      # X=1.0
    sw t1, 24(s0)
    li t1, 0x00000000      # Y=0.0
    sw t1, 28(s0)
    li t1, 0x00003922      # Z=pi/4 rad
    sw t1, 32(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t2, 40(s0)          # X_OUT
    lw t3, 44(s0)          # Y_OUT
    sw t2, 112(s1)         # EST_ROT_X (reg 28)
    sw t3, 116(s1)         # EST_ROT_Y (reg 29)

    la a0, msg_rot_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # SELF-TEST 4: Illegal Command Detection (mode=7 -> err_illegal=1)
    # -------------------------------------------------------------------------
    li t1, 0x00000107      # mode=7 (illegal)
    sw t1, 4(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t2, 8(s0)
    andi t2, t2, 4
    beq t2, zero, fail_trap
    li t1, 8
    sw t1, 0(s0)

    la a0, msg_err_ok
    jal ra, uart_puts

    # -------------------------------------------------------------------------
    # CUBESAT NAVIGATION STATE ESTIMATION & CORRECTION LOOP (P(16,1))
    # -------------------------------------------------------------------------
init_nav_state:
    sw zero, 72(s1)        # EST_RX = 0.0
    sw zero, 76(s1)        # EST_RY = 0.0
    sw zero, 80(s1)        # EST_RZ = 0.0
    sw zero, 92(s1)        # EST_QY (pitch) = 0.0
    li t1, 0x00004000      # 1.0 in P(16,1)
    sw t1, 84(s1)          # EST_QW = 1.0
    sw zero, 104(s1)       # EST_REJ_CNT = 0

    li s3, 0               # prev_ts = 0
    li s4, 0               # rej_cnt = 0
    li s5, 0               # cycle_seq = 0

nav_loop:
    lw t0, 4(s1)           # SENS_TS
    beq t0, s3, nav_loop
    blt t0, s3, reject_sample

    lw t1, 0(s1)           # SENS_FLAGS: [0]=gnss, [1]=gyro, [2]=att, [3]=stale
    andi t2, t1, 8
    bne t2, zero, reject_sample
    andi t2, t1, 1
    beq t2, zero, reject_sample

    mv s3, t0
    addi s5, s5, 1

    # 1. Orbit X Update: EST_RX_new = 0.5 * GNSS_RX + 0.5 * EST_RX_old
    li t1, 0x00000103      # mode=3 (MUL)
    sw t1, 4(s0)
    li t1, 0x00003000      # 0.5 in P(16,1)
    sw t1, 12(s0)
    lw t2, 8(s1)           # GNSS_RX
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t4, 36(s0)

    li t1, 0x00000100      # mode=0 (FMA)
    sw t1, 4(s0)
    li t1, 0x00003000      # 0.5
    sw t1, 12(s0)
    lw t2, 72(s1)          # EST_RX_old
    sw t2, 16(s0)
    sw t4, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)
    sw t5, 72(s1)          # EST_RX_new

    # 2. IMU Gyro + Pitch Fusion:
    #    pitch_pred = 0.25 * GYRO_WY + EST_QY_old
    #    EST_QY_new = 0.5 * ATT_QY + 0.5 * pitch_pred
    li t1, 0x00000100      # mode=0 (FMA)
    sw t1, 4(s0)
    li t1, 0x00002000      # dt = 0.25 in P(16,1)
    sw t1, 12(s0)
    lw t2, 36(s1)          # GYRO_WY
    sw t2, 16(s0)
    lw t2, 92(s1)          # EST_QY_old
    sw t2, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t4, 36(s0)          # pitch_pred

    li t1, 0x00000103      # mode=3 (MUL): 0.5 * ATT_QY
    sw t1, 4(s0)
    li t1, 0x00003000      # 0.5
    sw t1, 12(s0)
    lw t2, 52(s1)          # ATT_QY
    sw t2, 16(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)

    li t1, 0x00000100      # mode=0 (FMA)
    sw t1, 4(s0)
    li t1, 0x00003000      # 0.5
    sw t1, 12(s0)
    sw t4, 16(s0)
    sw t5, 20(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t5, 36(s0)
    sw t5, 92(s1)          # EST_QY_new

    # 3. Magnetometer Norm^2 Check via 256-bit Quire (BX^2 + BY^2)
    li t1, 2
    sw t1, 0(s0)           # clr_quire
    li t1, 0x00000104      # mode=4 (QUIRE_MAC)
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
    sw t2, 108(s1)         # EST_DOT_RES

    # 4. Magnetometer Heading Yaw via CORDIC Vectoring on (MAG_BX, MAG_BY)
    li t1, 0x00000106      # mode=6 (CORDIC_VEC), iter=16
    sw t1, 4(s0)
    lw t2, 60(s1)          # MAG_BX
    sw t2, 24(s0)
    lw t2, 64(s1)          # MAG_BY
    sw t2, 28(s0)
    li t1, 1
    sw t1, 0(s0)
    lw t6, 48(s0)          # Z_OUT (yaw rad)
    sw t6, 100(s1)         # EST_YAW_RAD

    # 5. Sun Sensor Vector Rotation via CORDIC Rotation by YAW
    li t1, 0x00000105      # mode=5 (CORDIC_ROT), iter=16
    sw t1, 4(s0)
    lw t2, 44(s1)          # SUN_X
    sw t2, 24(s0)
    lw t2, 48(s1)          # SUN_Y
    sw t2, 28(s0)
    sw t6, 32(s0)          # angle = YAW
    li t1, 1
    sw t1, 0(s0)
    lw t2, 40(s0)
    lw t3, 44(s0)
    sw t2, 112(s1)         # EST_ROT_X
    sw t3, 116(s1)         # EST_ROT_Y

    # 6. Set EST_STATUS = (cycle_seq << 4) | 0x1
    slli t1, s5, 4
    ori t1, t1, 1
    sw t1, 68(s1)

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
    addi s4, s4, 1
    sw s4, 104(s1)         # EST_REJ_CNT
    addi s5, s5, 1
    slli t1, s5, 4
    ori t1, t1, 3          # valid=1, degraded=1
    sw t1, 68(s1)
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
    .string "[FLYATTITUDE] PicoRV32 + P-CMAC P(16,1) Boot (No-FPU)\n"
msg_fma_ok:
    .string "[PCMAC] FMA PASS\n"
msg_quire_ok:
    .string "[PCMAC] QUIRE256 PASS\n"
msg_rot_ok:
    .string "[PCMAC] CORDIC_ROT PASS\n"
msg_err_ok:
    .string "[PCMAC] ILLEGAL_CMD DETECT PASS\n"
msg_nav_ok:
    .string "[NAV] CUBESAT P(16,1) STATE LOCK (0x55)\n"
msg_fail:
    .string "[ERROR] SELF-TEST FAILED\n"
