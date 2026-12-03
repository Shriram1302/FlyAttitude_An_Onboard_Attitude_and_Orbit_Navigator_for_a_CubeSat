"""
Test Vector Generator for FlyAttitude Vivado SystemVerilog Verification.

Generates >250 deterministic directed and reproducible seeded-random test cases
across:
  1. Posit(16,1) PAU (70 cases)
  2. Posit(32,2) PAU (60 cases)
  3. Posit(8,0) Quire8 / FMA 4-tap dot products (40 cases)
  4. Posit MAC MMIO Accelerator P(32,2) 3-tap MACs (30 cases)
  5. Fixed-Point Vectoring CORDIC (60 cases)

Outputs both human-readable JSON catalog (vectors/test_catalog.json) and
Vivado $readmemh-compatible hex files (vectors/*.hex).
"""

import json
import math
import os
import random

from posit_ref import posit_op, float_to_posit, Quire8Ref
from cordic_ref import cordic_vectoring_ref

OP_CODE_MAP = {"add": 0, "sub": 1, "mul": 2, "div": 3}


def gen_p16_1_vectors(out_dir: str):
    rng = random.Random(202616)
    directed = [
        # Zero, identity, sign, equal, cancellation
        (0x0000, 0x0000, "add", "P16_001_zero_plus_zero"),
        (0x0000, 0x4000, "add", "P16_002_zero_plus_one"),
        (0x4000, 0x0000, "sub", "P16_003_one_minus_zero"),
        (0x0000, 0x4000, "sub", "P16_004_zero_minus_one"),
        (0x4000, 0x4000, "sub", "P16_005_exact_cancel"),
        (0xC000, 0x4000, "add", "P16_006_neg1_plus_1_cancel"),
        (0x4000, 0x4000, "add", "P16_007_1_plus_1"),
        (0x5000, 0x4000, "add", "P16_008_2_plus_1"),
        (0x5800, 0x4000, "sub", "P16_009_3_minus_1"),
        (0x5000, 0x5000, "mul", "P16_010_2_mul_2"),
        (0x6000, 0x5000, "div", "P16_011_4_div_2"),
        (0x4000, 0x5000, "div", "P16_012_1_div_2"),
        (0xC000, 0xC000, "mul", "P16_013_neg1_mul_neg1"),
        (0x0001, 0x0001, "add", "P16_014_minpos_plus_minpos"),
        (0x0001, 0x3000, "mul", "P16_015_minpos_underflow_sat"),
        (0x7FFF, 0x5000, "mul", "P16_016_maxpos_overflow_sat"),
        (0x8001, 0x5000, "mul", "P16_017_negmaxpos_overflow_sat"),
        (0x8000, 0x4000, "add", "P16_018_nar_prop_add"),
        (0x4000, 0x0000, "div", "P16_019_div_by_zero_nar"),
        (0x0000, 0x4000, "div", "P16_020_zero_div_one"),
    ]
    cases = []
    for a, b, op, name in directed:
        exp = posit_op(a, b, op, 16, 1)
        cases.append({
            "test_id": name,
            "a": a, "b": b, "op": OP_CODE_MAP[op], "op_name": op,
            "expected": exp,
            "exp_zero": int(exp == 0),
            "exp_nar": int(exp == 0x8000),
            "seed": None,
        })

    ops = ["add", "sub", "mul", "div"]
    for idx in range(50):
        a = rng.randint(0, 0xFFFF)
        b = rng.randint(0, 0xFFFF)
        op = ops[idx % 4]
        exp = posit_op(a, b, op, 16, 1)
        cases.append({
            "test_id": f"P16_RND_{idx+1:03d}",
            "a": a, "b": b, "op": OP_CODE_MAP[op], "op_name": op,
            "expected": exp,
            "exp_zero": int(exp == 0),
            "exp_nar": int(exp == 0x8000),
            "seed": 202616,
        })

    # Write hex: 16 hex digits per line -> {a[15:0], b[15:0], op[15:0], expected[15:0]}
    with open(os.path.join(out_dir, "p16_1_vectors.hex"), "w") as f:
        for c in cases:
            word = ((c["a"] & 0xFFFF) << 48) | ((c["b"] & 0xFFFF) << 32) | ((c["op"] & 0xFFFF) << 16) | (c["expected"] & 0xFFFF)
            f.write(f"{word:016X}\n")
    return cases


def gen_p32_2_vectors(out_dir: str):
    rng = random.Random(202632)
    p_dt = float_to_posit(1.0, 32, 2)
    p_half = float_to_posit(0.5, 32, 2)
    p_sqrt2_2 = float_to_posit(math.sqrt(2.0) / 2.0, 32, 2)
    p_cos30 = float_to_posit(math.cos(math.radians(30.0)), 32, 2)
    p_sin30 = float_to_posit(math.sin(math.radians(30.0)), 32, 2)
    p_rorbit = float_to_posit(6871000.0, 32, 2)
    p_vorbit = float_to_posit(7616.5, 32, 2)

    directed = [
        (0x00000000, 0x00000000, "add", "P32_001_zero_plus_zero"),
        (0x40000000, 0x40000000, "add", "P32_002_1_plus_1"),
        (0x48000000, 0x48000000, "mul", "P32_003_2_mul_2"),
        (0x50000000, 0x50000000, "mul", "P32_004_4_mul_4"),
        (0x60000000, 0x50000000, "div", "P32_005_16_div_4"),
        (0x50000000, 0x50000000, "sub", "P32_006_4_minus_4_cancel"),
        (0x40000000, 0x48000000, "div", "P32_007_1_div_2"),
        (0xC0000000, 0x40000000, "add", "P32_008_neg1_plus_1"),
        (0xC0000000, 0xC0000000, "mul", "P32_009_neg1_mul_neg1"),
        (0x00000001, 0x00000001, "add", "P32_010_minpos_add"),
        (0x00000001, p_half,     "mul", "P32_011_minpos_underflow_sat"),
        (0x7FFFFFFF, 0x48000000, "mul", "P32_012_maxpos_overflow_sat"),
        (0x80000001, 0x48000000, "mul", "P32_013_negmaxpos_overflow_sat"),
        (0x80000000, 0x40000000, "add", "P32_014_nar_prop"),
        (0x40000000, 0x00000000, "div", "P32_015_div_by_zero"),
        (p_sqrt2_2,  p_sqrt2_2,  "mul", "P32_016_quat_norm_sq_term"),
        (p_cos30,    p_cos30,    "mul", "P32_017_cos30_sq"),
        (p_sin30,    p_sin30,    "mul", "P32_018_sin30_sq"),
        (p_rorbit,   p_dt,       "mul", "P32_019_orbit_r_mul_dt"),
        (p_vorbit,   p_dt,       "mul", "P32_020_orbit_v_mul_dt"),
    ]
    cases = []
    for a, b, op, name in directed:
        exp = posit_op(a, b, op, 32, 2)
        cases.append({
            "test_id": name,
            "a": a, "b": b, "op": OP_CODE_MAP[op], "op_name": op,
            "expected": exp,
            "exp_zero": int(exp == 0),
            "exp_nar": int(exp == 0x80000000),
            "seed": None,
        })

    ops = ["add", "sub", "mul", "div"]
    for idx in range(40):
        # Mix normal values & full-range random 32-bit patterns
        if idx < 20:
            va = rng.uniform(-1000.0, 1000.0)
            vb = rng.uniform(-1000.0, 1000.0)
            a = float_to_posit(va, 32, 2)
            b = float_to_posit(vb, 32, 2)
        else:
            a = rng.randint(0, 0xFFFFFFFF)
            b = rng.randint(0, 0xFFFFFFFF)
        op = ops[idx % 4]
        exp = posit_op(a, b, op, 32, 2)
        cases.append({
            "test_id": f"P32_RND_{idx+1:03d}",
            "a": a, "b": b, "op": OP_CODE_MAP[op], "op_name": op,
            "expected": exp,
            "exp_zero": int(exp == 0),
            "exp_nar": int(exp == 0x80000000),
            "seed": 202632,
        })

    # 128-bit line: {a[31:0], b[31:0], op[31:0], expected[31:0]}
    with open(os.path.join(out_dir, "p32_2_vectors.hex"), "w") as f:
        for c in cases:
            word = ((c["a"] & 0xFFFFFFFF) << 96) | ((c["b"] & 0xFFFFFFFF) << 64) | ((c["op"] & 0xFFFFFFFF) << 32) | (c["expected"] & 0xFFFFFFFF)
            f.write(f"{word:032X}\n")
    return cases


def gen_quire8_vectors(out_dir: str):
    rng = random.Random(202608)
    directed = [
        # ([(a, b, sub), ...], name)
        ([(0x00, 0x00, 0), (0x00, 0x00, 0), (0x00, 0x00, 0), (0x00, 0x00, 0)], "Q8_001_all_zeros"),
        ([(0x40, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0)], "Q8_002_sum_four_ones"),
        ([(0x40, 0x40, 0), (0x40, 0x40, 1), (0x20, 0x40, 0), (0x20, 0x40, 1)], "Q8_003_exact_cancel_to_zero"),
        ([(0x78, 0x78, 0), (0x78, 0x78, 1), (0x20, 0x20, 0), (0x00, 0x00, 0)], "Q8_004_catastrophic_cancel_exact"),
        ([(0x40, 0x50, 0), (0x50, 0x60, 0), (0x60, 0x40, 0), (0xC0, 0x40, 0)], "Q8_005_mixed_dot_product"),
        ([(0x80, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0)], "Q8_006_nar_poison_first"),
        ([(0x40, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x80, 0), (0x40, 0x40, 0)], "Q8_007_nar_poison_mid"),
        ([(0x01, 0x01, 0), (0x01, 0x01, 0), (0x01, 0x01, 0), (0x01, 0x01, 0)], "Q8_008_tiny_accum"),
        ([(0x7F, 0x40, 0), (0x7F, 0x40, 0), (0x7F, 0x40, 0), (0x7F, 0x40, 0)], "Q8_009_large_accum_sat"),
        ([(0xC0, 0xC0, 0), (0xA0, 0x40, 0), (0x40, 0x20, 0), (0x40, 0x20, 1)], "Q8_010_signed_fma"),
        ([(0x30, 0x30, 0), (0x50, 0x20, 0), (0x60, 0x10, 0), (0x40, 0x40, 1)], "Q8_011_frac_accum"),
        ([(0x58, 0x48, 0), (0x58, 0x48, 0), (0xC0, 0x40, 0), (0x00, 0x00, 0)], "Q8_012_nonpow2_dot"),
        ([(0x70, 0x70, 0), (0x70, 0x70, 1), (0x01, 0x01, 0), (0x00, 0x00, 0)], "Q8_013_big_cancel_plus_minpos"),
        ([(0xE0, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0), (0x40, 0x40, 0)], "Q8_014_neg_half_plus_3"),
        ([(0x40, 0x60, 0), (0x40, 0x60, 0), (0x40, 0x60, 0), (0x40, 0x60, 0)], "Q8_015_repeated_accum_2s"),
    ]

    cases = []
    for taps, name in directed:
        q = Quire8Ref()
        for a, b, s in taps:
            q.fma(a, b, bool(s))
        cases.append({
            "test_id": name,
            "taps": taps,
            "expected_q": q.q_word(),
            "expected_p": q.to_posit8(),
            "seed": None,
        })

    for idx in range(25):
        taps = []
        for _ in range(4):
            # Avoid 0x80 randomly unless intentional, keep within realistic P(8,0)
            a = rng.randint(0, 0xFF)
            b = rng.randint(0, 0xFF)
            if a == 0x80:
                a = 0x40
            if b == 0x80:
                b = 0x40
            s = rng.randint(0, 1)
            taps.append((a, b, s))
        q = Quire8Ref()
        for a, b, s in taps:
            q.fma(a, b, bool(s))
        cases.append({
            "test_id": f"Q8_RND_{idx+1:03d}",
            "taps": taps,
            "expected_q": q.q_word(),
            "expected_p": q.to_posit8(),
            "seed": 202608,
        })

    # Pack 4 taps + expected_q(32) + expected_p(8):
    # {a0(8), b0(8), s0(8), a1(8), b1(8), s1(8), a2(8), b2(8), s2(8), a3(8), b3(8), s3(8), exp_q(32), exp_p(8)} = 136 bits (34 hex)
    with open(os.path.join(out_dir, "quire8_vectors.hex"), "w") as f:
        for c in cases:
            taps = c["taps"]
            val = 0
            for a, b, s in taps:
                val = (val << 24) | ((a & 0xFF) << 16) | ((b & 0xFF) << 8) | (s & 0xFF)
            val = (val << 32) | (c["expected_q"] & 0xFFFFFFFF)
            val = (val << 8) | (c["expected_p"] & 0xFF)
            f.write(f"{val:034X}\n")
    return cases


def gen_mac_mmio_vectors(out_dir: str):
    """30 3-tap P(32,2) MAC sequences (matching CubeSat 3D dot-product / sensor fusion)."""
    rng = random.Random(202655)
    p1 = float_to_posit(1.0, 32, 2)
    p2 = float_to_posit(2.0, 32, 2)
    p05 = float_to_posit(0.5, 32, 2)
    pm1 = float_to_posit(-1.0, 32, 2)
    p0 = 0x00000000

    directed = [
        ([(p0, p0), (p0, p0), (p0, p0)], "MAC32_001_all_zero"),
        ([(p1, p1), (p1, p1), (p1, p1)], "MAC32_002_dot_ones_eq_3"),
        ([(p2, p2), (p1, p1), (p05, p2)], "MAC32_003_2x2_1x1_05x2"),
        ([(p1, p1), (pm1, p1), (p2, p05)], "MAC32_004_cancel_plus_1"),
        ([(p2, p05), (p2, p05), (p2, p05)], "MAC32_005_three_ones"),
        ([(float_to_posit(0.57735, 32, 2), float_to_posit(0.57735, 32, 2))] * 3, "MAC32_006_unit_vec_norm_sq"),
        ([(float_to_posit(1.5, 32, 2), float_to_posit(2.5, 32, 2)),
          (float_to_posit(-3.0, 32, 2), float_to_posit(1.25, 32, 2)),
          (float_to_posit(4.0, 32, 2), float_to_posit(0.25, 32, 2))], "MAC32_007_mixed_3d_fusion"),
        ([(float_to_posit(10.0, 32, 2), float_to_posit(10.0, 32, 2)),
          (float_to_posit(5.0, 32, 2), float_to_posit(2.0, 32, 2)),
          (float_to_posit(1.0, 32, 2), float_to_posit(0.5, 32, 2))], "MAC32_008_large_plus_small"),
        ([(pm1, pm1), (pm1, pm1), (pm1, p1)], "MAC32_009_neg_signs"),
        ([(float_to_posit(0.25, 32, 2), float_to_posit(0.25, 32, 2)),
          (float_to_posit(0.5, 32, 2), float_to_posit(0.5, 32, 2)),
          (float_to_posit(0.75, 32, 2), float_to_posit(0.75, 32, 2))], "MAC32_010_quat_partial_norm"),
    ]

    cases = []
    for taps, name in directed:
        acc = 0
        for a, b in taps:
            prod = posit_op(a, b, "mul", 32, 2)
            acc = posit_op(acc, prod, "add", 32, 2)
        cases.append({"test_id": name, "taps": taps, "expected": acc, "seed": None})

    for idx in range(20):
        taps = []
        acc = 0
        for _ in range(3):
            a = float_to_posit(rng.uniform(-16.0, 16.0), 32, 2)
            b = float_to_posit(rng.uniform(-16.0, 16.0), 32, 2)
            taps.append((a, b))
            prod = posit_op(a, b, "mul", 32, 2)
            acc = posit_op(acc, prod, "add", 32, 2)
        cases.append({"test_id": f"MAC32_RND_{idx+1:03d}", "taps": taps, "expected": acc, "seed": 202655})

    # Pack 3 taps (6 x 32b) + expected (32b) = 224 bits (56 hex chars)
    with open(os.path.join(out_dir, "mac_mmio_vectors.hex"), "w") as f:
        for c in cases:
            val = 0
            for a, b in c["taps"]:
                val = (val << 64) | ((a & 0xFFFFFFFF) << 32) | (b & 0xFFFFFFFF)
            val = (val << 32) | (c["expected"] & 0xFFFFFFFF)
            f.write(f"{val:056X}\n")
    return cases


def gen_cordic_vectors(out_dir: str):
    rng = random.Random(202699)
    directed = [
        (0, 0, "CORDIC_001_zero_vec"),
        (1000, 0, "CORDIC_002_0_deg"),
        (1000, 18, "CORDIC_003_small_pos_1deg"),
        (1000, -18, "CORDIC_004_small_neg_1deg"),
        (1000, 1000, "CORDIC_005_45_deg"),
        (0, 1000, "CORDIC_006_90_deg"),
        (-1000, 1000, "CORDIC_007_135_deg"),
        (-1000, 0, "CORDIC_008_180_deg"),
        (-1000, -1000, "CORDIC_009_neg_135_deg"),
        (0, -1000, "CORDIC_010_neg_90_deg"),
        (1000, -1000, "CORDIC_011_neg_45_deg"),
        (1000, 1, "CORDIC_012_quad_bound_q1_q4"),
        (1, 1000, "CORDIC_013_quad_bound_q1_q2"),
        (-1, 1000, "CORDIC_014_quad_bound_q2"),
        (-1000, 1, "CORDIC_015_quad_bound_q2_180"),
        (-1000, -1, "CORDIC_016_quad_bound_q3_180"),
        (-1, -1000, "CORDIC_017_quad_bound_q3_neg90"),
        (1, -1000, "CORDIC_018_quad_bound_q4"),
        (1, 0, "CORDIC_019_near_zero_x1"),
        (0, 1, "CORDIC_020_near_zero_y1"),
        (5000, 8660, "CORDIC_021_60_deg_mag"),
        (8660, 5000, "CORDIC_022_30_deg_mag"),
        (32767, 32767, "CORDIC_023_mag_saturation"),
        (-32768, 0, "CORDIC_024_neg_min_sat"),
    ]
    cases = []
    for x, y, name in directed:
        bam, deg, mag_i, mag_f = cordic_vectoring_ref(x, y)
        cases.append({
            "test_id": name,
            "x": x, "y": y,
            "expected_bam": bam,
            "expected_deg": round(deg, 6),
            "expected_mag": mag_i,
            "seed": None,
        })

    for idx in range(36):
        # Use well-scaled 16-bit vectors in [-20000, 20000] to avoid overflow before scaling
        x = rng.randint(-20000, 20000)
        y = rng.randint(-20000, 20000)
        bam, deg, mag_i, mag_f = cordic_vectoring_ref(x, y)
        cases.append({
            "test_id": f"CORDIC_RND_{idx+1:03d}",
            "x": x, "y": y,
            "expected_bam": bam,
            "expected_deg": round(deg, 6),
            "expected_mag": mag_i,
            "seed": 202699,
        })

    # Pack: {x[15:0], y[15:0], exp_bam[31:0], exp_mag[15:0], reserved[15:0]} = 96 bits (24 hex)
    with open(os.path.join(out_dir, "cordic_vectors.hex"), "w") as f:
        for c in cases:
            val = ((c["x"] & 0xFFFF) << 80) | ((c["y"] & 0xFFFF) << 64) | ((c["expected_bam"] & 0xFFFFFFFF) << 32) | ((c["expected_mag"] & 0xFFFF) << 16)
            f.write(f"{val:024X}\n")
    return cases


def main():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    vec_dir = os.path.join(base, "vectors")
    os.makedirs(vec_dir, exist_ok=True)

    p16 = gen_p16_1_vectors(vec_dir)
    p32 = gen_p32_2_vectors(vec_dir)
    q8 = gen_quire8_vectors(vec_dir)
    mac32 = gen_mac_mmio_vectors(vec_dir)
    cordic = gen_cordic_vectors(vec_dir)

    catalog = {
        "summary": {
            "p16_1_count": len(p16),
            "p32_2_count": len(p32),
            "quire8_count": len(q8),
            "mac_mmio_count": len(mac32),
            "cordic_count": len(cordic),
            "total_rtl_test_cases": len(p16) + len(p32) + len(q8) + len(mac32) + len(cordic),
        },
        "p16_1": p16,
        "p32_2": p32,
        "quire8": q8,
        "mac_mmio": mac32,
        "cordic": cordic,
    }
    with open(os.path.join(vec_dir, "test_catalog.json"), "w") as f:
        json.dump(catalog, f, indent=2)

    print("Generated test vectors:", json.dumps(catalog["summary"], indent=2))


if __name__ == "__main__":
    main()
