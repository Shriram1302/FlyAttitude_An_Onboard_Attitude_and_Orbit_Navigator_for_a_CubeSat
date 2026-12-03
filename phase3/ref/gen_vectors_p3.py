"""
Phase-3 Test Vector Generator for FlyAttitude P(16,1) FMA, 256-bit Quire,
and Unified Posit-Native P-CMAC (FMA + CORDIC Rotation & Vectoring, No-FPU).

Generates 250 deterministic directed & seeded-random test cases:
  1. P(16,1) Fused Multiply-Add (posar_fma)           : 70 cases
  2. P(16,1) 256-bit Exact Quire (posar_quire_param)  : 40 cases
  3. P-CMAC MMIO Arithmetic + Fault Modes             : 40 cases
  4. P-CMAC Posit-Native CORDIC Rotation Mode (16it)  : 50 cases
  5. P-CMAC Posit-Native CORDIC Vectoring Mode (16it) : 50 cases
"""

import json
import math
import os
import random

from posit_ref import (
    float_to_posit,
    posit_fma,
    posit_op,
    posit_to_float,
    QuireParamRef,
)
from cordic_ref import cordic_rotation_ref


def gen_fma16_vectors(out_dir: str):
    rng = random.Random(16001)
    p0 = 0x0000
    p1 = float_to_posit(1.0, 16, 1)
    p2 = float_to_posit(2.0, 16, 1)
    p3 = float_to_posit(3.0, 16, 1)
    p1_5 = float_to_posit(1.5, 16, 1)
    pm1 = float_to_posit(-1.0, 16, 1)
    p_tiny = float_to_posit(2.0 ** -12, 16, 1)
    pa_cat = float_to_posit(1.0 + 2.0 ** -6, 16, 1)
    pb_cat = float_to_posit(1.0 - 2.0 ** -6, 16, 1)

    directed = [
        (p0, p0, p0, "FMA16_001_zero"),
        (p1, p1, p0, "FMA16_002_1x1_plus_0"),
        (p2, p3, p1_5, "FMA16_003_2x3_plus_1p5"),
        (p1, p1, pm1, "FMA16_004_exact_cancel_to_zero"),
        (pa_cat, pb_cat, pm1, "FMA16_005_catastrophic_cancel_fused"),
        (float_to_posit(256.0, 16, 1), float_to_posit(256.0, 16, 1), float_to_posit(-65536.0, 16, 1), "FMA16_006_large_cancel"),
        (float_to_posit(256.0, 16, 1), float_to_posit(256.0, 16, 1), float_to_posit(-65535.0, 16, 1), "FMA16_007_large_cancel_plus_1"),
        (p0, p2, p_tiny, "FMA16_008_zero_mul_plus_tiny"),
        (p2, p0, pm1, "FMA16_009_mul_zero_plus_neg1"),
        (0x8000, p1, p1, "FMA16_010_nar_a"),
        (p1, 0x8000, p1, "FMA16_011_nar_b"),
        (p1, p1, 0x8000, "FMA16_012_nar_c"),
        (0x7FFF, p2, p1, "FMA16_013_maxpos_sat"),
        (0x8001, p2, pm1, "FMA16_014_negmaxpos_sat"),
        (0x0001, float_to_posit(0.5, 16, 1), p0, "FMA16_015_minpos_sat"),
        (float_to_posit(0.70710678, 16, 1), float_to_posit(0.70710678, 16, 1), float_to_posit(0.5, 16, 1), "FMA16_016_quat_norm"),
        (float_to_posit(-2.5, 16, 1), float_to_posit(4.0, 16, 1), float_to_posit(10.0, 16, 1), "FMA16_017_signed_cancel"),
        (float_to_posit(3.14159265, 16, 1), float_to_posit(0.5, 16, 1), float_to_posit(-1.0, 16, 1), "FMA16_018_pi_half_minus_1"),
        (float_to_posit(1e-4, 16, 1), float_to_posit(1e-4, 16, 1), p1, "FMA16_019_tiny_plus_1"),
        (float_to_posit(6871.0, 16, 1), float_to_posit(1e-2, 16, 1), float_to_posit(7.6165, 16, 1), "FMA16_020_orbit_km_step"),
    ]
    cases = []
    for a, b, c, name in directed:
        exp = posit_fma(a, b, c, 16, 1)
        cases.append({"test_id": name, "a": a, "b": b, "c": c, "expected": exp, "seed": None})

    for idx in range(50):
        if idx < 30:
            a = float_to_posit(rng.uniform(-200.0, 200.0), 16, 1)
            b = float_to_posit(rng.uniform(-200.0, 200.0), 16, 1)
            c = float_to_posit(rng.uniform(-200.0, 200.0), 16, 1)
        else:
            a = rng.randint(0, 0xFFFF)
            b = rng.randint(0, 0xFFFF)
            c = rng.randint(0, 0xFFFF)
        exp = posit_fma(a, b, c, 16, 1)
        cases.append({"test_id": f"FMA16_RND_{idx+1:03d}", "a": a, "b": b, "c": c, "expected": exp, "seed": 16001})

    # Store zero-extended in 32-bit lanes: {a(32), b(32), c(32), expected(32)} = 128 bits (32 hex)
    with open(os.path.join(out_dir, "fma16_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["a"] & 0xFFFF) << 96) | ((c["b"] & 0xFFFF) << 64) | ((c["c"] & 0xFFFF) << 32) | (c["expected"] & 0xFFFF)
            f.write(f"{w:032X}\n")
    return cases


def gen_quire256_vectors(out_dir: str):
    rng = random.Random(16002)
    p0 = 0x0000
    p1 = float_to_posit(1.0, 16, 1)
    p2 = float_to_posit(2.0, 16, 1)
    p1_5 = float_to_posit(1.5, 16, 1)
    p_big = float_to_posit(2.0 ** 20, 16, 1)
    p_sml = float_to_posit(2.0 ** -20, 16, 1)
    p_half = float_to_posit(0.5, 16, 1)

    directed = [
        ([(p0, p0, 0), (p0, p0, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_001_zeros"),
        ([(p1, p2, 0), (p2, p1_5, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_002_1x2_plus_2x1p5"),
        ([(p_big, p_big, 0), (p_sml, p_sml, 0), (p_big, p_big, 1), (p0, p0, 0)], "Q256_003_2e40_cancel_to_2e_m40"),
        ([(p1, p1, 0), (p1, p1, 0), (p1, p1, 0), (p1, p1, 0)], "Q256_004_four_ones"),
        ([(p_half, p_half, 0), (p_half, p_half, 0), (p_half, p_half, 0), (p_half, p_half, 0)], "Q256_005_quat_norm_1"),
        ([(0x8000, p1, 0), (p1, p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_006_nar_first"),
        ([(p1, p1, 0), (p1, 0x8000, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_007_nar_second"),
        ([(float_to_posit(-3.25, 16, 1), p2, 0), (float_to_posit(6.5, 16, 1), p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_008_exact_cancel"),
        ([(float_to_posit(1000.0, 16, 1), float_to_posit(0.125, 16, 1), 0), (float_to_posit(-125.0, 16, 1), p1, 0), (p1_5, p2, 0), (p0, p0, 0)], "Q256_009_mixed_sub"),
        ([(0x7FFF, p1, 0), (0x7FFF, p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q256_010_maxpos_sat"),
        ([(float_to_posit(1e5, 16, 1), float_to_posit(1e5, 16, 1), 0), (p1, p1, 0), (float_to_posit(1e5, 16, 1), float_to_posit(1e5, 16, 1), 1), (p0, p0, 0)], "Q256_011_1e10_cancel_1"),
        ([(p2, p2, 1), (p2, p2, 1), (p1, p1, 0), (p0, p0, 0)], "Q256_012_neg_accum"),
        ([(float_to_posit(0.25, 16, 1), float_to_posit(0.25, 16, 1), 0)] * 4, "Q256_013_quarter"),
        ([(float_to_posit(2.0 ** 12, 16, 1), float_to_posit(2.0 ** 12, 16, 1), 0), (p_half, p_half, 0), (float_to_posit(2.0 ** 12, 16, 1), float_to_posit(2.0 ** 12, 16, 1), 1), (p_half, p_half, 0)], "Q256_014_2e24_cancel_to_half"),
        ([(float_to_posit(12.25, 16, 1), float_to_posit(-4.5, 16, 1), 0), (float_to_posit(7.25, 16, 1), float_to_posit(8.0, 16, 1), 0), (p1, p1, 1), (p2, p2, 0)], "Q256_015_4tap_mixed"),
    ]

    cases = []
    for taps, name in directed:
        q = QuireParamRef(16, 1)
        for a, b, s in taps:
            q.fma(a, b, bool(s))
        cases.append({"test_id": name, "taps": taps, "expected_p": q.to_posit(), "seed": None})

    for idx in range(25):
        taps = []
        q = QuireParamRef(16, 1)
        for _ in range(4):
            a = float_to_posit(rng.uniform(-50.0, 50.0), 16, 1)
            b = float_to_posit(rng.uniform(-50.0, 50.0), 16, 1)
            s = rng.randint(0, 1)
            taps.append((a, b, s))
            q.fma(a, b, bool(s))
        cases.append({"test_id": f"Q256_RND_{idx+1:03d}", "taps": taps, "expected_p": q.to_posit(), "seed": 16002})

    # {4 taps (a32, b32, s8 = 72b each -> 288b), expected_p(32)} = 320 bits (80 hex)
    with open(os.path.join(out_dir, "quire256_vectors.hex"), "w") as f:
        for c in cases:
            val = 0
            for a, b, s in c["taps"]:
                val = (val << 72) | ((a & 0xFFFF) << 40) | ((b & 0xFFFF) << 8) | (s & 0xFF)
            val = (val << 32) | (c["expected_p"] & 0xFFFF)
            f.write(f"{val:080X}\n")
    return cases


def gen_pcmac16_arith_vectors(out_dir: str):
    rng = random.Random(16003)
    cases = []
    modes = [0, 1, 2, 3]
    for idx in range(40):
        mode = modes[idx % 4]
        if idx < 12:
            vals = [(1.0, 2.0, 3.0), (0.0, 5.0, -2.5), (-1.5, 4.0, 6.0), (0.5, 0.5, 0.75)]
            va, vb, vc = vals[idx % 4]
        else:
            va = rng.uniform(-30.0, 30.0)
            vb = rng.uniform(-30.0, 30.0)
            vc = rng.uniform(-30.0, 30.0)
        pa = float_to_posit(va, 16, 1)
        pb = float_to_posit(vb, 16, 1)
        pc = float_to_posit(vc, 16, 1)

        if mode == 0:
            exp = posit_fma(pa, pb, pc, 16, 1)
        elif mode == 1:
            exp = posit_op(pa, pb, "add", 16, 1)
        elif mode == 2:
            exp = posit_op(pa, pb, "sub", 16, 1)
        else:
            exp = posit_op(pa, pb, "mul", 16, 1)
        cases.append({
            "test_id": f"PCMAC16_ARITH_{idx+1:03d}",
            "mode": mode, "a": pa, "b": pb, "c": pc, "expected": exp,
            "seed": None if idx < 12 else 16003,
        })

    with open(os.path.join(out_dir, "pcmac16_arith_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["mode"] & 0xFFFFFFFF) << 128) | ((c["a"] & 0xFFFF) << 96) | ((c["b"] & 0xFFFF) << 64) | ((c["c"] & 0xFFFF) << 32) | (c["expected"] & 0xFFFF)
            f.write(f"{w:040X}\n")
    return cases


def gen_pcmac16_cordic_rot_vectors(out_dir: str):
    rng = random.Random(16004)
    directed_deg = [
        (1.0, 0.0, 0.0, "ROT16_001_0deg"),
        (1.0, 0.0, 1.0, "ROT16_002_pos1deg"),
        (1.0, 0.0, -1.0, "ROT16_003_neg1deg"),
        (1.0, 0.0, 30.0, "ROT16_004_30deg"),
        (1.0, 0.0, 45.0, "ROT16_005_45deg"),
        (1.0, 0.0, 90.0, "ROT16_006_90deg"),
        (1.0, 0.0, -90.0, "ROT16_007_neg90deg"),
        (1.0, 0.0, 135.0, "ROT16_008_135deg"),
        (1.0, 0.0, -135.0, "ROT16_009_neg135deg"),
        (1.0, 0.0, 179.0, "ROT16_010_179deg"),
        (1.0, 0.0, -179.0, "ROT16_011_neg179deg"),
        (1.0, 0.0, 180.0, "ROT16_012_180deg"),
        (2.5, -1.25, 45.0, "ROT16_013_arbitrary_vec_45"),
        (-3.0, 4.0, -60.0, "ROT16_014_arbitrary_vec_neg60"),
        (0.0, 0.0, 45.0, "ROT16_015_zero_vec"),
        (0.0, 1.0, 90.0, "ROT16_016_y_unit_90"),
        (0.05, 0.05, 25.0, "ROT16_017_small_vec"),
        (-1.0, -1.0, 120.0, "ROT16_018_q3_120deg"),
        (5.0, 0.0, -150.0, "ROT16_019_neg150deg"),
        (0.8660254, 0.5, -30.0, "ROT16_020_unrotate_to_x"),
    ]
    cases = []
    for vx, vy, deg, name in directed_deg:
        px = float_to_posit(vx, 16, 1)
        py = float_to_posit(vy, 16, 1)
        pz = float_to_posit(math.radians(deg), 16, 1)
        rx, ry = cordic_rotation_ref(posit_to_float(px, 16, 1), posit_to_float(py, 16, 1), posit_to_float(pz, 16, 1))
        cases.append({
            "test_id": name, "x": px, "y": py, "z": pz,
            "exp_x": float_to_posit(rx, 16, 1), "exp_y": float_to_posit(ry, 16, 1),
            "deg": deg, "seed": None,
        })

    for idx in range(30):
        vx = rng.uniform(-8.0, 8.0)
        vy = rng.uniform(-8.0, 8.0)
        deg = rng.uniform(-179.9, 179.9)
        px = float_to_posit(vx, 16, 1)
        py = float_to_posit(vy, 16, 1)
        pz = float_to_posit(math.radians(deg), 16, 1)
        rx, ry = cordic_rotation_ref(posit_to_float(px, 16, 1), posit_to_float(py, 16, 1), posit_to_float(pz, 16, 1))
        cases.append({
            "test_id": f"ROT16_RND_{idx+1:03d}", "x": px, "y": py, "z": pz,
            "exp_x": float_to_posit(rx, 16, 1), "exp_y": float_to_posit(ry, 16, 1),
            "deg": round(deg, 4), "seed": 16004,
        })

    with open(os.path.join(out_dir, "pcmac16_cordic_rot_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["x"] & 0xFFFF) << 128) | ((c["y"] & 0xFFFF) << 96) | ((c["z"] & 0xFFFF) << 64) | ((c["exp_x"] & 0xFFFF) << 32) | (c["exp_y"] & 0xFFFF)
            f.write(f"{w:040X}\n")
    return cases


def gen_pcmac16_cordic_vec_vectors(out_dir: str):
    rng = random.Random(16005)
    directed = [
        (0.0, 0.0, "VEC16_001_zero"),
        (1.0, 0.0, "VEC16_002_0deg"),
        (1.0, 0.017455, "VEC16_003_pos1deg"),
        (1.0, -0.017455, "VEC16_004_neg1deg"),
        (1.0, 1.0, "VEC16_005_45deg"),
        (0.0, 1.0, "VEC16_006_90deg"),
        (-1.0, 1.0, "VEC16_007_135deg"),
        (-1.0, 0.0, "VEC16_008_180deg"),
        (-1.0, -1.0, "VEC16_009_neg135deg"),
        (0.0, -1.0, "VEC16_010_neg90deg"),
        (1.0, -1.0, "VEC16_011_neg45deg"),
        (3.0, 4.0, "VEC16_012_3_4_5"),
        (-3.0, 4.0, "VEC16_013_neg3_4_5"),
        (-3.0, -4.0, "VEC16_014_neg3_neg4_5"),
        (3.0, -4.0, "VEC16_015_3_neg4_5"),
        (0.01, 0.01, "VEC16_016_near_zero_vec"),
        (50.0, 1.0, "VEC16_017_quad_bound_q1"),
        (-50.0, 1.0, "VEC16_018_quad_bound_q2"),
        (-50.0, -1.0, "VEC16_019_quad_bound_q3"),
        (50.0, -1.0, "VEC16_020_quad_bound_q4"),
    ]
    cases = []
    for vx, vy, name in directed:
        px = float_to_posit(vx, 16, 1)
        py = float_to_posit(vy, 16, 1)
        fx = posit_to_float(px, 16, 1)
        fy = posit_to_float(py, 16, 1)
        mag = math.hypot(fx, fy)
        ang = 0.0 if (fx == 0.0 and fy == 0.0) else math.atan2(fy, fx)
        cases.append({
            "test_id": name, "x": px, "y": py,
            "exp_mag": float_to_posit(mag, 16, 1),
            "exp_ang": float_to_posit(ang, 16, 1),
            "seed": None,
        })

    for idx in range(30):
        vx = rng.uniform(-15.0, 15.0)
        vy = rng.uniform(-15.0, 15.0)
        px = float_to_posit(vx, 16, 1)
        py = float_to_posit(vy, 16, 1)
        fx = posit_to_float(px, 16, 1)
        fy = posit_to_float(py, 16, 1)
        mag = math.hypot(fx, fy)
        ang = math.atan2(fy, fx)
        cases.append({
            "test_id": f"VEC16_RND_{idx+1:03d}", "x": px, "y": py,
            "exp_mag": float_to_posit(mag, 16, 1),
            "exp_ang": float_to_posit(ang, 16, 1),
            "seed": 16005,
        })

    with open(os.path.join(out_dir, "pcmac16_cordic_vec_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["x"] & 0xFFFF) << 96) | ((c["y"] & 0xFFFF) << 64) | ((c["exp_mag"] & 0xFFFF) << 32) | (c["exp_ang"] & 0xFFFF)
            f.write(f"{w:032X}\n")
    return cases


def main():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    vec_dir = os.path.join(base, "vectors")
    os.makedirs(vec_dir, exist_ok=True)

    fma = gen_fma16_vectors(vec_dir)
    q256 = gen_quire256_vectors(vec_dir)
    arith = gen_pcmac16_arith_vectors(vec_dir)
    rot = gen_pcmac16_cordic_rot_vectors(vec_dir)
    vec = gen_pcmac16_cordic_vec_vectors(vec_dir)

    catalog = {
        "summary": {
            "fma16_count": len(fma),
            "quire256_count": len(q256),
            "pcmac16_arith_count": len(arith),
            "pcmac16_cordic_rot_count": len(rot),
            "pcmac16_cordic_vec_count": len(vec),
            "total_phase3_vectors": len(fma) + len(q256) + len(arith) + len(rot) + len(vec),
        },
        "fma16": fma,
        "quire256": q256,
        "pcmac16_arith": arith,
        "pcmac16_cordic_rot": rot,
        "pcmac16_cordic_vec": vec,
    }
    with open(os.path.join(vec_dir, "phase3_catalog.json"), "w") as f:
        json.dump(catalog, f, indent=2)
    print("Generated Phase-3 P(16,1) test vectors:", json.dumps(catalog["summary"], indent=2))


if __name__ == "__main__":
    main()
