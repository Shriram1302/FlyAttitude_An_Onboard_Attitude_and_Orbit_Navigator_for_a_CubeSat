"""
Phase-2 Test Vector Generator for FlyAttitude P(32,2) FMA, 512-bit Quire,
and Unified Posit-Native P-CMAC (FMA + CORDIC Rotation & Vectoring).

Generates 250 deterministic directed & seeded-random test cases:
  1. P(32,2) Fused Multiply-Add (posar_fma)           : 70 cases
  2. P(32,2) 512-bit Exact Quire (posar_quire_param)  : 40 cases
  3. P-CMAC MMIO Arithmetic + Fault Modes             : 40 cases
  4. P-CMAC Posit-Native CORDIC Rotation Mode         : 50 cases
  5. P-CMAC Posit-Native CORDIC Vectoring Mode        : 50 cases
"""

import json
import math
import os
import random

from posit_ref import (
    decode_posit,
    encode_posit,
    float_to_posit,
    posit_fma,
    posit_op,
    posit_to_float,
    QuireParamRef,
)
from cordic_ref import cordic_rotation_ref


def gen_fma32_vectors(out_dir: str):
    rng = random.Random(32001)
    p0 = 0x00000000
    p1 = float_to_posit(1.0, 32, 2)
    p2 = float_to_posit(2.0, 32, 2)
    p3 = float_to_posit(3.0, 32, 2)
    p1_5 = float_to_posit(1.5, 32, 2)
    pm1 = float_to_posit(-1.0, 32, 2)
    p_tiny = float_to_posit(2.0 ** -25, 32, 2)
    # Catastrophic cancellation test: (1 + 2^-14)*(1 - 2^-14) + (-1) = -2^-28 (exact in FMA, 0 in rounded mul+add!)
    pa_cat = float_to_posit(1.0 + 2.0 ** -14, 32, 2)
    pb_cat = float_to_posit(1.0 - 2.0 ** -14, 32, 2)

    directed = [
        (p0, p0, p0, "FMA32_001_zero"),
        (p1, p1, p0, "FMA32_002_1x1_plus_0"),
        (p2, p3, p1_5, "FMA32_003_2x3_plus_1p5"),
        (p1, p1, pm1, "FMA32_004_exact_cancel_to_zero"),
        (pa_cat, pb_cat, pm1, "FMA32_005_catastrophic_cancel_fused"),
        (float_to_posit(1e6, 32, 2), float_to_posit(1e6, 32, 2), float_to_posit(-1e12, 32, 2), "FMA32_006_large_cancel"),
        (float_to_posit(1e6, 32, 2), float_to_posit(1e6, 32, 2), float_to_posit(-(1e12 - 1.0), 32, 2), "FMA32_007_large_cancel_plus_1"),
        (p0, p2, p_tiny, "FMA32_008_zero_mul_plus_tiny"),
        (p2, p0, pm1, "FMA32_009_mul_zero_plus_neg1"),
        (0x80000000, p1, p1, "FMA32_010_nar_a"),
        (p1, 0x80000000, p1, "FMA32_011_nar_b"),
        (p1, p1, 0x80000000, "FMA32_012_nar_c"),
        (0x7FFFFFFF, p2, p1, "FMA32_013_maxpos_sat"),
        (0x80000001, p2, pm1, "FMA32_014_negmaxpos_sat"),
        (0x00000001, float_to_posit(0.5, 32, 2), p0, "FMA32_015_minpos_sat"),
        (float_to_posit(0.70710678, 32, 2), float_to_posit(0.70710678, 32, 2), float_to_posit(0.5, 32, 2), "FMA32_016_quat_norm"),
        (float_to_posit(-2.5, 32, 2), float_to_posit(4.0, 32, 2), float_to_posit(10.0, 32, 2), "FMA32_017_signed_cancel"),
        (float_to_posit(3.14159265, 32, 2), float_to_posit(0.5, 32, 2), float_to_posit(-1.0, 32, 2), "FMA32_018_pi_half_minus_1"),
        (float_to_posit(1e-10, 32, 2), float_to_posit(1e-10, 32, 2), p1, "FMA32_019_tiny_plus_1"),
        (float_to_posit(6871000.0, 32, 2), float_to_posit(1e-3, 32, 2), float_to_posit(7616.5, 32, 2), "FMA32_020_orbit_step"),
    ]
    cases = []
    for a, b, c, name in directed:
        exp = posit_fma(a, b, c, 32, 2)
        cases.append({"test_id": name, "a": a, "b": b, "c": c, "expected": exp, "seed": None})

    for idx in range(50):
        if idx < 30:
            a = float_to_posit(rng.uniform(-500.0, 500.0), 32, 2)
            b = float_to_posit(rng.uniform(-500.0, 500.0), 32, 2)
            c = float_to_posit(rng.uniform(-500.0, 500.0), 32, 2)
        else:
            a = rng.randint(0, 0xFFFFFFFF)
            b = rng.randint(0, 0xFFFFFFFF)
            c = rng.randint(0, 0xFFFFFFFF)
        exp = posit_fma(a, b, c, 32, 2)
        cases.append({"test_id": f"FMA32_RND_{idx+1:03d}", "a": a, "b": b, "c": c, "expected": exp, "seed": 32001})

    # {a(32), b(32), c(32), expected(32)} = 128 bits (32 hex)
    with open(os.path.join(out_dir, "fma32_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["a"] & 0xFFFFFFFF) << 96) | ((c["b"] & 0xFFFFFFFF) << 64) | ((c["c"] & 0xFFFFFFFF) << 32) | (c["expected"] & 0xFFFFFFFF)
            f.write(f"{w:032X}\n")
    return cases


def gen_quire512_vectors(out_dir: str):
    rng = random.Random(32002)
    p0 = 0x00000000
    p1 = float_to_posit(1.0, 32, 2)
    p2 = float_to_posit(2.0, 32, 2)
    p1_5 = float_to_posit(1.5, 32, 2)
    p_big = float_to_posit(2.0 ** 60, 32, 2)
    p_sml = float_to_posit(2.0 ** -60, 32, 2)
    p_half = float_to_posit(0.5, 32, 2)

    directed = [
        ([(p0, p0, 0), (p0, p0, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_001_zeros"),
        ([(p1, p2, 0), (p2, p1_5, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_002_1x2_plus_2x1p5"),
        ([(p_big, p_big, 0), (p_sml, p_sml, 0), (p_big, p_big, 1), (p0, p0, 0)], "Q512_003_2e120_cancel_to_2e_m120"),
        ([(p1, p1, 0), (p1, p1, 0), (p1, p1, 0), (p1, p1, 0)], "Q512_004_four_ones"),
        ([(p_half, p_half, 0), (p_half, p_half, 0), (p_half, p_half, 0), (p_half, p_half, 0)], "Q512_005_quat_norm_1"),
        ([(0x80000000, p1, 0), (p1, p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_006_nar_first"),
        ([(p1, p1, 0), (p1, 0x80000000, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_007_nar_second"),
        ([(float_to_posit(-3.25, 32, 2), p2, 0), (float_to_posit(6.5, 32, 2), p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_008_exact_cancel"),
        ([(float_to_posit(1000.0, 32, 2), float_to_posit(0.125, 32, 2), 0), (float_to_posit(-125.0, 32, 2), p1, 0), (p1_5, p2, 0), (p0, p0, 0)], "Q512_009_mixed_sub"),
        ([(0x7FFFFFFF, p1, 0), (0x7FFFFFFF, p1, 0), (p0, p0, 0), (p0, p0, 0)], "Q512_010_maxpos_sat"),
        ([(float_to_posit(1e15, 32, 2), float_to_posit(1e15, 32, 2), 0), (p1, p1, 0), (float_to_posit(1e15, 32, 2), float_to_posit(1e15, 32, 2), 1), (p0, p0, 0)], "Q512_011_1e30_cancel_1"),
        ([(p2, p2, 1), (p2, p2, 1), (p1, p1, 0), (p0, p0, 0)], "Q512_012_neg_accum"),
        ([(float_to_posit(0.25, 32, 2), float_to_posit(0.25, 32, 2), 0)] * 4, "Q512_013_quarter"),
        ([(float_to_posit(2.0 ** 30, 32, 2), float_to_posit(2.0 ** 30, 32, 2), 0), (p_half, p_half, 0), (float_to_posit(2.0 ** 30, 32, 2), float_to_posit(2.0 ** 30, 32, 2), 1), (p_half, p_half, 0)], "Q512_014_2e60_cancel_to_half"),
        ([(float_to_posit(12.345, 32, 2), float_to_posit(-4.5, 32, 2), 0), (float_to_posit(7.25, 32, 2), float_to_posit(8.0, 32, 2), 0), (p1, p1, 1), (p2, p2, 0)], "Q512_015_4tap_mixed"),
    ]

    cases = []
    for taps, name in directed:
        q = QuireParamRef(32, 2)
        for a, b, s in taps:
            q.fma(a, b, bool(s))
        cases.append({"test_id": name, "taps": taps, "expected_p": q.to_posit(), "seed": None})

    for idx in range(25):
        taps = []
        q = QuireParamRef(32, 2)
        for _ in range(4):
            a = float_to_posit(rng.uniform(-100.0, 100.0), 32, 2)
            b = float_to_posit(rng.uniform(-100.0, 100.0), 32, 2)
            s = rng.randint(0, 1)
            taps.append((a, b, s))
            q.fma(a, b, bool(s))
        cases.append({"test_id": f"Q512_RND_{idx+1:03d}", "taps": taps, "expected_p": q.to_posit(), "seed": 32002})

    # {4 taps (a32, b32, s8 = 72b each -> 288b), expected_p(32)} = 320 bits (80 hex)
    with open(os.path.join(out_dir, "quire512_vectors.hex"), "w") as f:
        for c in cases:
            val = 0
            for a, b, s in c["taps"]:
                val = (val << 72) | ((a & 0xFFFFFFFF) << 40) | ((b & 0xFFFFFFFF) << 8) | (s & 0xFF)
            val = (val << 32) | (c["expected_p"] & 0xFFFFFFFF)
            f.write(f"{val:080X}\n")
    return cases


def gen_pcmac_arith_vectors(out_dir: str):
    """40 MMIO arithmetic cases covering MODE_FMA(0), MODE_ADD(1), MODE_SUB(2), MODE_MUL(3)."""
    rng = random.Random(32003)
    cases = []
    modes = [0, 1, 2, 3]
    for idx in range(40):
        mode = modes[idx % 4]
        if idx < 12:
            vals = [(1.0, 2.0, 3.0), (0.0, 5.0, -2.5), (-1.5, 4.0, 6.0), (0.5, 0.5, 0.75)]
            va, vb, vc = vals[idx % 4]
        else:
            va = rng.uniform(-50.0, 50.0)
            vb = rng.uniform(-50.0, 50.0)
            vc = rng.uniform(-50.0, 50.0)
        pa = float_to_posit(va, 32, 2)
        pb = float_to_posit(vb, 32, 2)
        pc = float_to_posit(vc, 32, 2)

        if mode == 0:
            exp = posit_fma(pa, pb, pc, 32, 2)
        elif mode == 1:
            exp = posit_op(pa, pb, "add", 32, 2)
        elif mode == 2:
            exp = posit_op(pa, pb, "sub", 32, 2)
        else:
            exp = posit_op(pa, pb, "mul", 32, 2)
        cases.append({
            "test_id": f"PCMAC_ARITH_{idx+1:03d}",
            "mode": mode, "a": pa, "b": pb, "c": pc, "expected": exp,
            "seed": None if idx < 12 else 32003,
        })

    # {mode(32), a(32), b(32), c(32), expected(32)} = 160 bits (40 hex)
    with open(os.path.join(out_dir, "pcmac_arith_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["mode"] & 0xFFFFFFFF) << 128) | ((c["a"] & 0xFFFFFFFF) << 96) | ((c["b"] & 0xFFFFFFFF) << 64) | ((c["c"] & 0xFFFFFFFF) << 32) | (c["expected"] & 0xFFFFFFFF)
            f.write(f"{w:040X}\n")
    return cases


def gen_pcmac_cordic_rot_vectors(out_dir: str):
    """50 Posit-native CORDIC Rotation tests covering [-pi, +pi]."""
    rng = random.Random(32004)
    directed_deg = [
        (1.0, 0.0, 0.0, "ROT_001_0deg"),
        (1.0, 0.0, 1.0, "ROT_002_pos1deg"),
        (1.0, 0.0, -1.0, "ROT_003_neg1deg"),
        (1.0, 0.0, 30.0, "ROT_004_30deg"),
        (1.0, 0.0, 45.0, "ROT_005_45deg"),
        (1.0, 0.0, 90.0, "ROT_006_90deg"),
        (1.0, 0.0, -90.0, "ROT_007_neg90deg"),
        (1.0, 0.0, 135.0, "ROT_008_135deg"),
        (1.0, 0.0, -135.0, "ROT_009_neg135deg"),
        (1.0, 0.0, 179.0, "ROT_010_179deg"),
        (1.0, 0.0, -179.0, "ROT_011_neg179deg"),
        (1.0, 0.0, 180.0, "ROT_012_180deg"),
        (2.5, -1.25, 45.0, "ROT_013_arbitrary_vec_45"),
        (-3.0, 4.0, -60.0, "ROT_014_arbitrary_vec_neg60"),
        (0.0, 0.0, 45.0, "ROT_015_zero_vec"),
        (0.0, 1.0, 90.0, "ROT_016_y_unit_90"),
        (1e-3, 1e-3, 25.0, "ROT_017_small_vec"),
        (-1.0, -1.0, 120.0, "ROT_018_q3_120deg"),
        (5.0, 0.0, -150.0, "ROT_019_neg150deg"),
        (0.8660254, 0.5, -30.0, "ROT_020_unrotate_to_x"),
    ]
    cases = []
    for vx, vy, deg, name in directed_deg:
        px = float_to_posit(vx, 32, 2)
        py = float_to_posit(vy, 32, 2)
        rad = math.radians(deg)
        pz = float_to_posit(rad, 32, 2)
        rx, ry = cordic_rotation_ref(posit_to_float(px, 32, 2), posit_to_float(py, 32, 2), posit_to_float(pz, 32, 2))
        cases.append({
            "test_id": name, "x": px, "y": py, "z": pz,
            "exp_x": float_to_posit(rx, 32, 2), "exp_y": float_to_posit(ry, 32, 2),
            "deg": deg, "seed": None,
        })

    for idx in range(30):
        vx = rng.uniform(-10.0, 10.0)
        vy = rng.uniform(-10.0, 10.0)
        deg = rng.uniform(-179.9, 179.9)
        px = float_to_posit(vx, 32, 2)
        py = float_to_posit(vy, 32, 2)
        pz = float_to_posit(math.radians(deg), 32, 2)
        rx, ry = cordic_rotation_ref(posit_to_float(px, 32, 2), posit_to_float(py, 32, 2), posit_to_float(pz, 32, 2))
        cases.append({
            "test_id": f"ROT_RND_{idx+1:03d}", "x": px, "y": py, "z": pz,
            "exp_x": float_to_posit(rx, 32, 2), "exp_y": float_to_posit(ry, 32, 2),
            "deg": round(deg, 4), "seed": 32004,
        })

    # {x(32), y(32), z(32), exp_x(32), exp_y(32)} = 160 bits (40 hex)
    with open(os.path.join(out_dir, "pcmac_cordic_rot_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["x"] & 0xFFFFFFFF) << 128) | ((c["y"] & 0xFFFFFFFF) << 96) | ((c["z"] & 0xFFFFFFFF) << 64) | ((c["exp_x"] & 0xFFFFFFFF) << 32) | (c["exp_y"] & 0xFFFFFFFF)
            f.write(f"{w:040X}\n")
    return cases


def gen_pcmac_cordic_vec_vectors(out_dir: str):
    """50 Posit-native CORDIC Vectoring tests covering all 4 quadrants & boundary cases."""
    rng = random.Random(32005)
    directed = [
        (0.0, 0.0, "VEC_001_zero"),
        (1.0, 0.0, "VEC_002_0deg"),
        (1.0, 0.017455, "VEC_003_pos1deg"),
        (1.0, -0.017455, "VEC_004_neg1deg"),
        (1.0, 1.0, "VEC_005_45deg"),
        (0.0, 1.0, "VEC_006_90deg"),
        (-1.0, 1.0, "VEC_007_135deg"),
        (-1.0, 0.0, "VEC_008_180deg"),
        (-1.0, -1.0, "VEC_009_neg135deg"),
        (0.0, -1.0, "VEC_010_neg90deg"),
        (1.0, -1.0, "VEC_011_neg45deg"),
        (3.0, 4.0, "VEC_012_3_4_5"),
        (-3.0, 4.0, "VEC_013_neg3_4_5"),
        (-3.0, -4.0, "VEC_014_neg3_neg4_5"),
        (3.0, -4.0, "VEC_015_3_neg4_5"),
        (1e-4, 1e-4, "VEC_016_near_zero_vec"),
        (1000.0, 1.0, "VEC_017_quad_bound_q1"),
        (-1000.0, 1.0, "VEC_018_quad_bound_q2"),
        (-1000.0, -1.0, "VEC_019_quad_bound_q3"),
        (1000.0, -1.0, "VEC_020_quad_bound_q4"),
    ]
    cases = []
    for vx, vy, name in directed:
        px = float_to_posit(vx, 32, 2)
        py = float_to_posit(vy, 32, 2)
        fx = posit_to_float(px, 32, 2)
        fy = posit_to_float(py, 32, 2)
        mag = math.hypot(fx, fy)
        ang = 0.0 if (fx == 0.0 and fy == 0.0) else math.atan2(fy, fx)
        cases.append({
            "test_id": name, "x": px, "y": py,
            "exp_mag": float_to_posit(mag, 32, 2),
            "exp_ang": float_to_posit(ang, 32, 2),
            "seed": None,
        })

    for idx in range(30):
        vx = rng.uniform(-25.0, 25.0)
        vy = rng.uniform(-25.0, 25.0)
        px = float_to_posit(vx, 32, 2)
        py = float_to_posit(vy, 32, 2)
        fx = posit_to_float(px, 32, 2)
        fy = posit_to_float(py, 32, 2)
        mag = math.hypot(fx, fy)
        ang = math.atan2(fy, fx)
        cases.append({
            "test_id": f"VEC_RND_{idx+1:03d}", "x": px, "y": py,
            "exp_mag": float_to_posit(mag, 32, 2),
            "exp_ang": float_to_posit(ang, 32, 2),
            "seed": 32005,
        })

    # {x(32), y(32), exp_mag(32), exp_ang(32)} = 128 bits (32 hex)
    with open(os.path.join(out_dir, "pcmac_cordic_vec_vectors.hex"), "w") as f:
        for c in cases:
            w = ((c["x"] & 0xFFFFFFFF) << 96) | ((c["y"] & 0xFFFFFFFF) << 64) | ((c["exp_mag"] & 0xFFFFFFFF) << 32) | (c["exp_ang"] & 0xFFFFFFFF)
            f.write(f"{w:032X}\n")
    return cases


def main():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    vec_dir = os.path.join(base, "vectors")
    os.makedirs(vec_dir, exist_ok=True)

    fma = gen_fma32_vectors(vec_dir)
    q512 = gen_quire512_vectors(vec_dir)
    arith = gen_pcmac_arith_vectors(vec_dir)
    rot = gen_pcmac_cordic_rot_vectors(vec_dir)
    vec = gen_pcmac_cordic_vec_vectors(vec_dir)

    catalog = {
        "summary": {
            "fma32_count": len(fma),
            "quire512_count": len(q512),
            "pcmac_arith_count": len(arith),
            "pcmac_cordic_rot_count": len(rot),
            "pcmac_cordic_vec_count": len(vec),
            "total_phase2_vectors": len(fma) + len(q512) + len(arith) + len(rot) + len(vec),
        },
        "fma32": fma,
        "quire512": q512,
        "pcmac_arith": arith,
        "pcmac_cordic_rot": rot,
        "pcmac_cordic_vec": vec,
    }
    with open(os.path.join(vec_dir, "phase2_catalog.json"), "w") as f:
        json.dump(catalog, f, indent=2)
    print("Generated Phase-2 test vectors:", json.dumps(catalog["summary"], indent=2))


if __name__ == "__main__":
    main()
