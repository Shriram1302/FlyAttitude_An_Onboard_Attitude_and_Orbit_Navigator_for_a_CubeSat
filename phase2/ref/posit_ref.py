"""
Independent Mathematical Reference Model for Parameterized Posit(N, ES) & Quire8.

Uses Python's exact arbitrary-precision rational arithmetic (fractions.Fraction)
rather than RTL bit-slicing algorithms so the reference is mathematically
independent from POSAR and PACoGen RTL.
"""

from fractions import Fraction
import math


def nar_bits(n: int) -> int:
    return 1 << (n - 1)


def mask_bits(n: int) -> int:
    return (1 << n) - 1


def decode_posit(bits: int, n: int, es: int):
    """Decode an N-bit Posit(N, ES) integer into an exact Fraction, or None for NaR."""
    bits &= mask_bits(n)
    if bits == 0:
        return Fraction(0)
    if bits == nar_bits(n):
        return None

    sign = (bits >> (n - 1)) & 1
    mag = ((-bits) & mask_bits(n)) if sign else bits

    # Inspect the N-1 magnitude bits from MSB down
    mag_bits = format(mag, f"0{n}b")[1:]  # length n-1
    r_bit = mag_bits[0]
    run = 0
    for ch in mag_bits:
        if ch == r_bit:
            run += 1
        else:
            break

    # Terminating bit consumes 1 more bit if present
    idx = run + (1 if run < len(mag_bits) else 0)
    k = (run - 1) if r_bit == "1" else (-run)

    rem = mag_bits[idx:]
    exp_str = rem[:es]
    if len(exp_str) < es:
        exp_str = exp_str.ljust(es, "0")
    exp_val = int(exp_str, 2) if es > 0 else 0

    frac_str = rem[es:]
    frac_val = Fraction(0)
    for i, ch in enumerate(frac_str, start=1):
        if ch == "1":
            frac_val += Fraction(1, 1 << i)

    scale = k * (1 << es) + exp_val
    if scale >= 0:
        val = (Fraction(1) + frac_val) * (1 << scale)
    else:
        val = (Fraction(1) + frac_val) / (1 << (-scale))

    return -val if sign else val


def encode_posit(val, n: int, es: int) -> int:
    """
    Encode an exact Fraction (or float/int, or None for NaR) into N-bit Posit(N, ES)
    using exact bitstream Round-to-Nearest, Ties-to-Even (RNE) and Posit saturation
    (no overflow to NaR, no underflow to zero for non-zero inputs).
    """
    if val is None:
        return nar_bits(n)
    if isinstance(val, float):
        if math.isnan(val) or math.isinf(val):
            return nar_bits(n)
        val = Fraction(val)
    elif not isinstance(val, Fraction):
        val = Fraction(val)

    if val == 0:
        return 0

    sign = 1 if val < 0 else 0
    abs_v = -val if sign else val

    # Compute exact floor(log2(abs_v)) using integer bit lengths
    num, den = abs_v.numerator, abs_v.denominator
    e_tot = num.bit_length() - den.bit_length()
    if e_tot >= 0:
        if num < (den << e_tot):
            e_tot -= 1
    else:
        if (num << (-e_tot)) < den:
            e_tot -= 1
    pow2 = Fraction(1 << e_tot) if e_tot >= 0 else Fraction(1, 1 << (-e_tot))

    # Normalized mantissa in [1, 2)
    f_rem = (abs_v / pow2) - 1

    # Posit regime & exponent decomposition
    es_pow = 1 << es
    k = e_tot // es_pow
    exp_val = e_tot - k * es_pow

    # Saturation checks on regime before bitstream truncation
    if k > (n - 2):
        mag_int = (1 << (n - 1)) - 1  # maxpos
        return ((-mag_int) & mask_bits(n)) if sign else mag_int
    if (-k) > (n - 2):
        mag_int = 1  # minpos
        return ((-mag_int) & mask_bits(n)) if sign else mag_int

    if k >= 0:
        regime_str = ("1" * (k + 1)) + "0"
    else:
        regime_str = ("0" * (-k)) + "1"

    exp_str = format(exp_val, f"0{es}b") if es > 0 else ""
    prefix = regime_str + exp_str

    target_len = n - 1
    frac_needed = max(0, target_len + 2 - len(prefix))

    # Extract exact binary expansion bits of f_rem
    frac_bits = []
    cur = f_rem
    for _ in range(frac_needed):
        cur *= 2
        if cur >= 1:
            frac_bits.append("1")
            cur -= 1
        else:
            frac_bits.append("0")

    stream = prefix + "".join(frac_bits)
    kept = stream[:target_len]
    guard = stream[target_len] if len(stream) > target_len else "0"
    round_b = stream[target_len + 1] if len(stream) > target_len + 1 else "0"
    sticky = (
        "1"
        if (any(c == "1" for c in stream[target_len + 2 :]) or cur > 0)
        else "0"
    )

    mag_int = int(kept, 2)
    # RNE tie-to-even rounding
    if guard == "1" and (round_b == "1" or sticky == "1" or (mag_int & 1) == 1):
        mag_int += 1

    maxpos = (1 << (n - 1)) - 1
    if mag_int > maxpos:
        mag_int = maxpos
    if mag_int == 0:
        mag_int = 1  # non-zero never rounds to zero in standard Posit

    return ((-mag_int) & mask_bits(n)) if sign else mag_int


def posit_to_float(bits: int, n: int, es: int) -> float:
    val = decode_posit(bits, n, es)
    if val is None:
        return float("nan")
    return float(val)


def float_to_posit(x: float, n: int, es: int) -> int:
    return encode_posit(x, n, es)


def posit_op(a_bits: int, b_bits: int, op: str, n: int, es: int) -> int:
    """Exact rational arithmetic followed by single Posit(N, ES) RNE rounding."""
    va = decode_posit(a_bits, n, es)
    vb = decode_posit(b_bits, n, es)
    if va is None or vb is None:
        return nar_bits(n)

    if op == "add":
        vr = va + vb
    elif op == "sub":
        vr = va - vb
    elif op == "mul":
        vr = va * vb
    elif op == "div":
        if vb == 0:
            return nar_bits(n)
        vr = va / vb
    else:
        raise ValueError(f"Unknown op: {op}")

    return encode_posit(vr, n, es)


def posit_fma(a_bits: int, b_bits: int, c_bits: int, n: int, es: int) -> int:
    """Exact Fused Multiply-Add: round(a * b + c) with zero intermediate rounding."""
    va = decode_posit(a_bits, n, es)
    vb = decode_posit(b_bits, n, es)
    vc = decode_posit(c_bits, n, es)
    if va is None or vb is None or vc is None:
        return nar_bits(n)
    return encode_posit(va * vb + vc, n, es)


class Quire8Ref:
    """
    Independent SoftPosit-compatible Quire8 reference for Posit(8, 0).
    Uses exact rational accumulation and converts exact sum to 32-bit Quire
    fixed-point (1.0 -> 2^12 = 0x00001000) and RNE Posit(8,0).
    """

    def __init__(self):
        self.acc = Fraction(0)
        self.is_nar = False

    def clear(self):
        self.acc = Fraction(0)
        self.is_nar = False

    def fma(self, a_bits: int, b_bits: int, sub: bool = False):
        if self.is_nar:
            return
        va = decode_posit(a_bits, 8, 0)
        vb = decode_posit(b_bits, 8, 0)
        if va is None or vb is None:
            self.is_nar = True
            return
        prod = va * vb
        self.acc = self.acc - prod if sub else self.acc + prod

    def q_word(self) -> int:
        if self.is_nar:
            return 0x80000000
        # 1.0 corresponds to 2^12 in Quire8
        scaled = self.acc * (1 << 12)
        assert scaled.denominator == 1, f"Quire8 precision overflow: {scaled}"
        val = scaled.numerator
        # Wrap to 32-bit two's complement
        val &= 0xFFFFFFFF
        if val == 0x80000000:
            return 0x80000000
        return val

    def to_posit8(self) -> int:
        if self.is_nar:
            return 0x80
        return encode_posit(self.acc, 8, 0)


class QuireParamRef:
    """
    Independent reference for Parameterized Quire (P(32,2) 512-bit / P(16,1) 256-bit).
    Matches posar_quire_param.v fixed-point layout (1.0 -> 2^Q_FRAC) using exact Fractions.
    """

    def __init__(self, n: int = 32, es: int = 2):
        self.n = n
        self.es = es
        self.quire_w = 256 if n <= 16 else 512
        self.q_frac = 128 if n <= 16 else 240
        self.acc = Fraction(0)
        self.is_nar = False

    def clear(self):
        self.acc = Fraction(0)
        self.is_nar = False

    def fma(self, a_bits: int, b_bits: int, sub: bool = False):
        if self.is_nar:
            return
        va = decode_posit(a_bits, self.n, self.es)
        vb = decode_posit(b_bits, self.n, self.es)
        if va is None or vb is None:
            self.is_nar = True
            return
        prod = va * vb
        self.acc = self.acc - prod if sub else self.acc + prod

    def q_word_low64(self) -> int:
        if self.is_nar:
            return 0
        scaled = self.acc * (1 << self.q_frac)
        return scaled.numerator & 0xFFFFFFFFFFFFFFFF

    def q_word_full(self) -> int:
        if self.is_nar:
            return 1 << (self.quire_w - 1)
        scaled = self.acc * (1 << self.q_frac)
        return scaled.numerator & ((1 << self.quire_w) - 1)

    def to_posit(self) -> int:
        if self.is_nar:
            return nar_bits(self.n)
        return encode_posit(self.acc, self.n, self.es)


if __name__ == "__main__":
    # Quick self-check against SoftPosit canonical cases from tb_posar_pau.v
    checks = [
        (8, 0, 0x40, 0x40, "add", 0x60),
        (8, 0, 0x60, 0x40, "add", 0x68),
        (8, 0, 0x60, 0x40, "sub", 0x40),
        (8, 0, 0x40, 0x40, "sub", 0x00),
        (8, 0, 0x60, 0x60, "mul", 0x70),
        (8, 0, 0x70, 0x60, "div", 0x60),
        (8, 0, 0x40, 0x60, "div", 0x20),
        (8, 0, 0x20, 0x20, "mul", 0x10),
        (8, 0, 0xC0, 0xC0, "mul", 0x40),
        (8, 0, 0xA0, 0x40, "add", 0xC0),
        (8, 0, 0x40, 0x00, "div", 0x80),
        (8, 0, 0x80, 0x40, "add", 0x80),
        (16, 1, 0x4000, 0x4000, "add", 0x5000),
        (16, 1, 0x5000, 0x4000, "add", 0x5800),
        (16, 1, 0x5800, 0x4000, "sub", 0x5000),
        (16, 1, 0x5000, 0x5000, "mul", 0x6000),
        (16, 1, 0x6000, 0x5000, "div", 0x5000),
        (16, 1, 0x4000, 0x5000, "div", 0x3000),
        (16, 1, 0xC000, 0xC000, "mul", 0x4000),
        (32, 2, 0x40000000, 0x40000000, "add", 0x48000000),
        (32, 2, 0x48000000, 0x48000000, "mul", 0x50000000),
        (32, 2, 0x50000000, 0x50000000, "mul", 0x60000000),
        (32, 2, 0x60000000, 0x50000000, "div", 0x50000000),
        (32, 2, 0x40000000, 0x48000000, "div", 0x38000000),
    ]
    for n, es, a, b, op, exp in checks:
        got = posit_op(a, b, op, n, es)
        assert got == exp, f"Mismatch P({n},{es}) {op}({a:#x},{b:#x}): got {got:#x}, exp {exp:#x}"
    print(f"All {len(checks)} self-checks passed!")
