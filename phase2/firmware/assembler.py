#!/usr/bin/env python3
"""
Custom RV32I/M Assembler for Rocket Navigation & Telemetry SoC
Assembles firmware/boot.s into firmware.hex and firmware.bin.
"""

import sys
import re

REGISTERS = {
    'zero': 0, 'ra': 1, 'sp': 2, 'gp': 3, 'tp': 4,
    't0': 5, 't1': 6, 't2': 7, 's0': 8, 'fp': 8, 's1': 9,
    'a0': 10, 'a1': 11, 'a2': 12, 'a3': 13, 'a4': 14, 'a5': 15,
    'a6': 16, 'a7': 17, 's2': 18, 's3': 19, 's4': 20, 's5': 21,
    's6': 22, 's7': 23, 's8': 24, 's9': 25, 's10': 26, 's11': 27,
    't3': 28, 't4': 29, 't5': 30, 't6': 31
}

for i in range(32):
    REGISTERS[f'x{i}'] = i

def parse_reg(name):
    name = name.strip().lower()
    if name in REGISTERS:
        return REGISTERS[name]
    raise ValueError(f"Unknown register: {name}")

def parse_imm(s, labels, current_pc):
    s = s.strip()
    if s in labels:
        return labels[s] - current_pc
    if s.startswith('%hi(') and s.endswith(')'):
        lbl = s[4:-1]
        val = labels[lbl] if lbl in labels else int(lbl, 0)
        return (val + 0x800) >> 12
    if s.startswith('%lo(') and s.endswith(')'):
        lbl = s[4:-1]
        val = labels[lbl] if lbl in labels else int(lbl, 0)
        return val & 0xFFF
    return int(s, 0)

def assemble(source_text):
    lines = source_text.splitlines()
    labels = {}
    tokens_list = []
    pc = 0

    # Pass 1: Parse structure and gather labels
    for raw_line in lines:
        line = raw_line.split('#')[0].split(';')[0].strip()
        if not line:
            continue
        # Check label (identifier followed by colon)
        lbl_match = re.match(r'^([a-zA-Z_][a-zA-Z0-9_]*)\s*:(.*)$', line)
        if lbl_match:
            lbl = lbl_match.group(1).strip()
            labels[lbl] = pc
            line = lbl_match.group(2).strip()
            if not line:
                continue

        if line.startswith('.'):
            # Directives
            parts = line.split(maxsplit=1)
            directive = parts[0]
            arg = parts[1] if len(parts) > 1 else ""
            if directive == '.word':
                for item in arg.split(','):
                    tokens_list.append((pc, 'DIRECTIVE', directive, item.strip()))
                    pc += 4
            elif directive == '.string' or directive == '.asciz':
                # Strip quotes
                m = re.match(r'^"(.*)"$', arg.strip())
                if m:
                    s = m.group(1).encode('utf-8').decode('unicode_escape') + '\0'
                    b = s.encode('latin1')
                    # Pad to 4 bytes
                    while len(b) % 4 != 0:
                        b += b'\0'
                    for i in range(0, len(b), 4):
                        word = int.from_bytes(b[i:i+4], 'little')
                        tokens_list.append((pc, 'DIRECTIVE', '.word', str(word)))
                        pc += 4
            elif directive == '.align':
                align = 1 << int(arg)
                while pc % align != 0:
                    tokens_list.append((pc, 'DIRECTIVE', '.word', '0'))
                    pc += 4
            continue

        # Check pseudo instructions
        m = re.split(r'[\s,()]+', line)
        m = [x for x in m if x]
        op = m[0].lower()

        if op == 'li':
            # li rd, imm -> lui rd, hi / addi rd, rd, lo
            rd = m[1]
            imm_str = m[2]
            tokens_list.append((pc, 'PSEUDO_LI', rd, imm_str))
            pc += 8
        elif op == 'la':
            rd = m[1]
            lbl = m[2]
            tokens_list.append((pc, 'PSEUDO_LA', rd, lbl))
            pc += 8
        elif op == 'nop':
            tokens_list.append((pc, 'INSN', 'addi', ['zero', 'zero', '0']))
            pc += 4
        elif op == 'ret':
            tokens_list.append((pc, 'INSN', 'jalr', ['zero', 'ra', '0']))
            pc += 4
        elif op == 'j':
            tokens_list.append((pc, 'INSN', 'jal', ['zero', m[1]]))
            pc += 4
        elif op == 'mv':
            tokens_list.append((pc, 'INSN', 'addi', [m[1], m[2], '0']))
            pc += 4
        else:
            tokens_list.append((pc, 'INSN', op, m[1:]))
            pc += 4

    # Pass 2: Assemble instructions
    machine_words = []
    
    for item in tokens_list:
        pc_cur = item[0]
        kind = item[1]
        
        if kind == 'DIRECTIVE':
            val_str = item[3]
            if val_str in labels:
                val = labels[val_str]
            else:
                val = int(val_str, 0)
            machine_words.append(val & 0xFFFFFFFF)
            
        elif kind == 'PSEUDO_LI':
            rd = parse_reg(item[2])
            imm_val = int(item[3], 0)
            hi = ((imm_val + 0x800) >> 12) & 0xFFFFF
            lo = imm_val - (hi << 12)
            # lui rd, hi
            insn_lui = (hi << 12) | (rd << 7) | 0x37
            # addi rd, rd, lo
            insn_addi = ((lo & 0xFFF) << 20) | (rd << 15) | (0 << 12) | (rd << 7) | 0x13
            machine_words.append(insn_lui)
            machine_words.append(insn_addi)
            
        elif kind == 'PSEUDO_LA':
            rd = parse_reg(item[2])
            lbl = item[3]
            addr = labels[lbl]
            hi = ((addr + 0x800) >> 12) & 0xFFFFF
            lo = addr - (hi << 12)
            insn_lui = (hi << 12) | (rd << 7) | 0x37
            insn_addi = ((lo & 0xFFF) << 20) | (rd << 15) | (0 << 12) | (rd << 7) | 0x13
            machine_words.append(insn_lui)
            machine_words.append(insn_addi)
            
        elif kind == 'INSN':
            op = item[2]
            args = item[3]
            
            if op == 'lui':
                rd = parse_reg(args[0])
                imm = int(args[1], 0) & 0xFFFFF
                machine_words.append((imm << 12) | (rd << 7) | 0x37)
            elif op == 'auipc':
                rd = parse_reg(args[0])
                imm = int(args[1], 0) & 0xFFFFF
                machine_words.append((imm << 12) | (rd << 7) | 0x17)
            elif op == 'jal':
                rd = parse_reg(args[0])
                target = labels[args[1]] if args[1] in labels else int(args[1], 0)
                offset = target - pc_cur
                # J-type encoding
                imm20 = (offset >> 20) & 1
                imm10_1 = (offset >> 1) & 0x3FF
                imm11 = (offset >> 11) & 1
                imm19_12 = (offset >> 12) & 0xFF
                machine_words.append((imm20 << 31) | (imm10_1 << 21) | (imm11 << 20) | (imm19_12 << 12) | (rd << 7) | 0x6F)
            elif op == 'jalr':
                rd = parse_reg(args[0])
                rs1 = parse_reg(args[1])
                imm = int(args[2], 0) & 0xFFF
                machine_words.append((imm << 20) | (rs1 << 15) | (0 << 12) | (rd << 7) | 0x67)
            elif op in ('beq', 'bne', 'blt', 'bge', 'bltu', 'bgeu'):
                rs1 = parse_reg(args[0])
                rs2 = parse_reg(args[1])
                target = labels[args[2]] if args[2] in labels else int(args[2], 0)
                offset = target - pc_cur
                funct3 = {'beq': 0, 'bne': 1, 'blt': 4, 'bge': 5, 'bltu': 6, 'bgeu': 7}[op]
                imm12 = (offset >> 12) & 1
                imm10_5 = (offset >> 5) & 0x3F
                imm4_1 = (offset >> 1) & 0xF
                imm11 = (offset >> 11) & 1
                machine_words.append((imm12 << 31) | (imm10_5 << 25) | (rs2 << 20) | (rs1 << 15) | (funct3 << 12) | (imm4_1 << 8) | (imm11 << 7) | 0x63)
            elif op in ('lw', 'lh', 'lb', 'lbu', 'lhu'):
                rd = parse_reg(args[0])
                imm = int(args[1], 0) & 0xFFF
                rs1 = parse_reg(args[2])
                funct3 = {'lb': 0, 'lh': 1, 'lw': 2, 'lbu': 4, 'lhu': 5}[op]
                machine_words.append((imm << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | 0x03)
            elif op in ('sw', 'sh', 'sb'):
                rs2 = parse_reg(args[0])
                imm = int(args[1], 0)
                rs1 = parse_reg(args[2])
                funct3 = {'sb': 0, 'sh': 1, 'sw': 2}[op]
                imm11_5 = (imm >> 5) & 0x7F
                imm4_0 = imm & 0x1F
                machine_words.append((imm11_5 << 25) | (rs2 << 20) | (rs1 << 15) | (funct3 << 12) | (imm4_0 << 7) | 0x23)
            elif op in ('addi', 'slli', 'slti', 'sltiu', 'xori', 'srli', 'srai', 'ori', 'andi'):
                rd = parse_reg(args[0])
                rs1 = parse_reg(args[1])
                imm = int(args[2], 0) & 0xFFF
                f3_map = {'addi': 0, 'slli': 1, 'slti': 2, 'sltiu': 3, 'xori': 4, 'srli': 5, 'srai': 5, 'ori': 6, 'andi': 7}
                funct3 = f3_map[op]
                if op == 'srai':
                    imm |= (0x20 << 5)
                machine_words.append((imm << 20) | (rs1 << 15) | (funct3 << 12) | (rd << 7) | 0x13)
            elif op in ('add', 'sub', 'sll', 'slt', 'sltu', 'xor', 'srl', 'sra', 'or', 'and', 'mul', 'div', 'rem'):
                rd = parse_reg(args[0])
                rs1 = parse_reg(args[1])
                rs2 = parse_reg(args[2])
                f3 = 0
                f7 = 0
                if op == 'add':   f3, f7 = 0, 0x00
                elif op == 'sub': f3, f7 = 0, 0x20
                elif op == 'sll': f3, f7 = 1, 0x00
                elif op == 'slt': f3, f7 = 2, 0x00
                elif op == 'xor': f3, f7 = 4, 0x00
                elif op == 'srl': f3, f7 = 5, 0x00
                elif op == 'sra': f3, f7 = 5, 0x20
                elif op == 'or':  f3, f7 = 6, 0x00
                elif op == 'and': f3, f7 = 7, 0x00
                elif op == 'mul': f3, f7 = 0, 0x01 # M-extension
                elif op == 'div': f3, f7 = 4, 0x01 # M-extension
                elif op == 'rem': f3, f7 = 6, 0x01 # M-extension
                machine_words.append((f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | 0x33)
            else:
                raise ValueError(f"Unsupported instruction: {op}")

    return machine_words

def main():
    src_file = "firmware/boot.s" if len(sys.argv) < 2 else sys.argv[1]
    out_hex = "firmware.hex" if len(sys.argv) < 3 else sys.argv[2]
    
    with open(src_file, "r") as f:
        src = f.read()

    words = assemble(src)
    print(f"Assembled {len(words)} instructions ({len(words)*4} bytes).")

    with open(out_hex, "w") as f:
        for w in words:
            f.write(f"{w:08x}\n")

    print(f"Successfully generated {out_hex}")

if __name__ == "__main__":
    main()
