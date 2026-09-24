"""S1: which rounding the firmware's baseline update really does.

capsense_core.c updates the baseline as

    float baseline = (capsense_baseline[channel] * 0.8f) + (raw * 0.2f);

and GCC (-std=gnu18 contracts floating point) fuses one of the two products
into a VFMA. Which one decides the stored u16 for some (baseline, raw) pairs,
and a one-count baseline difference changes every later touch decision, so an
offline replay of a touch trace (docs/touch-trace.md) is only bit-exact when it
emulates the same variant:

- fused-baseline: vmul raw * 0.2f (rounded), then vfma += baseline * 0.8f
  (one rounding), then vcvt.u32. What GNU Tools for STM32 13.3 emits, and what
  tools/touch_trace replays by default.
- fused-raw: vmul baseline * 0.8f, then vfma += raw * 0.2f.
- unfused: both products rounded (two vmul and a vadd, or vmul and vmla, as
  -ffp-contract=off gives).

The mnemonics alone do not tell the first two apart, so this follows the
registers: from the literal-pool loads of the two arrays and of the two
constants through ldrh, vmov, vcvt, vmul and vfma to the vcvt.u32 whose result
is stored back into the baseline array. The flow is read in address order,
ignoring branches; where that misreads a value (a register set on a path the
code merges, as -O2 does for the zero-baseline start) the site reads as
"unknown" and fails, it never reads as the other variant: which constant sits
in the vfma decides the variant. It reads a linked ELF (literal values
resolved with nm) or an object file (relocations). Exit 0 when every site is
the expected variant, 1 when not, 2 when the disassembly could not be read.

    py scripts/check_fma_operands.py Release/Curva_G431_Mai.elf
"""
import argparse
import re
import shutil
import subprocess
import sys

FUNCTION = "capsense_process_standard_block"
BASELINE_SYMBOL = "capsense_baseline"
RAW_SYMBOL = "Touch"
K_BASELINE = 0x3F4CCCCD     # 0.8f
K_RAW = 0x3E4CCCCD          # 0.2f
VARIANTS = ("fused-baseline", "fused-raw", "unfused")
EXPECTED = "fused-baseline"

LABEL = re.compile(r"^([0-9a-f]+) <([^>]+)>:\s*$")
RELOC = re.compile(r"^\s*([0-9a-f]+):\s+R_ARM_\w+\s+(\S+)")
INSN = re.compile(r"^\s*([0-9a-f]+):\s+(\S+)(?:\s+(.*))?$")
PC_LITERAL = re.compile(r"^\[pc(?:, #-?\d+)?\]$")
LITERAL_TARGET = re.compile(r"^\(?([0-9a-f]+)")
REGISTER = re.compile(r"^(r\d+|ip|lr|sp|fp|sl|sb|s\d+|d\d+)$")
NO_DEF = ("b", "bl", "blx", "bx", "cbz", "cbnz", "cmp", "cmn", "tst", "teq", "it", "ite", "itt",
          "itte", "ittt", "itee", "push", "pop", "stm", "stmdb", "stmia", "ldm", "ldmia", "ldmdb",
          "vcmp", "vcmpe", "vmrs", "vpush", "vpop", "nop", "dmb", "dsb", "isb", "bkpt", "svc")


def split_operands(text):
    """'r6, [r5, r4, lsl #1]' -> ['r6', '[r5, r4, lsl #1]']."""
    parts, depth, current = [], 0, ""
    for ch in text:
        if ch in "[{":
            depth += 1
        elif ch in "]}":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append(current.strip())
            current = ""
        else:
            current += ch
    if current.strip():
        parts.append(current.strip())
    return parts


def parse(text):
    """objdump -d -r -z output -> {function: [(addr, mnemonic, operands, comment)]},
    literal words {(function, addr): value} and relocations {(function, addr): symbol}."""
    functions, literals, relocs = {}, {}, {}
    current = None
    for line in text.splitlines():
        if line.startswith("Disassembly of section"):
            current = None
            continue
        label = LABEL.match(line)
        if label:
            current = label.group(2)
            functions.setdefault(current, [])
            continue
        if current is None:
            continue
        reloc = RELOC.match(line)
        if reloc:
            relocs[(current, int(reloc.group(1), 16))] = reloc.group(2)
            continue
        insn = INSN.match(line)
        if not insn:
            continue
        addr, mnemonic, rest = int(insn.group(1), 16), insn.group(2), insn.group(3) or ""
        operands, _, comment = rest.partition("@")
        if mnemonic == ".word":
            literals[(current, addr)] = int(operands.strip(), 16)
            continue
        functions[current].append((addr, mnemonic, split_operands(operands), comment.strip()))
    return functions, literals, relocs


def load_symbols(nm, path):
    """Data symbols of a linked image: [(address, size, name)]."""
    out = subprocess.run([nm, "-S", "--defined-only", path], capture_output=True, text=True)
    symbols = []
    for line in out.stdout.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[2] in "bBdDrR":
            symbols.append((int(fields[0], 16), int(fields[1], 16), fields[3]))
    return symbols


def symbol_of(value, symbols):
    for addr, size, name in symbols:
        if addr <= value < addr + max(size, 1):
            return name if value == addr else f"{name}+0x{value - addr:x}"
    return None


class Flow:
    """Straight-line register data flow of one function, in address order.
    Values are nested tuples, so two uses of one definition compare equal."""

    def __init__(self, function, literals, relocs, symbols):
        self.function, self.literals, self.relocs, self.symbols = function, literals, relocs, symbols
        self.regs = {}
        self.stores = []

    def get(self, reg):
        return self.regs.get(reg, ("arg", reg))

    def put(self, reg, value):
        self.regs[reg] = value
        if reg.startswith("d"):             # d<n> overlaps s<2n>, s<2n+1>
            n = int(reg[1:])
            self.regs.pop(f"s{2 * n}", None)
            self.regs.pop(f"s{2 * n + 1}", None)

    def literal(self, comment):
        target = LITERAL_TARGET.match(comment)
        if target is None:
            return None
        addr = int(target.group(1), 16)
        key = (self.function, addr)
        value = self.literals.get(key, 0)
        name = self.relocs.get(key)
        if name is not None:
            name = name if value == 0 else f"{name}+0x{value:x}"
        else:
            name = symbol_of(value, self.symbols)
        return addr, value, name

    def address(self, operand):
        """'[r5, r4, lsl #1]' -> ('mem', base, index, shift)."""
        inner = [p.strip() for p in operand.strip("[]!").split(",")]
        base = self.get(inner[0])
        index = self.get(inner[1]) if len(inner) > 1 and REGISTER.match(inner[1]) else \
            (inner[1] if len(inner) > 1 else "#0")
        return ("mem", base, index, ",".join(inner[2:]))

    def step(self, addr, mnemonic, ops, comment):
        base = mnemonic.split(".")[0]
        if base in NO_DEF or not ops:
            return
        dst = ops[0]
        if base in ("ldr", "vldr") and len(ops) == 2 and PC_LITERAL.match(ops[1]):
            lit = self.literal(comment)
            if lit is None:
                self.put(dst, ("op", addr))
            elif base == "vldr":
                self.put(dst, ("const", lit[1]))
            else:
                self.put(dst, ("lit", lit[0], lit[2]))
            return
        if base in ("ldrh", "ldrb", "ldr", "ldrsh", "ldrsb") and len(ops) == 2 and ops[1].startswith("["):
            self.put(dst, ("load", base) + self.address(ops[1]))
            return
        if base in ("strh", "strb", "str") and len(ops) == 2 and ops[1].startswith("["):
            self.stores.append((addr, ("load", "ldr" + base[3:]) + self.address(ops[1]), self.get(dst)))
            return
        if base in ("vmov", "mov") and len(ops) == 2 and REGISTER.match(ops[1]) and \
                mnemonic in ("vmov", "mov", "mov.w", "vmov.f32"):
            self.put(dst, self.get(ops[1]))
            return
        if base in ("uxth", "uxtb") and len(ops) == 2 and REGISTER.match(ops[1]):
            # A narrowing before strh/strb stores the same low bits.
            self.put(dst, self.get(ops[1]))
            return
        if mnemonic in ("vcvt.f32.s32", "vcvt.f32.u32"):
            self.put(dst, ("float", self.get(ops[1])))
            return
        if mnemonic in ("vcvt.u32.f32", "vcvt.s32.f32", "vcvtr.u32.f32", "vcvtr.s32.f32"):
            self.put(dst, ("int", self.get(ops[1])))
            return
        if mnemonic == "vmul.f32" and len(ops) == 3:
            self.put(dst, ("mul", self.get(ops[1]), self.get(ops[2])))
            return
        if mnemonic == "vadd.f32" and len(ops) == 3:
            self.put(dst, ("add", self.get(ops[1]), self.get(ops[2])))
            return
        if mnemonic == "vfma.f32" and len(ops) == 3:
            self.put(dst, ("fma", self.get(dst), self.get(ops[1]), self.get(ops[2])))
            return
        if mnemonic == "vmla.f32" and len(ops) == 3:
            # Not fused: the product is rounded before the add, as vmul + vadd.
            self.put(dst, ("add", self.get(dst), ("mul", self.get(ops[1]), self.get(ops[2]))))
            return
        if REGISTER.match(dst):
            self.put(dst, ("op", addr, mnemonic))


def product(a, b):
    """A float(load) x constant product -> (load, constant word), else None."""
    for f, k in ((a, b), (b, a)):
        if f[0] == "float" and f[1][0] == "load" and k[0] == "const":
            return f[1], k[1]
    return None


def classify(target, value):
    """Variant of `int(value)` stored to `target`, and the load the other
    product reads (the raw sample)."""
    if value[0] != "int":
        return None, None
    x = value[1]
    terms = []
    if x[0] == "fma" and x[1][0] == "mul":
        fused, acc = product(x[2], x[3]), product(x[1][1], x[1][2])
        if fused and acc:
            terms = [("fused", fused), ("acc", acc)]
    elif x[0] == "add" and x[1][0] == "mul" and x[2][0] == "mul":
        a, b = product(x[1][1], x[1][2]), product(x[2][1], x[2][2])
        if a and b:
            terms = [("add", a), ("add", b)]
    if len(terms) != 2:
        return "unknown", None
    base_terms = [t for t in terms if t[1][0] == target and t[1][1] == K_BASELINE]
    raw_terms = [t for t in terms if t[1][0] != target and t[1][1] == K_RAW]
    if len(base_terms) != 1 or len(raw_terms) != 1:
        return "unknown", None
    raw_load = raw_terms[0][1][0]
    if base_terms[0][0] == "add":
        return "unfused", raw_load
    return ("fused-baseline" if base_terms[0][0] == "fused" else "fused-raw"), raw_load


def lit_name(load):
    """Name of the array a ('load', ...) node reads, from its literal-pool base."""
    base = load[3]
    return base[2] if base[0] == "lit" else None


def analyze(text, symbols=(), function=FUNCTION):
    """Every stored float-arithmetic result of the function (or of every
    function, if it was inlined away): [(function, addr, variant, stored array,
    raw array)]."""
    functions, literals, relocs = parse(text)
    names = [function] if function in functions else sorted(functions)
    sites = []
    for name in names:
        flow = Flow(name, literals, relocs, symbols)
        for insn in functions[name]:
            flow.step(*insn)
        for addr, target, value in flow.stores:
            variant, raw_load = classify(target, value)
            if variant is None:
                continue
            sites.append((name, addr, variant, lit_name(target),
                          lit_name(raw_load) if raw_load else None))
    return sites


def find_tool(name, explicit):
    if explicit:
        return explicit
    found = shutil.which(name)
    if found is None:
        raise SystemExit(f"S1: {name} not found; pass --objdump/--nm or put the ARM toolchain on PATH")
    return found


def check(sites, expect=EXPECTED, baseline_symbol=BASELINE_SYMBOL, raw_symbol=RAW_SYMBOL):
    """[] when the sites prove `expect`, else the reasons they do not."""
    if not sites:
        return ["no baseline update found (vcvt.u32 of float arithmetic stored to an array)"]
    problems = []
    for name, addr, variant, stored, raw in sites:
        where = f"{name} store at 0x{addr:x}"
        if variant != expect:
            problems.append(f"{where}: {variant}, expected {expect}")
        if (stored or "").split("+")[0] != baseline_symbol:
            problems.append(f"{where}: stores to {stored}, expected {baseline_symbol}")
        if (raw or "").split("+")[0] != raw_symbol:
            problems.append(f"{where}: raw operand from {raw}, expected {raw_symbol}")
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("file", help="linked ELF or object file with capsense_core.c")
    parser.add_argument("--objdump", help="arm-none-eabi-objdump (default: from PATH)")
    parser.add_argument("--nm", help="arm-none-eabi-nm (default: from PATH)")
    parser.add_argument("--function", default=FUNCTION)
    parser.add_argument("--expect", default=EXPECTED, choices=VARIANTS)
    args = parser.parse_args(argv)

    objdump = find_tool("arm-none-eabi-objdump", args.objdump)
    nm = find_tool("arm-none-eabi-nm", args.nm)
    proc = subprocess.run([objdump, "-d", "-r", "-z", "--no-show-raw-insn",
                           f"--disassemble={args.function}", args.file],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        print(f"S1: objdump failed: {proc.stderr.strip()}", file=sys.stderr)
        return 2
    text = proc.stdout
    if f"<{args.function}>:" not in text:
        # Inlined away: look at every function.
        text = subprocess.run([objdump, "-d", "-r", "-z", "--no-show-raw-insn", args.file],
                              capture_output=True, text=True).stdout
    sites = analyze(text, load_symbols(nm, args.file), args.function)
    for name, addr, variant, stored, raw in sites:
        print(f"S1: {name} store at 0x{addr:x}: {variant} ({stored} <- {raw})")
    problems = check(sites, args.expect)
    for problem in problems:
        print(f"S1: FAIL {problem}", file=sys.stderr)
    if not problems:
        print(f"S1: OK, every baseline update is {args.expect}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
