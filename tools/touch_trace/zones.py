"""Touch zone names and the firmware's logical layout.

The firmware's logical index is the game's TouchPanelArea index (A1=0 ... E8=33,
verified end to end in the design notes), so one table serves device bits and
game masks alike. Physical channels are PSoC channels; `touch_sheet[logical]`
maps a zone to its channel.
"""

ZONE_COUNT = 34
NAMES = ([f"A{i}" for i in range(1, 9)] + [f"B{i}" for i in range(1, 9)] + ["C1", "C2"]
         + [f"D{i}" for i in range(1, 9)] + [f"E{i}" for i in range(1, 9)])
INDEX = {name: index for index, name in enumerate(NAMES)}

# capsense_check() order and the variance limit each standard block passes.
HOLD_BLOCKS = ((0, 8), (18, 8))          # A and D: hold state machine
STANDARD_BLOCKS = ((8, 8, "CAPSENSE_BASELINE_VARIANCE_B"),
                   (16, 2, "CAPSENSE_BASELINE_VARIANCE_C"),
                   (26, 8, "CAPSENSE_BASELINE_VARIANCE_E"))


def name(logical):
    return NAMES[logical] if 0 <= logical < ZONE_COUNT else f"#{logical}"


def parse_zone(text):
    """'A1', 'a1' or a logical index '0'..'33'."""
    key = text.strip().upper()
    if key in INDEX:
        return INDEX[key]
    value = int(key, 0)
    if not 0 <= value < ZONE_COUNT:
        raise ValueError(f"zone {text!r} is not A1..E8 or 0..33")
    return value


def hold_index(logical):
    """capsense_hold_index_for_logical(): A1..A8 -> 0..7, D1..D8 -> 8..15."""
    if logical < 8:
        return logical
    if 18 <= logical < 26:
        return logical - 10
    return None


def is_hold(logical):
    return hold_index(logical) is not None


def group(logical):
    return NAMES[logical][0]


def bits_to_set(bits):
    """Packed LSB-first bytes (or an int mask) -> set of logical indexes."""
    if isinstance(bits, int):
        mask = bits
    else:
        mask = int.from_bytes(bytes(bits), "little")
    return {i for i in range(ZONE_COUNT) if mask >> i & 1}


def mask_names(mask):
    return " ".join(NAMES[i] for i in range(ZONE_COUNT) if mask >> i & 1)
