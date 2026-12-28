"""Parse explicit movement sequences without relying on model-generated commands."""

import math
import re
import unicodedata

NUMBER = r"(?:[0-9]+(?:\.[0-9]+)?|[零〇一二两三四五六七八九十百千万]+(?:点[零〇一二两三四五六七八九]+)?)"
DISTANCE = re.compile(rf"({NUMBER})(毫米|厘米|公分|米)(?:({NUMBER})(毫米|厘米|公分))?")
ANGLE = re.compile(rf"({NUMBER})(?:度|°)")
SEPARATOR = re.compile(r"[，,、；;]*(?:然后|接着|随后|最后|再|并且|并|[，,、；;])[，,、；;]*")
DIRECTIONS = (
    ("forward", r"(?:向前|往前)(?:走|移动|开)?|前进"),
    ("backward", r"(?:向后|往后)(?:走|移动|退)?|后退|倒退"),
    ("left", r"(?:向左|往左)(?:横移|平移|移动)|左(?:横移|平移|移)|(?:横移|平移)到?左边"),
    ("right", r"(?:向右|往右)(?:横移|平移|移动)|右(?:横移|平移|移)|(?:横移|平移)到?右边"),
    ("turn_left", r"(?:原地)?(?:向左转(?:动)?|往左转(?:动)?|左转(?:动)?|逆时针(?:转(?:动)?)?)"),
    ("turn_right", r"(?:原地)?(?:向右转(?:动)?|往右转(?:动)?|右转(?:动)?|顺时针(?:转(?:动)?)?)"),
)
PREFIX = re.compile(r"^(?:请(?:帮我)?|帮我|麻烦你|让底盘|底盘)?(?:先|请|现在)?")
PATTERNS = tuple((direction, re.compile(rf"(?:{verb})")) for direction, verb in DIRECTIONS)
DIGITS = dict(zip("零一二三四五六七八九", range(10))) | {"〇": 0, "两": 2}
UNITS = {"十": 10, "百": 100, "千": 1000}
METERS = {"米": 1, "厘米": 0.01, "公分": 0.01, "毫米": 0.001}


def chinese_integer(text):
    total = section = 0
    digit = None
    for char in text:
        if char in DIGITS:
            digit = (digit or 0) * 10 + DIGITS[char]
        elif char in UNITS:
            section += (1 if digit is None else digit) * UNITS[char]
            digit = None
        else:
            total += (section + (digit or 0)) * 10000
            section = 0
            digit = None
    return total + section + (digit or 0)


def number(text):
    if text.isascii():
        return float(text)
    integer, _, decimal = text.partition("点")
    tail = "".join(str(DIGITS[char]) for char in decimal)
    return float(chinese_integer(integer)) + (float("0." + tail) if tail else 0.0)


def movement_from_text(text):
    """Return None for unrelated text, [] for incomplete moves, or the whole plan."""
    if text.rstrip().endswith(("?", "？")):
        return None
    text = re.sub(r"\s+", "", unicodedata.normalize("NFKC", text)).strip("。.!！")
    # ASR may render spoken metric units as Latin abbreviations.
    text = re.sub(
        r"(?<=\d)(mm|cm|m)(?![a-z])",
        lambda match: {"mm": "毫米", "cm": "厘米", "m": "米"}[match[1].lower()],
        text, flags=re.IGNORECASE,
    )
    # ASR can spell the sequencing word 再 as 在 between complete commands.
    text = re.sub(r"(?<=[米度°，,])在(?=(?:向|往|原地|前进|后退|倒退|左|右|顺时针|逆时针))", "再", text)
    parts = SEPARATOR.split(text)
    result = []
    for part in parts:
        part = PREFIX.sub("", part, count=1).rstrip("吧")
        candidate = next(((direction, match) for direction, pattern in PATTERNS
                          if (match := pattern.match(part))), None)
        if candidate is None:
            return [] if result else None
        direction, prefix = candidate
        measure = part[prefix.end():].removeprefix("走")
        if direction.startswith("turn"):
            match = ANGLE.fullmatch(measure)
            if not match:
                return []
            amount = math.radians(number(match[1]))
        else:
            match = DISTANCE.fullmatch(measure)
            if not match:
                return []
            amount = number(match[1]) * METERS[match[2]]
            if match[3]:
                amount += number(match[3]) * METERS[match[4]]
        if not math.isfinite(amount) or amount <= 0:
            return []
        result.append({"direction": direction, "amount": amount})
    return result
