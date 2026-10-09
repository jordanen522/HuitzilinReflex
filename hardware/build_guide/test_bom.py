"""The build guide's parts list and HuitzilinReflex_v2.md Appendix A agree.

Runs without ROS or reportlab:
    python -m pytest hardware/build_guide/test_bom.py

They are two lists of one purchase. The guide prints the kit handed to the
builders (bom.BOM); the appendix lists everything bought, which is that kit
plus bom.KEPT_BACK. They drifted apart once already ($1,149.21 against
$1,152.66), so the comparison is a test rather than a habit.
"""

import pathlib
import re

from bom import BOM, BOM_COUNT, BOM_TOTAL, KEPT_BACK

V2 = pathlib.Path(__file__).resolve().parents[2] / "HuitzilinReflex_v2.md"

ROW = re.compile(r"^\|\s*\d+\s*\|.*\|\s*\$([\d,]+\.\d\d)\s*\|[^|]*\|\s*$")
SUBTOTAL = re.compile(r"^\|.*subtotal.*\|\s*\*\*\$([\d,]+\.\d\d)\*\*\s*\|")


def _cents(price):
    return round(float(price.replace(",", "").lstrip("$")) * 100)


def _kit_lines():
    return [item for _, items in BOM for item in items]


def _appendix():
    """(item prices in cents, stated subtotal in cents) from Appendix A."""
    text = V2.read_text(encoding="utf-8")
    section = text.split("## Appendix A", 1)[1].split("\n## ", 1)[0]
    prices, subtotal = [], None
    for line in section.splitlines():
        if (m := ROW.match(line)):
            prices.append(_cents(m.group(1)))
        elif (m := SUBTOTAL.match(line)):
            subtotal = _cents(m.group(1))
    assert subtotal is not None, "Appendix A has no subtotal row"
    return prices, subtotal


def test_kit_lines_sum_to_the_printed_total():
    lines = _kit_lines()
    assert len(lines) == BOM_COUNT
    assert sum(_cents(p) for _, _, _, p, _ in lines) == _cents(BOM_TOTAL)


def test_appendix_rows_sum_to_its_subtotal():
    prices, subtotal = _appendix()
    assert sum(prices) == subtotal


def test_appendix_is_the_kit_plus_what_was_kept_back():
    prices, subtotal = _appendix()
    kept = sum(_cents(p) for _, _, _, p, _ in KEPT_BACK)
    assert subtotal == _cents(BOM_TOTAL) + kept
    assert len(prices) == BOM_COUNT + len(KEPT_BACK)
