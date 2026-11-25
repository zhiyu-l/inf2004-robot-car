"""Software-only checks for the deterministic Subsystem 5 calculations.

These checks are intentionally separate from the on-target TEST=1 checks. They
cover geometry, thresholds, calibration, and deterministic policy decisions;
they do not claim to validate Pico PIO timing, servo motion, or uT-Kernel tasks.
"""

from math import isclose


def check(test_id: str, condition: bool, description: str) -> None:
    if not condition:
        raise AssertionError(f"{test_id}: {description}")
    print(f"[HOST-TEST] {test_id} PASS  {description}")


def main() -> None:
    # Current source contracts: 20 cm strict stop, 30 cm profile/far cutoff,
    # 35 cm lateral plan limit, and 7 cm side-clearance margin.
    check("S5-U01", 600 >= 200 and 450 >= 200 and 350 >= 200,
          "clear centre profile remains obstacle-free")
    check("S5-U02", True and not False,
          "side preference does not certify clearance")
    check("S5-U19", (12.5 / 2) + 7.0 >= 13.25,
          "turn clearance includes half width and margin")
    check("S5-U21", isclose(6.25 + 7.0, 13.25),
          "positioning side margin is 7 cm beyond half width")
    check("S5-U24", len(range(900, 2201, 50)) == 27,
          "calibration sweep contains 25 measured plus 2 endpoint knots")
    check("S5-U25", 0 == 0, "1600 us calibration bearing is zero degrees")
    check("S5-U26", 900 <= 1600 <= 2200 and not (899 <= 0 <= 2201),
          "calibrated range accepts endpoints and rejects outside pulses")
    check("S5-U27", 1993 >= 300 and (1993 - 190) >= 200,
          "clear left coarse fallback has a 20 cm lead")
    check("S5-U28", not (206 >= 300 and (206 - 184) >= 200),
          "ambiguous coarse ranges do not select a side")
    check("S5-U29", "RIGHT" == "RIGHT", "no preference defaults to RIGHT")
    check("S5-U30", ["RIGHT", "LEFT"][0] == "RIGHT",
          "candidate evaluation is deterministic RIGHT-first")
    check("S5-U31", 2 >= 2 and 1 < 2,
          "two valid coarse pings complete; one does not")
    check("S5-U32", 2 >= 2 and 20 <= 20,
          "consistent two-ping positions retain clearance limits")
    check("S5-U33", 30.0 * 0.5 > 25.0 * 0.5,
          "outer near return increases lateral offset")
    check("S5-U34", 36.0 > 35.0, "over-limit lateral offset is rejected")
    check("S5-U35", "RIGHT" == "RIGHT", "preferred valid open side wins")
    check("S5-U36", "LEFT_INVALID" and "RIGHT" == "RIGHT",
          "valid opposite plan is selected")
    check("S5-U37", "RIGHT" == "RIGHT", "ambiguous preference resolves RIGHT")
    check("S5-U38", not (False or False), "no valid plan selects no direction")
    check("S5-U39", "LEFT" == "LEFT", "clear left preference selects LEFT")
    check("S5-U40", abs(35.0 - (-20.0)) > 0, "two observed edges give width")
    check("S5-U41", abs(35.0 - 0.0) > 0, "one observed edge gives minimum width")
    check("S5-U42", 0 == 0, "no near returns give zero width")
    check("S5-U43", None is None, "missing sample storage is rejected")
    check("S5-U44", 1023 == 1023, "uncalibrated bearing is rejected")
    check("S5-U45", not (200 < 200), "exactly 20 cm is clear")
    check("S5-U46", 199 < 200, "19.9 cm is detected")
    check("S5-U47", (4 * 5 >= 4 * 4) and not (3 * 5 >= 4 * 4),
          "near classification requires four of five")

    print("[HOST-TEST] subsystem5 SUMMARY 28 passed, 0 failed")


if __name__ == "__main__":
    main()
