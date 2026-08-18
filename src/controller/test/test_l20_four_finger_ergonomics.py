import numpy as np

from controller.l20_four_finger_ergonomics import (
    DEFAULT_ERGONOMICS_FINGERS,
    FourFingerErgonomics,
    LONG_FINGER_SLOTS,
    apply_four_finger_slots,
    ergonomics_slots,
    parse_ergonomics_fingers,
)


def _calibration() -> FourFingerErgonomics:
    opened = np.full(20, 255, dtype=np.uint8)
    closed = opened.copy()
    closed[[1, 2, 3, 4, 16, 17, 18, 19]] = 0
    yaw_close = opened.copy()
    yaw_close[6:10] = 0
    return FourFingerErgonomics(
        root_keys=("ir", "mr", "rr", "pr"),
        tip_groups=(("it",), ("mt",), ("rt",), ("pt",)),
        root_open=np.zeros(4), root_closed=np.full(4, 100.0),
        tip_open=np.zeros(4), tip_closed=np.full(4, 100.0),
        flex_open_command=opened, flex_closed_command=closed,
        yaw_keys=("iy", "my", "ry", "py"),
        yaw_open=np.zeros(4), yaw_close=np.full(4, -10.0), yaw_spread=np.full(4, 10.0),
        yaw_open_command=opened, yaw_close_command=yaw_close, yaw_spread_command=opened,
    )


def test_ergonomics_owns_exactly_the_twelve_long_finger_slots():
    values = {key: 50.0 for key in ("ir", "mr", "rr", "pr", "it", "mt", "rt", "pt")}
    values.update({"iy": -5.0, "my": 5.0, "ry": 0.0, "py": 0.0})
    command = _calibration().command(values)
    assert command[1] == 128
    assert command[16] == 128
    assert command[6] == 128
    assert command[7] == 255
    assert np.all(command[list(set(range(20)) - set(LONG_FINGER_SLOTS))] == 0)


def test_default_overlay_keeps_index_and_middle_ik_bytes():
    base = np.arange(20, dtype=np.uint8)
    four_finger = np.full(20, 200, dtype=np.uint8)
    result = apply_four_finger_slots(base, four_finger)
    assert DEFAULT_ERGONOMICS_FINGERS == ("ring", "pinky")
    assert np.all(result[list(ergonomics_slots(("ring", "pinky")))] == 200)
    assert np.array_equal(result[[1, 2, 6, 7, 16, 17]], base[[1, 2, 6, 7, 16, 17]])
    assert np.array_equal(result[[0, 5, 10, 11, 12, 13, 14, 15]], base[[0, 5, 10, 11, 12, 13, 14, 15]])


def test_overlay_can_explicitly_cover_all_four_long_fingers():
    base = np.arange(20, dtype=np.uint8)
    four_finger = np.full(20, 200, dtype=np.uint8)
    result = apply_four_finger_slots(base, four_finger, fingers="index,middle,ring,pinky")
    assert np.all(result[list(LONG_FINGER_SLOTS)] == 200)


def test_parse_ergonomics_fingers_rejects_invalid_or_duplicate_names():
    assert parse_ergonomics_fingers("ring,pinky") == ("ring", "pinky")
    for value in ("thumb", "ring,ring", ""):
        try:
            parse_ergonomics_fingers(value)
        except ValueError:
            continue
        raise AssertionError(f"expected {value!r} to fail")
