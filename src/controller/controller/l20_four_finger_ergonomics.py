"""MANUS Ergonomics mapping for the twelve non-thumb L20 command slots."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np
import yaml


LONG_FINGER_SLOTS = (1, 2, 3, 4, 6, 7, 8, 9, 16, 17, 18, 19)
LONG_FINGER_NAMES = ("index", "middle", "ring", "pinky")
# Empty means that the Wuji IK command is kept for all long fingers. The
# previous ring/pinky overlay remains available by passing it explicitly.
DEFAULT_ERGONOMICS_FINGERS = ()


def parse_ergonomics_fingers(value: str | Sequence[str]) -> tuple[str, ...]:
    """Validate long fingers whose L20 slots Ergonomics may override.

    An empty value is valid and disables the overlay, leaving Wuji IK bytes
    untouched for every long finger.
    """
    if isinstance(value, str) and value.strip().lower() in ("", "none", "off", "disabled"):
        return ()
    entries = value.split(",") if isinstance(value, str) else value
    fingers = tuple(str(item).strip().lower() for item in entries if str(item).strip())
    invalid = [finger for finger in fingers if finger not in LONG_FINGER_NAMES]
    if invalid or len(set(fingers)) != len(fingers):
        raise ValueError(
            "ergonomics fingers must be unique entries from "
            f"{LONG_FINGER_NAMES}, got {fingers!r}"
        )
    return fingers


def ergonomics_slots(fingers: str | Sequence[str]) -> tuple[int, ...]:
    """Return root, yaw, and tip slots for the selected long fingers."""
    return tuple(
        slot
        for finger in parse_ergonomics_fingers(fingers)
        for slot in (
            1 + LONG_FINGER_NAMES.index(finger),
            6 + LONG_FINGER_NAMES.index(finger),
            16 + LONG_FINGER_NAMES.index(finger),
        )
    )


@dataclass(frozen=True, slots=True)
class FourFingerErgonomics:
    root_keys: tuple[str, str, str, str]
    tip_groups: tuple[tuple[str, ...], tuple[str, ...], tuple[str, ...], tuple[str, ...]]
    root_open: np.ndarray
    root_closed: np.ndarray
    tip_open: np.ndarray
    tip_closed: np.ndarray
    flex_open_command: np.ndarray
    flex_closed_command: np.ndarray
    yaw_keys: tuple[str, str, str, str]
    yaw_open: np.ndarray
    yaw_close: np.ndarray
    yaw_spread: np.ndarray
    yaw_open_command: np.ndarray
    yaw_close_command: np.ndarray
    yaw_spread_command: np.ndarray
    yaw_defaults: Mapping[str, float] = field(default_factory=dict)

    @classmethod
    def from_files(cls, flexion_path: str | Path, yaw_path: str | Path) -> "FourFingerErgonomics":
        flex = _load_yaml(flexion_path)
        yaw = _load_yaml(yaw_path)
        _require_source(flex, flexion_path)
        _require_source(yaw, yaw_path)
        flex_samples = _mapping(flex.get("samples"), "samples", flexion_path)
        yaw_samples = _mapping(yaw.get("samples"), "samples", yaw_path)
        flex_open = _mapping(flex_samples.get("natural_open"), "samples.natural_open", flexion_path)
        flex_closed = _mapping(flex_samples.get("four_finger_fist"), "samples.four_finger_fist", flexion_path)
        yaw_open = _mapping(yaw_samples.get("natural_open"), "samples.natural_open", yaw_path)
        yaw_close = _mapping(yaw_samples.get("finger_close"), "samples.finger_close", yaw_path)
        yaw_spread = _mapping(yaw_samples.get("finger_spread"), "samples.finger_spread", yaw_path)
        flex_command = _mapping(flex.get("command"), "command", flexion_path)
        yaw_command = _mapping(yaw.get("command"), "command", yaw_path)
        yaw_keys = _str4(yaw.get("ergonomics_keys"), "ergonomics_keys", yaw_path)
        defaults = yaw.get("missing_ergonomics_defaults", {})
        if not isinstance(defaults, Mapping):
            raise ValueError(f"{yaw_path}: missing_ergonomics_defaults must be a mapping")
        return cls(
            root_keys=_str4(flex.get("root_ergonomics_keys"), "root_ergonomics_keys", flexion_path),
            tip_groups=_groups(flex.get("tip_ergonomics_key_groups"), flexion_path),
            root_open=_float4(flex_open.get("root_value"), "root open", flexion_path),
            root_closed=_float4(flex_closed.get("root_value"), "root closed", flexion_path),
            tip_open=_float4(flex_open.get("tip_value"), "tip open", flexion_path),
            tip_closed=_float4(flex_closed.get("tip_value"), "tip closed", flexion_path),
            flex_open_command=_command20(flex_command.get("open_command"), "open_command", flexion_path),
            flex_closed_command=_command20(flex_command.get("four_finger_closed_command"), "four_finger_closed_command", flexion_path),
            yaw_keys=yaw_keys,
            yaw_open=_float4(yaw_open.get("yaw_rad"), "yaw open", yaw_path),
            yaw_close=_float4(yaw_close.get("yaw_rad"), "yaw close", yaw_path),
            yaw_spread=_float4(yaw_spread.get("yaw_rad"), "yaw spread", yaw_path),
            yaw_open_command=_command20(yaw_command.get("natural_open_command"), "yaw open command", yaw_path),
            yaw_close_command=_command20(yaw_command.get("finger_close_command"), "yaw close command", yaw_path),
            yaw_spread_command=_command20(yaw_command.get("finger_spread_command"), "yaw spread command", yaw_path),
            yaw_defaults={str(key): float(value) for key, value in defaults.items()},
        )

    def command(self, ergonomics: Mapping[str, float], *, root_gamma: float = 1.0, tip_gamma: float = 1.0) -> np.ndarray:
        result = np.zeros(20, dtype=np.uint8)
        roots = _values(ergonomics, self.root_keys)
        tips = np.asarray([sum(float(ergonomics[key]) for key in group) for group in self.tip_groups])
        for offset, amount in enumerate(_normalized(roots, self.root_open, self.root_closed, root_gamma)):
            result[1 + offset] = _lerp(self.flex_open_command[1 + offset], self.flex_closed_command[1 + offset], amount)
        for offset, amount in enumerate(_normalized(tips, self.tip_open, self.tip_closed, tip_gamma)):
            result[16 + offset] = _lerp(self.flex_open_command[16 + offset], self.flex_closed_command[16 + offset], amount)
        for offset, value in enumerate(_values(ergonomics, self.yaw_keys, self.yaw_defaults)):
            close = _normalized_signed(value, self.yaw_open[offset], self.yaw_close[offset])
            spread = _normalized_signed(value, self.yaw_open[offset], self.yaw_spread[offset])
            slot = 6 + offset
            result[slot] = _lerp(
                self.yaw_open_command[slot],
                self.yaw_close_command[slot] if close >= spread else self.yaw_spread_command[slot],
                max(close, spread),
            )
        return result


def apply_four_finger_slots(
    ik_command: np.ndarray,
    ergonomics_command: np.ndarray,
    *,
    fingers: str | Sequence[str] = DEFAULT_ERGONOMICS_FINGERS,
) -> np.ndarray:
    """Overlay Ergonomics only for the selected long fingers onto IK bytes."""
    result = np.asarray(ik_command, dtype=np.uint8).copy()
    source = np.asarray(ergonomics_command, dtype=np.uint8)
    if result.shape != (20,) or source.shape != (20,):
        raise ValueError("L20 commands must have shape (20,)")
    slots = ergonomics_slots(fingers)
    result[list(slots)] = source[list(slots)]
    return result


def _load_yaml(path_value: str | Path) -> Mapping[str, Any]:
    path = Path(path_value).expanduser()
    with path.open(encoding="utf-8") as handle:
        return _mapping(yaml.safe_load(handle) or {}, "document", path)


def _require_source(data: Mapping[str, Any], path: str | Path) -> None:
    if str(data.get("source", "")).lower() != "ergonomics":
        raise ValueError(f"{path}: calibration source must be ergonomics")


def _mapping(value: Any, name: str, path: str | Path) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ValueError(f"{path}: {name} must be a mapping")
    return value


def _str4(value: Any, name: str, path: str | Path) -> tuple[str, str, str, str]:
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError(f"{path}: {name} must contain four entries")
    return tuple(str(item) for item in value)  # type: ignore[return-value]


def _groups(value: Any, path: str | Path) -> tuple[tuple[str, ...], tuple[str, ...], tuple[str, ...], tuple[str, ...]]:
    if not isinstance(value, (list, tuple)) or len(value) != 4 or any(not group for group in value):
        raise ValueError(f"{path}: tip_ergonomics_key_groups must contain four non-empty groups")
    return tuple(tuple(str(key) for key in group) for group in value)  # type: ignore[return-value]


def _float4(value: Any, name: str, path: str | Path) -> np.ndarray:
    values = np.asarray(value, dtype=np.float64)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError(f"{path}: {name} must contain four finite values")
    return values


def _command20(value: Any, name: str, path: str | Path) -> np.ndarray:
    values = np.asarray(value, dtype=np.float64)
    if values.shape != (20,) or not np.isfinite(values).all():
        raise ValueError(f"{path}: {name} must contain 20 finite values")
    return np.clip(np.rint(values), 0, 255).astype(np.uint8)


def _values(values: Mapping[str, float], keys: tuple[str, str, str, str], defaults: Mapping[str, float] | None = None) -> np.ndarray:
    defaults = defaults or {}
    missing = [key for key in keys if key not in values and key not in defaults]
    if missing:
        raise ValueError(f"MANUS Ergonomics fields missing: {missing}")
    return np.asarray([float(values[key]) if key in values else float(defaults[key]) for key in keys])


def _normalized(values: np.ndarray, opened: np.ndarray, closed: np.ndarray, gamma: float) -> np.ndarray:
    amount = np.clip((values - opened) / (closed - opened), 0.0, 1.0)
    return amount ** max(0.05, float(gamma))


def _normalized_signed(value: float, opened: float, endpoint: float) -> float:
    span = endpoint - opened
    return 0.0 if abs(span) <= 1e-8 else float(np.clip((value - opened) / span, 0.0, 1.0))


def _lerp(start: int, end: int, amount: float) -> np.uint8:
    return np.uint8(np.clip(round(float(start) + (float(end) - float(start)) * amount), 0, 255))
