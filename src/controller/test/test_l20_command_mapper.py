import numpy as np

from controller.l20_command_mapper import L20CommandMapper, L20CommandRateLimiter


def _config():
    slots = [{"fixed_command": 17} for _ in range(20)]
    slots[0] = {
        "joint": "thumb_cmc_pitch",
        "min_rad": 0.0,
        "max_rad": 1.0,
        "min_command": 255,
        "max_command": 0,
    }
    slots[15] = {
        "joint": "thumb_mcp",
        "multiplier": 1.0142,
        "min_rad": 0.0,
        "max_rad": 1.0142,
        "min_command": 255,
        "max_command": 0,
    }
    return {
        "slots": slots,
        "safe_command": [255] * 20,
        "safety": {
            "min_command": [10] * 20,
            "max_command": [250] * 20,
            "max_delta_per_cycle": 4,
        },
    }


def test_l20_mapper_applies_mimic_multiplier_and_slot_direction():
    mapper = L20CommandMapper(_config())
    command = mapper.command_from_qpos(
        np.asarray([0.5, 0.5]),
        {"thumb_cmc_pitch": 0, "thumb_mcp": 1},
    )
    assert command.shape == (20,)
    assert command[0] == 128
    assert command[15] == 128
    assert command[1] == 17


def test_rate_limiter_bounds_then_limits_per_frame_delta():
    mapper = L20CommandMapper(_config())
    limiter = L20CommandRateLimiter(mapper)
    limiter.reset(np.asarray([100] * 20))
    first = limiter.apply(np.asarray([255] * 20))
    second = limiter.apply(np.asarray([0] * 20))
    assert np.all(first == 104)
    assert np.all(second == 100)
