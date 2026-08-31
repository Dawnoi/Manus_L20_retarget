from manus_l20_haptics.haptic_mapper import HapticMapper, HapticMappingConfig


def test_force_is_scaled_and_filtered():
    mapper = HapticMapper(
        HapticMappingConfig(
            normal_force_full_scale=100.0,
            attack_alpha=1.0,
            release_alpha=1.0,
        )
    )
    assert mapper.update([50.0, 0.0, 100.0, -1.0, 200.0]) == [0.5, 0.0, 1.0, 0.0, 1.0]


def test_contact_threshold_suppresses_small_force():
    mapper = HapticMapper(
        HapticMappingConfig(
            contact_threshold=0.2,
            attack_alpha=1.0,
            release_alpha=1.0,
        )
    )
    assert mapper.update([10.0, 20.0, 30.0, 0.0, 0.0]) == [0.0, 0.2, 0.3, 0.0, 0.0]


def test_release_uses_release_alpha():
    mapper = HapticMapper(
        HapticMappingConfig(attack_alpha=1.0, release_alpha=0.5)
    )
    assert mapper.update([100.0] * 5) == [1.0] * 5
    assert mapper.update([0.0] * 5) == [0.5] * 5
