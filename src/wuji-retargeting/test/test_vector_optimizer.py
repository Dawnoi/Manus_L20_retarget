from pathlib import Path

import yaml

from wuji_retargeting.opt import BaseOptimizer, VectorOptimizer


def test_vector_optimizer_is_registered_for_explicit_experiments():
    repo_root = Path(__file__).resolve().parents[3]
    config_path = repo_root / "src/controller/config/retarget_manus_l20_left.yaml"
    config = yaml.safe_load(config_path.read_text())

    config["optimizer"]["type"] = "VectorOptimizer"
    config["optimizer"]["urdf_path"] = str(
        repo_root
        / "src/l20_description/urdf/linkerhand_L20v10.1_left_wuji_compatible.urdf"
    )
    config["retarget"]["key_vectors"] = [
        {
            "origin": "hand_base_link",
            "task": "index_proximal",
            "origin_kp": 0,
            "task_kp": 6,
        },
    ]

    optimizer = BaseOptimizer.from_config(config)

    assert isinstance(optimizer, VectorOptimizer)
    assert optimizer.num_vectors == 1
