# Optional Wuji tools

These files come from the upstream Wuji project but are not used by the
MANUS-to-L20 runtime:

- `opt/vector.py`: the unused generic vector optimizer;
- `viz/tuning_viewer.py`: the standalone upstream tuning viewer;
- `viz/config_watcher.py`, `viz/hud.py`, and `viz/param_map.py`: tuning UI
  support modules.

The active package keeps only `AdaptiveOptimizerAnalytical` and
`viz/skeleton_drawer.py`.
