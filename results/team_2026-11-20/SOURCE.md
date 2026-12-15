# Source of this snapshot

Team benchmark results collected on 2026-11-20 by the run pipeline of
`oToTak/slam-project-methods` (branches `runner-StarDestroyer`, `runner-Teodor`),
shared as `slam_results_2026-11-20.zip`.

Kept in git (small, ~0.9 MB):
- `summaries/summary_all.csv`, `summaries/summary_extra_all.csv` — one row per run;
- `README.md`, `STATUS.md` — the pipeline's own description and run status;
- `<method>/<mode>/<dataset>/<seq>/meta*.yaml` — per-run parameters and notes.

Not in git (283 MB): trajectories `traj_run*.txt` and plots `traj_xy*.pdf`.
They are expected under `data/team_2026-11-20/results/` (same layout) by the analysis scripts.

Metrics are produced by `scripts/eval.py` of `slam-project-methods`:
ATE RMSE with evo, `--t_max_diff 0.02`, Sim(3) for mono and SE(3) otherwise;
RPE is not computed on UCU by design; drift over 50/100 m GT-path segments.
The snapshot is used as-is, nothing in it is edited.
