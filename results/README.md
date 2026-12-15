# Результати

```
results/
  team_2026-11-20/      знімок командного бенчмарку: summary CSV, meta.yaml, README/STATUS конвеєра; SOURCE.md
  analysis/             зведений аналіз усіх методів
    FINDINGS.md           висновки (почати звідси)
    per_seq.csv           метод × сиквенс: valid/failed/diverged, ATE (м, % шляху), coverage, дрейф
    per_method.csv        метод × група (усі, кампус, парк, лінійний, день, сутінки)
    pairs.csv             контрольовані пари: освітлення, напрям, середовище
    common_window*.csv    ATE на спільному часовому вікні mono-методів
    figures/              теплові карти ATE і покриття, ATE vs coverage (PNG + PDF)
  gnss/gnss_quality.csv якість GNSS GT по сиквенсах (статус фіксу, σ, пропуски, стрибки)
  orbslam3/
    tuning/               тюнінг mono-inertial: README (протокол), runs.csv, by_variant.csv, variant_totals.csv
    reloc/                релокалізація: README (протокол), runs.csv
    mono/, rgbd/          ранні прогони до midterm (TUM fr1_xyz, UCU seq01)
    summary_early.csv     ранні прогони ORB-SLAM3 (до midterm)
  dpvo/                   ранні прогони DPVO (до midterm) і summary_early*.csv
```

Визначення (детально — `analysis/FINDINGS.md`, розділ 0):
- **failed** — трекінг втрачено, траєкторії немає; **diverged** — ATE > 0.5 довжини GT-шляху; **valid** — решта.
- **coverage** — частка кадрів сиквенсу, для яких метод видав позу.
- **ATE, % шляху** — ATE RMSE / довжина GNSS-шляху (208–626 м). Mono: Sim(3), VIO: SE(3), `--t_max_diff 0.02`.

Відтворення аналізу (траєкторії знімка в `data/team_2026-11-20/results/`, GT у `data/ucu_tum/seqNN/`):
```bash
make analysis
python -I scripts/gnss/gnss_quality.py data/ucu/sequence-N seqNN          # для кожного сиквенсу
python scripts/orbslam3/tuning/collect.py && scripts/orbslam3/reloc/eval_all.sh
```
