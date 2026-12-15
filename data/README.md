# data/ — data card

Сирі дані **не комітяться** (`.gitignore`): `.mcap` займають десятки ГБ.

## Назва і джерело
**UCU Campus SLAM Dataset v1** — Hugging Face `ucu-autonomous-ugv/ucu-slam-dataset-v1` (gated;
потрібно прийняти умови і `hf auth login`). Експортер у TUM: github.com/ucu-autonomous-ugv/ucu-slam-dataset.
Наданий стейкхолдером UCU APPS, записаний клубом UCU Autonomous UGV.

## Ліцензія
MIT.

## Що всередині
- 13 оцінювальних сиквенсів (+3 калібрувальні), 208–626 м: кампус (5), Стрийський парк (5), лінійні (3);
  3 у сутінках (05, 08, 13); пари прямо/реверс (02↔03, 06↔07, 11↔12). Опис по сиквенсах: `configs/sequences.csv`.
- Платформа Clearpath Husky A200: RGB (RealSense D435), IMU, колісна одометрія, GNSS.
- Ground truth: GNSS base_link в ENU, 1 Гц, лише позиція; горизонтальна σ 2.9–6.1 м
  (перевірка: `results/gnss/gnss_quality.csv`).

## Відомі проблеми
- Depth у v1 зламаний (seq01: 386 depth-кадрів на 6532 RGB) — RGB-D не використовується.
- `IMU.T_b_c1` у конфігах ORB-SLAM3 = Kalibr `T_ic` (обернений до `T_base_color` з calibration.yaml);
  абляція підтвердила, що це правильно (`results/orbslam3/tuning/`).

## Як отримати
```bash
scripts/data/fetch_ucu.sh <N> --keep-mcap      # sequence-N: .mcap + експорт у data/ucu_tum/seqNN/
scripts/data/fetch_tum.sh                      # TUM fr1_xyz для sanity-check
```
Знімок траєкторій усіх методів для `make analysis` — `data/team_2026-11-20/` (не в git; див.
`results/team_2026-11-20/SOURCE.md`).

## Як цитувати
Датасет: UCU APPS / UCU Autonomous UGV, UCU Campus SLAM Dataset v1, 2026 (Hugging Face).
