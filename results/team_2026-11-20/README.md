# Результати SLAM-методів (датасет ucu, 13 сиквенсів)

Зібрано 2026-11-20 з гілок `runner-StarDestroyer` і `runner-Teodor` репозиторію `slam-project-methods`.

## Структура

```
results/<метод>/<режим>/<датасет>/<seqNN>/
    traj_run1.txt, traj_run2.txt, traj_run3.txt   траєкторії (формат TUM: timestamp tx ty tz qx qy qz qw)
    meta.yaml                                      параметри прогону, коміт, конфіг, час, ПК, VRAM/RAM (поле notes)
    traj_xy.pdf                                    графік траєкторії в площині XY
summaries/
    summary_all.csv         ATE RMSE, RPE, coverage, tracking_lost для кожного прогону (колонка host = який ПК рахував)
    summary_extra_all.csv   додаткові метрики: drift на 50/100 м, прогалини, кількість поз
STATUS.md                   зведений статус виконання (знімок 2026-11-20)
```

## Що всередині

| Метод:режим | Сиквенси | Прогонів у summary | Файлів траєкторій |
|---|---|---:|---:|
| dpvo:mono | seq01–13 (+ тестовий tum/fr1_xyz, 1 прогін) | 40 | 40 |
| dpvslam:mono | seq01–13 | 39 | 39 |
| orbslam3:mono | seq01–13 | 39 | 39 |
| dso:mono | seq01–13 | 39 | 39 |
| openvins:mono_inertial | seq01–13 | 39 | 39 |
| orbslam3:mono_inertial | seq01–13 | 39 | 32 |
| wheel_odom:odom | seq01–13 (детермінований, 1 прогін) | 13 | 13 |

Основна матриця за `methods.conf` (dpvo, wheel_odom, dpvslam, orbslam3:mono) — 130 прогонів, 100 %. `dso`, `openvins` і `orbslam3:mono_inertial` пораховано додатково (їх нема в `methods.conf`).

## Важливо

- **Збій методу — теж результат.** Прогони з `tracking_lost=true` у summary не мають значення ATE, а їхньої траєкторії може не бути (у `orbslam3:mono_inertial` траєкторій нема для 7 прогонів: seq05 ×3, seq07 ×1, seq08 ×2, seq09 ×1; на seq12 трекінг теж втрачено, але файли є). Це не втрачені файли.
- Різні прогони одного методу рахували різні ПК (StarDestroyer: RTX 3060, Teodor: GTX 1660 SUPER). Числа між ПК можуть трохи відрізнятися; ПК вказано в `notes` у `meta.yaml` і в колонці `host`.
- dpvo seq02: прогони 1–2 рахував Teodor, прогін 3 — StarDestroyer. `meta.yaml` і `traj_xy.pdf` є в двох версіях: з суфіксом `_Teodor` (його прогони) і без суфікса (StarDestroyer). Кожен `meta.yaml` описує лише один прогін (поле `run`).
