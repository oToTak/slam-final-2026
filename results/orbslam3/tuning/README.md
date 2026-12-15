# Тюнінг ORB-SLAM3 mono-inertial: протокол

**Мета.** У командному бенчмарку ORB-SLAM3 mono-inertial на UCU валідний лише в 62 % прогонів
(10 failed, 5 diverged із 39), OpenVINS розходиться в 30 із 39. Обидва VIO використовують те саме
калібрування IMU/камери з датасету, тож шукаємо причину в параметрах IMU, а не в конкретному методі.

**Що фіксовано.** Конвеєр команди `oToTak/slam-project-methods` (драйвер, `run.sh`, `postprocess.py`,
`eval.py`) використовується без змін, лише для читання. ORB-SLAM3 4452a3c, локальна збірка
(Pangolin v0.6, C++14; у команди Pangolin v0.9.1, C++17; алгоритм той самий). Дані: експорт
`fetch_ucu.sh` того самого коміту експортера, GT збігається з командним (ATE seq02 відтворено до 1 мм).
Оцінка: ATE з evo (`-a`, SE(3), `--t_max_diff 0.02`), як у команди.

**Що змінюється.** Рівно одна група параметрів на варіант відносно командного
`configs/orbslam3/UCU_mono_inertial.yaml` (`scripts/orbslam3/tuning/make_variants.py`):

| варіант | зміна | гіпотеза |
|---|---|---|
| `base` | — | контроль |
| `noise_x10` | `IMU.NoiseGyro`, `IMU.NoiseAcc` ×10 | щільності Allan-variance зі стоянки занижені для руху з вібрацією |
| `walk_x10` | `IMU.GyroWalk`, `IMU.AccWalk` ×10 | зміщення дрейфують швидше, ніж модель дозволяє |
| `accwalk_x100` | `IMU.AccWalk` ×100 (≈3.3e-3, рівень прикладу EuRoC в ORB-SLAM3) | модель вважає зміщення акселерометра майже сталим (3.3e-5) |
| `all_x10` | усі чотири ×10 | разом |
| `t_ci` | `IMU.T_b_c1` = `T_cam_imu` замість `T_ic` | екстрінсік у датасеті «інвертований» (абляція з `make_settings.py` команди) |
| `pace1` | `base`, кадри подаються в реальному часі (`ORB3_PACE=1`) | без паузи локальне картографування не встигає за трекінгом |

**Сиквенси.** seq01 (працює в команди), seq02 (частково diverged), seq03 (diverged 3/3),
seq05 (сутінки, failed 3/3). По 3 прогони на варіант × сиквенс (ORB-SLAM3 недетермінований).
Валідація кращого варіанта проти `base` — на решті сиквенсів (`grid_C`), по 3 прогони.

**Класи прогонів** (як у `scripts/analysis/aggregate.py`): failed — немає траєкторії
(`tracking_lost`), diverged — ATE > 0.5 довжини GT-шляху, valid — решта. Покриття — частка кадрів з позою.

**Відтворення.**
```bash
python scripts/orbslam3/tuning/make_variants.py --base ~/slam-project-methods/configs/orbslam3/UCU_mono_inertial.yaml
JOBS=3 scripts/orbslam3/tuning/run_grid.sh <jobs.txt>      # рядки "<variant> <seq> <run>"
python scripts/orbslam3/tuning/collect.py                  # -> runs.csv, by_variant.csv, variant_totals.csv
```

**Зауваги щодо відтворюваності.** Без `pace` результат залежить від швидкості машини та її
завантаження (потоки трекінгу й картографування працюють асинхронно). Приклад: командний `base`
на seq03 розійшовся 3/3 (StarDestroyer), у нас — 0/3. Тому порівнюються варіанти, прогнані на
одній машині в однакових умовах (3 паралельні прогони), а не з командними числами напряму.
