# Бенчмаркінг SLAM-алгоритмів на UCU Campus SLAM Dataset

Порівнюємо 7 SLAM-методів різних парадигм на 13 реальних маршрутах наземного робота УКУ — кампус,
Стрийський парк, сутінки — під єдиним протоколом оцінки. Семестровий проєкт курсу «Штучний інтелект», УКУ.

![Покриття: частка часу, коли метод мав позу, по 7 методах і 13 сиквенсах](results/analysis/figures/coverage_heatmap.png)

## Команда

| Ім'я | GitHub | Роль |
|---|---|---|
| Теодор Талан | [@oToTak](https://github.com/oToTak) | конвеєр прогонів: черга на двох ПК, обгортки методів, оцінка (evo); прогони DPVO, DPV-SLAM, DSO |
| Олександр Цибрівський | [@OleksandrTsybrivskyi](https://github.com/OleksandrTsybrivskyi) | OpenVINS, baseline колісної одометрії, data card, порівняння точності й стійкості методів |
| Ярема Тебенько | [@gruverty](https://github.com/gruverty) | ORB-SLAM3: збірка, конфіги, тюнінг mono-inertial, релокалізація; незалежна перевірка ATE і GNSS; зведений аналіз |

Конвеєр прогонів перенесено з [oToTak/slam-project-methods](https://github.com/oToTak/slam-project-methods), де лежить повна історія його комітів.

## Проблема і мотивація

SLAM — базова технологія автономної навігації наземних роботів, але за слабкого освітлення падає
контраст, росте шум і змаз, і класичні методи втрачають трекінг. Наявні бенчмарки охоплюють переважно
освітлені приміщення (EuRoC) або денне водіння (KITTI). Ми переносимо протокол попередньої роботи на
LaMARia на реальні дані з рухомої платформи і додаємо вимір релокалізації. Детально — пропоузал,
`docs/proposal/`.

## Дані

**UCU Campus SLAM Dataset v1** (Hugging Face, gated, MIT): 13 сиквенсів 208–626 м — кампус (5), парк (5),
лінійні (3); 3 у сутінках; пари прямо/реверс. Clearpath Husky A200: RGB, IMU, колісна одометрія, GNSS.
Ground truth — GNSS, 1 Гц, лише позиція, σ 3–6 м. Depth у v1 зламаний, тому RGB-D не використовуємо.
Data card, завантаження і відомі проблеми — [`data/README.md`](data/README.md).

## Підхід

```mermaid
flowchart LR
    A[".mcap з Hugging Face"] --> B["експорт у TUM\nscripts/data/"]
    B --> C["черга прогонів\nscripts/queue/ (2 ПК)"]
    C --> D["7 методів × 13 сиквенсів × 3 прогони\nscripts/&lt;метод&gt;/run.sh"]
    D --> E["оцінка evo: ATE, дрейф, coverage\nscripts/eval.py"]
    E --> F["аналіз: таблиці, пари, графіки\nscripts/analysis/"]
    D --> G["ORB-SLAM3: тюнінг і релокалізація\nscripts/orbslam3/tuning|reloc/"]
    G --> F
```

| Метод | Парадигма |
|---|---|
| ORB-SLAM3 mono | feature-based |
| DSO | direct |
| DPVO | learning-based VO |
| DPV-SLAM | learning-based SLAM (loop closure) |
| ORB-SLAM3 mono-inertial | VIO, оптимізація |
| OpenVINS | VIO, фільтр (MSCKF) |
| Колісна одометрія | baseline без камери |

Kimera-VIO, запланований у пропоузалі, виключено: у датасеті немає стерео, а режим mono+IMU він не
підтримує ([`docs/kimera_decision.md`](docs/kimera_decision.md)).

## Результати

Медіани по 13 сиквенсах × 3 прогони (247 прогонів). Повні висновки — [`results/analysis/FINDINGS.md`](results/analysis/FINDINGS.md).

| Метод | Valid | Coverage | ATE, % шляху | Дрейф / 100 м |
|---|---|---|---|---|
| ORB-SLAM3 mono | 100 % | 0.60 | 0.70 | 4.6 м |
| DSO | 100 % | 0.99 | 1.41 | 7.7 м |
| DPVO | 100 % | 1.00 | 1.86 | 10.3 м |
| DPV-SLAM | 100 % | 1.00 | 1.83 | 10.1 м |
| ORB-SLAM3 mono-inertial | 62 % | 0.67 | 3.13 | 17.8 м |
| OpenVINS | 23 % | 0.99 | 7.35 | 26.9 м |
| Колісна одометрія | 100 % | 1.00 | 12.81 | 79.2 м |

Головне:
1. **На спільних ділянках точність однакова.** Там, де позу мають усі mono-методи, медіанний ATE
   2.6–3.7 м — на рівні похибки самого GNSS (σ 3–6 м). Але дрейф на довгих маршрутах різниться вдвічі
   (4.6 м проти 10 м на 100 м).
2. **У сутінках класичні методи здаються, learning-based дрейфують.** DSO і ORB-SLAM3 мають позу лише
   8–30 % часу; DPVO / DPV-SLAM — 100 %, але ATE зростає до ×14.
3. **Гіпотеза пропоузалу про IMU не підтвердилась.** Без налаштування шумів IMU VIO-методи найменш
   стабільні (62 % і 23 % valid). Тюнінг ORB-SLAM3 (`IMU.AccWalk` ×100) знизив частку збоїв з 44 до 31 %.
4. **Релокалізація ORB-SLAM3** працює в тих самих умовах (3/3), але не після розвороту (0/5) і не в сутінках (0/9).

Обмеження: GT з σ 3–6 м (різниці < 2 м не інтерпретуємо); тюнінг і релокалізація — лише для ORB-SLAM3
(DPVO / DPV-SLAM потребують GPU); 3 прогони на комбінацію.

## Quick start

```bash
git clone https://github.com/oToTak/slam-final-2026.git && cd slam-final-2026
make setup                       # .venv, залежності аналізу, pre-commit
make test                        # юніт-тести конвеєра
hf auth login                    # доступ до gated-датасету
scripts/data/fetch_ucu.sh 1 --keep-mcap
```

Один прогін ORB-SLAM3 mono на seq01 (після збірки `docker/orbslam3/setup_orbslam3.sh` або `scripts/setup/`):
```bash
bash scripts/orbslam3/run.sh ucu seq01 --run 1
```

Повний прогін усіх методів через чергу на кількох ПК — [`scripts/RUNBOOK.md`](scripts/RUNBOOK.md).
Відтворення аналізу зі знімка траєкторій — `make analysis` ([`results/README.md`](results/README.md)).

## Структура репозиторію

```
configs/<метод>/              конфіги методів; configs/orbslam3/tuning/ — варіанти тюнінгу; configs/sequences.csv
docker/orbslam3/              збірка ORB-SLAM3 (4452a3c) + Pangolin v0.6
scripts/setup/                встановлення методів
scripts/data/                 завантаження .mcap, експорт у TUM / EuRoC
scripts/queue/                черга прогонів і реєстр методів (methods.conf)
scripts/<метод>/              запуск кожного методу
scripts/eval.py               оцінка (evo)
scripts/analysis/, gnss/      зведений аналіз, якість GT
scripts/orbslam3/tuning|reloc експерименти ORB-SLAM3
scripts/report/               звіт про стан черги прогонів
results/                      результати й аналіз (див. results/README.md)
data/                         дані не комітяться; data/README.md — data card
docs/                         пропоузал, постер, слайди, CONVENTIONS (протокол), рішення щодо Kimera-VIO
```

## Відтворюваність

- ORB-SLAM3 `4452a3c`, Pangolin v0.6, OpenCV 4.2; Python 3.12; evo 1.37.1 (`requirements.txt`).
- ПК: RTX 3060 і GTX 1660 SUPER (усі методи), WSL2 Ubuntu, 12 ГБ RAM (ORB-SLAM3 тюнінг і релокалізація).
- 3 прогони на комбінацію: ORB-SLAM3 і DPVO недетерміновані. Кожен прогін пише `meta.yaml` (коміт, конфіг, ПК).
- ATE командного конвеєра незалежно перераховано: збіг до 1 мм (seq02, три методи).

## AI usage

Команда використовувала AI-асистентів (зокрема Claude Code) як допомогу в інженерній роботі:

| Для чого | Як перевіряли |
|---|---|
| скрипти запуску, конвертації даних і оцінки | прогін на реальних даних, юніт-тести конвеєра |
| налагодження збірки й конфігурації методів | успішна збірка, контрольний запуск на TUM fr1_xyz (ATE ≈ 1 см) |
| скрипти аналізу й графіки | незалежний перерахунок ATE (збіг до 1 мм), звірка цифр у README з `results/analysis/*.csv` |
| чернетки документації, слайдів і тексту доповіді | ручне редагування всією командою |

Не делегували: вибір методів і протоколу оцінки, інтерпретацію результатів і висновки.

## Contribution statement

| Учасник | Внесок | Частка |
|---|---|---|
| Теодор Талан | конвеєр прогонів і черга на двох ПК, обгортки й прогони всіх методів, оцінка; задача, дані й протокол у доповіді | 34 % |
| Олександр Цибрівський | OpenVINS і колісна одометрія, data card, порівняння точності й стійкості методів; результати порівняння в доповіді | 33 % |
| Ярема Тебенько | ORB-SLAM3 (збірка, тюнінг, релокалізація), перевірка ATE і GNSS, зведений аналіз, README; експерименти ORB-SLAM3 і висновки в доповіді | 33 % |

Пропоузал, постер і презентацію готували всією командою.

## Ліцензія і цитування

MIT (`LICENSE`). Як цитувати — `CITATION.cff`; датасет — `data/README.md`.

## Подяки

UCU APPS і клуб UCU Autonomous UGV за датасет; ментору Олександру Косовану.
