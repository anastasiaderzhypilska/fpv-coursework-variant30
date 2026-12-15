# Автономна навігація БПЛА в лабіринті

Курсовий проєкт — варіант 30.

## Параметри завдання

| Параметр | Значення |
|---|---|
| Варіант | 30 |
| Маршрут | R02 |
| Алгоритм | Dijkstra |
| Сусідство | 8-зв'язне |
| Безпечний відступ | 0,8 м |
| Максимальна швидкість | 0,7 м/с |
| Допустима похибка | 0,2 м |
| Висота польоту | 3 м |

## Технології

- Ubuntu 24.04
- Python 3.12
- ROS 2 Jazzy
- Gazebo Harmonic
- ArduPilot SITL
- MAVLink
- SLAM Toolbox
- RViz2
- NumPy, SciPy, Matplotlib
- Pytest

## Структура проєкту

| Файл або каталог | Призначення |
|---|---|
| src/ | Програмні модулі навігації |
| config/ | Конфігурація системи |
| simulation/ | Моделі та світи Gazebo |
| scripts/ | Скрипти запуску та тестування |
| tests/ | Модульні та інтеграційні тести |
| results/ | Результати експериментів |
| flight_mission.py | Керування польотною місією |
| requirements.txt | Python-залежності |

## Підготовка середовища

Необхідно встановити ROS 2 Jazzy, Gazebo Harmonic,
ROS–Gazebo Bridge, SLAM Toolbox, RViz2,
ArduPilot SITL та ardupilot_gazebo.

Стандартне розташування зовнішніх компонентів:

- ~/projects/ardupilot
- ~/projects/ardupilot_gazebo

Альтернативні шляхи можна задати через змінні
ARDUPILOT_DIR та ARDUPILOT_GAZEBO_DIR.

ArduPilot SITL та плагіни ardupilot_gazebo
мають бути попередньо зібрані.

Встановлення Python-залежностей:

```bash
python3 -m venv --system-site-packages ~/venv-coursework
source ~/venv-coursework/bin/activate
pip install -r requirements.txt
source /opt/ros/jazzy/setup.bash
```

## Запуск симуляції

Команди виконуються з кореневого каталогу проєкту.
Для кожного процесу використовується окремий термінал.

Gazebo:

```bash
./scripts/start_gazebo.sh base
```

Графічний інтерфейс Gazebo:

```bash
./scripts/start_gui.sh
```

ArduPilot SITL:

```bash
./scripts/start_sitl.sh
```

ROS 2 та SLAM:

```bash
./scripts/start_ros.sh
```

Перевірка готовності:

```bash
python3 src/check_ready.py
```

Запуск місії:

```bash
./scripts/run_mission.sh base
```

Візуалізація карти:

```bash
rviz2 -d config/coursework.rviz --ros-args -p use_sim_time:=true
```

## Сценарії випробувань

| Сценарій | Опис |
|---|---|
| T1 | Перевірка готовності системи |
| T2 | Політ базовим лабіринтом |
| T3 | Політ зі статичною перешкодою |
| T4 | Політ зі статичною та динамічною перешкодами |
| T5 | Дослідження впливу допустимої похибки |

Для T3 використовується параметр static у скриптах
start_gazebo.sh та run_mission.sh.

Для T4 використовується параметр dynamic.

Для T5 використовується статичний сценарій
зі значеннями tolerance 0.1, 0.2 та 0.4
у файлі config/route.yaml.

Перед кожним експериментом симуляцію необхідно
перезапустити.

## Тестування

```bash
./scripts/run_tests.sh
```

Результати модульного тестування:

| Модуль | Покриття |
|---|---:|
| coordinates.py | 100% |
| dijkstra.py | 96% |
| map_utils.py | 100% |
| route.py | 100% |
| Загальне покриття цих модулів | 97% |

Успішно пройдено 28 модульних тестів.

## Результати

Результати польотів та експериментів
зберігаються у results/data/.

## Зупинка симуляції

Після завершення місії та посадки:

```bash
./scripts/stop_sim.sh
```

Скрипт призначений для окремого середовища симуляції.

Проєкт призначений виключно для моделювання.
