# kursova_drones

Курсовий проєкт «Розроблення та дослідження системи автономного керування БпЛА у симуляційному середовищі».
Варіант 51: маршрут R09, алгоритм D (Dijkstra, 8 сусідів, h = 0), безпечний відступ 0,5 м,
базова гранична швидкість 0,8 м/с, досліджуваний параметр — гранична швидкість (0,6 / 0,8 / 1,0 м/с).

Дрон злітає в лабіринті `maze` (ardupilot_gz), будує карту за 2D-LiDAR (Cartographer SLAM),
прокладає шлях Dijkstra через 5 контрольних точок, обходить випадкові перешкоди
(2 статичні до зльоту, 1 динамічна під час польоту) і сідає після останньої точки.

## Вимоги

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
- робочий простір `~/ardu_ws` з ArduPilot SITL, `ardupilot_gz` і `ardupilot_ros`
  (див. https://ardupilot.org/dev/docs/ros2-cartographer-slam.html)

## Складання

    mkdir -p ~/kursova_ws/src && cd ~/kursova_ws/src
    git clone https://github.com/Yurii-Khomyn/kursova_drones.git
    cd ~/kursova_ws
    source ~/ardu_ws/install/setup.bash
    colcon build --symlink-install
    source install/setup.bash

## Запуск місії (одна команда)

    source ~/ardu_ws/install/setup.bash && source ~/kursova_ws/install/setup.bash
    ros2 launch drone_nav mission.launch.py

Параметри запуску:

| Аргумент | За замовчуванням | Призначення |
|---|---|---|
| `max_speed` | `0.8` | гранична швидкість, м/с (писати з крапкою: `1.0`, не `1`) |
| `seed` | `-1` | зерно генератора перешкод; `-1` — нове при кожному старті |
| `static_obstacles` | `2` | перешкоди, створені до зльоту |
| `dynamic_obstacles` | `1` | перешкоди, створені під час польоту |
| `results_csv` | `~/kursova_results/results.csv` | куди дописується рядок із показниками |
| `rviz` | `true` | відкрити RViz з картою |

Серія експериментів (однаковий `seed` = однакові перешкоди):

    ros2 launch drone_nav mission.launch.py max_speed:=0.6 seed:=42
    ros2 launch drone_nav mission.launch.py max_speed:=0.8 seed:=42
    ros2 launch drone_nav mission.launch.py max_speed:=1.0 seed:=42

Зупинка: `Ctrl+C` у терміналі запуску.

Таблиця й графік за результатами серії (потрібен `sudo apt install python3-matplotlib`):

    python3 scripts/plot_results.py ~/kursova_results/results.csv

Скрипт друкує таблицю (Markdown) і зберігає `~/kursova_results/results.png`.

Знімок карти SLAM із поточним шляхом, точками P1–P5 і дроном (у будь-який момент польоту):

    ros2 run drone_nav save_map

Файл зберігається як `~/kursova_results/map_ГГХХСС.png`.

## Тести

    cd ~/kursova_ws/src/kursova_drones
    python3 -m pytest -q --cov --cov-report=term-missing

## Структура

| Шлях | Відповідальність |
|---|---|
| `drone_nav/core/` | логіка без ROS (тестується окремо): карта, Dijkstra, згладжування, зсув недосяжної точки, виконавець шляху, безпека, перешкоди, метрики |
| `drone_nav/nodes/planner_node.py` | карта `/map` + ціль `/mission/goal` → шлях `/planned_path`, перебудова при блокуванні |
| `drone_nav/nodes/mission_node.py` | стани місії, зліт, проходження точок, зупинка за LiDAR, тайм-аути, посадка, метрики |
| `drone_nav/nodes/obstacle_spawner.py` | випадкові перешкоди через сервіс Gazebo `/world/maze/create` |
| `config/params.yaml` | усі параметри (маршрут, швидкість, допуски, тайм-аути) |
| `drone_nav/nodes/scan_filter_node.py` | `/scan` → `/scan_filtered`: відкидає промені, що при нахилі дрона влучили в підлогу (інакше Cartographer малює фантомні стіни) |
| `launch/mission.launch.py` | запуск усієї системи |
| `scripts/plot_results.py` | таблиця й графіки експериментів із `results.csv` |

## Відхилення від маршруту варіанта

Точка P4 (−7,0; −0,8) лежить у стіні лабіринту (x = −7). Планувальник автоматично зсуває
недосяжну точку до найближчої досяжної клітини в бік наступної точки маршруту
(не далі ніж `max_goal_shift` = 1 м) і записує зсув у журнал. Для P4 це ≈ (−6,35; −0,85), зсув 0,65 м.

## Використані джерела

- ArduPilot: ROS 2 / Gazebo / Cartographer SLAM — https://ardupilot.org/dev/docs/ros2.html
- світ `maze.sdf` і модель `iris_with_lidar` — пакет `ardupilot_gz` (https://github.com/ArduPilot/ardupilot_gz)
