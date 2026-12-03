# kursova_drones

Курсовий проєкт: автономне керування БпЛА в Gazebo + ArduPilot SITL + ROS 2.
Варіант 51: маршрут R09, Dijkstra (8 сусідів), досліджуваний параметр — гранична швидкість.

## Тести ядра (без симуляції)

    pip install pytest pytest-cov numpy pyyaml
    python3 -m pytest -q --cov=drone_nav --cov-report=term-missing

Параметри — у `drone_nav/config/params.yaml`.
