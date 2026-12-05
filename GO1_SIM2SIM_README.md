# Sim2sim Go1 в unitree_mujoco + go2_policy_runner

Архив повторяет структуру репозитория `unitree-go2-rl`: распакуйте его в корень репозитория
(`~/unitree-go2-rl`) с заменой файлов.

## Что внутри

| Путь | Что это |
|---|---|
| `unitree_mujoco/unitree_robots/go1/` | Модель Go1 для unitree_mujoco: `go1.xml` (моторные приводы с ограничением 23.7 / 35.55 Н·м, датчики в порядке моста unitree_mujoco: q, dq, tau, imu_quat, imu_gyro, imu_acc, frame_pos, frame_vel), `scene.xml`, меши |
| `ros2_ws/src/go2_policy_runner/go2_policy_runner/config/go1.yaml` | Конфиг раннера для Go1: пределы суставов T2, позы lie/stand Go1, fix_stand kp 40 / kd 1, пределы teleop 0.6 м/с и 0.6 рад/с |
| `.../src/policy/action_manager.cpp`, `.../include/.../action_manager.hpp`, `.../src/policy/policy_env.cpp` | Ограничитель цели, как в обучении (RateLimitedJointPositionAction): `min_target` / `max_target`, шаг ≤ 5° за шаг политики, отказ от нечисловой цели, старт от измеренной позы. Включается, только если эти ключи есть в deploy.yaml, поэтому политики Go2 работают как раньше |
| `.../test/test_action_limiter.cpp` | 3 теста ограничителя (+ запись в CMakeLists) |
| `.../policies/go1_kp40/` | Обученная политика Kp40 (`exported/policy.onnx`, `params/deploy.yaml`) |
| `.../scripts/go1_sim2sim_eval.py` | Автоматический прогон сценариев задания 1 с метриками |

## 1. unitree_mujoco

В `unitree_mujoco/simulate_python/config.py` поменяйте три строки:

```python
ROBOT = "go1"
ROBOT_SCENE = "../unitree_robots/go1/scene.xml"
SIMULATE_DT = 0.002   # родной шаг модели Go1; если симуляция не успевает в реальном времени — 0.005
```

`DOMAIN_ID = 0`, `INTERFACE = "lo"`, `USE_JOYSTICK = 0` оставьте как есть.

## 2. Сборка раннера

```bash
cd ~/unitree-go2-rl/ros2_ws
source /opt/ros/humble/setup.bash
# + setup.bash вашего unitree_ros2 (сообщения unitree_go / unitree_api), как вы делаете для Go2
colcon build --packages-select go2_policy_runner_interfaces go2_policy_runner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select go2_policy_runner && colcon test-result --verbose
source install/setup.bash
```

## 3. Запуск (три терминала)

**Терминал 1 — симулятор:**
```bash
source ~/unitree_env/bin/activate
cd ~/unitree-go2-rl/unitree_mujoco/simulate_python
python3 unitree_mujoco.py
```
Собака появится с прямыми ногами и упадёт на пол — это нормально, раннер ещё в режиме passive.

**Терминал 2 — раннер:**
```bash
source ~/unitree-go2-rl/ros2_ws/install/setup.bash
ros2 launch go2_policy_runner policy_runner.launch.py \
  config:=$(ros2 pkg prefix go2_policy_runner)/share/go2_policy_runner/config/go1.yaml \
  policy_dir:=go1_kp40 network_interface:=lo input:=none
```
Своя политика: `policy_dir:=/путь/к/папке`, где лежат `exported/policy.onnx` и
`params/deploy.yaml` (папка лога unitree_rl_lab тоже подходит — берётся последний запуск).

**Терминал 3 — прогон сценариев:**
```bash
source ~/unitree-go2-rl/ros2_ws/install/setup.bash
ros2 run go2_policy_runner go1_sim2sim_eval.py --scenario task1 --csv /tmp/task1.csv
```
Скрипт сам переключает passive → stand → walk, отправляет `/cmd_vel` по сценарию и печатает
метрики каждого отрезка: средняя скорость вперёд и рыскание, процент отслеживания команды,
длина пройденного пути и боковой увод на прямой, угол разворота, радиус дуги, минимальная
высота корпуса. Сценарии: `stand`, `straight` (3 м), `turn` (180°), `arc` (R 3.5 м), `task1`
(весь маршрут), `speeds` (0.1 / 0.3 / 0.6 м/с и рад/с), `all`.

Вручную вместо скрипта:
```bash
ros2 service call /policy_controller/set_mode go2_policy_runner_interfaces/srv/SetMode "{mode: stand}"
ros2 service call /policy_controller/set_mode go2_policy_runner_interfaces/srv/SetMode "{mode: walk}"
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.35}}"
```
Или клавиатура: `input:=keyboard`, F12 включает управление, `1` stand, `2` walk, WASD/QE,
пробел — passive (нужна группа `input`).

## Что проверено у меня

Код раннера (PolicyEnv + ограничитель + ONNX) я собрал отдельно без ROS и замкнул на эту же
модель MuJoCo с PD, как в мосте unitree_mujoco. Сам ROS-узел и мост не запускал: в моём
окружении нет ROS 2 и пакетов unitree_go.

| Команда | Факт | Отслеживание |
|---|---|---|
| прямая 0.35 м/с | 0.246 м/с | 70% |
| 0.6 м/с | 0.49 м/с | 82% |
| дуга 0.35 / 0.10 | R = 3.83 м | 0.064 рад/с |
| разворот 0.5 рад/с | 0.20 рад/с | 40% |
| 0.10 м/с | 0.001 м/с | стоит на месте |
| 0.15 / 0.20 м/с | 0.04 / 0.09 м/с | 24% / 44% |
| 0.1 / 0.3 рад/с | 0.003 / 0.03 рад/с | стоит / почти стоит |

Падений нет, шаг физики 2 мс и 5 мс даёт одинаковый результат. Цифры совпадают с моим
Python-вариантом sim2sim (прямая 0.238 м/с, R 3.79 м), то есть раннер воспроизводит политику
так же, как go1_control.
