# Дообучение Kp40 под задание 1: Unitree-Go1-Real-Flat-Kp40-Task1

Распаковать в корень unitree-go2-rl (файлы ложатся в `unitree_rl_lab/`). Задача стартует с
чекпойнта Kp40: наблюдения, действия, привод и deploy.yaml те же, политика подходит
go1_control и go2_policy_runner без изменений.

## Изменённые файлы
- `tasks/locomotion/robots/go1/velocity_env_cfg_task1.py` — новая задача (описание причин и изменений в docstring)
- `commands.py` — `Go1Task1VelocityCommand`: смесь команд задания 1 (разворот на месте 30 %, прямая 25 %, дуга 40 %, медленно назад 5 %, ещё 10 % стоят)
- `rewards.py` — `feet_air_time_moving`: награда за шаг и при развороте на месте
- `agents.py` — `Go1Task1PPORunnerCfg` (папка эксперимента та же, что у Kp40; lr 3e-4, entropy 0.005)
- `__init__.py` — регистрация задачи
- `tests/test_go1_task1.py` — 7 офлайн-тестов (`python -m unittest discover -s tests -p 'test_go1_task1.py'`)

## Запуск
```bash
conda activate env_isaaclab
cd ~/unitree-go2-rl/unitree_rl_lab
ls logs/rsl_rl/unitree_go1_real_flat_kp40/          # имя папки запуска Kp40
python scripts/rsl_rl/train.py --task Unitree-Go1-Real-Flat-Kp40-Task1 --headless \
  --resume --load_run <папка_Kp40> --checkpoint model_1137.pt
```
Новый запуск появится в той же папке с суффиксом `_task1`, номера итераций продолжатся
(1138, 1139, …). `max_iterations = 3000` — это ДОПОЛНИТЕЛЬНЫЕ итерации; обычно хватает 1000–1500.

Если Isaac ругается на `torsional_patch_radius` — поставьте `TORSIONAL_PATCH_RADIUS = None`
в `velocity_env_cfg_task1.py`.

## Что смотреть в TensorBoard
- `Episode_Reward/track_ang_vel_z_fine`, `track_lin_vel_xy_fine` — должны расти (максимум = вес 1.0)
- `Metrics/base_velocity/error_vel_yaw`, `error_vel_xy` — падать
- `Episode_Termination/*` — падения не должны вырасти
- первые ~50 итераций value loss подскочит — это нормально (новые слагаемые награды)

## Экспорт и проверка
```bash
python scripts/rsl_rl/play.py --task Unitree-Go1-Real-Flat-Kp40-Task1 \
  --load_run <папка_task1> --checkpoint model_XXXX.pt
```
Затем `exported/policy.onnx` + `params/deploy.yaml` → `policies/<имя>` раннера и
`go1_sim2sim_eval.py --scenario speeds`, `--scenario task1`. Цель: ≥ 80 % отслеживания
на 0.1–0.6 м/с и 0.1–0.6 рад/с, без падений.
