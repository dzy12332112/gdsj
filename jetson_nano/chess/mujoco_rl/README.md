# MuJoCo 固定速度强化学习

这个目录是独立的训练入口，不改变现有 Jetson/STM32 控制链。MuJoCo 负责棋子、两辆车、地面和边界墙的接触动力学。棋子会被车体和推杆碰撞、摩擦、推出和推入球门。

策略动作只有两个量

- 车体坐标系下的运动方向，范围 `[-pi, pi]`
- 归一化角速度，实际范围 `[-1.8, 1.8] rad/s`

平移速度由 `--speed` 固定，策略不能通过动作提高速度。观测包括带噪声的棋子相机列表、360 度雷达、己方/对方得分和本车状态。雷达扫描明确跳过对方车体，然而 MuJoCo 接触几何仍保留对方车，所以“雷达看不见但会撞到”会进入训练。

## 安装

建议用 Python 3.11～3.13 的独立环境，不要安装到 Jetson 的 ROS Python 中。

```powershell
py -3.14 -m venv .venv-mujoco
.\.venv-mujoco\Scripts\python.exe -m pip install -r jetson_nano\chess\mujoco_rl\requirements-mujoco-rl.txt
```

如果当前 Python 没有对应的 MuJoCo wheel，改用 Conda 的 Python 3.12 环境再执行同一安装命令。

## 训练和评估

```powershell
Set-Location jetson_nano\chess\mujoco_rl
..\..\..\.venv-mujoco\Scripts\python.exe train.py --team red --speed 0.40 --steps 500000
..\..\..\.venv-mujoco\Scripts\python.exe evaluate.py models\ppo_red_speed_0.40 --team red --speed 0.40 --episodes 50
```

训练前先用 `reset/step` 做短跑和 `stable_baselines3.common.env_checker.check_env`。速度、棋子质量、摩擦、车体外廓和电机滞后都需要用实测数据替换默认值。当前模型是有碰撞和传感器盲区的可训练动力学模型，校准完成前不能把它当作实车性能保证。
