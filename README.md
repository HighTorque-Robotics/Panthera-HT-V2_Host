# Panthera-HT Host

简体中文 · [English](README_en.md)

Panthera-HT 六轴机械臂上位机。通过浏览器控制关节和夹爪、拖动示教、回放路点、运行 SDK 脚本，并在 3D 模型中查看实机反馈。没有机械臂时可用 Demo 模式熟悉界面。

![Panthera-HT 上位机界面总览](images/00.png)

## Ubuntu 安装与启动

### 1. 准备环境

先安装 Git 和 Miniconda 或 Anaconda。已有项目的用户直接进入仓库根目录，首次下载可执行以下命令。

```bash
git clone https://github.com/HighTorque-Robotics/Panthera-HT-V2_Host.git
cd Panthera-HT-V2_Host
```

后续命令均在仓库根目录执行。确认 Conda 可用，并给脚本添加执行权限。

```bash
conda --version
chmod +x install_oneclick.sh install.sh backend.sh frontend.sh
```

### 2. 选择一种安装方式

**方式 A · 首次安装，或尚未安装电机 SDK**

```bash
./install_oneclick.sh
```

脚本新建 `panthera` 环境（Python 3.10），已有同名环境时直接更新。它会安装系统依赖、匹配的电机 SDK、高层库依赖、后端依赖和 Node.js，并构建前端。

- 安装前确认 [motor_whl](panthera_python/motor_whl) 中有匹配的 `hightorque_robot 6.1.1` 安装包。
- 默认会用 `sudo` 安装系统依赖，并写入允许所有本机用户访问 `ttyACM*` 设备的 udev 规则。

**方式 B · 已按 [Python SDK 说明](panthera_python/README.md) 配置好电机 SDK 和高层库**

先用 `conda env list` 确认已有 `panthera` 环境。若环境名称不同，先执行 `export PANTHERA_ENV_NAME=实际环境名`，后续启动脚本也使用该变量。

```bash
./install.sh
```

此方式只补齐本项目依赖并构建前端，保留已有 SDK。

两种方式默认都安装系统依赖。

### 3. 验证安装并启动 Demo 离线模拟

```bash
conda run -n "${PANTHERA_ENV_NAME:-panthera}" python -c "import flask, flask_socketio, pinocchio, scipy; print('OK')"
./backend.sh --demo
```

浏览器打开 [http://localhost:5000](http://localhost:5000)，确认 **Robot Connection** 显示 `Demo Mode`。试着拖动关节滑块并点击 `Send Position`，模型应随之运动。在终端按 `Ctrl+C` 停止 Demo。

若提示缺少 `flask`，检查环境名后重新运行 `./install.sh`。

### 4. 连接实机

> **启动默认控制实机。** 启动前清空机械臂运动范围，确认供电、通信和夹爪配置。`Disconnect` 仅断开网页连接，不能用作急停。

在 [Follower.yaml](panthera_python/robot_param/Follower.yaml) 中核对 `gripper_installed` 和限位。按实际接线核对[电机配置](panthera_python/robot_param/motor_param/6dof_Panthera_params_follower.yaml)中的 `canport_id`、电机数量和 ID。

验证电机 SDK 能正常导入。

```bash
conda run -n "${PANTHERA_ENV_NAME:-panthera}" python -c "import hightorque_robot; print('SDK OK')"
```

#### 摆放机械臂并调零

先停止后端和其他控制程序。将实机机械臂的六个关节摆放到下图所示姿态，完全闭合夹爪，并保持静止。

![机械臂关节与夹爪的零位姿态](images/zero.png)

确认姿态正确后，在仓库根目录运行 [0_robot_set_zero.py](panthera_python/scripts/0_robot_set_zero.py)。**脚本会直接将当前位置写为电机零点，请勿在其他姿态下运行。**

```bash
conda run --no-capture-output -n "${PANTHERA_ENV_NAME:-panthera}" python panthera_python/scripts/0_robot_set_zero.py
```

确认终端显示的各关节和夹爪位置均接近 `0 rad`，按 `Ctrl+C` 退出调零脚本，等待程序结束。

#### 启动实机后端

```bash
./backend.sh
```

启动后确认关节和夹爪在 **Position** 模式下保持当前姿态。若反馈无效或超出启动限位，后端会停止启动。

![Robot Connection 连接状态与设备信息](images/01.png)

## 控制教程

### 切换模式

![Control Mode 模式切换区域](images/02.png)

在 **Robot Connection → Control Mode** 中选择模式。切回 `Position` 时，后端按反馈保持关节和夹爪的当前位置。

| 模式 | 关节 | 夹爪 |
| --- | --- | --- |
| Position | 通过 Joints 设置目标位置和速度 | 可单独设置开度 |
| Gravity | 重力补偿，适合手动示教 | 释放，可手动开合 |
| Gra+Fri | 增加摩擦力补偿，减小拖动阻力 | 释放，可手动开合 |
| Impedance | 以切换时的关节位置为目标，允许外力推动 | 以 1.0 rad 为目标轻柔保持 |

### Joints · 位置控制

![Joints 面板与 Position 模式](images/03.png)

- **预览与发送**　拖动滑块查看局部预览，或直接输入目标值。主模型跟随实机反馈。点击 `Send Position` 后才发送已修改的目标。
- **角度与速度**　关节可切换 `rad` / `deg`，夹爪始终使用弧度。`Velocity` 决定本次发送的速度，默认 0.6 rad/s，可调范围 0.1–1.3 rad/s。
- **立即执行**　`Zero Arm` 仅将六个关节回零，`Close Gripper` 仅闭合夹爪。两者均无需再点 `Send Position`。
- **⚠️注意**　拖动过程中时刻注意预览画面，千万不能穿模，避免关节堵转。

### Waypoints · 示教与回放

![Waypoints 路点列表与回放控件](images/04.png)

1. 用 `Position` 移动到目标姿态，或在 `Gravity` / `Gra+Fri` 下手动拖动关节并调整夹爪后点击 `+ Add Current`，可以记录实测关节角度和夹爪开度（`G`）。
2. 记录 2–6 个路点。每行秒数表示从该点到下一点的计划时长，后端根据关节和夹爪的位移、速度及加速度限制自动延长。末点没有下一段。
3. 确认路径安全后点击 `Run Trajectory`。机械臂从当前姿态过渡到首点，再同步回放关节和夹爪，无需先回零。也可用 `Move to Point 1` 单独移动到首点。

`Stop` 停止回放，`Clear` 清空路点。`Impedance` 模式下路点操作不可用。

### Scripts · SDK 示例

![Scripts 脚本选择、运行与输出](images/05.png)

面板直接读取 [panthera_python/scripts](panthera_python/scripts) 下的 [9 个指定脚本](Panthera_digital_twin-main/backend/script_catalog.py)，涵盖关节 PD、位置速度、速度控制、MoveJ、两种插值、正弦轨迹和 MoveL 平移与旋转。

选择脚本后点击 `Run`，在 `Output` 查看输出。`Refresh` 刷新列表。实机运行前请先核对脚本中的目标位置、速度和夹爪动作。

脚本正常结束或点击 `Stop` 后，后端切回 `Position` 并保持当前关节位置和夹爪开度。若出现 `Retry hold`，表示保持未成功，请先检查实机状态、反馈和限位，再重试。

## 观察模型与状态

![观察模型与状态](images/06.png)

- **3D 视图**　左键拖动旋转视角，滚轮缩放。悬停连杆显示黄色发光轮廓，点击保留选中状态。红点标记末端位置。自动运动时模型按反馈插值显示，手动拖动时直接跟随反馈。
- **工具栏**　`Visual`、`Collision`、`Axes`、`Shadow` 分别切换外观、碰撞体、坐标轴和阴影。`Files` 加载模型，`Structure` 查看连杆与关节的连接关系。悬停控件可查看英文说明。
- **Instant Status → End Effector**　查看末端位置和姿态，在阻抗模式下查看估算的外力与力矩。
- **Instant Status → Joint**　点击 `J1`–`J6` 或 `Gripper` 查看速度、力矩和角度变化曲线。`MOS temp` 显示对应驱动器的温度（°C）。温度数据超过 1 秒未更新时显示 `—`。

## 参数与维护

| 调整项 | 配置位置 |
| --- | --- |
| Position 模式加速度 | [backend/app.py](Panthera_digital_twin-main/backend/app.py) 中的 `POSITION_MOVE_ACCELERATION` 和 `GRIPPER_MOVE_ACCELERATION`，默认均为 0.8 rad/s²，关节和夹爪均使用位置、速度、加速度接口 |
| Impedence 模式阻抗增益 | [backend/app.py](Panthera_digital_twin-main/backend/app.py) 中的 `impedance_K`（刚度）和 `impedance_B`（阻尼），按 J1–J6 排列 |

修改 `app.py` 后重启后端。开发前端时可另开终端运行 `./frontend.sh`，访问 [http://localhost:3000](http://localhost:3000)。要更新 5000 端口的页面，在 [frontend](Panthera_digital_twin-main/frontend) 目录执行 `npm run build` 后刷新浏览器。
