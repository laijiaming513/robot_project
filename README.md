# K1 智能移动机器人

这是一台以 SpacemiT K1 为主控的四轮麦克纳姆机器人。说「你好米奇」可以唤醒语音助手，查询底盘状态、下达移动指令或停车。也可以用手柄低速建图，在电脑的 RViz2 中查看地图、雷达和车体，再加载已保存的地图进行定位和点到点导航联调。

## 成品使用效果

| 场景 | 操作与反馈 |
| --- | --- |
| 语音交互 | 说「你好米奇」，扬声器回复「我在」，OLED 显示聆听、思考和播报动画。开启连续对话后，播报结束有 6 秒追问窗口。 |
| 底盘查询 | 可以问「底盘电压是多少」「底盘使能了吗」或「底盘停稳了吗」。串口断开或状态过期时，播报「暂时无法确认底盘状态」。 |
| 语音移动 | 可以说「前进 20 厘米，再向左横移 10 厘米」，也可以下达后退和原地转向。多段动作依序连续执行。语音移动中直接说「停车」可以取消当前和剩余动作，收到新的停稳反馈后才确认停车。 |
| 手柄遥控 | START 使能或解除使能，按住 L2 才能行驶。按住 L2 时摇杆回中发送零速，松开 L2 触发电气刹车。L1/R1 调速，停稳后按 X 清零轮式里程计。 |
| 建图和地图管理 | 手柄低速行驶时，RViz2 可查看 5 cm 分辨率的地图、雷达点和实际车身轮廓。在 K1 的地图界面可命名、保存、加载地图，以及切换建图和导航模式。 |
| 加载地图后定位 | 优先尝试用保存时的停车位姿定位。车挪过或停车位姿无效时尝试全局定位，失败后可手工指定初始位置和朝向。 |
| 点到点导航 | RViz2 给定目标和朝向，K1 用 AMCL 定位、Nav2 规划和控制。低速实车联调中仍出现未到点停车，连续绕障与稳定到点在验证中。 |

## 系统怎么工作

- **语音**由讯飞六麦模块硬件唤醒，Silero VAD 判定开口和句尾。讯飞 ASR 的最终转写交给 Nanobot，本地 Ollama 的 Qwen2.5-0.5B 生成回复，按句送讯飞 TTS 播放。空闲时由 Qwen2.5-7B 按需执行 Dream 记忆整理，唤醒时优先处理语音。
- **运动**由 Nanobot 或 RViz2 提交请求，Task Manager 管理任务和控制权，Robot Gateway 通过 ROS 2 接口与 C30D 驱动交互。STM32F407 负责四轮速度闭环，心跳、速度超时和停车确认由底盘链路执行。
- **定位**使用轮式里程计的 `vx`、`vy` 和独立 IMU 的 `gz`。K1 对陀螺仪做动态零偏补偿，EKF 发布 `odom → base_link`。建图时由 SLAM Toolbox 发布 `map → odom`，定位时由 AMCL 发布。
- **雷达**由思岚 C1 发布 `/scan_filtered`，在驱动内剔除车体和车尾喇叭回波。RViz2 显示实际 30 × 25 cm 车身及尾部喇叭，Nav2 碰撞计算采用 50 × 45 cm 规划轮廓。

## 启动和查看

软件运行及地图保存均在 K1。电脑端可以用 WSL Ubuntu 22.04 的 ROS 2 Humble / RViz2 连接板端。下面的命令适用于已配置设备、模型和依赖的 K1。

每个 ROS 2 终端先加载环境：

```bash
cd ~/robot_project
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
```

按需在独立终端手动启动：

| 功能 | 命令 |
| --- | --- |
| 底盘驱动和 EKF | `ros2 launch c30d_base c30d_ekf.launch.py` |
| 思岚 C1 | `ros2 launch c1_lidar c1_lidar.launch.py port:=<C1串口设备路径>` |
| Task Manager 和 Robot Gateway | `python3 apps/robot_control/main.py` |
| 手柄 | `ros2 launch c30d_teleop joy_drive.launch.py` |
| 地图管理 | `python3 apps/robot_control/map_manager.py` |
| 地图管理网页 | `ros2 run c1_lidar scan_viewer` |

用实际 C1 串口路径替换占位值。地图管理网页打开 `http://<K1的IP>:8765/mapping`。选择建图时先停稳，地图管理程序确认轮式里程计和 EKF 归零后启动空白地图。建好后命名保存，再切换到导航模式。RViz2 用 `map` 作固定坐标系，查看 `/map` 和 `/scan_filtered`。需要手工指定初始位姿时使用 `/k1_navigation/initialpose`，导航联调目标发到 `/k1_navigation/goal_pose`。

语音助手在 K1 上单独手动启动：

```bash
cd ~/robot_project/apps/voice_assistant
./nanobot_runtime/run.sh --wake hardware --oled \
  --speaker alsa_output.usb-GeneralPlus_USB_Audio_Device-00.analog-stereo
```

启动时加 `--continuous` 可开启连续对话，也可运行中说「开启连续对话」。环境准备和语音测试见 [Nanobot 运行说明](apps/voice_assistant/nanobot_runtime/README.md)。

## 验收与当前边界

- 已做板上或实车验证的项目包括硬件唤醒与 OLED 联动、语音底盘查询和停车、语音分段移动、手柄使能与刹车、轮式里程计清零、EKF 动态零偏补偿，以及手柄绕圈建图。存档中的一轮建图约行驶 5.83 m，返回停车后相对起点相差约 7.2 cm 和 0.94°，含人工停车偏差。自动回环是否触发仍待验证。
- 保存地图后原地切换可尝试自动定位。挪车实测中自动加载了新地图，全局定位未收敛，手工给定位置和朝向后，雷达点与墙面重新对齐。
- Nav2 已接入规划和低速实车联调。稳定绕障和到点仍待验收。最近的静止排查发现，两张代价地图的扫描观测源高度上限读回为 0 m，低于 C1 约 0.115 m 的安装高度。纸箱完整时序和修正后的绕行效果有待复测。
- 网关继续保留速度流 220 ms、雷达数据 350 ms 的停车保护。语义地图和语音地点导航暂未接入。

## 目录

| 路径 | 内容 |
| --- | --- |
| [apps/voice_assistant](apps/voice_assistant/) | 唤醒、录音、语音识别、Nanobot、合成和播报 |
| [apps/oled_status](apps/oled_status/) | K1 OLED 状态面板与语音动画 |
| [apps/robot_control](apps/robot_control/) | 任务管理、网关、雷达保护、地图管理和导航协同 |
| [ros2_ws/src](ros2_ws/src/) | C30D 底盘驱动、EKF、手柄、C1、SLAM 和导航配置 |
| [docs](docs/) | [系统架构](docs/01_system_architecture.md)与[接口设计和实测记录](docs/02_robot_interfaces.md) |

这份电脑端副本包含 K1 同步时的源码和配置。运行模型、讯飞密钥、地图文件和构建产物由 K1 单独管理。
