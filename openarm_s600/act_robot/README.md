# OpenArm V2 双臂：VR 遥控与数据采集

适用于本机 Jetson Orin Nano 8GB、ROS 2 Humble 和 OpenArm V2 双臂。

- 左臂：`can2`；右臂：`can1`；ROS 域：`99`。
- VR 和数据采集环境：`act-recorder`；ACT 推理环境：`act`。
- 当前 VR 使用实验性 DLS IK，模型包含临时肩部参考补偿；真机流畅度和完整工作空间仍需现场验证。

## 1. 启动真机驱动

打开机器人电源，确保双臂固定或有支撑、急停可用，然后运行：

```bash
cd ~/Documents/robot_grasp/act_robot
./start_openarm_real.sh
```

看到双臂驱动、控制器和电机已使能，以及左右关节角度后，继续下一步。驱动在后台运行。启动失败时查看同目录的 `openarm-real-start.log`；如果报告电机故障，先排查故障，不要反复使能。

## 2. 启动 VR 遥控

真机驱动启动后，在同一终端运行：

```bash
conda activate act-recorder
cd ~/Documents/robot_grasp/act_robot/openarm_recorder
./run.sh
```

等待终端显示 **“VR 已启动”**，在 Meta 头显浏览器打开 `https://10.172.1.147:4443`，接受证书提示并进入 VR Mode。IP 变化时，在 Jetson 用 `hostname -I` 查看，并将网址中的 IP 替换为实际地址。

在运行 `run.sh` 的终端输入下列按键并回车：

| 按键 | 功能 |
| --- | --- |
| `e` | 开启真机 VR 遥控。启动后默认关闭，需手动开启。 |
| `x` | 关闭遥控输出，VR 服务继续运行。 |
| `q` | 关闭遥控并退出 VR 服务；真机驱动继续运行。 |

左右手柄的侧面握持键控制对应手臂；食指扳机按下闭合夹爪、松开张开。左手 **X** 复位左臂，右手 **A** 复位右臂；回位时按对应握持键可取消。复位目标是之前保存的姿态，并非确认过的官方零位。

首次操作先空载、小幅测试单臂，确认方向及松手后停止，再测试另一侧。复位时现场观察：模型不会识别桌面、线缆、人或夹持物，异常时使用硬件急停。

## 3. 录制 LeRobot 数据集

`./run.sh` 不带参数只启动 VR，**不录制数据**。录制前先启动相机的 ROS 驱动；本脚本不会自动启动相机。

```bash
conda activate act-recorder
cd ~/Documents/robot_grasp/act_robot/openarm_recorder
./run.sh --list-cameras
```

确认图像话题后，退出前面单独启动的 VR 服务，再运行以下命令，同时启动真机 VR 和录制器：

```bash
./run.sh --real --start-vr \
  --camera front=/camera_front/image_raw \
  --task '双臂抓取物体' \
  --dataset-name grasp_001 \
  --fps 10 --width 640 --height 480
```

把 `/camera_front/image_raw` 换成实际话题；每次新建数据集使用不同的 `--dataset-name`。如果要使用三路相机，可继续添加 `--camera wrist_left=/实际话题` 和 `--camera wrist_right=/实际话题`。`--real --start-vr` 默认使用 DLS IK；如需旧 IK，添加 `--ik-solver original`。

头显进入 VR Mode 后，在录制终端输入按键并回车：

| 按键 | 功能 |
| --- | --- |
| `e` / `x` | 开启 / 关闭遥控。 |
| `r` | 开始录制一段示范。 |
| `s` | 结束并保存当前示范。 |
| `d` | 丢弃当前示范。 |
| `q` | 退出；未保存的示范会丢弃。 |

可以在一次运行中重复 `r`、`s` 录制多段。程序不会续录到已有数据集；采样中断或丢帧时会丢弃当前段。建议先录制几段短示范，核对画面和动作，再正式采集。真实相机与双臂的完整录制链路仍需现场验证。

数据直接保存为 LeRobot v3 格式，无需再次转换：

```text
~/Documents/robot_grasp/act_robot/dataset/数据集名称/
```

每帧包含图像、16 维 `observation.state` 和 16 维 `action`。状态与动作顺序均为：右臂 7 关节、右夹爪、左臂 7 关节、左夹爪；真机动作来自轨迹控制器的位置参考值。相机按消息到达时间取最新帧，并非硬件精确同步。

如果 VR 服务已经单独运行，录制时去掉 `--start-vr`；这时 `q` 只退出录制器，需回到原 VR 终端输入 `x` 或 `q` 关闭遥控。

## 4. 常见问题

- **提示已有 VR 服务或 4443 端口占用**：回到旧 VR 终端输入 `q`，退出后再启动；不要同时启动两套 VR 服务。
- **提示未配置相机视频**：不带参数的 `./run.sh` 只启动 VR 遥控；头显可显示模型，但没有真实相机画面。要录制图像，请先启动相机 ROS 驱动并按第 3 节配置话题。
- **没有相机话题**：先启动相机 ROS 驱动，确认相机节点使用 ROS 域 `99`，再运行 `./run.sh --list-cameras`。
- **无法开始录制**：确认相机、关节状态、控制器目标和手柄数据均已到达；看到数据未就绪提示时继续检查话题。
- **复位没有动作**：松开对应握持键，每次复位一侧，查看 VR 终端的回位提示。
- **电机未使能或报告故障**：查看 `openarm-real-start.log`；确认现场安全和故障原因后再处理，不要绕过检查。

ACT 训练、TensorRT 导出及策略真机部署不属于本录制流程，目前尚未用本机真实采集数据完成端到端验证。
