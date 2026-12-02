# 从干净系统启动双臂工作站

先在 PC 上构建模型与运动学插件，用模拟器确认 RViz 能规划轨迹。连接实物时，两条 CAN 总线接在 S600 上，PC 经局域网 SSH 收取反馈和发送轨迹。以下命令使用 Bash。

| 主机 | 已验证的环境 | 职责 |
| --- | --- | --- |
| PC | Ubuntu 22.04、amd64、ROS 2 Humble、Python 3.10 | RViz、MoveIt、Pinocchio 和操作面板 |
| S600 | RDK OS 5.1 / Ubuntu 24.04、arm64、Python 3.12 | PEAK PCAN-USB Pro FD、SocketCAN 和本地 100 Hz 控制 |

## 1. 在 PC 安装依赖

在 Ubuntu 22.04 配置 ROS 2 Humble 的 APT 软件源。如从裸系统开始，先完成官方指南中的语言环境与软件源配置。[ROS 2 Humble 的 Ubuntu 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt update
sudo apt install git build-essential cmake rsync openssh-client \
  python3-colcon-common-extensions python3-rosdep python3-dev \
  python3-numpy python3-scipy python3-yaml python3-pyqt5 python3-paramiko \
  libeigen3-dev libboost-all-dev libassimp-dev liboctomap-dev \
  ros-humble-desktop ros-humble-moveit ros-humble-urdfdom

git clone https://github.com/SENSIA814/Dual-arm-Robotics.git
cd Dual-arm-Robotics
source /opt/ros/humble/setup.bash
```

下文的 PC 命令均从这个仓库根目录执行。首次使用时，校验仓库随附的模型分卷并解包。它们包含两套模型原有的 195 个视觉和碰撞网格，解包后即位于模型描述引用的路径。此步需要 `tar` 和 `xz-utils`。

```bash
(
  set -eo pipefail
  (cd assets/model-meshes && sha256sum --check --quiet SHA256SUMS)
  cat assets/model-meshes/models.tar.xz.part-* | tar -xJf -
)
```

用 rosdep 补齐两个 PC 工作区的依赖。默认双臂预设使用 RViz 与实体夹爪，跳过可选的 ZED 相机、Gazebo，以及下一步单独准备的 Pinocchio。

```bash
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update --rosdistro humble
rosdep install --from-paths openarm_live_pc/src openarm_motion_pc/src \
  --ignore-src --rosdistro humble --skip-keys "pinocchio zed_description ros_gz" -y
```

将 Pinocchio、coal 和 eigenpy 下载并解包到构建脚本使用的本地前缀。已验证的三个上游版本分别是 4.1.0、3.0.3 和 3.13.0。APT 从同一个 Humble 软件源选择当前可用的配套版本。

```bash
(
  set -e
  vendor_dir="$PWD/openarm_live_pc/vendor_ros"
  download_dir="$(mktemp -d)"
  trap 'rm -rf -- "$download_dir"' EXIT
  mkdir -p "$vendor_dir"
  cd "$download_dir"
  apt download ros-humble-pinocchio ros-humble-coal ros-humble-eigenpy
  for package in ./*.deb; do
    dpkg-deb -f "$package" Package Version
    dpkg-deb -x "$package" "$vendor_dir"
  done
)
```

## 2. 构建并用模拟器检查

先构建模型，再编译依赖模型环境的 C++ 插件。生成的配置、URDF 和远端执行包保存在 `openarm_motion_pc/log/`。

```bash
bash openarm_live_pc/build.sh
bash openarm_motion_pc/build.sh
source openarm_motion_pc/environment.sh
/usr/bin/python3 -c 'import pinocchio; print(pinocchio.__version__)'
/usr/bin/python3 -m openarm_motion_pc.prepare
/usr/bin/python3 -m unittest discover -s tests -p 'test_openarm_*.py'
bash ./启动机械臂Pinocchio规划.sh --simulate
```

看到面板显示“模拟器”和 `16/16` 后，在 RViz 的 **MotionPlanning** 中选择左臂或右臂，拖动末端标记，点击 **Plan**。RViz 会播放候选轨迹。模拟会话可独立于 S600 运行。按 `Ctrl+C` 结束该会话，再切换到真机。

## 3. 准备 S600 和两条 CAN 总线

将两条总线接到同一个 PEAK PCAN-USB Pro FD。项目按适配器物理通道号识别左右，通道 0 是右臂、通道 1 是左臂。每侧 ID 1–7 对应七个关节，ID 8 对应夹爪。S600 上的轨迹执行包使用系统 Python 和 Linux SocketCAN。以下操作在 **S600 终端**执行。

```bash
sudo apt update
sudo apt install openssh-server python3 iproute2 usbutils rsync g++ util-linux
sudo systemctl enable --now ssh
mkdir -p "$HOME/openarm_s600"
lsusb -d 0c72:0011
ip -details link show type can
```

`$HOME/openarm_s600` 应由 SSH 登录用户可写，驱动在此创建互斥锁。预期看到 PEAK 设备和两个 CAN 接口。驱动根据 `peak_usb`、同一 USB 设备和两个通道的 `dev_id` 校验身份。总线使用 CAN FD，仲裁速率为 1 Mbit/s，数据速率为 5 Mbit/s。

接口在重启后可能处于 DOWN。启动程序此时会用 `sudo -n ip link set` 设置接口速率并启用接口。让 S600 管理员为 SSH 用户授权这两个具体接口的初始化命令，或由管理员在启动会话前配好接口。以下以 `sunrise`、`can0`、`can1`、`/usr/sbin/ip` 为例，先用 `command -v ip` 和上面的接口列表核对，再用 `sudo visudo -f /etc/sudoers.d/dual-arm-can` 写入。

```sudoers
sunrise ALL=(root) NOPASSWD: /usr/sbin/ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on, /usr/sbin/ip link set can0 up, /usr/sbin/ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on, /usr/sbin/ip link set can1 up
```

## 4. 在 PC 建立 SSH 会话

默认目标是 `sunrise@192.168.1.135`。第一次连接时，和 S600 现场提供的 SSH 主机指纹核对后再接受提示。

```bash
ssh sunrise@192.168.1.135 true
robot_sock=/tmp/openarm_s600_ssh_control
ssh -o ControlMaster=auto -S "$robot_sock" -o ControlPersist=3600 \
  -o StrictHostKeyChecking=yes -fN sunrise@192.168.1.135
ssh -S "$robot_sock" -O check sunrise@192.168.1.135
ssh -S "$robot_sock" -o BatchMode=yes sunrise@192.168.1.135 'test -w "$HOME/openarm_s600"'
```

`Master running` 表示 SSH 会话可复用，最后一条命令退出码为 0 表示远端目录可写。现场也可使用已配置好免交互认证的 SSH 密钥。仓库中的默认目标和套接字路径需要与实际连接一致。

## 5. 验证 16 个电机，再打开 RViz

在 **PC 终端**运行下面的命令，复制独立连接探针所需源码并在 S600 本机编译。此探针与运动面板共用驱动锁，先结束已打开的实机控制或标定会话。

```bash
rsync -aR -e "ssh -S $robot_sock" \
  openarm_s600/check_connection.sh openarm_s600/configure_can.py \
  openarm_s600/build_native.sh openarm_s600/connection_probe.cpp \
  openarm_s600/act_robot/src/openarm_can \
  sunrise@192.168.1.135:./
ssh -S "$robot_sock" sunrise@192.168.1.135 'cd ~/openarm_s600 && bash build_native.sh'
bash ./检查机械臂连接.sh --batch
```

正常输出是两条总线各收到 `8/8` 个电机的新反馈，同时列出状态和角度。只看到部分电机时，从最先无反馈的关节检查线束与供电。需要调整接线时先断电。

```bash
bash ./启动机械臂Pinocchio规划.sh
```

启动程序经 SSH 部署执行包，面板从 `DISABLED` 开始。确认反馈持续为 `16/16` 后，在 RViz 拖动末端并点击 **Plan**，先查看轨迹。现场支撑好双臂、确认活动范围后，由操作者在控制面板点击“使能并保持当前位置”，等待 `HOLD`，再在 RViz 点击 **Execute**。关闭 RViz 或中断启动终端会结束本次会话。
