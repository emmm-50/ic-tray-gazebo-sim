# IC Tray 搬运机器人仿真

固定工位的 ROS 2 / Gazebo 演示：四轴 PRRR 机械臂从静态取料台取起预置托盘，转运到货架上层单槽，释放并退臂。工程使用 ROS 2 Jazzy、Gazebo Harmonic、`ros2_control` 和解析逆运动学；不依赖 MoveIt。

仓库还包含[移动工位仿真](mobile_workcell/README.zh-CN.md)。

## 固定工位：单槽取放演示

![Gazebo 中的机械臂、取料台和货架](docs/images/gazebo-transfer.png)

### 范围和模型

- `prrr_arm_description/` 是 SolidWorks 总装导出的 URDF 与五组合并网格。升降轴行程 0–0.3 m，三条旋转轴为 continuous；平面两段臂长 0.25、0.20 m。模型的质量、惯量和占位零件存在限制，见[模型说明](prrr_arm_description/README.zh-CN.md)。
- `ic_tray_sim/` 在启动时生成含控制插件和教学驱动参数的模型副本，不改源 URDF。驱动力和速度不是设备额定值，不能用于实机。
- 工位和托盘由基本几何体构建：托盘 0.3226 × 0.136 × 0.00635 m、0.25 kg；取料台顶面高 0.4 m；货架上层高 0.505 m。参数可在 `ic_tray_sim/config/task.yaml` 修改。
- 吸附由 Gazebo DetachableJoint 固定连接近似，不模拟真空压力或密封，也不检查抓取距离。固定工位演示在预置位置完成一次取放。

## 车载分站：布局与静态场景预览

取料台和货架分设两端，中间固定岛隔开直线路径。下图展示 A 取盘点、B1/B2 货架停靠位及绕岛参考路线；B1 和 B2 是同一辆车的分次站位。

![车载分站俯视布局，标示 A 取盘点、绕岛路线及 B1、B2 停靠位](artifacts/asset_sourcing/layout/slam/layout.png)

静态预览用小车和机械臂模型展示工位及参考路线。 [场景说明、参数与启动命令](artifacts/asset_sourcing/layout/slam/README.zh-CN.md) · [素材来源与许可](artifacts/asset_sourcing/README.zh-CN.md)

### SLAM 自主导航与取放

移动工位可在 Gazebo 从 A 位取盘，使用 SLAM 导航到 B1 上层第 1–4 槽，按停稳后的定位修正放盘目标。导航支持停车越界重停和前向遇障停车续行。 [运行移动工位](mobile_workcell/README.zh-CN.md#slam-自主导航到-b1-并修正放盘)

准备好依赖后，从仓库根目录运行一键课程演示。 [演示说明](mobile_workcell/README.zh-CN.md#课程演示)

```bash
bash mobile_workcell/run.sh demo
```

安装原生 Jazzy 的 Nav2 依赖后，可让 Nav2 负责工位之间的行驶与遇障重规划，保留原精停和放盘补偿。 [Nav2 演示与依赖](mobile_workcell/README.zh-CN.md#nav2-开阔区导航)

```bash
bash mobile_workcell/run.sh demo --headless --nav2 --target b2-upper5 --target b1-lower3
```

## 项目结构

- `prrr_arm_description/`：机械臂 URDF、网格和模型说明。
- `ic_tray_sim/launch/sim.launch.py`：生成仿真世界并按顺序启动模型、控制器和托盘。
- `ic_tray_sim/ic_tray_sim/`：场景生成、解析运动学和取放动作。
- `ic_tray_sim/config/`：控制器与工位参数。
- `mobile_workcell/` 包含移动仿真、导航和停车修正。
- `slam_fallback/` 包含 SLAM Toolbox 建图和地图保存入口。
- `tools/run_isolated.sh`：激活 Conda 环境并隔离运行路径。
- `docs/implementation.zh-CN.md`：实现、配置示例和故障排查。

## 运行固定工位单槽演示

需要 Linux 图形环境、Miniforge/Conda 和下载依赖的网络。以下从仓库根目录运行；默认 Miniforge 在 `~/miniforge3`。`environment.yml` 使用 RoboStack Jazzy 和 conda-forge，依赖未锁定，后续解析的包版本可能与验收环境不同。

```bash
git clone https://github.com/emmm-50/ic-tray-gazebo-sim.git
cd ic-tray-gazebo-sim
CONDA_ROOT="$HOME/miniforge3"
CONDA_PKGS_DIRS="$PWD/.conda/pkgs" CONDA_CHANNEL_PRIORITY=strict \
  "$CONDA_ROOT/bin/conda" env create --prefix "$CONDA_ROOT/envs/ic_tray_jazzy" --file environment.yml
bash tools/run_isolated.sh colcon --log-base log/conda build \
  --base-paths prrr_arm_description ic_tray_sim --build-base build/conda --install-base install/conda
bash tools/run_isolated.sh ros2 launch ic_tray_sim sim.launch.py
```

保持启动终端运行，等待机械臂、控制器和托盘生成完成。在另一个终端进入仓库根目录，执行一次：

```bash
bash tools/run_isolated.sh ros2 run ic_tray_sim pick_place
```

成功时动作终端会输出 `Transfer complete: trajectory actions and suction transitions confirmed`。这表示轨迹动作和吸附状态转换已确认，仍需观察托盘是否落在预期位置并得到支撑。

无界面启动可在 launch 命令末尾追加 `gui:=false`。修改源码或默认配置后重新构建；使用普通构建，不使用 `--symlink-install`。用 Ctrl+C 停止启动终端。**再次完整演示前应停止旧世界并重启**，以恢复托盘和吸附初态，不要在同一世界中直接重跑已完成的取放。

Miniforge 或环境安装在其他位置时，可分别设置 `IC_TRAY_CONDA_ROOT` 和 `IC_TRAY_ENV_PREFIX`；例如：

```bash
export IC_TRAY_CONDA_ROOT="$HOME/other-miniforge"
export IC_TRAY_ENV_PREFIX="$HOME/my-envs/ic_tray_jazzy"
```

创建环境时也使用相应的 Conda 路径和 prefix。运行入口隔离系统 ROS 路径，使用 ROS domain 73 和独立 Gazebo partition，日志写入项目的 `log/conda/`。使用说明、参数示例和代码入口见[实现与使用](docs/implementation.zh-CN.md)。

## 修改配置与排查

默认工位配置为 `ic_tray_sim/config/task.yaml`，单位为米、弧度和千克。若使用自定义配置，应将**同一个配置文件的绝对路径**分别传给 launch 的 `task_config` 参数和 `pick_place` 的 ROS 参数，否则场景和动作目标可能不一致。完整命令及参数含义见[修改配置](docs/implementation.zh-CN.md#修改配置)。修改位置后还需要检查机械臂可达范围和运动过程中的碰撞间距。

- `Trajectory controller unavailable`：检查 launch 终端，确认控制器已启动后再执行动作。
- `Target outside ...`：检查目标坐标、单位和机械臂可达范围。
- `No Gazebo suction state confirmation`：检查托盘是否生成，以及桥接和吸附插件是否正常。
- 查看 `log/conda/` 和两个终端的输出；更多信息见[定位问题](docs/implementation.zh-CN.md#定位问题)。

## A 位固定停靠取盘

车体固定在 A 位，中心为 `(−2.30, −1.20)`，朝向 −X。机械臂安装点为 `(−2.48, −1.20, 0.25)`，传送台面高 0.65 m，托盘中心平面坐标为 `(−2.91, −1.20)`。场景用简化的静态碰撞体表示车体与传送台。吸取点向车体一侧偏离托盘中心 90 mm，以避开上臂与传送台的干涉。托盘吸附后先垂直抬升，再随机械臂收回，结束时保持吸附。

构建后，在第一个终端启动场景。

```bash
bash tools/run_isolated.sh env ROS_DOMAIN_ID=178 GZ_PARTITION=ic_tray_a_pickup GZ_IP=127.0.0.1 \
  ros2 launch ic_tray_sim sim.launch.py gui:=false task_config:="$PWD/ic_tray_sim/config/a_pickup.yaml"
```

等控制器激活、托盘生成后，在第二个终端执行取盘。

```bash
bash tools/run_isolated.sh env ROS_DOMAIN_ID=178 GZ_PARTITION=ic_tray_a_pickup GZ_IP=127.0.0.1 \
  ros2 run ic_tray_sim pick_place --ros-args -p task_config:="$PWD/ic_tray_sim/config/a_pickup.yaml"
```

用 `gui:=true` 显示场景。

## B1 位固定放盘

从仓库根目录运行。此场景将车体固定在 `(1.49, 1.51)`、朝向 +Y，并以 A 位收纳后的相对姿态生成已吸附的完整托盘。货架碰撞体使用项目布局，目标为上层第 3 槽。机械臂先侧向展开，在货架上方对准槽中心线，再插入、下降、释放并退臂收纳。接近路径经过相邻槽上方，验收时相邻槽为空。

```bash
bash tools/run_isolated.sh env ROS_DOMAIN_ID=182 GZ_PARTITION=ic_tray_integration GZ_IP=127.0.0.1 \
  ros2 launch ic_tray_sim sim.launch.py gui:=false task_config:="$PWD/ic_tray_sim/config/b1_place.yaml"
```

待控制器和托盘生成后，在第二个终端、同一目录执行：

```bash
bash tools/run_isolated.sh env ROS_DOMAIN_ID=182 GZ_PARTITION=ic_tray_integration GZ_IP=127.0.0.1 \
  ros2 run ic_tray_sim pick_place --ros-args -p task_config:="$PWD/ic_tray_sim/config/b1_place.yaml"
```

可将上面两条命令中的配置文件同时换为其他槽位配置。车头均朝 +Y：

| 上层槽位 | 配置文件 | 名义车体中心 (m) |
| --- | --- | --- |
| 1 | `b1_slot1.yaml` | (1.17, 1.51) |
| 2 | `b1_slot2.yaml` | (1.33, 1.51) |
| 3 | `b1_place.yaml` | (1.49, 1.51) |
| 4 | `b1_slot4.yaml` | (1.49, 1.54) |

移动场景已在相邻槽摆放全尺寸托盘的条件下分别验证上层第 1–4 槽，记录位姿通过邻盘相交检查。各配置依赖对应停车姿态。上层第 5 槽超出 B1 标称停车位的臂展，移动演示使用 B2 停靠和单独的展开路径避开东侧板。上层第 5 槽和下层第 3 槽的目标选择及复现命令见[移动工位演示](mobile_workcell/README.zh-CN.md#b2-上层第-5-槽和-b1-下层第-3-槽)。

仿真使用固定关节近似吸附，固定放盘场景从携盘状态开始。网格碰撞检查覆盖记录的仿真位姿采样。

## 验证与限制

已在隔离 Conda 环境中完成 GUI 取盘、搬运、释放和退臂，并成功重播。该验证覆盖预置托盘到上层单槽的一次取放，不代表实机精度或长期可靠性。一次性检查代码和详细验收记录不纳入仓库。

原 CAD 有内部重叠，仿真未启用机械臂内部自碰撞；轨迹结果、仿真吸附状态和最终托盘位置各自说明不同事实。不能据此推断真实吸力、密封、结构强度或运行安全。

## 来源、许可与后续方向

机械臂由 SolidWorks 总装导出；`prrr_arm_description/package.xml` 标记为 **Proprietary**，发布或再利用前请核实权利与授权。本仓库未指定统一的开源许可证，不能据此假定其他内容已获开源授权。

工位与托盘使用本项目基本体。传送台几何参考 [Gazebo 官方示例](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/conveyor.sdf)（[Apache 2.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8/LICENSE)）；[OSRF bookshelf](https://github.com/osrf/gazebo_models/blob/master/bookshelf/model.sdf)（[CC BY 3.0](https://github.com/osrf/gazebo_models/blob/master/LICENSE)）仅作尺寸和素材调研，未直接使用。接口参考 [ROS/Gazebo 版本对应](https://gazebosim.org/docs/harmonic/ros_installation/)、[gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) 和 [DetachableJoint](https://gazebosim.org/api/sim/8/detachablejoints.html)。

后续可扩展其余下层槽位及导航场景。现场联调要依据实测模型、安装高度、驱动限值、抓取及安全条件。
