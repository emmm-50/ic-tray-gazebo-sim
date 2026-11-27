# 本机 SLAM 备用方案

本阶段验收在线建图和地图保存。仿真与键盘沿用项目 Conda 环境，SLAM 与地图保存器使用独立解包的系统 Jazzy 二进制。测试使用了虚拟终端输入键盘指令。

## 准备依赖

需要本机已有 `/opt/ros/jazzy`、APT 包索引和网络。以下命令从仓库根目录运行，仅下载并解包缺失的运行包，不执行系统安装。APT 解析结果随系统现有包状态变化。依赖存于 Git 忽略的 `artifacts/native-ros`，重启后仍保留。

```bash
mkdir -p artifacts/native-ros/slam/{debs,root}
(
  cd artifacts/native-ros/slam/debs
  apt-get download $(apt-get -s install --no-install-recommends ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server | awk '/^Inst/ && $2 !~ /-dev(-compat)?$/ {print $2}')
  for deb in *.deb; do dpkg-deb -x "$deb" ../root || exit; done
)
```

## 启动

从仓库根目录，在每个终端设置相同的域和 Gazebo 分区：

```bash
export IC_TRAY_MOBILE_ROS_DOMAIN_ID=181
export IC_TRAY_MOBILE_GZ_PARTITION=ic_tray_slam_fallback
```

终端 1：`bash mobile_workcell/run.sh sim`（无界面可追加 `--headless`）。终端 2：`bash slam_fallback/run.sh mapping`。终端 3：`bash mobile_workcell/run.sh keyboard`，按 S 倒车、A/D 转向，空格停车，Q 退出。保持建图运行并缓慢移动扫描环境。测试时通过虚拟终端约每秒输入一次 S，持续倒车约 1 米，地图从 20 × 101 扩展到 42 × 101；也可长按或连续点按，以实际位移为准。

终端 4 保存地图：

```bash
mkdir -p log/slam_fallback/maps
bash slam_fallback/run.sh save "$PWD/log/slam_fallback/maps/workcell"
```

生成 `workcell.pgm` 和 `workcell.yaml`。等待 `/map` 出现后再保存。检查接口：

```bash
bash slam_fallback/run.sh ros topic echo /map nav_msgs/msg/OccupancyGrid --qos-durability transient_local --once --field info
bash slam_fallback/run.sh ros run tf2_ros tf2_echo map laser
```

TF 链为 `map → odom → base_link → laser`。地图质量取决于扫描路径和里程计；仿真雷达为前向 180°。可用 `IC_TRAY_SLAM_ROOT` 指向其他解包根目录。停止所有进程后可删除 `artifacts/native-ros/slam` 清理依赖。

## 已知工位几何辅助采集实扫地图

这是一条与在线 SLAM 分开的采图路线。采图时，已有激光拟合器用粗略 SDF 几何和实时 `/scan` 提供 `workcell → odom`；SLAM Toolbox 将实际扫描按此位姿累积成占据栅格，不再做扫描匹配，也不发布定位 TF。采图依赖已知场地几何；运行期则加载采得的实扫栅格，由 AMCL 和实时激光定位。不要同时启动 `mapping`、普通 `--fixed-map` 或其他 `/map`、`workcell → odom` 发布者。

在每个终端设置同一隔离环境，然后分别启动仿真、仅发布位姿的拟合器和采图器：

```bash
export IC_TRAY_MOBILE_ROS_DOMAIN_ID=232
export IC_TRAY_MOBILE_GZ_PARTITION=ic_tray_survey_232
export IC_TRAY_MOBILE_RUNTIME_DIR="$PWD/log/slam_fallback/survey-runtime"
```

```bash
bash mobile_workcell/run.sh sim --headless
```

```bash
bash slam_fallback/run.sh python mobile_workcell/align_slam.py --fixed-map --pose-only
```

```bash
bash slam_fallback/run.sh survey
```

等待拟合器输出 `workcell_base` 和 `/map` 出现，再沿需要的路线缓慢采集。以下为 A → B1 → A 的单底盘仿真采集命令；分别运行两个导航命令，等待前者结束：

```bash
mkdir -p log/slam_fallback/maps
layout="$PWD/artifacts/asset_sourcing/layout/slam/slam_workcell.sdf"
bash slam_fallback/run.sh python mobile_workcell/navigate.py --sdf "$layout" --static-layout \
  --destination B1 --csv log/slam_fallback/maps/to-b1.csv --output log/slam_fallback/maps/b1.json
bash slam_fallback/run.sh python mobile_workcell/navigate.py --sdf "$layout" --static-layout \
  --destination A --csv log/slam_fallback/maps/to-a.csv --output log/slam_fallback/maps/a.json
bash slam_fallback/run.sh save "$PWD/log/slam_fallback/maps/survey"
```

生成的 `survey.yaml` 和 `survey.pgm` 需一起保存。栅格坐标直接表达在 `workcell` 中：用下方 map_server 以 `map` 帧加载时，该地图对应的 `workcell → map` 标定为零。更换几何、初始条件或采图方式后应重新检查对应关系；不要对普通在线 SLAM 地图套用这个零变换。

样图 `mobile_workcell/nav2/maps/final-map-232.yaml` 和同名 PGM 来自单底盘 A → B1 → A 实测，采用 50 mm 栅格。去返路径中心均落在自由格，占据格与采图所用几何对齐。重新采集时应检查路线覆盖、未知区和障碍位置。

## 准备 Nav2

Nav2 演示与在线 SLAM 使用独立入口。本机使用原生 Jazzy 和 Nav2 1.3.14，Gazebo 继续在项目的 Conda 环境中运行。以下命令把所需 Nav2 包解到独立目录，无需系统安装。

```bash
mkdir -p artifacts/native-ros/nav2/{debs,root}
(
  cd artifacts/native-ros/nav2/debs
  nav2_packages=$(apt-get -s install --no-install-recommends \
    ros-jazzy-nav2-controller ros-jazzy-nav2-planner ros-jazzy-nav2-bt-navigator \
    ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-regulated-pure-pursuit-controller \
    ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-amcl ros-jazzy-laser-filters \
    | awk '/^Inst/ && $2 !~ /-dev(-compat)?$/ {print $2}')
  apt-get download $nav2_packages
  for deb in *.deb; do dpkg-deb -x "$deb" ../root || exit; done
)
```

可用 `IC_TRAY_NAV2_ROOT` 指定其他解包根目录。`bash slam_fallback/run.sh nav2` 启动激光散点过滤、规划、控制、行为树和生命周期节点，`nav2-python` 在同一原生依赖环境中运行导航客户端。地图和定位由固定工位模式提供。 [完整演示命令](../mobile_workcell/README.zh-CN.md#nav2-开阔区导航)

## 保存地图后的 AMCL 定位入口

先使用上面的 `survey` 或 `mapping` 和 `save` 完成覆盖通道和工位的建图，并核对地图与工位坐标系的关系。地图 YAML 中的 origin 描述栅格在 `map` 中的位置。`workcell_map_x/y/yaw` 描述 `map` 原点及朝向在 `workcell` 中的位姿。按 `workcell` 位姿采集的样图使用零变换。使用普通在线 SLAM 地图时，需要另行标定并检查工位的位置和方向误差。

在已启动仿真的同一 ROS 域和 Gazebo 分区下，先停止 `mapping` 和 `align_slam.py`，再分别运行：

```bash
export IC_TRAY_MOBILE_ROS_DOMAIN_ID=180
export IC_TRAY_MOBILE_GZ_PARTITION=ic_tray_mobile_workcell
bash slam_fallback/run.sh localization \
  map:="$PWD/mobile_workcell/nav2/maps/final-map-232.yaml" \
  workcell_map_x:=0 workcell_map_y:=0 workcell_map_yaw:=0
```

另一个终端设置相同环境变量后启动导航：

```bash
bash slam_fallback/run.sh nav2 global_frame:=map
```

定位入口启动 map_server、AMCL 和其生命周期管理器，TF 为 `workcell → map → odom → base_link → laser`。运行时只有 AMCL 发布 `map → odom`；不要同时启动建图器或固定 SDF 配准器。导航的默认 `global_frame` 仍为 `workcell`，原固定地图模式不必修改。AMCL 模式要设为 `map`，使非滚动全局代价地图与静态地图同框；既有导航目标仍以 `workcell` 表示，交由 Nav2 转换。

AMCL 激活后，使用 RViz 的 2D Pose Estimate 或发布 `/initialpose` 提供 `map` 坐标系下的粗略起始位置及非零协方差。以下示例使用上述样图和仿真 A 位附近的近似位姿；其他地图或起点需要替换 x、y、方向四元数及符合实际不确定度的协方差。

```bash
bash slam_fallback/run.sh ros topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: -2.3, y: -1.2, z: 0.0}, orientation: {z: 1.0, w: 0.0}}, covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.0685]}}'
```

等待 `/amcl_pose`、雷达和完整 TF 可用。从 A 位出发并在 B1 精停的命令如下。从通道中间出发时加 `--from-open-space`，跳过 A 位倒车段。

```bash
mkdir -p log/slam_fallback/amcl
bash slam_fallback/run.sh nav2-python mobile_workcell/navigate.py --nav2 --scan-docking \
  --sdf artifacts/asset_sourcing/layout/slam/slam_workcell.sdf --destination B1 \
  --csv log/slam_fallback/amcl/to-b1.csv --output log/slam_fallback/amcl/b1.json
```

`--scan-docking` 在 Nav2 到达等待区并停稳后，用同一时刻的 AMCL 位姿作初值，将实时激光扫描拟合到已知工位几何。周界墙取朝室内的长面，避免墙厚造成位置歧义。近站控制和停车 JSON 都使用拟合后外推到最新里程计时刻的 `workcell` 位姿。拟合暂时不可用时底盘保持停车，等待有效扫描。A 位窄通道倒车也使用这套局部位姿。Nav2 站间路径仍由实扫栅格、AMCL 和实时激光障碍层负责。工位、取料台和货架几何或坐标发生变化时，需要重新验证拟合和停靠精度。Gazebo 位姿仅用于独立验收。

已用这份样图在 Gazebo 验证两处开放区起点到 B1 和 B2、A 位到 B1 通道增加箱体，以及 B1 返回 A 窄通道。四次初始定位各带约 0.1 m 平移和 0.07–0.08 rad 航向偏差。最终停车的二维真值误差分别约为 2.22、2.61、0.37 和 1.85 mm，各次停车均满足对应工位容差。站间定位误差中位数约 6–10 cm，近站精度取决于工位激光几何和拟合质量。
