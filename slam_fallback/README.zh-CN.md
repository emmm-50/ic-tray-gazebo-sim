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

## 准备 Nav2

Nav2 演示与在线 SLAM 使用独立入口。本机使用原生 Jazzy 和 Nav2 1.3.14，Gazebo 继续在项目的 Conda 环境中运行。以下命令把所需 Nav2 包解到独立目录，无需系统安装。

```bash
mkdir -p artifacts/native-ros/nav2/{debs,root}
(
  cd artifacts/native-ros/nav2/debs
  nav2_packages=$(apt-get -s install --no-install-recommends \
    ros-jazzy-nav2-controller ros-jazzy-nav2-planner ros-jazzy-nav2-bt-navigator \
    ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-regulated-pure-pursuit-controller \
    ros-jazzy-nav2-lifecycle-manager ros-jazzy-laser-filters \
    | awk '/^Inst/ && $2 !~ /-dev(-compat)?$/ {print $2}')
  apt-get download $nav2_packages
  for deb in *.deb; do dpkg-deb -x "$deb" ../root || exit; done
)
```

可用 `IC_TRAY_NAV2_ROOT` 指定其他解包根目录。`bash slam_fallback/run.sh nav2` 启动激光散点过滤、规划、控制、行为树和生命周期节点，`nav2-python` 在同一原生依赖环境中运行导航客户端。地图和定位由固定工位模式提供。 [完整演示命令](../mobile_workcell/README.zh-CN.md#nav2-开阔区导航)
