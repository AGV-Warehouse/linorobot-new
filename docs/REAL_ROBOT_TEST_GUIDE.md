# 真机联调与模块化架构指南（`linorobot-new` · Real-Robot Test & Fail Kit）

本文档面向直接在 Jetson 真机上做 **Test & Fail** 调试的工程师：清晰列出 **Core 内核 vs 独立模块化 ROS 2 包**、关键接口合同、常见修改点（调参速查），以及从开机自检到车队调度的完整实操命令。

---

## 一、模块化包结构（Core 内核 vs 独立功能包）

```text
linorobot-new/
├── firmware/ & linorobot2_base/      [Core] Nucleo/Teensy 底层驱动、轮式里程计 (/odom/unfiltered)
├── linorobot2_bringup/               [Core] 激光雷达滤波(/scan)、IMU、EKF(/odom)、开机自启 agv-start.sh
│   └── launch/camera.launch.py       [Mod ] D435i YOLOX-s 检测（可选感知包，不碰 /cmd_vel）
├── linorobot2_navigation/            [Core] Nav2 配置、AMCL 定位、object_boxes (/map_nav)、已存地图 maps/
├── vda5050_core/                     [Core] VDA 5050 2.0.0 C++ 协议数据结构与校验库
│
├── linorobot2_fleet_bridge/          [SAFE_FLEET]    MQTT/TLS 接入 Fleetserver + safety_state 运动门禁
├── linorobot2_direct_control/        [UNSAFE_DIRECT] 单机直连网页控制台模式守护 (mode_guard + rosbridge)
├── linorobot2_mapping/               [UNSAFE_DIRECT] SLAM + Frontier 自动扫图 + 一键保存地图
├── linorobot2_bench_inputs/          [UNSAFE_BENCH]  仅限架空台架假电源/假急停注入（需确认参数）
└── tools/robot_preflight.py          [Tool]          一键只读真机体检（设备/systemd/9090端口/互斥检查）
```

> 安全隔离铁律：**同一时间只能有一个 `/cmd_vel` 所有者和一个 `map -> odom` TF 所有者**。`linorobot2_direct_control`、`linorobot2_mapping` 和 `linorobot2_fleet_bridge` 之间均通过 `/agv/control_mode` 互斥。

---

## 二、标准接口合同（Topics / Services / Actions）

| 方向 | 接口名称 | 类型 | 所属模块 | 说明 |
|---|---|---|---|---|
| Robot → UI/Nav | `/scan` | `sensor_msgs/LaserScan` | `linorobot2_bringup` | 滤除尾部电池遮挡后的 360° 激光 |
| Robot → Nav/Bridge | `/odom` | `nav_msgs/Odometry` | `linorobot2_bringup` (EKF) | 必须鲜活，否则 Nav2/Bridge 拒动 |
| SLAM/Map → UI | `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` / `map_server` | 原始栅格地图（米制 origin） |
| Object → Nav2 | `/map_nav` | `nav_msgs/OccupancyGrid` | `object_boxes.py` | 仅 `navigation.launch.py` 发布；`slam`/`mapping` 已自动改回 `/map` |
| Pose → UI | `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | `slam_toolbox` | 建图阶段小车实时位姿 |
| Pose → UI/Bridge | `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `amcl` | 定图导航阶段小车实时位姿 |
| UI → Direct/Explore | `/cmd_vel` | `geometry_msgs/Twist` | 底盘控制输入 | 直连手操按 10 Hz 发送，固件 200 ms 看门狗兜底 |
| UI ↔ Explore | `/agv/explore/enable` / `status` | `std_msgs/Bool` / JSON `String` | `linorobot2_mapping` | 启动/暂停自动扫图，默认暂停态启动 |
| UI ↔ MapSaver | `/agv/save_map/request` / `result` | `std_msgs/String` / JSON `String` | `linorobot2_mapping` | 将 SLAM 地图保存为 `.yaml + .pgm` |
| Safety → Bridge | `/battery_state`, `/fleet/safety_state` | `BatteryState`, `Bool/JSON` | 硬件驱动（或台架工具） | **缺失或超时时 `fleet_bridge` 严格锁死底盘** |
| Guard → All | `/agv/control_mode` | `std_msgs/String` (JSON) | `direct_control` / `mapping` | `TRANSIENT_LOCAL` 模式声明 |

---

## 三、常见调试与修改入口速查（Where to Edit）

- **底盘直连点动速度 & 看门狗**：`agvapp/src/pages/direct/direct-app.js`（`JOG_LINEAR = 0.1`、`JOG_ANGULAR = 0.3`）；`agvapp/src/pages/direct/bridge.js`（`JOG_PUBLISH_INTERVAL_MS = 100`）。
- **Nav2 车体包络与导航速度上限**：
  - 正常导航 / 车队：`linorobot2_navigation/config/navigation.yaml`（`footprint: "[[0.275, 0.275], ...]"`、`inflation_radius: 0.40`）与 `linorobot2_fleet_bridge/config/fleet_navigation.yaml`。
  - 自动扫图限速：`linorobot2_mapping/launch/mapping.launch.py`（`FollowPath.max_vel_x` 当前压在 `0.15 m/s`）。
- **轮距 / 转向比例标定**：`linorobot2_base` / `firmware` 见 `TESTING.md §19`（有效轮距 `0.3963 m`）。
- **SLAM 分辨率与扫描门限**：`linorobot2_navigation/config/slam.yaml`（默认 `0.025`，`mapping.launch.py` 支持启动传 `resolution:=0.05` 适配大厂房并控制在 800 万栅格导入上限内）。
- **自动探索边界距离与超时**：`linorobot2_mapping/linorobot2_mapping/frontier_explorer.py`（`clearance_m=0.35`、`goal_timeout_s=45.0`、`min_frontier_cells=6`）。
- **激光电池盒遮罩几何**：`linorobot2_bringup/config/box_laser_filter.yaml`。
- **实车车队 MQTT/身高/地图参数**：`linorobot2_fleet_bridge/config/bridge.yaml` 与 `linorobot2_fleet_bridge/launch/fleet.launch.py`。

---

## 四、分阶段 Test & Fail 上机 Runbook

### Stage 0：上电自检（Jetson 上只读运行）

```bash
cd ~/linorobot2_ws/src/linorobot-new
source /opt/ros/jazzy/setup.bash
source ../../install/setup.bash
python3 tools/robot_preflight.py --mode direct   # 或 mapping / fleet
```

> 注意端口冲突：Jetson 开机自启 `agv-bringup.service`（`robot.launch.py`）默认已经占用 **`rosbridge :9090`**！因此启动 `direct_control.launch.py` 或 `mapping.launch.py` 时默认 `start_rosbridge:=false`，**不要重复开第二个 :9090**；只有手工以 `rosbridge:=false` 启动底盘时才传 `start_rosbridge:=true`。

---

### Stage 1：单机直连遥控 & 点图导航（`UNSAFE_DIRECT`）

1. **Jetson**：保持 `agv-bringup` 和 `agv-navigation` 运行，仅启动模式守护（或确认 `:9090` 未开时加 `start_rosbridge:=true`）：
   ```bash
   ros2 launch linorobot2_direct_control direct_control.launch.py
   ```
2. **电脑浏览器开纯 HTTP 网页**（**不要用 `https://` 打开直连页面**，否则浏览器拦截 `ws://`）：
   ```bash
   # 在电脑的 agvapp 目录执行（不依赖任何第三方库）
   python tools/serve_direct.py --robot-ip <ROBOT_IP>
   ```
   用终端输出的 `http://<PC-IP>:8088/direct.html?ros=ws://<ROBOT_IP>:9090` 打开，先测试 **W/A/S/D 点动** 和 **急停**，再点「设定位姿」校准朝向后测「点图导航」。

---

### Stage 2：自动扫图建图 + 导出给车队（`linorobot2_mapping`）

1. **停掉 `agv-navigation`（极其关键！否则 AMCL 和 SLAM 抢发 TF）**：
   ```bash
   sudo systemctl stop agv-navigation
   python3 tools/robot_preflight.py --mode mapping
   ```
2. **启动建图与 Frontier 自动探索（默认暂停，不会自己乱跑）**：
   ```bash
   colcon build --packages-select linorobot2_mapping
   source install/setup.bash
   ros2 launch linorobot2_mapping mapping.launch.py resolution:=0.05
   ```
3. **在电脑浏览器打开 HTTP 版 `direct.html?ros=ws://<ROBOT_IP>:9090`**：
   - 确认右侧状态显示 `定位来源: SLAM (/pose)`；
   - 点击 **「开始自动扫图」**，小车以 ≤`0.15 m/s` 自动遍历未知前沿并实时刷新栅格图（随时可用 **急停** 中断）；
   - 扫完后点 **「保存到小车」**（落盘到 `linorobot2_navigation/maps/<name>.yaml+.pgm`）和 **「下载 ROS 地图」**。
4. 打开车队服务器 `https://<PC-IP>/editor.html` 导入 `.yaml + .png`，画点/路线/工位，填写 `AGV-01`，点 **「导出含车辆的 openTCS JSON」** 或 **「发布草稿到 openTCS」**。

---

### Stage 3 → Stage 4：接入正式车队调度（`SAFE_FLEET`）

1. 先按 `Fleetserver/fleet_integration/certs/ca.crt` 与 `fleet_integration/.env` 中的 `MQTT_AGV01_PASSWORD` 配置 Jetson `bridge.yaml`（参考 `agvapp/docs/WINDOWS_WSL_FLEET_SETUP.md`）。
2. 确保关停 `agv-navigation` 与网页 `direct.html`：
   ```bash
   sudo systemctl stop agv-navigation
   python3 tools/robot_preflight.py --mode fleet
   ros2 launch linorobot2_fleet_bridge fleet.launch.py \
     start_hardware:=false \
     map:=/home/$USER/linorobot2_ws/src/linorobot-new/linorobot2_navigation/maps/site_map_v1.yaml \
     bridge_config:=/path/to/bridge.yaml
   ```
3. **架空测试特例**：若实车尚未接 `/battery_state` 和真实硬件 E-Stop，想先在轮子**悬空架起**状态下联调完整 VDA 5050 下单闭环，才允许在另一终端显式运行：
   ```bash
   ros2 run linorobot2_bench_inputs bench_inputs_publisher --i-confirm-wheels-up-bench-test
   ```

---

## 五、常见 Fail 现象速查表

| 现象 | 直接原因 | 处理方法 |
|---|---|---|
| `rosbridge_websocket` 报 `Address already in use :9090` | `agv-bringup` 已经起了 `:9090` | 默认使用 `start_rosbridge:=false`；不要重复启动 |
| `direct.html` 一直转圈连不上实车 | 用 `https://` 打开触发了混合内容拦截 | 改用 `python tools/serve_direct.py --robot-ip <IP>` 提供的 HTTP 地址 |
| 建图叠影 / 地图乱跳 | 没停 `agv-navigation`（AMCL 抢 `map->odom`） | `sudo systemctl stop agv-navigation` 后重启 `mapping.launch.py` |
| `fleet_bridge` 连上了服务器但订单死活不动 | 缺少 `/battery_state` 或 `/fleet/safety_state` | 接真实电源/急停，或仅限架空台架用 `linorobot2_bench_inputs` |
| `mode_guard` 直接退出码 `2` | 对立模式节点仍在图里 | 停掉 `fleet_bridge` 或 `amcl` 后重进 |
