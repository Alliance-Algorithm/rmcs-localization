# rmcs_localization

基于先验地图的定位节点。输入为 `odom` 坐标系下的 Point-LIO 点云与 `odom -> base_link` TF，持续输出动态 `world -> odom` 变换，用于消除里程计累积漂移。

## 快速开始

### 1. 构建

除 ROS / PCL / Eigen 外只依赖 small_gicp（FetchContent 编译进 `install/lib`，随 `sync-remote` 同步）。

```bash
zsh -lc "build-rmcs --packages-select rmcs_localization"
```

### 2. 检查配置

默认配置文件位于 `config/localization.yaml`，需要重点确认以下参数：

- `map_path`：先验地图 `.pcd` 文件路径，或离线生成的先验地图包目录（含 `map.pcd` 与 `scan_context.bin`，目录模式下启动时直接加载描述子库）
- `frames.world` / `frames.odom` / `frames.base`：默认 `world` / `odom` / `base_link`
- `frontend.*`：前端输入（点云 / 里程计话题、`odom -> base` 位姿来源、重置服务），切换 Point-LIO / ZLIO / 奥丁之眼只改这一段
- `debug.publish_registration_clouds`：是否发布配准调试点云
- `initial_world_to_odom.red` / `initial_world_to_odom.blue`：红蓝方的初始 `world -> odom` 位姿

### 3. 启动节点

```bash
ros2 launch rmcs_localization launch.py
```

节点启动后进入 `WAITING` 状态，**首次定位成功前不发布 `world -> odom` TF**，避免下游导航误以为定位已就绪；进入异常恢复或重置态时自动冻结 TF 输出。

### 4. 触发重定位

两种入口等价，多次触发未被处理时只保留最后一次：

```bash
# FIFO（兼容现有导航端）
echo red > /tmp/rmcs-localization/relocalize/trigger
# ROS 2 Service，mode 忽略大小写与首尾空白
ros2 service call /rmcs_localization/relocalize rmcs_localization/srv/Relocalize "{mode: blue}"
```

服务入队后立即应答（`accepted` / `message`），不等待重定位完成。重定位结果（成功/失败 + 位姿）写入 `/tmp/rmcs-navigation/relocalize/result` 供导航端读取，同时出现在 `~/localization_state` 的 `last_relocalization` 字段。

### 5. 查看输出

- 动态 TF：`world -> odom`
- `/rmcs_localization/localization_pose`（`geometry_msgs/PoseWithCovarianceStamped`）：`world` 系下的 `base` 位姿，与 TF 同频。先验地图模式且位姿可信时填入漂移滤波协方差（ROS 约定 `[x, y, z, rx, ry, rz]`），否则协方差全零
- `/rmcs_localization/localization_state`（`rmcs_localization/msg/LocalizationState`）：健康态、可信标记、TF 冻结标记、代次、节点阶段与最近一次重定位结果。内容变化时立即发布，否则按 `output.state_period` 心跳；QoS 为 reliable + transient_local
- 调试点云（`debug.publish_registration_clouds: true` 时才创建，无订阅者时不序列化）：
  - `/rmcs_localization/origin_pointcloud`：最近一次重定位裁剪出的局部地图
  - `/rmcs_localization/mapped_pointcloud`：最近一次被接受的输入点云映射到 `world` 系的结果

## 架构

```
              /cloud_registered_undistort        odom -> base_link (TF)
                         │                                │
                    ScanWindow ──────────────┬────────────┘
                         │                   │
         ┌───────────────┴───────┐           │
         ▼                       ▼           ▼
    Relocalizer               Tracker ──► DriftFilter
  (yaw 粗搜 + 精配准)      (配准 + 质量门控)  (卡尔曼 + 卡方门控)
         │                       │           │
         └─────────── world -> odom ◄────────┘
                         │
                 TransformSmoother ──► TF world -> odom
```

```
src/
├── app/             ROS 2 接线与调度层，唯一依赖 rclcpp 的目录
├── common/          零 ROS 依赖公共类型与 SE(3) 李群工具
├── odometry/        前端（Point-LIO）输入：点云窗口、发散与断流检测
├── registration/    点云配准、Hessian 谱分析、分级验收与 Scan Context
├── localization/    先验地图模式：重定位、跟踪、漂移滤波、5 态健康机
├── mapping/         无图模式：关键帧位姿图、回环与一致性校验
├── fusion/          可选多源融合插件（UWB 位置观测）
├── tools/           离线地图工具（clean_map_bundle 动态残影清理、build_pcd_map_bundle 先验地图包生成）
├── output/          world -> odom 限速平滑输出
└── util/            ROS 参数、日志、FIFO 服务等工具
test/                基于 rmcs_localization_core 静态库的 GTest 单元测试
```

| 文件 | 职责 |
|---|---|
| `app/main.cc` | 入口：init / spin / shutdown |
| `app/localization_node.{hh,cc}` | 状态机调度与唯一状态提交边界；配准在工作线程中执行，不阻塞 TF 输出 |
| `app/config.{hh,cc}` | 集中读取 ROS 参数，转成各算法模块的纯 C++ Config |
| `app/frontend_adapter.{hh,cc}` | 前端适配：订阅点云 / 里程计，点云转到 `odom` 系，`odom -> base` 位姿来自 TF 或里程计插值，前端重置后隔离旧数据 |
| `app/reset_coordinator.{hh,cc}` | 前端重置：`std_srvs/Trigger` 请求、超时重试、按代次丢弃过期应答 |
| `app/publisher.{hh,cc}` | 输出：TF、`~/localization_pose`、`~/localization_state`、调试点云、FIFO 结果回传 |
| `app/trigger_service.{hh,cc}` | 重定位触发：FIFO + `~/relocalize` 服务，写入同一个原子请求槽 |
| `common/lie.hh` | SE(3) 的 exp / log / 伴随矩阵，漂移滤波与位姿图共用 |
| `common/rejection.hh` | 跟踪拒绝原因：弱观测（WEAK）与冲突观测（CONFLICT） |
| `odometry/scan_window.hh` | 按时间戳缓存最近的 `odom` 系点云帧并合并 |
| `odometry/divergence_monitor.hh` | Point-LIO 发散检测：里程计速度超过底盘能力即判为发散 |
| `registration/registration.{hh,cc}` | 配准引擎：体素 + 离群点预处理，small_gicp ICP/GICP/VGICP |
| `registration/scan_context.{hh,cc}` | Scan Context 描述子的生成与带旋转的比较 |
| `localization/prior_map.hh` | 加载先验 PCD，按半径裁剪局部地图 |
| `localization/relocalizer.{hh,cc}` | 局部重定位：绕机器人位置做 yaw 粗搜后精配准；也为全局重定位的候选做精配准验收 |
| `localization/global_relocalizer.{hh,cc}` | 全局重定位：启动时由先验地图按网格生成描述子库，检索候选位置与 yaw 后逐个精配准 |
| `localization/tracker.{hh,cc}` | 持续跟踪：以当前估计为初值配准整张地图，并做质量门控 |
| `localization/drift_filter.hh` | 漂移滤波：估计 `world -> odom` 及其协方差，融合配准观测 |
| `mapping/keyframe_graph.{hh,cc}` | 无图模式：关键帧管理、Scan Context 回环检测 + GICP 验证、稀疏 Gauss-Newton 位姿图优化 |
| `output/transform_smoother.hh` | 限速逼近目标位姿，避免 TF 跳变 |

## 状态机

`use_prior_map` 决定走先验地图模式还是无图模式，两种模式共用 `WAITING` 与 `RESETTING`。

- `WAITING`：等待开局触发。

先验地图模式（`use_prior_map: true`）：

- `RELOCALIZING`：清空点云窗口，收集 `relocalization.collect_duration` 秒后执行全局重定位。成功后重置漂移滤波，输出直接跳变到新结果并进入 `TRACKING`；失败时若之前已定位过则回到 `TRACKING`，否则回到 `WAITING`。
- `TRACKING`：每 `tracking.period` 秒取最近 `tracking.window_duration` 秒的点云做一次跟踪。连续出现 `tracking.max_failures` 次冲突观测后，以当前估计为初值进入恢复重定位（`mode=recovery`）。期间可随时重新触发 red/blue 重定位。

- `RESETTING`：跟踪中检测到 Point-LIO 发散，或恢复重定位连续失败 `relocalization.max_recovery_failures` 次后进入。调用 `frontend.reset_service` 让前端以当前位置为原点重新初始化（`frontend.reset_timeout` 内无应答则重试），丢弃旧 `odom` 系下的点云与 TF，输出先用最后可信位姿近似。`frontend.reset_service` 为空时跳过重置，直接在当前 `odom` 系下全局重定位。
- `GLOBAL_RELOCALIZING`：在新的 `odom` 系下收集点云后做全局重定位，只检索最后可信位置 `global_relocalization.hint_radius` 范围内的描述子（排除场地对称一侧），对前 `candidates` 个候选逐个精配准，取通过验收且 fitness 最优者。失败则换一批新点云重试，期间可随时触发 red/blue 重定位。

无图模式（`use_prior_map: false`）：

- `MAPPING`：以开局 red/blue 的初始位姿定义 `world`。机器人每走过 `loop_closure.keyframe.distance` 或转过 `keyframe.angle` 就新建关键帧（重力对齐、以 `base_link` 为原点）。新关键帧在当前估计位置 `search_radius` 内、且相隔至少 `min_index_gap` 帧的历史关键帧中按 Scan Context 检索，GICP 验证通过即加入回环边，并对整张位姿图做 Gauss-Newton 优化，`world -> odom` 随之修正。回环边带 DCS 鲁棒核：χ² 按回环噪声叠加两端之间里程计链的累积协方差计算，超过 `dcs_threshold` 后权重下降，误检的回环无法把图拉歪。检测到 Point-LIO 发散时进入 `RESETTING`。
- `LOOP_RELOCALIZING`：Point-LIO 重置后，在最后可信位置 `relocalization_radius` 内的历史关键帧中找回环，把新 `odom` 系接回原有位姿图。连续 `relocalization_attempts` 次找不到回环时，以最后可信位姿近似接续（只加一条弱约束 `bridge_sigma`），之后回到走过的地方再由回环修正。

重定位、跟踪和建图的配准都在工作线程中执行，状态机只轮询结果，配准期间 `world -> odom` 照常按 `output.period` 发布。

## 跟踪门控

被拒绝的观测分为两类：

- 弱观测（WEAK）：只说明此刻信息不足，继续沿用里程计，不计入失败次数。
  - `tracking.min_points`：预处理后点数过少
  - 所有方向的观测标准差都超过 `filter.max_observation_sigma`
- 冲突观测（CONFLICT）：与当前估计矛盾，计入失败次数。
  - `tracking.min_inlier_ratio`：内点数 / 预处理后的点数
  - `tracking.max_fitness`：内点均方距离上限
  - 可观子空间内的马氏距离超过 `filter.chi2_thresholds` 中对应自由度的门限

## 漂移滤波

Point-LIO 短时间内很准，误差体现为 `world -> odom` 的缓慢漂移，因此只估计这一个变换。

- 状态：`world -> odom` 与 6×6 协方差，定义在右乘扰动上，顺序 `[rx, ry, rz, tx, ty, tz]`，与配准 Hessian 一致。
- 预测：变换不变，协方差按两次跟踪间机器人走过的距离和转过的角度增长（`filter.drift`），静止时不增长。每个跟踪周期都会预测，与观测是否被接受无关。噪声定义在机器人处，经伴随矩阵映射到 `odom` 原点。
- 观测信息矩阵：配准 Hessian 除以本次配准每自由度的残差方差（配得越好权重越高），再按 `tracking.effective_points` 个独立点折算（抵消点间相关性导致的过度自信）。
- 更新：对信息矩阵做特征分解，只在标准差不超过 `filter.max_observation_sigma` 的方向上更新。贴墙、走廊等场景只丢弃弱方向，其余方向照常修正。
- 门控：可观子空间内的马氏距离与对应自由度的卡方分位点比较。长时间没有观测、协方差变大后，允许的修正量自然放宽。
- 融合结果由 `TransformSmoother` 按 `output.max_translation_rate` / `output.max_rotation_rate` 限速逼近。

## 离线地图工具

包内自带两个零 ROS 依赖的离线工具（移植自 `z-localization`，兼容其 `keyframes.txt` + `clouds/*.pcd` 关键帧包格式）：

```bash
# 0. 无图模式建图时导出关键帧地图包（供 clean_map_bundle 使用；map_voxel < 0 跳过生成未清理的 map.pcd）
ros2 service call /rmcs_localization/save_map_bundle rmcs_localization/srv/SaveMapBundle \
  "{directory: '/path/to/raw_bundle', map_voxel: 0.15}"

# 1. 自动清理关键帧地图包中的动态残影（基于 FreeDOM 射线自由空间可见性）
ros2 run rmcs_localization clean_map_bundle \
  --in /path/to/raw_bundle \
  --out /path/to/clean_bundle \
  --lidar-origin 0 0 0 --voxel-resolution 0.2 --free-observations 3 --map-voxel 0.15

# 2. 由精修后的 .pcd 生成先验地图包（map.pcd + 预计算 Scan Context 描述子 scan_context.bin）
# 推荐使用主机一键脚本（自动从 config/localization.yaml 同步 Scan Context 参数）：
build-map-bundle /path/to/refined.pcd

# 或直接调用底层工具：
ros2 run rmcs_localization build_pcd_map_bundle \
  --input /path/to/refined.pcd \
  --out-bundle /path/to/prior_bundle \
  --grid-resolution 1.0 --map-voxel 0.15 \
  --sc-rings 20 --sc-sectors 60 --sc-max-radius 15.0 --sc-base-height 0.04
```

将 `config/localization.yaml` 中的 `map_path` 指向 `<prior_bundle>` 目录后，节点启动时直接加载 `map.pcd` 与 `scan_context.bin`，免去启动期全图遍历建库；若描述子参数与配置文件不一致则自动回退到在线生成。
