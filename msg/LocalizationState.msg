# rmcs_localization 定位状态：健康态 + 可信标记 + 代次
# 状态变化时立即发布，否则按固定心跳周期重发；QoS 为 reliable + transient_local，后加入的订阅者也能拿到最新状态

# 健康态
uint8 WAITING = 0       # 尚未完成首次定位，不发布 TF
uint8 NORMAL = 1        # 正常跟踪，位姿可信
uint8 OBS_DEGRADED = 2  # 出现观测冲突但未达阈值，位姿仍可信
uint8 SUSPECT = 3       # 连续冲突达阈值，TF 冻结，正在局部恢复
uint8 LOST = 4          # 前端发散/断流或恢复失败，TF 冻结，正在重置前端与全局重定位

std_msgs/Header header

uint8 status
string status_name

# 节点运行阶段：WAITING / RELOCALIZING / TRACKING / RESETTING / GLOBAL_RELOCALIZING / MAPPING / LOOP_RELOCALIZING
string phase

# 最近一次重定位/建图的触发来源：red / blue / recovery / global / loop，未触发过时为空
string mode

# 已完成首次定位，world -> odom TF 正在发布
bool localized

# status 为 NORMAL 或 OBS_DEGRADED
bool pose_trusted

# status 为 SUSPECT 或 LOST，TF 保持最后输出不再更新
bool tf_frozen

# 单调递增代次：每次触发、重定位成功、进入 SUSPECT/LOST 都会推进，下游可据此识别位姿跳变
uint64 generation

int32 consecutive_conflicts
string reason

# 最近一次重定位结果，与 FIFO 回传给导航端的文本一致：SUCCESS ... / FAILED ...
string last_relocalization
