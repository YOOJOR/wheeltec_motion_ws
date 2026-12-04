# CoNavBot Motion

本工作区提供 ROS 2 运动控制器和消息接口，由实机和仿真共用。仿真随 [Agent 仓库](https://github.com/YOOJOR/conavgpt2_ws/tree/main/simulation) 提供，实机设备启动与标定在并列的 [实机工作区](../wheeltec_robot_ws/README.md) 维护。

| 包 | 职责 |
| --- | --- |
| `wheeltec_motion_control` | 以 20 Hz 跟踪 `camera_init` 路径，执行有限运动 Action，独立校验输入、限速、控制加速度及停止。 |
| `wheeltec_motion_interfaces` | 定义 `NavigationPath`、`MotionStatus`、`ExecuteMotion` 和 `ActionHeartbeat`。 |

## 构建和参数

从本工作区执行以下命令。构建需要 ROS 2 Humble 和 colcon。

```bash
bash scripts/build.sh
```

控制器是本车 `/<robot_id>/cmd_vel` 的唯一发布者。各车使用独立话题和 frame，客户端按本车命名空间访问 `wheeltec_motion`。独立使用 `motion_control.launch.py` 时，`robot_namespace` 与 `params_file` 指定节点及部署参数。默认 [通用参数模板](src/wheeltec_motion_control/config/motion_control.example.yaml) 禁用速度输出且外参未确认。

- 实机加载 [motion_control.yaml](../wheeltec_robot_ws/config/motion_control.yaml)，包含首台车的底盘安装外参及运动参数。
- 仿真场景生成器根据通用模板和 [simulation.yaml](../conavgpt2_ws/simulation/src/conavbot_sim/config/simulation.yaml) 生成独立参数。

车端 Agent 的旋转扫描使用有心跳的 `ExecuteMotion`。Motion 只在收到匹配 ID 的新鲜心跳后输出速度。输入逾期清零并结束 Action。车端掉线后，路径和有心跳 Action 都受 3 秒时效约束。独立的有限位移或转角 Action 默认使用自己的动作超时。

已随合并后的 Agent 和仿真工作区通过默认双车搜索与停车确认。实机和跨设备 DDS 待验收。[仿真验收](https://github.com/YOOJOR/conavgpt2_ws/tree/main/simulation#仿真验证状态)

开发约定见 [AGENTS.md](AGENTS.md)，历史见 [CHANGELOG.md](CHANGELOG.md)。
