# CoNavBot Motion 开发约定

- 先读本仓库 [README](README.md)。实车由 [实机](../wheeltec_robot_ws/README.md) 维护，Agent 与 [仿真](../conavgpt2_ws/simulation/README.md) 共用 [Agent 仓库](../conavgpt2_ws/README.md)。本仓库收录控制器、ROS 接口、构建脚本及通用参数模板。
- 通用项目和代码使用 CoNavBot、`conavbot`。ROS 包和话题保留 `wheeltec_motion_*` 和 `/wheeltec_motion/*`，改名同步更新代码、配置及文档。
- 对 FAST-LIO 位姿应用完整刚体变换后取平面位姿。各平台设置底盘外参和速度上限。通用模板默认禁用速度输出及外参确认。
- Motion 接收 `camera_init` 下的路径和速度上限，以 20 Hz 跟踪，默认前视距离 0.25 m。上层负责建图和路径规划。保留输入校验、速度和加速度限制、位姿与请求时效、动作超时，以及导航与 Action 互斥。
- 上层每次用新观测发新路径，3 s 路径时效按原决策戳计算。路径接口是唯一导航入口，由 Motion 发布 `/cmd_vel`。启动扫描使用异步 2π Action，成功后才启用导航。长等待前停车，故障恢复后由调用方发起新任务。
- 运动控制逻辑集中在 `node.py`。参数从启动 YAML 读取，修改后重启。保留现有功能边界和接口，禁止恢复旧速度接口、热更新、横移纠偏和移除的运动监测。
- 修改前检查 Git 状态，保留本地改动。默认离线开发，允许源码、语法、构建、依赖引用和配置核查。软件测试、合成输入验证及临时测试脚本均不新增或运行。推送和重写历史须取得明确授权。
- 项目自有文档集中于根目录 `README.md`、`AGENTS.md`、`CHANGELOG.md`。默认跳过旧聊天、原始日志和归档，构建产物与历史运行记录留在本地。
