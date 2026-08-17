# 工程进展

## 已完成的事项

- **需求确认**：PRD.md 已与用户逐条确认（交付形态、多线程、避让算法、渲染、编辑器、贴地、事件接口、演示行为、地图规模、转弯平滑共 11 个决策点）
- **Unity 工程骨架**：Unity 2022.3.62f3 工程，manifest 含 Burst 1.8.18 / Collections 2.5.1 / Mathematics 1.3.2 / test-framework 1.4.5
- **运行时核心**（`Assets/PathFinding/Runtime/`）：
  - GridConfig（ScriptableObject 网格数据，200×200 / 0.5m）
  - AStarSolver（八方向 A*、禁斜穿角、DDA 视线拉直、就近修正）
  - PathfindBatchJob（批量寻路 IJob，每帧限 32 请求）
  - SimulationJobs（空间哈希构建、RVO 避让 + pure pursuit 移动 + 前方阻挡左右侧检测、批量 RaycastCommand 贴地）
  - GridManager（单例调度器，Update 调度 Jobs / LateUpdate 完成并派发躲避事件，动态阻碍 API）
  - NpcAgent（业务接口组件，SetDestination / OnObstacleAhead 事件）
- **编辑器工具**（`Assets/PathFinding/Editor/`）：Grid Painter 刷格子窗口（笔刷/框选/撤销）、Create Demo Scene 一键建场景菜单
- **演示**（`Assets/PathFinding/Demo/`）：1000 NPC GPU 实例化渲染、随机漫游 + 右键指挥 + 拖动刷动态阻碍、程序化斜坡地面、FPS 面板、躲避事件变色演示
- **PlayMode 冒烟测试**（`Assets/PathFinding/Tests/`）：batchmode 下 1000 agent 600 帧通过
- **编译验证**：batchmode 编译 0 错误（Logs/compile.log）
- **README.md**（`Assets/PathFinding/README.md`）：接入任意工程的步骤 + API 速查

## 关键决策

- Burst + Jobs 多线程；重计算全部 Job 化，主线程只做调度
- 避让：自研轻量 RVO（空间哈希邻居 ≤8 个，O(n)）；转弯圆滑用 pure pursuit 前瞻点（替代显式贝塞尔）
- 贴地：RaycastCommand 批量射线，地面用内置 Default 层（不改 TagManager）
- 位置/速度双缓冲消除并行读写竞争；agent 索引用空闲池、终身不变
- 演示 NPC 的 NpcAgent `syncTransform=false`，渲染统一走 DrawMeshInstanced

## 验证数据

- 冒烟测试（batchmode，无渲染）：`frames=600 avgFrame=1.36ms registered=1000 success=1000 queueLeft=0`
- 编译：error CS = 0

## 未完成的待办

- [ ] **Editor Play 实测 200 FPS**（headless 环境无法测渲染帧率，需用户在 Editor 打开 Demo 场景按 Play 验证；smoke 数据显示模拟侧余量充足）
- [ ] 用户在 Editor 里跑一次菜单 `GridPathfinding/Create Demo Scene` 生成 Demo.unity（工具已实现，未实际点击验证过 GUI 交互）
- [ ] Grid Painter 的 Scene 笔刷手感需用户实际试用反馈
- [ ] 已知小瑕疵：`SimulationJobs.cs` 有 RaycastCommand 旧构造函数 CS0618 过时警告（不影响功能）
- [ ] 可选优化：A* scratch 改常驻 + 访问戳避免每请求清零（当前实测已够快，暂不需要）
