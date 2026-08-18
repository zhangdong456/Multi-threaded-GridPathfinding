# Multi-threaded NPC Pathfinding (Grid + NavMesh)

基于 Unity 2022 + Burst Compiler + C# Job System 的可复用 NPC 大规模寻路系统，包含两套并存、可独立拷贝接入的子系统：

- **v1 网格寻路**：八方向 A* + RVO 避让 + 斜坡贴地，支持 **1000 个 NPC 同时寻路**，目标 Editor Play ≥ 200 FPS
- **v2 NavMesh 寻路**：基于 Unity 内置导航网格数据，`NavMeshQuery` 多线程 Job 并行寻路 + RVO 避让 + NavMesh 高度贴地，支持 **1000 个 NPC 自由寻路**，目标 Standalone Release ≥ 250 FPS

两套系统重计算全部 Job 化，主线程只做调度；逐帧零 GC；零第三方插件（仅 Unity 官方包）。

## 特性

### v1 网格寻路（`Assets/PathFinding/Runtime` 等）

- 八方向 A* 寻路（禁斜穿角、就近修正）+ DDA 视线拉直
- 批量寻路分帧限流调度，多线程 Job 执行（Burst）
- RVO 动态避让 + 前方左/中/右检测与躲避事件
- 批量射线（`RaycastCommand`）斜坡贴地
- 运行时动态阻碍 API（单格 / 矩形区域）
- 编辑器工具：Scene 刷阻碍格、一键生成演示场景

### v2 NavMesh 寻路（`Assets/PathFinding/NavMesh/`）

- `NavMeshQuery`（`UnityEngine.Experimental.AI`）在 C# Job 内多线程并行寻路，每 worker 线程独立 query 实例
- 多边形走廊 + 漏斗算法（string pulling）提取平滑路径角点；目标不可达时取最近可达点
- 复用 RVO 避让（Burst）+ 前方左/中/右检测与躲避事件
- NavMesh 高度采样贴地，无物理射线依赖
- `NavMeshSurface` 烘焙（官方包 com.unity.ai.navigation），支持 NavMeshObstacle 雕刻动态障碍演示
- 编辑器菜单一键烘焙 + 生成演示场景

## 环境

- Unity 2022.3.62f3
- Burst 1.8.18 / Collections 2.5.1 / Mathematics 1.3.2 / AI Navigation 1.1.5（均为 Unity 官方包，零第三方插件）
- 渲染管线：Built-in

## 目录结构

```
Assets/PathFinding/
├── Runtime/                  # v1 运行时核心（asmdef GridPathfinding.Runtime）
│   ├── GridManager.cs        # 单例调度器：Update 调度 Jobs、LateUpdate 完成并派发事件
│   ├── NpcAgent.cs           # 业务接口组件：SetDestination / OnObstacleAhead 事件
│   ├── Core/                 # GridConfig（ScriptableObject 网格数据）、PathData、AStarSolver
│   └── Jobs/                 # PathfindBatchJob、SimulationJobs（RVO 移动 / 空间哈希 / 贴地）
├── Editor/                   # v1 编辑器工具：Grid Painter 刷格子、Create Demo Scene
├── Demo/                     # v1 演示（1000 NPC 漫游 / 指挥 / 动态阻碍 / FPS 面板）
├── Tests/PlayMode/           # v1 冒烟测试（1000 agent / 600 帧）
└── NavMesh/                  # v2 NavMesh 子系统（asmdef GridPathfinding.NavMesh.*）
    ├── Runtime/              # NavMeshPathManager / NavMeshPathAgent
    │   ├── Core/             # 寻路数据结构 + 漏斗算法
    │   └── Jobs/             # NavMeshPathfindJob（多线程）/ 移动 RVO（Burst）/ 高度采样
    ├── Editor/               # Create NavMesh Demo Scene（一键烘焙 + 生成场景）
    ├── Demo/                 # NavMeshDemo.unity（已烘焙）+ 演示脚本
    └── Tests/PlayMode/       # v2 冒烟测试（运行时烘焙，1000 agent / 600 帧）
```

## 快速开始

1. 用 Unity 2022.3 打开本项目。
2. v1 网格演示：菜单 `GridPathfinding/Create Demo Scene` 一键生成演示场景。
3. v2 NavMesh 演示：直接打开 `Assets/PathFinding/NavMesh/Demo/NavMeshDemo.unity`（NavMesh 已烘焙），或菜单 `GridPathfinding/Create NavMesh Demo Scene` 重新生成。
4. 进入 Play 模式：1000 个 NPC 自动漫游，右键指挥移动；v1 场景左键拖动刷动态阻碍，v2 场景按 C 键开关 NavMeshObstacle 雕刻障碍演示。
5. 帧率考核以 **Standalone Release 打包** 为准（Editor Play 含编辑器开销，仅供参考）。

## 接入自己的项目

- v1：将 `Assets/PathFinding` 整个目录拷入你的工程。
- v2：将 `Assets/PathFinding/NavMesh` 目录拷入工程（依赖 v1 的 `GridPathfinding.Runtime` 一并拷贝），并确保 manifest 含 com.unity.ai.navigation。

详细接入文档见 `Assets/PathFinding/README.md`。

核心用法（两套 API 形状一致）：

```csharp
// 注册 agent（v2 用 NavMeshPathAgent，v1 用 NpcAgent）
var agent = npcGameObject.AddComponent<NavMeshPathAgent>();

// 设置目标点
agent.SetDestination(targetPosition);

// 订阅躲避事件（前方有障碍时触发，side 指示障碍方位）
agent.OnObstacleAhead += info => { /* info.side: Left / Right / Center */ };

// v1 运行时动态阻碍
GridManager.Instance.SetCellBlocked(x, z, true);
GridManager.Instance.SetRectBlocked(x, z, w, h, true);
```

## 测试

```bash
Unity.exe -batchmode -nographics -runTests -testPlatform PlayMode \
  -projectPath <本项目路径> -testResults Logs/testresults.xml
```

当前状态：编译 0 错误；v1 + v2 PlayMode 冒烟测试全部通过（1000 agent / 600 帧，batchmode 无渲染环境下 v2 avgFrame=0.52ms、v1 avgFrame=1.59ms，仅供模拟侧参考）。

## 更多文档

- `PRD.md` — 需求与验收标准（v2 NavMesh 扩展见第 8~13 节）
- `BurstJobsGuide.md` — Burst + Jobs 入门教程与本 Demo 调用解析
- `project_context.md` — 项目上下文与已知坑点
- `progress.md` — 工程进展与验证数据
