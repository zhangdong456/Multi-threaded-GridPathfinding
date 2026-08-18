# 项目上下文：NPC 大规模寻路系统（网格 v1 + NavMesh v2）

Unity 2022 可复用 NPC 寻路系统，两套子系统并存：
- **v1 网格寻路**（`Assets/PathFinding/Runtime` 等）：1000 NPC A* + RVO + 斜坡贴地，目标 Editor Play ≥ 200 FPS
- **v2 NavMesh 寻路**（`Assets/PathFinding/NavMesh/`）：Unity 内置导航网格数据 + NavMeshQuery 多线程 Job 寻路 + RVO 避让 + NavMesh 高度贴地，目标 Standalone ≥ 250 FPS

需求与验收标准见根目录 `PRD.md`（v2 见第 8~13 节），接入文档见 `Assets/PathFinding/README.md`。

## 技术栈

- 引擎：Unity 2022.3.62f3（本机编辑器 `C:\software\UnityEditor\2022.3.62f3\Editor\Unity.exe`）
- 语言：C#（.NET Standard 2.1）
- 性能栈：Burst Compiler 1.8.18 + C# Job System（Unity.Collections 2.5.1、Unity.Mathematics 1.3.2）+ AI Navigation 1.1.5（NavMeshSurface/烘焙，v2 用），全部 Unity 官方包，零第三方插件
- 测试：com.unity.test-framework 1.4.5（PlayMode）
- 渲染管线：Built-in（材质用内置 Standard shader）

## 目录结构

```
Assets/PathFinding/
├── Runtime/                  # 运行时核心（asmdef GridPathfinding.Runtime，命名空间 GridPathfinding）
│   ├── GridManager.cs        # ★ 单例调度器：Update 调度 Jobs、LateUpdate 完成并派发事件；动态阻碍 API
│   ├── NpcAgent.cs           # ★ 业务接口组件：SetDestination / OnObstacleAhead 事件 / transform 同步
│   ├── Core/
│   │   ├── GridConfig.cs     # ScriptableObject 网格数据（width/height/cellSize/origin/bool[] blocked）
│   │   ├── PathData.cs       # PathRequest / PathResult / ObstacleSide / AgentState 等 struct
│   │   └── AStarSolver.cs    # 八方向 A*（禁斜穿角、就近修正）+ DDA 视线拉直（供 Burst job 内联调用）
│   └── Jobs/
│       ├── PathfindBatchJob.cs   # 批量寻路 IJob（scratch 用 Allocator.Temp，勿改 TempJob，见坑点）
│       └── SimulationJobs.cs     # BuildSpatialHashJob / MoveAgentsJob(RVO+pure pursuit+侧向检测) / 贴地 Jobs
├── Editor/                   # 编辑器工具（asmdef GridPathfinding.Editor，命名空间 GridPathfinding.EditorTools）
│   ├── GridPaintWindow.cs    # 菜单 GridPathfinding/Grid Painter：Scene 刷阻碍格（笔刷/R键框选/Undo/Y轴偏移/笔刷开关/隐藏Grid）
│   └── DemoSceneBuilder.cs   # 菜单 GridPathfinding/Create Demo Scene：一键生成演示场景
├── Demo/Scripts/             # 演示（asmdef GridPathfinding.Demo，命名空间 GridPathfinding.Demo）
│   ├── DemoController.cs     # spawn 1000 NPC、漫游/右键指挥/拖动刷动态阻碍/FPS 面板/RTS 相机
│   ├── InstancedNpcRenderer.cs # DrawMeshInstanced 渲染 + 躲避事件变色（Left红/Right黄/Center蓝）
│   └── DemoGround.cs         # 程序化起伏地面+斜坡，MeshCollider，layer=Default(0)
└── Tests/PlayMode/
    └── SimulationSmokeTest.cs # 1000 agent 600 帧冒烟测试
Assets/PathFinding/NavMesh/   # v2 NavMesh 子系统（asmdef/命名空间 GridPathfinding.NavMesh.*）
├── Runtime/                  # NavMeshPathManager（镜像 GridManager 调度）/ NavMeshPathAgent
│   ├── Core/                 # NavMeshPathData + FunnelAlgorithm（漏斗算法，无 [BurstCompile]）
│   └── Jobs/                 # NavMeshPathfindJob（非Burst，NavMeshQuery 多线程）/ NavMeshSimulationJobs（Burst移动RVO + 高度采样）
├── Editor/                   # NavMeshDemoSceneBuilder（菜单 GridPathfinding/Create NavMesh Demo Scene，可 -executeMethod）
├── Demo/                     # NavMeshDemo.unity（已生成+已烘焙 NavMeshData）/ Controller / InstancedRenderer
└── Tests/PlayMode/           # NavMeshSimulationSmokeTest（运行时 BuildNavMesh，1000 agent / 600 帧）
Packages/manifest.json        # Burst/Collections/Mathematics/test-framework
BurstJobsGuide.md             # Burst + Jobs 入门教程与本 Demo 调用解析
```

## 关键约定

- 命名空间：`GridPathfinding`（Runtime）/ `GridPathfinding.EditorTools` / `GridPathfinding.Demo` / `GridPathfinding.Tests`；代码注释用英文
- 状态管理：agent 全部状态在 GridManager 的 SoA NativeArray（位置/速度双缓冲，帧末交换引用）；agent 索引用空闲池回收、终身不变；扩容双倍增长、仅发生在注册时
- 逐帧零 GC：Native 容器 Persistent 常驻；禁用 LINQ/逐帧委托分配
- 组件写法：NpcAgent 默认 syncTransform=true（同步 transform）；演示中设 false 改由 InstancedNpcRenderer 读 GridManager 数据渲染
- 网格索引：`z*width+x`；格子 (0,0) 角点 = GridConfig.origin，向 +X/+Z 延伸；默认 200×200、cellSize 0.5m
- 地面：用内置 Default 层（layer 0），不新建 TagManager 层；GridManager.groundMask 指向它

## 每帧数据流（定位性能 bug 先读这里）

Update：① NeedRepath agent 重入队 → ② 出队 ≤32 请求跑 PathfindBatchJob（同步 Complete）→ ③ 路点写回 agent 固定槽位（每 agent 128 路点）→ ④ 链式调度 BuildSpatialHash → MoveAgents → BuildRaycastCommands → RaycastCommand.ScheduleBatch → ApplyGround。
LateUpdate：CompleteAll → 交换双缓冲 → 冷却到期的 agent 触发 NpcAgent.OnObstacleAhead。

## 已完成功能清单

| 功能 | 文件 |
|---|---|
| 网格数据/静态阻碍存储 | Runtime/Core/GridConfig.cs |
| A* 寻路 + 视线拉直 | Runtime/Core/AStarSolver.cs |
| 批量寻路调度（分帧限流） | Runtime/Jobs/PathfindBatchJob.cs + GridManager.cs |
| RVO 动态避让 + 前方左右侧检测 | Runtime/Jobs/SimulationJobs.cs（MoveAgentsJob） |
| 斜坡贴地（批量射线） | Runtime/Jobs/SimulationJobs.cs（Build/ApplyGround） |
| 运行时动态阻碍 API | GridManager.SetCellBlocked / SetRectBlocked |
| 躲避动作事件接口 | NpcAgent.OnObstacleAhead（ObstacleInfo.side） |
| 编辑器刷格子 | Editor/GridPaintWindow.cs |
| 一键演示场景 | Editor/DemoSceneBuilder.cs（菜单触发，Demo.unity 尚未生成） |
| 1000 NPC 实例化渲染演示 | Demo/Scripts/InstancedNpcRenderer.cs + DemoController.cs |
| 冒烟测试 | Tests/PlayMode/SimulationSmokeTest.cs |

## 待办与下一步

1. Editor Play 实测 200 FPS（headless 无法测渲染帧率；batchmode 冒烟 avgFrame=1.36ms 仅供参考）
2. Editor 内运行菜单 GridPathfinding/Create Demo Scene 生成 Demo.unity 并试玩
3. Grid Painter 笔刷手感实测调优
4. 可选：A* scratch 常驻化；修 SimulationJobs.cs 的 CS0618 过时警告

## 已知坑点与注意事项（v2 新增）

- **NavMeshQuery 不能 Burst 编译**：native 调用；寻路/高度采样 Job 挂 [BurstCompile] 会失败，保持普通 IJobParallelFor 即可（多线程已够快）
- **NavMeshQuery 非线程安全**：Manager Awake 预分配 JobsUtility.MaxJobThreadCount 个 Persistent 实例，Job 内 `[NativeSetThreadIndex]` 索引；`NativeArray<NavMeshQuery>` 需 `[NativeDisableContainerSafetyRestriction]`（嵌套 native container 限制），线程安全由 thread-index 结构性保证
- 寻路流程：MapLocation 吸附 → BeginFindPath/EndFindPath 得走廊（接受 PartialResult）→ GetPortalPoints → 漏斗取角点；scratch 上限 256 多边形，超长路径截断到最后门廊；全失败回退 NoPath
- 生成 v2 场景（batchmode）：`-executeMethod GridPathfinding.NavMesh.EditorTools.NavMeshDemoSceneBuilder.CreateScene`

## 已知坑点与注意事项（v1）

- **PathfindBatchJob 的 scratch 必须用 Allocator.Temp**：它是主线程 Schedule().Complete() 同步执行，IsExecutingJob==false，用 TempJob 必抛 InvalidOperationException
- **AStarSolver 不能挂 [BurstCompile]**：被 Burst job 内联调用即可；挂了会被当 direct-call 入口，Burst 不允许入口按值传 struct（BC1064/BC1067）
- Collections 2.x 容器名是 NativeParallelHashMap / NativeParallelMultiHashMap（旧名已废弃）
- IJobParallelFor 内不能分配 Temp 容器 → 哈希构建与移动计算必须分两个 Job
- MoveAgentsJob 读 positionsIn/velocitiesIn 写 positionsOut/velocitiesOut（双缓冲），禁止直接读写同一数组，否则并行竞争
- 侧向检测有效距离 = min(detectRange, neighborRadius≈2m)，复用邻居扫描；要更远的检测需拆独立哈希查询
- RaycastHit.colliderInstanceID 需 2022.2+；命中判断靠它（未命中 ==0）
- 验证命令（batchmode 编译）：`"/c/software/UnityEditor/2022.3.62f3/Editor/Unity.exe" -batchmode -nographics -quit -projectPath "C:/work/AIWorkSpace/Public/FindPathProject" -logFile Logs/compile.log`；测试把 `-quit` 换成 `-runTests -testPlatform PlayMode -testResults Logs/testresults.xml`
- Editor Play 想上 200 FPS：GridManager.drawGizmos 保持 false、用 Game 视图（非 Scene 视图）测帧率

---

最近更新：2026-08-18（v2 NavMesh 子系统完成：编译 0 错误，v1+v2 冒烟测试全通过，NavMeshDemo.unity 已生成并烘焙；v1 首个可运行版本见 progress.md）
