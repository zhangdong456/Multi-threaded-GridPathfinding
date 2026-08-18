# GridPathfinding — NPC 大规模网格寻路系统

可复用的 Unity NPC 网格寻路系统：支持 **1000 个 NPC 同时寻路 + 动态避让**，基于 Burst Compiler + C# Job System 多线程计算，目标帧率 ≥ 200 FPS（Editor Play 模式）。

- 兼容 Unity 2022 LTS（开发环境 2022.3.62f3），Built-in 渲染管线
- 零第三方插件：仅依赖 Unity 官方内置包 **Burst / Collections / Mathematics**
- 全部代码位于 `Assets/PathFinding/`，可整体拷贝接入任意 Unity 工程

## 性能指标

| 项目 | 指标 |
|---|---|
| 同屏 NPC | 1000 |
| 帧率 | Editor Play ≥ 200 FPS（实例化渲染 1~2 个 DrawCall） |
| 寻路 | A* 八方向 + 二叉堆 + LOS 拉直，Burst 编译，请求队列每帧限流（默认 32/帧） |
| 避让 | 轻量 RVO + 空间哈希（邻居 ≤ 8，O(n)），Worker 线程执行 |
| 贴地 | `RaycastCommand.ScheduleBatch` 批量射线，Job 化 |
| GC | 逐帧零分配（SoA NativeArray 双缓冲 + 常驻渲染缓冲） |

## 目录结构

```
Assets/PathFinding/
├── Runtime/                  运行时核心（asmdef: GridPathfinding.Runtime）
│   ├── Core/GridConfig.cs        网格数据 ScriptableObject（含阻碍数组）
│   ├── Core/AStarSolver.cs       Burst A* + 拉直（纯静态函数，Job 可调用）
│   ├── Core/PathData.cs          请求/结果/枚举定义
│   ├── Jobs/PathfindBatchJob.cs  批量寻路 Job
│   ├── Jobs/SimulationJobs.cs    空间哈希 / 移动+RVO / 贴地 Job
│   ├── GridManager.cs            中央调度器（单例）
│   └── NpcAgent.cs               NPC 业务组件（事件 + Transform 同步）
├── Editor/                   编辑器工具（asmdef: GridPathfinding.Editor）
│   ├── GridPaintWindow.cs        Scene 视图刷格子工具
│   └── DemoSceneBuilder.cs       一键生成演示场景
├── Demo/                     演示（asmdef: GridPathfinding.Demo）
│   └── Scripts/
│       ├── DemoGround.cs             程序化起伏地面 + 斜坡
│       ├── InstancedNpcRenderer.cs   GPU 实例化渲染 + 躲避事件变色
│       └── DemoController.cs         生成 1000 NPC、输入、HUD、RTS 相机
└── Tests/PlayMode/           PlayMode 冒烟测试
```

## 接入任意工程

1. 把整个 `Assets/PathFinding/` 文件夹拷贝到目标工程。
2. 场景里新建空物体挂 **GridManager**：
   - `config`：指定一个 GridConfig 资产（Project 右键 → Create → GridPathfinding → Grid Config），不指定则运行时用空默认 200×200 网格；
   - `groundMask`：设为地面所在 Layer（默认 Default）；
   - `maxPathRequestsPerFrame`：每帧寻路上限，按 CPU 余量调。
3. 菜单 **GridPathfinding → Grid Painter** 打开刷格子工具，选中目标 GridConfig 后在 Scene 视图涂刷静态阻碍（左键涂、Shift+左键擦、R 矩形框选，支持 Undo）。
4. NPC 接入（二选一）：
   - **组件方式**：NPC 物体挂 `NpcAgent`，调 `agent.SetDestination(pos)`；设 `syncTransform = true` 时组件自动同步位置/朝向到 Transform；
   - **纯代码方式**：`int idx = GridManager.Instance.RegisterAgent(radius, speed, detectRange, startPos)`，之后用 `RequestPath / GetAgentPosition / GetAgentVelocity` 读写，自行渲染（参考 Demo 的 InstancedNpcRenderer）。
5. 运行时用 `GridManager.SetCellBlocked / SetRectBlocked` 动态增删阻碍，受影响的 NPC 走近阻碍格时自动懒式重寻路。

演示场景：菜单 **GridPathfinding → Create Demo Scene** 一键生成（含相机、灯光、GridManager、地面、DemoController），保存到 `Assets/PathFinding/Demo/Demo.unity` 并加入 Build Settings。

## API 速查

### GridManager（单例，`GridManager.Instance`）

| 成员 | 说明 |
|---|---|
| `RegisterAgent(radius, speed, detectRange, startPos) → int` | 注册代理，返回稳定索引 |
| `UnregisterAgent(index)` | 注销并回收索引 |
| `RequestPath(index, goalWorldPos)` | 排队寻路请求（分帧限流处理） |
| `GetAgentPosition / GetAgentVelocity(index)` | 读最新模拟状态 |
| `IsAgentMoving(index)` | 是否处于移动状态 |
| `SetCellBlocked(x, z, bool)` / `SetRectBlocked(x0, z0, x1, z1, bool)` | 运行时动态阻碍 |
| `PendingPathRequests` | 寻路队列剩余长度（调试用） |
| `config` / `groundMask` / `maxPathRequestsPerFrame` / `drawGizmos` | Inspector 配置 |

### NpcAgent（挂在 NPC 物体上）

| 成员 | 说明 |
|---|---|
| `SetDestination(Vector3)` | 命令前往目标点 |
| `Stop()` | 立即停止并清空路径 |
| `Position` / `Velocity` / `IsMoving` / `AgentIndex` | 状态只读属性 |
| `event Action<ObstacleInfo> OnObstacleAhead` | 前方有阻挡者时触发（带冷却） |
| `ObstacleInfo { other, distance, side, relativeVelocity }` | `side` ∈ Left / Right / Center / None |
| `syncTransform` / `moveSpeed` / `radius` / `detectRange` / `obstacleEventCooldown` | Inspector 配置 |

### GridConfig（ScriptableObject 资产）

| 成员 | 说明 |
|---|---|
| `width` / `height` / `cellSize` / `origin` | 网格定义（默认 200×200，0.5m） |
| `blocked` | 一维阻碍数组，索引 `z * width + x` |
| `IsBlocked / SetBlocked(x, z, ...)` | 读写格子 |
| `CellToWorld / WorldToCell` | 坐标转换 |
| `Resize(w, h)` | 调整尺寸（保留重叠区域数据） |

## 注意事项

- **Burst 首次编译耗时**：首次打开工程 / 首次进入 Play 会编译 Burst Job，属一次性成本。
- **groundMask**：必须指向地面 Collider 所在 Layer，否则贴地射线全部落空，NPC 保持出生高度。Demo 地面放在内置 Default 层（layer 0）。
- **依赖包**：需要 Package Manager 中的 Burst、Collections、Mathematics（均为 Unity 官方包）；运行 PlayMode 测试还需 Test Framework。
- **空间哈希格宽 3m**：`neighborRadius` 与 `detectRange` 不要超过 3m，否则远处邻居可能漏检（代码内已 clamp detectRange）。
- **NpcAgent 注册时机**：OnEnable 时若 GridManager 尚未就绪，会在首个 Update 惰性注册，场景加载顺序无需关心。
- **动态阻碍重寻路是懒式的**：被新阻碍挡住路径的 NPC 走到阻碍格附近才会触发重新寻路，避免 1000 人同时重寻造成尖峰。

---

# NavMesh 大规模寻路子系统（v2，并存扩展）

基于 **Unity 内置 NavMesh 数据**的寻路子系统，与 v1 网格系统完全独立并存，全部代码位于 `Assets/PathFinding/NavMesh/`。寻路用 `NavMeshQuery`（`UnityEngine.Experimental.AI`）在 C# Job 内多线程并行；移动 / RVO 避让 / 空间哈希复用 v1 的 Burst Job；贴地用 NavMesh 高度采样（无物理射线）。**不使用 NavMeshAgent**。目标：1000 NPC，Standalone Release ≥ 250 FPS。

- 额外依赖：官方包 **com.unity.ai.navigation**（提供 `NavMeshSurface` / `NavMeshModifier`），其余同 v1
- 帧率考核以 Standalone Release 为准；Editor Play 为参考值

## 目录结构（v2）

```
Assets/PathFinding/NavMesh/
├── Runtime/                    运行时核心（asmdef: GridPathfinding.NavMesh.Runtime）
│   ├── Core/NavMeshPathData.cs     NavMeshPathRequest（float3 起终点；结果复用 v1 PathResult/PathStatus）
│   ├── Core/FunnelAlgorithm.cs     漏斗算法 string pulling（无 [BurstCompile]，供非 Burst Job 内联调用）
│   ├── Jobs/NavMeshPathfindJob.cs  多线程寻路（非 Burst：NavMeshQuery 为 native 调用）
│   ├── Jobs/NavMeshSimulationJobs.cs  NavMeshMoveAgentsJob（Burst，移植自 v1）+ NavMeshSnapHeightJob（非 Burst 高度采样）
│   ├── NavMeshPathManager.cs       中央调度器（单例，架构镜像 GridManager）
│   └── NavMeshPathAgent.cs         NPC 业务组件（事件 + Transform 同步，镜像 NpcAgent）
├── Editor/NavMeshDemoSceneBuilder.cs   菜单一键生成 + 烘焙演示场景
├── Demo/Scripts/               演示（asmdef: GridPathfinding.NavMesh.Demo）
│   ├── NavMeshDemoGround.cs        程序化起伏地形 + 静态障碍建筑（NavMeshModifier 雕刻）
│   ├── NavMeshDemoController.cs    生成 1000 NPC、漫游/右键指挥、HUD、RTS 相机、雕刻障碍演示
│   └── NavMeshInstancedRenderer.cs GPU 实例化渲染 + 躲避事件变色
└── Tests/PlayMode/             PlayMode 冒烟测试（运行时 BuildNavMesh + 1000 agent / 600 帧）
```

## 接入步骤（v2）

1. 拷贝整个 `Assets/PathFinding/`（v2 代码在 `NavMesh/` 子目录），并在 Package Manager 加入 **com.unity.ai.navigation**。
2. 场景里用 **NavMeshSurface** 烘焙导航网格（官方包组件）：把可走地面/障碍放到一个根物体下，`collectObjects = Children`；不可走物体挂 `NavMeshModifier`（overrideArea → Not Walkable）。也可用编辑器菜单 **GridPathfinding → Create NavMesh Demo Scene** 一键生成完整演示场景（含烘焙好的 `NavMeshDemo-NavMesh.asset`）。
3. 场景新建空物体挂 **NavMeshPathManager**（`maxPathRequestsPerFrame` 默认 64；`mapLocationExtents` 控制起终点吸附范围）。
4. NPC 挂 **NavMeshPathAgent**，调 `agent.SetDestination(pos)`；事件 `OnObstacleAhead`（Left/Right/Center 方位、距离、相对速度）与 v1 一致。纯代码方式：`NavMeshPathManager.Instance.RegisterAgent(...)` + `RequestPath / GetAgentPosition / GetAgentVelocity`。

## 技术要点（v2）

- **NavMeshQuery 线程隔离**：NavMeshQuery 非线程安全，Manager 在 Awake 预分配 `JobsUtility.MaxJobThreadCount` 个 Persistent 实例，Job 内用 `[NativeSetThreadIndex]` 取本线程实例；OnDestroy 逐个 Dispose。多边形走廊 / 门廊刮擦缓冲同为 per-thread Persistent 常驻，逐帧零分配。
- **寻路流程**：`MapLocation` 吸附起终点 → `BeginFindPath/EndFindPath` 得多边形走廊（接受 PartialResult：目标不可达时走到最近可达多边形）→ `GetPortalPoints` 提取门廊 → 漏斗算法输出角点写入 agent 固定路点槽位（每 agent 64 个）；漏斗失败回退门廊中点路径。
- **非 Burst 的部分**：寻路 Job 与高度采样 Job 不能 Burst（native 调用）；移动 / 避让 / 空间哈希照旧 Burst。
- **NavMeshObstacle 雕刻**：演示默认关闭（按 C 开关），限量 4 个同时激活；每次开关会在**主线程**触发局部重烘焙，HUD 有标注；开启后全体 NPC 重新下发漫游指令以绕开新洞。NPC 间避让始终走自研 RVO Job，不依赖雕刻。
