# NPC 大规模网格寻路系统 PRD

## 1. 项目概述

实现一个可复用的 Unity NPC 网格寻路系统，支持 **1000 个 NPC 同时寻路、动态避让**，运行帧率 **≥ 200 FPS（含 Editor Play 模式）**。

- **Unity 版本**：Unity 2022 LTS（开发环境 `C:\software\UnityEditor\2022.3.62f3\Editor`）
- **交付形态**：完整 Unity 工程，寻路系统置于 `Assets/PathFinding/` 独立文件夹，零第三方插件依赖，可整体拷贝接入任意 Unity 工程
- **性能方案**：Burst Compiler + C# Job System（Unity 2022 内置官方包）多线程计算
- **避让算法**：自研轻量 RVO（Reciprocal Velocity Obstacles）+ 空间哈希邻居查询

## 2. 已确认的关键决策

| 决策点 | 结论 |
|---|---|
| 交付形态 | 完整工程 + `Assets/PathFinding/` 独立模块（拷贝即接入） |
| 多线程 | Burst + Job System，寻路/避让/贴地计算放 worker 线程 |
| 避让算法 | 自研轻量 RVO，支持提前避让与左右侧判断 |
| NPC 渲染 | 简单人形 Mesh + GPU Instancing（`Graphics.RenderMeshInstanced`），寻路系统只输出位置/朝向 |
| 编辑器配置 | Scene 视图刷格子工具（笔刷/框选/橡皮擦/矩形填充），数据存 ScriptableObject 资产 |
| 帧率考核 | Editor Play 模式也要 ≥ 200 FPS |
| 斜坡贴地 | Physics 射线贴地，运行时用批量 `RaycastCommand`（Job 化）保证性能 |
| 躲避动作接口 | C# 事件回调：通知「前方有阻挡者 + 位于左/右/正前侧」，业务层自播动画 |
| 演示行为 | 随机漫游 + 鼠标右键点击指挥 NPC 前往目标点 |
| 地图规模 | 200×200 格子，单格 0.5m（100m×100m 场地） |
| 转弯平滑 | 路径拉直（视线检查去拐点）+ 贝塞尔/Catmull-Rom 切角圆滑 |

## 3. 功能需求

### F1 网格系统（核心）
- 平面网格：200×200，cell 0.5m，原点/尺寸可在 Inspector 配置
- 每个格子状态：可走 / 静态阻碍 / 动态阻碍（运行时）
- 网格数据用 `NativeArray`/一维数组存储，支持 Job 访问
- 编辑器下 Scene 视图显示网格 Gizmos（可开关）

### F2 静态阻碍配置（编辑器）
- 自定义 EditorWindow + Scene 手柄工具：
  - 笔刷涂刷阻碍格子（可调笔刷大小）
  - 矩形框选填充 / 擦除
  - 支持 Undo/Redo
- 阻碍数据序列化到 `GridConfig`（ScriptableObject 资产），随场景加载

### F3 运行时动态阻碍
- API：`SetCellBlocked(x, z, bool)` / `SetRectBlocked(...)`，运行时任意时刻可标记/取消阻碍格子
- 已被新阻碍占住的路径：受影响的 NPC 自动触发重新寻路（懒式：走到阻碍格附近才重寻）

### F4 寻路（A*）
- A* 八方向寻路，禁止斜穿阻碍角
- 优化：二叉堆开放列表、格子索引免 GC、Job 化分帧执行
- 路径请求队列：每帧限量出队计算，避免单帧尖峰
- 路径后处理：
  - **拉直**：视线检查（LOS）去除冗余拐点
  - **圆滑**：拐点处贝塞尔/Catmull-Rom 切角，输出平滑路径点序列

### F5 NPC 移动与贴地
- NPC 沿平滑路径移动，速度/加速度/转向速率可调
- 贴地：对地面 Layer 做射线取 Y 坐标，贴合任意角度斜坡
- 射线用 `RaycastCommand` 批量 Job 化执行，避免 1000 次主线程 `Physics.Raycast`

### F6 动态避让（RVO）
- 空间哈希网格做邻居查询（Job 化）
- 轻量 RVO：根据邻居位置/速度计算避让速度，提前避让（考虑未来 t 秒内的碰撞）
- 避让结果与全局路径速度合成，保证既不撞人又不偏离路径太远
- 1000 人避让计算放 worker 线程，主线程只读写结果

### F7 前方阻挡侧向通知（业务接口）
- NPC 身上挂 `NpcAgent` 组件，暴露事件：
  ```csharp
  event Action<ObstacleInfo> OnObstacleAhead;
  // ObstacleInfo: 阻挡者引用、距离、所在侧（Left / Right / Center）、相对速度
  ```
- 触发条件：前方 X 米扇区内有阻挡者且预计碰撞；带冷却时间防连发
- 业务层订阅事件自行播放躲避动画，系统不耦合动画

### F8 演示场景
- 1000 个简单人形 NPC，`Graphics.RenderMeshInstanced` 渲染（1 个 DrawCall）
- 默认随机漫游；鼠标右键点地面 → 命令 NPC（全部或框选批次）前往该点
- 斜坡地形演示区（起伏地面验证贴地）
- 运行时点击/按键可在地图上动态增删阻碍区域（验证 F3）
- 屏幕显示实时 FPS、NPC 数量、寻路队列长度等调试信息

### F9 可移植性
- 系统全部代码在 `Assets/PathFinding/` 内，不依赖工程其他目录
- 仅依赖 Unity 内置包：Burst、Jobs（Collections/Mathematics）
- 提供 `README.md`：接入步骤（拷贝文件夹 → 场景挂 `GridManager` → 生成/加载 GridConfig → 挂 `NpcAgent`）

## 4. 非功能需求

- **性能**：1000 NPC 同屏移动 + 避让 + 持续寻路，Editor Play ≥ 200 FPS；Standalone Release ≥ 200 FPS
- **内存**：网格数据 ≤ 数 MB；零逐帧 GC 分配（对象池 + NativeContainer）
- **代码规范**：遵循 Unity C# 惯例（PascalCase 公共成员、camelCase 私有字段加 `_` 前缀），命名空间 `GridPathfinding.*`

## 5. 技术架构（概要）

```
主线程                          Worker 线程 (Jobs + Burst)
┌────────────────────┐        ┌──────────────────────────┐
│ GridManager        │        │ PathfindJob (A*)          │
│ PathRequestQueue ──┼───────▶│ AvoidanceJob (RVO+哈希)   │
│ NpcAgent(表现/事件) │◀──────┼│ GroundRaycastJob (批量)   │
│ InstancedRenderer  │        └──────────────────────────┘
└────────────────────┘   双缓冲 NativeArray 交换位置/朝向/避让事件
```

- `Assets/PathFinding/Runtime/`：运行时全部逻辑
- `Assets/PathFinding/Editor/`：刷格子编辑器工具
- `Assets/PathFinding/Demo/`：演示场景、NPC 渲染、输入控制

## 6. 验收标准

1. 演示场景放入 1000 个 NPC，随机漫游 + 点击指挥，Editor Play 实测 ≥ 200 FPS
2. Scene 刷格子工具可配置静态阻碍，NPC 正确绕行
3. 运行时调用 API 增删阻碍，NPC 路径正确更新
4. NPC 之间互相避让，不穿模、不卡死（对冲测试）
5. `OnObstacleAhead` 事件正确报告左/右/正前侧，示例脚本收到事件可播放对应动作（演示用颜色/旋转示意即可）
6. NPC 在斜坡地形行走始终贴地
7. 路径转弯平滑，无生硬直角
8. `Assets/PathFinding/` 拷贝到全新 Unity 2022 工程可正常工作

## 7. 风险与对策

| 风险 | 对策 |
|---|---|
| Editor Play 200 FPS 难度高（Editor 开销） | 实例化渲染压 DrawCall；调试 Gizmos 默认关闭；Job 化所有重计算；必要时提供「性能模式」开关隐藏 Scene 视图 |
| Burst 编译首次耗时 | 属一次性成本，文档说明 |
| RVO 1000 人全配对 O(n²) | 空间哈希限制邻居数（≤8），保证 O(n) |
| 1000 人同时请求寻路导致尖峰 | 请求队列分帧限流 + 相同目标区域共享路径 |

---

# 第二部分：NavMesh 大规模寻路系统（v2 扩展）

## 8. 概述

在**完整保留 v1 网格寻路系统全部功能**的前提下，新增基于 **Unity 内置导航网格（NavMesh）数据**的寻路子系统：利用 `NavMeshQuery` 在 C# Job 中多线程并行寻路，移动 / 避让 / 贴地等重计算全部 Burst + Jobs 化，主线程只做调度。目标：**1000 个 NPC 自由寻路 + 互相避让，Standalone Release ≥ 250 FPS**（Editor Play 尽力逼近，记录实测参考值）。

## 9. 已确认的关键决策（v2）

| 决策点 | 结论 |
|---|---|
| 与 v1 关系 | 独立子模块并存：`Assets/PathFinding/NavMesh/`，v1 网格系统代码零改动、功能全部保留 |
| NavMesh 数据来源 | Unity 内置 NavMesh + 官方包 com.unity.ai.navigation（`NavMeshSurface` 组件烘焙） |
| 寻路执行方式 | `NavMeshQuery`（`UnityEngine.Experimental.AI`）在 C# Job 内多线程并行 `CalculatePath`。**技术事实**：NavMeshQuery 底层为 native 调用，无法被 Burst 编译，寻路 Job 为「多线程 Job、非 Burst」；这是官方支持的标准用法（ECS 示例同） |
| 其余重计算 | 移动、RVO 避让、空间哈希等纯数学计算全部 Burst 编译，复用 v1 `SimulationJobs` |
| 不使用 NavMeshAgent | 主线程组件，1000 个实例性能不达标；本系统自研 Job 化移动 |
| 路径角点提取 | CalculatePath 得到多边形走廊后，用漏斗算法（string pulling）输出平滑角点；失败时回退多边形中心点 |
| 贴地方式 | Job 内 NavMesh 高度采样（`MapLocation` / `MoveAlongSurface`），贴合烘焙地形，不做物理射线 |
| 动态阻碍 | 两者都要：RVO 避让（默认常开）+ `NavMeshObstacle` 雕刻演示（可开关，限量同时激活，文档说明其主线程开销） |
| 帧率考核 | **Standalone Release ≥ 250 FPS**；Editor Play 尽力（记录实测值，不作为硬性验收） |
| 演示 | 新增独立 NavMeshDemo 场景，与 v1 Demo 场景并存互不影响 |

## 10. 功能需求（v2）

### N1 NavMesh 烘焙
- `Packages/manifest.json` 增加 com.unity.ai.navigation（官方包，非第三方插件）
- 演示场景用 `NavMeshSurface` 烘焙：起伏地形 + 静态障碍建筑，agent radius / height 适配 NPC 尺寸
- 提供编辑器菜单一键烘焙（及运行时 `BuildNavMesh()` 能力，供 PlayMode 测试使用）

### N2 NavMesh 数据访问
- 运行时通过 `NavMeshWorld.GetDefaultWorld()` 获取内置导航网格数据，零拷贝供 Job 访问
- 起点 / 终点用 `MapLocation` 就近吸附到 NavMesh；目标不可达时取最近可达点，保证 NPC 不卡死

### N3 Job 化寻路
- 路径请求队列分帧限流（默认每帧 ≤ 64 条，可配置），避免 1000 NPC 同时请求造成尖峰
- Job 内 `NavMeshQuery.CalculatePath` → 多边形走廊 → 漏斗算法输出路径角点，写入 agent 固定路点槽位
- 每个 worker 线程独立的 `NavMeshQuery` 实例，避免并发竞争

### N4 移动与避让
- 复用 v1 `SimulationJobs`（Burst）：pure pursuit 路径跟随 + 轻量 RVO + 空间哈希邻居查询 + 前方左/中/右检测
- 位置/速度双缓冲 SoA，主线程只调度、不碰数据

### N5 贴地
- Job 内 NavMesh 高度采样贴合烘焙地形起伏，无物理射线、无 `Physics` 依赖

### N6 躲避事件接口
- `NavMeshPathAgent` 组件暴露与 v1 一致的 `OnObstacleAhead` 事件（阻挡者、距离、Left/Right/Center 方位、相对速度），业务层自播动画

### N7 动态阻碍（演示）
- NPC 间避让默认走自研 RVO Job
- 演示场景提供可开关的 `NavMeshObstacle`（carve）动态障碍：限量同时激活，UI 标注其会触发主线程局部重烘焙

### N8 演示场景
- 编辑器菜单一键生成 `NavMeshDemo.unity`：烘焙好的地形 + 障碍、1000 NPC `DrawMeshInstanced` 渲染、随机漫游、右键指挥、FPS / 队列长度调试面板
- 与 v1 `Demo.unity` 并存，可分别打开测试

### N9 可移植性
- 子系统全部代码在 `Assets/PathFinding/NavMesh/` 内，仅依赖 Unity 内置包 + com.unity.ai.navigation
- README 增补 NavMesh 子系统接入步骤

## 11. 技术架构（v2 概要）

```
主线程                              Worker 线程 (Jobs)
┌──────────────────────┐          ┌────────────────────────────────┐
│ NavMeshPathManager   │          │ NavMeshPathfindJob (非Burst)    │
│  PathRequestQueue ───┼─────────▶│   NavMeshQuery.CalculatePath   │
│  NavMeshPathAgent    │          │   + 漏斗算法取角点              │
│  InstancedRenderer   │◀─────────┼│ BuildSpatialHashJob (Burst)    │
│  (躲避事件派发)       │  双缓冲   │ MoveAgentsJob (Burst, 复用 v1)  │
└──────────────────────┘          │ NavMeshSnapJob (非Burst, 高度)  │
                                  └────────────────────────────────┘
```

- `Assets/PathFinding/NavMesh/Runtime/`：NavMeshPathManager、NavMeshPathAgent、Core（数据结构/漏斗算法）、Jobs
- `Assets/PathFinding/NavMesh/Editor/`：一键烘焙 + 一键生成演示场景菜单
- `Assets/PathFinding/NavMesh/Demo/`：演示控制与渲染（渲染器尽量复用 v1）
- `Assets/PathFinding/NavMesh/Tests/`：PlayMode 冒烟测试

## 12. 验收标准（v2）

1. Standalone Release：1000 NPC 漫游 + 右键指挥，实测 ≥ 250 FPS；Editor Play 记录实测参考值
2. NPC 沿 NavMesh 正确寻路并绕开烘焙的静态障碍
3. NPC 间 RVO 避让不穿模、不卡死；`OnObstacleAhead` 正确报告左/右/正前方位
4. NPC 全程贴合烘焙地形起伏，无悬空 / 下陷
5. NavMeshObstacle 雕刻开关演示正常，开启时帧率下降可解释
6. v1 网格系统回归无损：原冒烟测试通过、`Demo.unity` 行为不变
7. `Assets/PathFinding/NavMesh/` 可整体拷贝到全新 Unity 2022 工程正常工作

## 13. 风险与对策（v2）

| 风险 | 对策 |
|---|---|
| NavMeshQuery 无法 Burst 编译 | 寻路本身多线程并行已足够快；计算密集的移动/避让用 Burst 弥补 |
| Editor Play 250 FPS 受编辑器开销限制 | 硬性考核以 Standalone Release 为准；Editor 给参考值 + 性能模式开关 |
| 漏斗算法实现复杂度 / 正确性 | 冒烟测试覆盖可达性与卡死检测；角点提取失败时回退多边形中心点路径 |
| NavMeshObstacle 雕刻触发主线程局部重烘焙 | 演示默认关闭，限量同时激活，UI 明确标注开销来源 |
| 1000 NPC 同时请求寻路尖峰 | 请求队列分帧限流（≤64/帧） |
| 烘焙与 GridConfig 数据冲突 | 两子系统数据完全独立，场景各自持有 |
