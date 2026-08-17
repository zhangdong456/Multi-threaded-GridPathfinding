# Multi-threaded GridPathfinding

基于 Unity 2022 + Burst Compiler + C# Job System 的可复用 NPC 大规模网格寻路系统：支持 **1000 个 NPC 同时寻路、互相避让（RVO）、斜坡贴地**，目标 Editor Play ≥ 200 FPS。

## 特性

- 八方向 A* 寻路（禁斜穿角、就近修正）+ DDA 视线拉直
- 批量寻路分帧限流调度，多线程 Job 执行
- RVO 动态避让 + 前方左/中/右检测与躲避事件
- 批量射线斜坡贴地
- 运行时动态阻碍 API（单格 / 矩形区域）
- 编辑器工具：Scene 刷阻碍格、一键生成演示场景
- `DrawMeshInstanced` 实例化渲染 1000 NPC 演示

## 环境

- Unity 2022.3.62f3
- Burst 1.8.18 / Collections 2.5.1 / Mathematics 1.3.2（均为 Unity 内置包，零第三方插件）
- 渲染管线：Built-in

## 目录结构

```
Assets/PathFinding/
├── Runtime/                  # 运行时核心（asmdef GridPathfinding.Runtime）
│   ├── GridManager.cs        # 单例调度器：Update 调度 Jobs、LateUpdate 完成并派发事件
│   ├── NpcAgent.cs           # 业务接口组件：SetDestination / OnObstacleAhead 事件
│   ├── Core/                 # GridConfig（ScriptableObject 网格数据）、PathData、AStarSolver
│   └── Jobs/                 # PathfindBatchJob、SimulationJobs（RVO 移动 / 空间哈希 / 贴地）
├── Editor/                   # 编辑器工具
│   ├── GridPaintWindow.cs    # 菜单 GridPathfinding/Grid Painter：Scene 刷阻碍格
│   └── DemoSceneBuilder.cs   # 菜单 GridPathfinding/Create Demo Scene：一键生成演示场景
├── Demo/                     # 演示场景与脚本（1000 NPC 漫游 / 指挥 / 动态阻碍 / FPS 面板）
└── Tests/PlayMode/           # 1000 agent / 600 帧冒烟测试
```

## 快速开始

1. 用 Unity 2022.3 打开本项目。
2. 菜单 `GridPathfinding/Create Demo Scene` 一键生成演示场景，或直接打开 `Assets/PathFinding/Demo/Demo.unity`。
3. 进入 Play 模式：1000 个 NPC 自动漫游，右键指挥移动，左键拖动刷动态阻碍。

## 接入自己的项目

将 `Assets/PathFinding` 整个目录拷入你的工程，详细接入文档见 `Assets/PathFinding/README.md`。

核心用法：

```csharp
// 注册 agent
var agent = npcGameObject.AddComponent<NpcAgent>();

// 设置目标点
agent.SetDestination(targetPosition);

// 订阅躲避事件（前方有障碍时触发，side 指示障碍方位）
agent.OnObstacleAhead += info => { /* info.side: Left / Right / Center */ };

// 运行时动态阻碍
GridManager.Instance.SetCellBlocked(x, z, true);
GridManager.Instance.SetRectBlocked(x, z, w, h, true);
```

## 测试

```bash
Unity.exe -batchmode -nographics -runTests -testPlatform PlayMode \
  -projectPath <本项目路径> -testResults Logs/testresults.xml
```

## 更多文档

- `PRD.md` — 需求与验收标准
- `BurstJobsGuide.md` — Burst + Jobs 入门教程与本 Demo 调用解析
- `project_context.md` — 项目上下文与已知坑点
