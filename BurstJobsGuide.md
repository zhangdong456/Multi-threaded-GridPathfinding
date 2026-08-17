# Burst Compiler + C# Job System 入门与本项目实战解析

面向零基础的读者：先讲清"是什么、为什么"，再用最小示例讲"怎么用"，最后逐行级拆解本 Demo（1000 NPC 寻路避让）里的关键调用。

---

## 1. 这两个东西分别是什么

### 1.1 C# Job System（Unity.Jobs）

Unity 官方的多线程框架。核心思想：

- 你把一段计算封装成一个 **struct**（叫 Job），实现 `IJob` 或 `IJobParallelFor` 接口；
- 主线程调用 `Schedule()` 把 Job 扔进 Unity 管理的 **worker 线程池**执行，主线程可以继续干别的；
- 用 `JobHandle` 表示"这个 Job 的完成凭证"，可以链式表达依赖（B 依赖 A 完成），最后在需要的时候 `Complete()` 等待结果。

它解决的不是"算得更快"，而是"**让多核 CPU 一起算**"，把每帧的重计算从主线程挪走。

### 1.2 Burst Compiler（Unity.Burst）

一个基于 LLVM 的编译器，把 C# Job 的 `Execute()` 编译成高度优化的原生机器码（SIMD 向量化、循环展开等）。用法就是在 Job struct 上打一个标记：

```csharp
[BurstCompile]
public struct MyJob : IJob { ... }
```

典型提速 5~50 倍。代价是严格限制：Burst 编译的代码只能用 **blittable 值类型**（`int`、`float`、`float3`、纯 struct……），不能碰任何托管对象（类、字符串、委托、`UnityEngine.Object` 等）。

### 1.3 为什么它俩是黄金搭档

- Job System 给你**并行度**（多线程）；
- Burst 给你**单线程内的极致速度**（原生码 + SIMD）；
- `Unity.Collections` 的 Native 容器（`NativeArray` 等）是它俩之间**共享数据的安全通道**——非托管内存，worker 线程可直接读写，且有安全系统做数据竞争检测。

三者合称 "DOTS 技术栈的性能底座"。本项目不用 ECS，只用这三个包：`com.unity.burst`、`com.unity.collections`、`com.unity.mathematics`（见 `Packages/manifest.json`）。

---

## 2. 最小可运行示例

一个"把数组每个元素 ×2"的并行 Job，涵盖 80% 的日常用法：

```csharp
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using UnityEngine;

[BurstCompile]
struct DoubleJob : IJobParallelFor   // 并行版：每个下标执行一次 Execute(i)
{
    public NativeArray<float> data;  // Native 容器：托管/Job 之间的桥梁

    public void Execute(int i)
    {
        data[i] = data[i] * 2f;
    }
}

public class Demo : MonoBehaviour
{
    void Start()
    {
        // 1. 分配 Native 容器（Allocator.Persistent = 长期存活，必须手动 Dispose）
        var data = new NativeArray<float>(1000, Allocator.Persistent);
        for (int i = 0; i < data.Length; i++) data[i] = i;

        // 2. 填充 Job 字段并调度
        var job = new DoubleJob { data = data };
        JobHandle handle = job.Schedule(data.Length, 64); // 64 = batch size，每个 worker 一次领 64 个下标

        // 3. 等待完成（这期间主线程本可以做别的事）
        handle.Complete();

        Debug.Log(data[999]); // 1998

        // 4. 释放，否则内存泄漏（编辑器里会有泄漏报警）
        data.Dispose();
    }
}
```

四个固定步骤：**分配 Native 容器 → new Job 填字段 → Schedule 拿 JobHandle → Complete 等结果 → 用完后 Dispose**。

---

## 3. 核心概念详解

### 3.1 Job 的三种常见接口

| 接口 | Execute 签名 | 用途 |
|---|---|---|
| `IJob` | `Execute()` | 单线程跑一整个任务（如本项目的建哈希、批量寻路） |
| `IJobParallelFor` | `Execute(int index)` | 按数组下标并行（如 1000 个 NPC 的移动、贴地） |
| `IJobParallelForBatch` | `Execute(int start, int count)` | 一次处理一段，本项目未用 |

### 3.2 Schedule 与 JobHandle 依赖链

```csharp
JobHandle hA = jobA.Schedule();
JobHandle hB = jobB.Schedule(hA);        // B 等 A 完成后才开始
JobHandle hC = jobC.Schedule(count, 64, hB); // 并行 Job 同理，第三个参数传依赖
hC.Complete();                            // 只等最后一个，前面的自动被等待
```

**这是本项目最重要的手法**：`Update()` 里把 5 个 Job 串成一条链丢给 worker 线程，主线程不等；到 `LateUpdate()` 才 `Complete()`。中间这段时间主线程在跑渲染、其他脚本，worker 线程在并行算 NPC——主线程几乎零开销。

### 3.3 Native 容器与 Allocator

| Allocator | 生命周期 | 适用 |
|---|---|---|
| `Allocator.Temp` | 一帧内（实际是当前作用域，最快） | Job 内部的临时 scratch，Execute 返回前必须 Dispose |
| `Allocator.TempJob` | ≤ 4 帧 | 跨帧的 Job 中间产物；**主线程同步 Complete 的 Job 内不能用**（见 5.3 坑点） |
| `Allocator.Persistent` | 永久 | 常驻数据（本项目所有 agent 状态数组），必须手动 Dispose |

**铁律：谁分配谁释放。** `Allocator.Persistent` 忘记 Dispose 就是泄漏（编辑器 Console 会报 "A Native Collection has not been disposed"）。

### 3.4 [ReadOnly] / [WriteOnly] 与数据竞争安全系统

Job 字段上的标记不只是文档：

```csharp
[ReadOnly] public NativeArray<float3> positionsIn;  // 我只读它
public NativeArray<float3> positionsOut;            // 我会写它
```

Unity 的 Job 安全系统会在**编辑器/开发包**里自动检测：

- 两个并行 Job 同时写同一个容器 → 报错；
- 主线程在 Job 未完成时读写该容器 → 报错（所以访问前必须 `Complete()`）；
- 并行 Job 中两个线程写同一容器且没标 `[WriteOnly]`/`NativeDisableParallelWriteRestriction` → 报错。

标记 `[ReadOnly]` 还允许"多个 Job 同时读"不冲突。**写完数据竞争 bug 的第一步就是检查这些标记标对了没有。**

### 3.5 Burst 的限制（写 Job 前必看）

`Execute()` 能触及的代码里**不允许**出现：

- 托管类型：class 实例、string、delegate、泛型里的托管参数；
- UnityEngine API：`Debug.Log`（Release 下被剥离但别依赖）、`Physics.Raycast`、`transform` 等；
- 异常、lock、`try/catch`（部分支持，别用）。

替代方案：

- 向量/数学用 `Unity.Mathematics`：`float3`、`math.distance`、`math.floor`……SIMD 友好；
- 射线检测用 `RaycastCommand.ScheduleBatch`（Unity 把 PhysX 射线也做成了 Job 接口，见 4.4）；
- 纯静态 struct 方法可以被 Burst **内联调用**（本项目的 `AStarSolver` 就是这样，见 5.2）。

---

## 4. 本 Demo 的完整 Job 链路（GridManager.cs）

所有调度集中在 `Assets/PathFinding/Runtime/GridManager.cs`。每帧数据流：

```
Update()                                                    LateUpdate()
  │                                                            │
  ├─ ① NeedRepath 的 agent 重新入队（主线程，纯托管 Queue）      │
  ├─ ② 出队 ≤32 个请求 → PathfindBatchJob                     │
  │      .Schedule().Complete()  ← 同步执行，当场算完            │
  ├─ ③ 路点写回每个 agent 的固定槽位 _pathPool                  │
  └─ ④ 链式调度（全部异步，主线程立即返回）：                     │
        BuildSpatialHashJob (IJob)                             │
          → MoveAgentsJob (IJobParallelFor, 1000 并行)          │
            → BuildRaycastCommandsJob (IJobParallelFor)         │
              → RaycastCommand.ScheduleBatch (引擎内部并行射线)   │
                → ApplyGroundJob (IJobParallelFor)              │
                    只存下 _chainHandle ──────────────────→ ⑤ CompleteChain()
                                                            交换双缓冲 → 派发躲避事件
```

关键代码（`GridManager.Update()`，GridManager.cs:256-325）：

```csharp
JobHandle h = buildHash.Schedule();          // 链头：无依赖
h = move.Schedule(_agentCount, 64, h);       // 并行 1000 个 agent，依赖哈希建完
h = buildRays.Schedule(_agentCount, 64, h);  // 依赖移动完的新位置
h = RaycastCommand.ScheduleBatch(commands, hits, 32, h); // 批量射线
h = ground.Schedule(_agentCount, 64, h);     // 把射线结果写回 y
_chainHandle = h;                            // 不 Complete！主线程直接去渲染
```

到 `LateUpdate()`（GridManager.cs:376-384）才等待并交换双缓冲：

```csharp
_chainHandle.Complete();
(_posCur, _posNext) = (_posNext, _posCur);   // 元组交换引用，零拷贝
```

**为什么要 Update 调度 / LateUpdate 完成？** 如果 Schedule 后立刻 Complete，主线程会空转等 worker——多线程白开了。间隔期间主线程做逻辑和渲染提交，worker 并行算模拟，这才是收益来源。

---

## 5. 各个 Job 内部解析

### 5.1 MoveAgentsJob（SimulationJobs.cs:61-308）——最复杂的一个

`IJobParallelFor`，1000 个 agent 分到所有 CPU 核心并行执行。每个 `Execute(i)` 做：

1. **纯追踪（pure pursuit）沿路径前进**：沿剩余折线累计长度，取前方 `lookahead` 米的点作为转向目标（SimulationJobs.cs:164-186）；
2. **邻居扫描**：扫空间哈希 3×3 格子（SimulationJobs.cs:207-271）；
3. **轻量 RVO 避让**：预测相对运动轨迹 `p(t) = relP + relV·t` 在 `timeHorizon` 内的最近点，若会撞则按紧迫度 `1/tca` 加权推离（SimulationJobs.cs:234-250），最后只取一半修正量——这就是 "Reciprocal" 的含义（SimulationJobs.cs:273-281）；
4. **前方障碍左/右分类**：±45° 锥内找最近的"静止或朝我走来"的邻居，用叉积符号判左右（SimulationJobs.cs:283-299）；
5. **积分写回**（SimulationJobs.cs:301-306）。

**双缓冲防竞争**（重点）：`IJobParallelFor` 里 1000 个线程同时跑，如果 agent A 读了 agent B 正在写的位置就是数据竞争。所以：

- 所有"读别人"的地方只读 `positionsIn / velocitiesIn`（帧初快照，标 `[ReadOnly]`）；
- 自己的新状态写 `positionsOut / velocitiesOut`；
- 每个分支都必须写输出（注释 SimulationJobs.cs:106-113："Outputs must always be written so the double-buffer swap stays coherent"）；
- 帧末主线程交换两个数组的**引用**。

这是并行模拟的通用范式：**读快照、写新缓冲、帧末交换**。

### 5.2 BuildSpatialHashJob（SimulationJobs.cs:27-48）

`IJob`（单线程）。把每个活跃 agent 按位置哈希进 `NativeParallelMultiHashMap<int, int>`（key = 哈希格，value = agent 下标，一对多）。

**为什么不能并进 MoveAgentsJob？** `IJobParallelFor` 的 Execute 里不允许向普通哈希表并发写入（会竞争），也不允许分配 Temp 容器。所以"建哈希"和"用哈希"必须拆成两个 Job，用 JobHandle 串起来。

哈希函数是经典的位运算散列（SimulationJobs.cs:11-17），把 (x, z) 格坐标压成一个 int key。

### 5.3 PathfindBatchJob（PathfindBatchJob.cs）——含本项目最大坑点

`IJob`，一批（≤32）寻路请求在一个 Job 里顺序跑完 A*。注意它的调用方式不同（GridManager.cs:229）：

```csharp
pathJob.Schedule().Complete();  // 同步：调度后立刻完成
```

为什么要同步？寻路结果要马上写回 `_pathPool` 供本帧 MoveAgentsJob 使用，而且批量小（32 个请求）、主线程等得起，省一次上下文切换。

**坑点（PathfindBatchJob.cs:33-38 注释）**：这个 Job 虽然是 `Schedule()`，但立即 `.Complete()` 会在**主线程**上同步执行，此时 `IsExecutingJob == false`，如果在 Execute 里用 `Allocator.TempJob` 分配容器会直接抛 `InvalidOperationException`（"Jobs can only create Temp memory"）。所以 scratch 容器一律用 `Allocator.Temp`：

```csharp
var raw = new NativeList<int2>(256, Allocator.Temp);  // 对
// var raw = new NativeList<int2>(256, Allocator.TempJob);  // 必崩
```

**AStarSolver 为什么没挂 [BurstCompile]**：`AStarSolver.Solve(...)` 是普通静态方法，被 Burst Job 的 Execute **内联调用**就已经享受了 Burst 编译。如果给它自己挂 `[BurstCompile]`，它会被当成 direct-call 入口函数，而 Burst 不允许入口函数按值传 struct 参数，直接报 BC1064/BC1067。规则一句话：**helper 函数别挂标记，靠 Job 内联。**

### 5.4 贴地三连（SimulationJobs.cs:315-367）

斜坡贴地用 Unity 官方的批量射线 Job 接口，分三步：

1. `BuildRaycastCommandsJob`：为每个 agent 生成一条从头顶 2m 向下的 `RaycastCommand`；
2. `RaycastCommand.ScheduleBatch(commands, hits, 32, h)`：**这不是你写的 Job**，是引擎把一批射线丢给 worker 线程走 PhysX，第三个参数 32 是每批射线数；
3. `ApplyGroundJob`：读 `hits[i]`，命中（`colliderInstanceID != 0`）就把 `positions.y` 改成命中点高度；没命中保持原 Y。

---

## 6. 主线程与 Job 的边界纪律（GridManager 的设计）

读 `GridManager.cs` 时抓住三条纪律，就懂了所有"看起来多余"的代码：

1. **任何公开 API 先 `CompleteChain()`**。`GetAgentPosition`、`SetCellBlocked`、`RegisterAgent` 等（GridManager.cs:394-505）开头都有 `CompleteChain()`——安全系统规定 Job 没完成时主线程碰容器会报错，所以读前先等待。这也是"读取返回的是最近一次完成的状态"的含义。
2. **`_goals` 数组只有主线程碰**，所以 `RequestPath`（GridManager.cs:448-455）不用 Complete 就能写。
3. **容器全部 `Allocator.Persistent` 常驻，逐帧零 GC 分配**：所有 NativeArray 在 `Awake` 分配、`OnDestroy` 释放（GridManager.cs:159-177），扩容只在注册时双倍增长（`GrowCapacity`，GridManager.cs:594-627）。

---

## 7. 调试与验证工具

- **Jobs Debugger**：菜单 `Jobs > Debugger`（2022 在 `Window > Analysis` 附近），开关安全系统、查看 worker 状态。
- **Burst Inspector**：菜单 `Jobs > Burst > Open Inspector`，能看到每个 Burst Job 编译出的汇编/优化情况。
- **Burst AOT 设置**：`Jobs > Burst > Open Settings`，编辑器里可临时关掉 Burst 对比性能（`Enable Burst Compilation`）。
- **排错口诀**：
  - `InvalidOperationException: ... previously scheduled ... reads/writes` → 有 Job 没 Complete 就碰了它的容器，或依赖链漏传 JobHandle；
  - `A Native Collection has not been disposed` → Persistent 容器忘 Dispose；
  - BC1xxx 编译错 → Burst 限制被触犯（见 3.5），最常见是 Job 里碰了托管类型。

---

## 8. 动手练习建议

1. 在 `SimulationSmokeTest`（`Assets/PathFinding/Tests/PlayMode/SimulationSmokeTest.cs`）里打断点，跟一帧 `GridManager.Update()`，看 5 个 JobHandle 如何传递；
2. 把 `MoveAgentsJob` 的 `[BurstCompile]` 注释掉跑一遍，再打开跑一遍，用 Profiler 对比 `MoveAgentsJob` 耗时——直观感受 Burst 的威力；
3. 故意把 `positionsOut` 改成 `positionsIn` 看安全系统报什么错（改完记得改回来）；
4. 试写一个 `IJobParallelFor`：给所有 agent 的速度 ×1.5，体验从分配容器到 Complete 的完整流程。

---

## 附：本项目 Job 速查表

| Job | 接口 | 位置 | 职责 |
|---|---|---|---|
| `PathfindBatchJob` | IJob（同步 Complete） | Jobs/PathfindBatchJob.cs | 批量 A* 寻路 + 路径拉直 |
| `BuildSpatialHashJob` | IJob | Jobs/SimulationJobs.cs:27 | 重建空间哈希 |
| `MoveAgentsJob` | IJobParallelFor | Jobs/SimulationJobs.cs:61 | 纯追踪 + RVO 避让 + 障碍侧向检测 |
| `BuildRaycastCommandsJob` | IJobParallelFor | Jobs/SimulationJobs.cs:315 | 填充批量射线命令 |
| `RaycastCommand.ScheduleBatch` | 引擎内置 | GridManager.cs:310 | 并行 PhysX 射线 |
| `ApplyGroundJob` | IJobParallelFor | Jobs/SimulationJobs.cs:349 | 射线结果写回 Y（贴地） |
