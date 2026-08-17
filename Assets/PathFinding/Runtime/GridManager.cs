using System.Collections.Generic;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace GridPathfinding
{
    /// <summary>
    /// Central scheduler. Owns all agent SoA native containers, the path-request
    /// queue and the per-frame job chain:
    ///
    ///   Update():
    ///     1. requeue agents whose state is NeedRepath (lazy dynamic-obstacle repath)
    ///     2. dequeue up to maxPathRequestsPerFrame requests, run PathfindBatchJob
    ///        (scheduled + completed on the spot; batches are tiny)
    ///     3. copy resulting waypoints into each agent's fixed slot of the path pool
    ///     4. schedule the simulation chain:
    ///        BuildSpatialHashJob -> MoveAgentsJob -> BuildRaycastCommandsJob
    ///        -> RaycastCommand.ScheduleBatch -> ApplyGroundJob
    ///   LateUpdate():
    ///     5. complete the chain, swap the position/velocity double buffers,
    ///        then fire NpcAgent.OnObstacleAhead events (per-agent cooldown)
    ///
    /// Public read/write APIs complete the pending chain first, so they are safe
    /// to call from any script at any time (reads return last-completed state).
    ///
    /// Agent indices are stable: UnregisterAgent returns the index to a free
    /// list instead of swap-back, so no remapping events are ever needed.
    ///
    /// DefaultExecutionOrder(-100) makes this component's Update/LateUpdate run
    /// before regular scripts, so NpcAgent can safely read state in LateUpdate.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class GridManager : MonoBehaviour
    {
        public static GridManager Instance { get; private set; }

        [Header("Grid")]
        public GridConfig config;
        public LayerMask groundMask = 1; // built-in "Default" layer

        [Header("Pathfinding")]
        public int maxPathRequestsPerFrame = 32;

        [Header("Agents")]
        public int initialAgentCapacity = 1200;
        public float neighborRadius = 2f;
        public float timeHorizon = 1.5f;

        [Header("Debug")]
        public bool drawGizmos;

        /// <summary>Fixed waypoint slot size per agent in the shared path pool.</summary>
        public const int MaxWaypointsPerRequest = 128;

        // Spatial hash cell size. The neighbor query scans a 3x3 block of cells,
        // so this must be >= neighborRadius and >= the largest detectRange in
        // use, otherwise far candidates can be missed.
        const float HashCellSize = 3f;
        const float RayStartHeight = 2f;
        const float RayDistance = 10f;

        // ---- grid data ----
        NativeArray<byte> _blockedNative;
        int _width, _height;
        float _cellSize;
        float2 _originXZ;

        // ---- agent SoA (length = _capacity, high-water mark = _agentCount) ----
        int _capacity;
        int _agentCount;
        NativeList<int> _freeIndices;
        NativeArray<byte> _active;
        NativeArray<float3> _posCur, _posNext; // double buffered
        NativeArray<float3> _velCur, _velNext; // double buffered
        NativeArray<float> _speeds;
        NativeArray<float> _radii;
        NativeArray<float> _detectRanges;
        NativeArray<float> _cooldownTimers;
        NativeArray<float2> _goals;            // main-thread only (last requested goal)
        NativeArray<byte> _states;
        NativeArray<int> _pathOffset;
        NativeArray<int> _pathCount;
        NativeArray<int> _currentWaypoint;
        NativeArray<float2> _pathPool;         // _capacity * MaxWaypointsPerRequest
        NativeArray<byte> _obstacleSides;
        NativeArray<float> _obstacleDistances;
        NativeArray<int> _obstacleAgentIndices;
        NpcAgent[] _npcMap;                    // index -> owning component (may be null)

        // ---- spatial hash ----
        NativeParallelMultiHashMap<int, int> _spatialMap;

        // ---- path batching ----
        Queue<PathRequest> _pendingRequests; // struct queue: no per-op GC after warmup
        NativeArray<PathRequest> _requestBuffer;
        NativeArray<PathResult> _resultBuffer;
        NativeArray<float2> _batchWaypointPool;

        // ---- ground snap ----
        NativeArray<RaycastCommand> _rayCommands;
        NativeArray<RaycastHit> _rayHits;

        JobHandle _chainHandle;
        bool _chainPending;
        bool _initialized;

        void Awake()
        {
            if (Instance != null && Instance != this)
            {
                Destroy(gameObject);
                return;
            }
            Instance = this;

            if (config == null)
            {
                Debug.LogWarning("[GridPathfinding] GridManager has no GridConfig assigned; using an empty default 200x200 grid.", this);
                config = ScriptableObject.CreateInstance<GridConfig>();
                config.Resize(config.width, config.height); // allocates blocked
            }

            _width = config.width;
            _height = config.height;
            _cellSize = config.cellSize;
            _originXZ = new float2(config.origin.x, config.origin.z);

            _blockedNative = new NativeArray<byte>(_width * _height, Allocator.Persistent);
            SyncBlockedFromConfig();

            _capacity = Mathf.Max(1, initialAgentCapacity);
            _agentCount = 0;
            _freeIndices = new NativeList<int>(64, Allocator.Persistent);
            AllocateAgentArrays(_capacity);

            _npcMap = new NpcAgent[_capacity];
            _spatialMap = new NativeParallelMultiHashMap<int, int>(_capacity, Allocator.Persistent);

            _pendingRequests = new Queue<PathRequest>(64);
            int batch = Mathf.Max(1, maxPathRequestsPerFrame);
            _requestBuffer = new NativeArray<PathRequest>(batch, Allocator.Persistent);
            _resultBuffer = new NativeArray<PathResult>(batch, Allocator.Persistent);
            _batchWaypointPool = new NativeArray<float2>(batch * MaxWaypointsPerRequest, Allocator.Persistent);

            _rayCommands = new NativeArray<RaycastCommand>(_capacity, Allocator.Persistent);
            _rayHits = new NativeArray<RaycastHit>(_capacity, Allocator.Persistent);

            _initialized = true;
        }

        void OnDisable()
        {
            // Never leave a scheduled chain dangling while disabled.
            CompleteChain();
        }

        void OnDestroy()
        {
            CompleteChain();
            if (Instance == this)
                Instance = null;
            if (!_initialized)
                return;

            DisposeIfCreated(ref _blockedNative);
            _freeIndices.Dispose();
            DisposeAgentArrays();
            _spatialMap.Dispose();
            DisposeIfCreated(ref _requestBuffer);
            DisposeIfCreated(ref _resultBuffer);
            DisposeIfCreated(ref _batchWaypointPool);
            DisposeIfCreated(ref _rayCommands);
            DisposeIfCreated(ref _rayHits);
            _initialized = false;
        }

        // ------------------------------------------------------------------
        // Per-frame scheduling
        // ------------------------------------------------------------------

        void Update()
        {
            if (!_initialized)
                return;
            // The chain scheduled last frame was completed in LateUpdate, so all
            // native containers are safe to touch on the main thread here.
            float dt = Time.deltaTime;

            // 1. Lazy re-path: agents that walked into a newly blocked cell.
            for (int i = 0; i < _agentCount; i++)
            {
                if (_active[i] != 0 && _states[i] == AgentState.NeedRepath)
                {
                    _states[i] = AgentState.Idle;
                    _pendingRequests.Enqueue(new PathRequest { agentIndex = i, goal = _goals[i] });
                }
            }

            // 2+3. Solve a bounded batch of path requests on the spot.
            int n = 0;
            int maxBatch = Mathf.Min(maxPathRequestsPerFrame, _requestBuffer.Length);
            while (n < maxBatch && _pendingRequests.Count > 0)
            {
                PathRequest req = _pendingRequests.Dequeue();
                int ai = req.agentIndex;
                if (ai < 0 || ai >= _agentCount || _active[ai] == 0)
                    continue;
                float3 p = _posCur[ai];
                req.start = new float2(p.x, p.z);
                _requestBuffer[n++] = req;
            }
            if (n > 0)
            {
                var pathJob = new PathfindBatchJob
                {
                    blocked = _blockedNative,
                    width = _width,
                    height = _height,
                    cellSize = _cellSize,
                    originXZ = _originXZ,
                    requests = _requestBuffer,
                    results = _resultBuffer,
                    waypointPool = _batchWaypointPool,
                    maxWaypointsPerRequest = MaxWaypointsPerRequest,
                    requestCount = n
                };
                pathJob.Schedule().Complete();

                for (int r = 0; r < n; r++)
                {
                    PathResult res = _resultBuffer[r];
                    int ai = res.agentIndex;
                    if (ai < 0 || ai >= _agentCount || _active[ai] == 0)
                        continue;
                    if (res.status == PathStatus.Success && res.waypointCount > 0)
                    {
                        _pathPool.GetSubArray(ai * MaxWaypointsPerRequest, res.waypointCount)
                            .CopyFrom(_batchWaypointPool.GetSubArray(res.waypointStart, res.waypointCount));
                        _pathCount[ai] = res.waypointCount;
                        _currentWaypoint[ai] = 0;
                        _states[ai] = AgentState.Moving;
                    }
                    else
                    {
                        // No path / already at goal / invalid endpoint: stay idle.
                        _pathCount[ai] = 0;
                        _states[ai] = AgentState.Idle;
                    }
                }
            }

            // 4. Simulation chain; completed in LateUpdate so the main thread
            //    does not spin while the workers run.
            if (_agentCount > 0)
            {
                var buildHash = new BuildSpatialHashJob
                {
                    positions = _posCur,
                    active = _active,
                    spatialMap = _spatialMap,
                    hashCellSize = HashCellSize
                };
                JobHandle h = buildHash.Schedule();

                var move = new MoveAgentsJob
                {
                    dt = dt,
                    width = _width,
                    height = _height,
                    cellSize = _cellSize,
                    originXZ = _originXZ,
                    hashCellSize = HashCellSize,
                    neighborRadius = neighborRadius,
                    timeHorizon = timeHorizon,
                    maxNeighbors = 8,
                    blocked = _blockedNative,
                    active = _active,
                    waypointPool = _pathPool,
                    pathOffset = _pathOffset,
                    pathCount = _pathCount,
                    speeds = _speeds,
                    radii = _radii,
                    detectRanges = _detectRanges,
                    spatialMap = _spatialMap,
                    positionsIn = _posCur,
                    velocitiesIn = _velCur,
                    positionsOut = _posNext,
                    velocitiesOut = _velNext,
                    currentWaypointIndex = _currentWaypoint,
                    states = _states,
                    obstacleSides = _obstacleSides,
                    obstacleDistances = _obstacleDistances,
                    obstacleAgentIndices = _obstacleAgentIndices
                };
                h = move.Schedule(_agentCount, 64, h);

                var buildRays = new BuildRaycastCommandsJob
                {
                    positions = _posNext,
                    active = _active,
                    commands = _rayCommands,
                    layerMask = groundMask.value,
                    rayStartHeight = RayStartHeight,
                    rayDistance = RayDistance
                };
                h = buildRays.Schedule(_agentCount, 64, h);

                h = RaycastCommand.ScheduleBatch(
                    _rayCommands.GetSubArray(0, _agentCount),
                    _rayHits.GetSubArray(0, _agentCount),
                    32, h);

                var ground = new ApplyGroundJob
                {
                    hits = _rayHits,
                    active = _active,
                    positions = _posNext
                };
                h = ground.Schedule(_agentCount, 64, h);

                _chainHandle = h;
                _chainPending = true;
            }
        }

        void LateUpdate()
        {
            if (!_initialized)
                return;

            // 5. Complete the chain, publish the fresh state, fire events.
            CompleteChain();

            float dt = Time.deltaTime;
            for (int i = 0; i < _agentCount; i++)
            {
                if (_active[i] == 0)
                    continue;
                if (_cooldownTimers[i] > 0f)
                    _cooldownTimers[i] -= dt;

                byte side = _obstacleSides[i];
                if (side == (byte)ObstacleSide.None || _cooldownTimers[i] > 0f)
                    continue;

                NpcAgent npc = _npcMap[i];
                if (npc == null)
                    continue;

                int otherIdx = _obstacleAgentIndices[i];
                NpcAgent other = null;
                Vector3 relVel = Vector3.zero;
                if (otherIdx >= 0 && otherIdx < _agentCount)
                {
                    other = _npcMap[otherIdx];
                    relVel = (Vector3)(_velCur[otherIdx] - _velCur[i]);
                }

                npc.RaiseObstacleAhead(new NpcAgent.ObstacleInfo
                {
                    other = other,
                    distance = _obstacleDistances[i],
                    side = (ObstacleSide)side,
                    relativeVelocity = relVel
                });
                _cooldownTimers[i] = npc.obstacleEventCooldown;
            }
        }

        /// <summary>
        /// Completes the pending job chain (if any) and swaps the position /
        /// velocity double buffers so _posCur/_velCur hold the latest state.
        /// </summary>
        void CompleteChain()
        {
            if (!_chainPending)
                return;
            _chainHandle.Complete();
            _chainPending = false;
            (_posCur, _posNext) = (_posNext, _posCur);
            (_velCur, _velNext) = (_velNext, _velCur);
        }

        // ------------------------------------------------------------------
        // Public API
        // ------------------------------------------------------------------

        /// <summary>Number of path requests still waiting in the queue (debug HUD / tests).</summary>
        public int PendingPathRequests => _initialized ? _pendingRequests.Count : 0;

        /// <summary>Registers an agent; returns a stable index (reused via a free list).</summary>
        public int RegisterAgent(float radius, float speed, float detectRange, Vector3 startPos)
        {
            CompleteChain();

            int idx;
            if (_freeIndices.Length > 0)
            {
                idx = _freeIndices[_freeIndices.Length - 1];
                _freeIndices.RemoveAtSwapBack(_freeIndices.Length - 1);
            }
            else
            {
                idx = _agentCount++;
                if (idx >= _capacity)
                    GrowCapacity(Mathf.Max(_capacity * 2, idx + 1)); // doubling; registration-time only
            }

            _active[idx] = 1;
            _posCur[idx] = startPos;
            _posNext[idx] = startPos;
            _velCur[idx] = float3.zero;
            _velNext[idx] = float3.zero;
            _speeds[idx] = speed;
            _radii[idx] = radius;
            _detectRanges[idx] = detectRange;
            _goals[idx] = new float2(startPos.x, startPos.z);
            _states[idx] = AgentState.Idle;
            _pathOffset[idx] = idx * MaxWaypointsPerRequest;
            _pathCount[idx] = 0;
            _currentWaypoint[idx] = 0;
            _obstacleSides[idx] = (byte)ObstacleSide.None;
            _obstacleDistances[idx] = 0f;
            _obstacleAgentIndices[idx] = -1;
            _cooldownTimers[idx] = 0f;
            return idx;
        }

        /// <summary>Deactivates an agent and returns its index to the free pool.</summary>
        public void UnregisterAgent(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return;
            CompleteChain();
            _active[agentIndex] = 0;
            _states[agentIndex] = AgentState.Idle;
            _velCur[agentIndex] = float3.zero;
            _velNext[agentIndex] = float3.zero;
            _pathCount[agentIndex] = 0;
            _obstacleSides[agentIndex] = (byte)ObstacleSide.None;
            _npcMap[agentIndex] = null;
            _freeIndices.Add(agentIndex);
        }

        /// <summary>Queues a path request; processed within the next frames (bounded per frame).</summary>
        public void RequestPath(int agentIndex, Vector3 goalWorldPos)
        {
            if (!IsValidAgent(agentIndex))
                return;
            var goal = new float2(goalWorldPos.x, goalWorldPos.z);
            _goals[agentIndex] = goal; // main-thread only array: safe without completing jobs
            _pendingRequests.Enqueue(new PathRequest { agentIndex = agentIndex, goal = goal });
        }

        public Vector3 GetAgentPosition(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return Vector3.zero;
            CompleteChain();
            return _posCur[agentIndex];
        }

        public Vector3 GetAgentVelocity(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return Vector3.zero;
            CompleteChain();
            return _velCur[agentIndex];
        }

        public bool IsAgentMoving(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return false;
            CompleteChain();
            return _states[agentIndex] == AgentState.Moving;
        }

        public void SetCellBlocked(int x, int z, bool blocked)
        {
            if (config == null || !config.InBounds(x, z))
                return;
            CompleteChain();
            config.SetBlocked(x, z, blocked);
            _blockedNative[config.Index(x, z)] = blocked ? (byte)1 : (byte)0;
        }

        public void SetRectBlocked(int x0, int z0, int x1, int z1, bool blocked)
        {
            if (config == null)
                return;
            CompleteChain();
            int minX = Mathf.Clamp(Mathf.Min(x0, x1), 0, _width - 1);
            int maxX = Mathf.Clamp(Mathf.Max(x0, x1), 0, _width - 1);
            int minZ = Mathf.Clamp(Mathf.Min(z0, z1), 0, _height - 1);
            int maxZ = Mathf.Clamp(Mathf.Max(z0, z1), 0, _height - 1);
            for (int z = minZ; z <= maxZ; z++)
            for (int x = minX; x <= maxX; x++)
            {
                config.SetBlocked(x, z, blocked);
                _blockedNative[z * _width + x] = blocked ? (byte)1 : (byte)0;
            }
        }

        // ------------------------------------------------------------------
        // Internal API (NpcAgent)
        // ------------------------------------------------------------------

        internal void BindAgent(int agentIndex, NpcAgent npc)
        {
            if (agentIndex >= 0 && agentIndex < _npcMap.Length)
                _npcMap[agentIndex] = npc;
        }

        /// <summary>Immediately stops an agent: clears its path and velocity.</summary>
        internal void ClearPath(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return;
            CompleteChain();
            _pathCount[agentIndex] = 0;
            _currentWaypoint[agentIndex] = 0;
            _states[agentIndex] = AgentState.Idle;
            _velCur[agentIndex] = float3.zero;
            _velNext[agentIndex] = float3.zero;
            float3 p = _posCur[agentIndex];
            _goals[agentIndex] = new float2(p.x, p.z);
        }

        // ------------------------------------------------------------------
        // Internals
        // ------------------------------------------------------------------

        bool IsValidAgent(int agentIndex)
        {
            return _initialized && agentIndex >= 0 && agentIndex < _agentCount && _active[agentIndex] != 0;
        }

        void SyncBlockedFromConfig()
        {
            // Guard against a config asset whose blocked array does not match
            // width * height (e.g. edited outside OnValidate).
            int n = Mathf.Min(_blockedNative.Length, config.blocked != null ? config.blocked.Length : 0);
            for (int i = 0; i < n; i++)
                _blockedNative[i] = config.blocked[i] ? (byte)1 : (byte)0;
        }

        void AllocateAgentArrays(int capacity)
        {
            _active = new NativeArray<byte>(capacity, Allocator.Persistent);
            _posCur = new NativeArray<float3>(capacity, Allocator.Persistent);
            _posNext = new NativeArray<float3>(capacity, Allocator.Persistent);
            _velCur = new NativeArray<float3>(capacity, Allocator.Persistent);
            _velNext = new NativeArray<float3>(capacity, Allocator.Persistent);
            _speeds = new NativeArray<float>(capacity, Allocator.Persistent);
            _radii = new NativeArray<float>(capacity, Allocator.Persistent);
            _detectRanges = new NativeArray<float>(capacity, Allocator.Persistent);
            _cooldownTimers = new NativeArray<float>(capacity, Allocator.Persistent);
            _goals = new NativeArray<float2>(capacity, Allocator.Persistent);
            _states = new NativeArray<byte>(capacity, Allocator.Persistent);
            _pathOffset = new NativeArray<int>(capacity, Allocator.Persistent);
            _pathCount = new NativeArray<int>(capacity, Allocator.Persistent);
            _currentWaypoint = new NativeArray<int>(capacity, Allocator.Persistent);
            _pathPool = new NativeArray<float2>(capacity * MaxWaypointsPerRequest, Allocator.Persistent);
            _obstacleSides = new NativeArray<byte>(capacity, Allocator.Persistent);
            _obstacleDistances = new NativeArray<float>(capacity, Allocator.Persistent);
            _obstacleAgentIndices = new NativeArray<int>(capacity, Allocator.Persistent);
        }

        void DisposeAgentArrays()
        {
            DisposeIfCreated(ref _active);
            DisposeIfCreated(ref _posCur);
            DisposeIfCreated(ref _posNext);
            DisposeIfCreated(ref _velCur);
            DisposeIfCreated(ref _velNext);
            DisposeIfCreated(ref _speeds);
            DisposeIfCreated(ref _radii);
            DisposeIfCreated(ref _detectRanges);
            DisposeIfCreated(ref _cooldownTimers);
            DisposeIfCreated(ref _goals);
            DisposeIfCreated(ref _states);
            DisposeIfCreated(ref _pathOffset);
            DisposeIfCreated(ref _pathCount);
            DisposeIfCreated(ref _currentWaypoint);
            DisposeIfCreated(ref _pathPool);
            DisposeIfCreated(ref _obstacleSides);
            DisposeIfCreated(ref _obstacleDistances);
            DisposeIfCreated(ref _obstacleAgentIndices);
        }

        void GrowCapacity(int newCapacity)
        {
            GrowArray(ref _active, newCapacity);
            GrowArray(ref _posCur, newCapacity);
            GrowArray(ref _posNext, newCapacity);
            GrowArray(ref _velCur, newCapacity);
            GrowArray(ref _velNext, newCapacity);
            GrowArray(ref _speeds, newCapacity);
            GrowArray(ref _radii, newCapacity);
            GrowArray(ref _detectRanges, newCapacity);
            GrowArray(ref _cooldownTimers, newCapacity);
            GrowArray(ref _goals, newCapacity);
            GrowArray(ref _states, newCapacity);
            GrowArray(ref _pathOffset, newCapacity);
            GrowArray(ref _pathCount, newCapacity);
            GrowArray(ref _currentWaypoint, newCapacity);
            GrowArray(ref _obstacleSides, newCapacity);
            GrowArray(ref _obstacleDistances, newCapacity);
            GrowArray(ref _obstacleAgentIndices, newCapacity);

            var newPool = new NativeArray<float2>(newCapacity * MaxWaypointsPerRequest, Allocator.Persistent);
            NativeArray<float2>.Copy(_pathPool, newPool, _pathPool.Length);
            _pathPool.Dispose();
            _pathPool = newPool;

            GrowArray(ref _rayCommands, newCapacity);
            GrowArray(ref _rayHits, newCapacity);

            _spatialMap.Dispose();
            _spatialMap = new NativeParallelMultiHashMap<int, int>(newCapacity, Allocator.Persistent);

            System.Array.Resize(ref _npcMap, newCapacity);
            _capacity = newCapacity;
        }

        static void GrowArray<T>(ref NativeArray<T> arr, int newLength) where T : struct
        {
            var next = new NativeArray<T>(newLength, Allocator.Persistent);
            if (arr.IsCreated)
            {
                NativeArray<T>.Copy(arr, next, arr.Length);
                arr.Dispose();
            }
            arr = next;
        }

        static void DisposeIfCreated<T>(ref NativeArray<T> arr) where T : struct
        {
            if (arr.IsCreated)
                arr.Dispose();
        }

        // ------------------------------------------------------------------
        // Debug gizmos (editor only)
        // ------------------------------------------------------------------

        void OnDrawGizmos()
        {
            if (!drawGizmos || config == null)
                return;
            int w = config.width, h = config.height;
            float cs = config.cellSize;
            Vector3 o = config.origin;

            Gizmos.color = new Color(1f, 1f, 1f, 0.12f);
            for (int x = 0; x <= w; x++)
                Gizmos.DrawLine(o + new Vector3(x * cs, 0f, 0f), o + new Vector3(x * cs, 0f, h * cs));
            for (int z = 0; z <= h; z++)
                Gizmos.DrawLine(o + new Vector3(0f, 0f, z * cs), o + new Vector3(w * cs, 0f, z * cs));

            if (config.blocked != null)
            {
                Gizmos.color = new Color(1f, 0.25f, 0.25f, 0.6f);
                Vector3 size = new Vector3(cs * 0.9f, 0.05f, cs * 0.9f);
                for (int z = 0; z < h; z++)
                for (int x = 0; x < w; x++)
                {
                    if (config.blocked[z * w + x])
                        Gizmos.DrawCube(config.CellToWorld(x, z), size);
                }
            }
        }
    }
}
