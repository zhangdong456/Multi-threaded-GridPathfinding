using System.Collections.Generic;
using Unity.Collections;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Experimental.AI;

namespace GridPathfinding.NavMesh
{
    /// <summary>
    /// Central scheduler of the NavMesh pathfinding subsystem. Mirrors the
    /// architecture of GridManager (grid system): it owns all agent SoA native
    /// containers, the path-request queue and the per-frame job chain:
    ///
    ///   Update():
    ///     1. requeue agents whose state is NeedRepath
    ///     2. dequeue up to maxPathRequestsPerFrame requests, schedule
    ///        NavMeshPathfindJob on the worker threads (NOT Burst: NavMeshQuery
    ///        is native). Results are written back in LateUpdate.
    ///     3. schedule the simulation chain:
    ///        BuildSpatialHashJob (reused from the grid system)
    ///        -> NavMeshMoveAgentsJob (Burst, RVO + pure pursuit)
    ///        -> NavMeshSnapHeightJob (NavMesh height sampling, no raycasts)
    ///   LateUpdate():
    ///     4. complete the chain, swap the position/velocity double buffers
    ///     5. complete the pathfind job, copy resulting waypoints into each
    ///        agent's fixed slot of the path pool
    ///     6. fire NavMeshPathAgent.OnObstacleAhead events (per-agent cooldown)
    ///
    /// NavMeshQuery is not thread-safe, so Awake pre-allocates one Persistent
    /// query per possible worker thread (JobsUtility.MaxJobThreadCount);
    /// the jobs pick their instance via [NativeSetThreadIndex]. The per-thread
    /// scratch pools (polygon corridor / portal lists) are Persistent too, so
    /// the per-frame cost is zero GC and zero native allocations.
    ///
    /// Public read/write APIs complete all pending jobs first, so they are
    /// safe to call from any script at any time (reads return last-completed
    /// state). Agent indices are stable: UnregisterAgent returns the index to
    /// a free list instead of swap-back.
    ///
    /// Requires a baked NavMesh in the default NavMeshWorld (e.g. a
    /// NavMeshSurface that was baked in the editor or at runtime). Without one,
    /// MapLocation fails and requests resolve to NoPath (agents stay idle).
    ///
    /// DefaultExecutionOrder(-100) makes this component's Update/LateUpdate run
    /// before regular scripts, so NavMeshPathAgent can safely read state in
    /// LateUpdate.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class NavMeshPathManager : MonoBehaviour
    {
        public static NavMeshPathManager Instance { get; private set; }

        [Header("Pathfinding")]
        public int maxPathRequestsPerFrame = 64;
        [Tooltip("Half-extents of the search box used to snap path start/goal onto the NavMesh.")]
        public Vector3 mapLocationExtents = new Vector3(1.5f, 3f, 1.5f);

        [Header("Ground Snap (NavMesh height sampling)")]
        public Vector3 heightSampleExtents = new Vector3(0.4f, 2f, 0.4f);
        public float heightSampleUpOffset = 1f;

        [Header("Agents")]
        public int initialAgentCapacity = 1200;
        public float neighborRadius = 2f;
        public float timeHorizon = 1.5f;

        /// <summary>Fixed waypoint slot size per agent in the shared path pool.</summary>
        public const int MaxWaypointsPerRequest = 64;

        // Spatial hash cell size. The neighbor query scans a 3x3 block of cells,
        // so this must be >= neighborRadius and >= the largest detectRange in
        // use, otherwise far candidates can be missed.
        const float HashCellSize = 3f;
        const int AgentTypeId = 0;   // built-in "Humanoid" agent type
        const int AreaMask = -1;     // NavMesh.AllAreas
        const int PathNodePoolSize = 1024; // A* node pool per NavMeshQuery instance

        // ---- per-thread NavMeshQuery pool + scratch (Persistent) ----
        NativeArray<NavMeshQuery> _queries;
        NativeArray<PolygonId> _polygonScratch;
        NativeArray<float3> _portalLeftScratch;
        NativeArray<float3> _portalRightScratch;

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
        NativeArray<float3> _goals;            // main-thread only (last requested goal)
        NativeArray<byte> _states;
        NativeArray<int> _pathOffset;
        NativeArray<int> _pathCount;
        NativeArray<int> _currentWaypoint;
        NativeArray<float2> _pathPool;         // _capacity * MaxWaypointsPerRequest
        NativeArray<byte> _obstacleSides;
        NativeArray<float> _obstacleDistances;
        NativeArray<int> _obstacleAgentIndices;
        NavMeshPathAgent[] _agentMap;          // index -> owning component (may be null)

        // ---- spatial hash ----
        NativeParallelMultiHashMap<int, int> _spatialMap;

        // ---- path batching ----
        Queue<NavMeshPathRequest> _pendingRequests; // struct queue: no per-op GC after warmup
        NativeArray<NavMeshPathRequest> _requestBuffer;
        NativeArray<PathResult> _resultBuffer;
        NativeArray<float2> _batchWaypointPool;

        JobHandle _pathHandle;
        bool _pathPending;
        int _pathBatchCount;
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

            // One NavMeshQuery per possible worker thread (thread index 0 is
            // the main thread). Created on the main thread with Allocator.
            // Persistent; disposed in OnDestroy.
            int queryCount = Mathf.Max(1, JobsUtility.MaxJobThreadCount);
            NavMeshWorld world = NavMeshWorld.GetDefaultWorld();
            _queries = new NativeArray<NavMeshQuery>(queryCount, Allocator.Persistent);
            for (int i = 0; i < queryCount; i++)
                _queries[i] = new NavMeshQuery(world, Allocator.Persistent, PathNodePoolSize);
            _polygonScratch = new NativeArray<PolygonId>(
                queryCount * NavMeshPathfindJob.MaxPolygonsPerPath, Allocator.Persistent);
            _portalLeftScratch = new NativeArray<float3>(
                queryCount * MaxWaypointsPerRequest, Allocator.Persistent);
            _portalRightScratch = new NativeArray<float3>(
                queryCount * MaxWaypointsPerRequest, Allocator.Persistent);

            _capacity = Mathf.Max(1, initialAgentCapacity);
            _agentCount = 0;
            _freeIndices = new NativeList<int>(64, Allocator.Persistent);
            AllocateAgentArrays(_capacity);

            _agentMap = new NavMeshPathAgent[_capacity];
            _spatialMap = new NativeParallelMultiHashMap<int, int>(_capacity, Allocator.Persistent);

            _pendingRequests = new Queue<NavMeshPathRequest>(64);
            int batch = Mathf.Max(1, maxPathRequestsPerFrame);
            _requestBuffer = new NativeArray<NavMeshPathRequest>(batch, Allocator.Persistent);
            _resultBuffer = new NativeArray<PathResult>(batch, Allocator.Persistent);
            _batchWaypointPool = new NativeArray<float2>(batch * MaxWaypointsPerRequest, Allocator.Persistent);

            _initialized = true;
        }

        void OnDisable()
        {
            // Never leave scheduled jobs dangling while disabled.
            CompletePending();
        }

        void OnDestroy()
        {
            CompletePending();
            if (Instance == this)
                Instance = null;
            if (!_initialized)
                return;

            if (_queries.IsCreated)
            {
                for (int i = 0; i < _queries.Length; i++)
                    _queries[i].Dispose();
                _queries.Dispose();
            }
            DisposeIfCreated(ref _polygonScratch);
            DisposeIfCreated(ref _portalLeftScratch);
            DisposeIfCreated(ref _portalRightScratch);
            _freeIndices.Dispose();
            DisposeAgentArrays();
            _spatialMap.Dispose();
            DisposeIfCreated(ref _requestBuffer);
            DisposeIfCreated(ref _resultBuffer);
            DisposeIfCreated(ref _batchWaypointPool);
            _initialized = false;
        }

        // ------------------------------------------------------------------
        // Per-frame scheduling
        // ------------------------------------------------------------------

        void Update()
        {
            if (!_initialized)
                return;
            // The jobs scheduled last frame were completed in LateUpdate, so all
            // native containers are safe to touch on the main thread here.
            float dt = Time.deltaTime;

            // 1. Lazy re-path hook (parity with the grid system; nothing in the
            //    NavMesh jobs sets NeedRepath, but external code may).
            for (int i = 0; i < _agentCount; i++)
            {
                if (_active[i] != 0 && _states[i] == AgentState.NeedRepath)
                {
                    _states[i] = AgentState.Idle;
                    _pendingRequests.Enqueue(new NavMeshPathRequest { agentIndex = i, goal = _goals[i] });
                }
            }

            // 2. Dequeue a bounded batch of path requests.
            int n = 0;
            int maxBatch = Mathf.Min(maxPathRequestsPerFrame, _requestBuffer.Length);
            while (n < maxBatch && _pendingRequests.Count > 0)
            {
                NavMeshPathRequest req = _pendingRequests.Dequeue();
                int ai = req.agentIndex;
                if (ai < 0 || ai >= _agentCount || _active[ai] == 0)
                    continue;
                req.start = _posCur[ai];
                _requestBuffer[n++] = req;
            }

            // 3. Solve the batch on the worker threads; completed in LateUpdate
            //    so the main thread does not spin here.
            if (n > 0)
            {
                var pathJob = new NavMeshPathfindJob
                {
                    requests = _requestBuffer,
                    queries = _queries,
                    results = _resultBuffer,
                    waypointPool = _batchWaypointPool,
                    polygonScratch = _polygonScratch,
                    portalLeftScratch = _portalLeftScratch,
                    portalRightScratch = _portalRightScratch,
                    maxWaypoints = MaxWaypointsPerRequest,
                    mapExtents = mapLocationExtents,
                    agentTypeId = AgentTypeId,
                    areaMask = AreaMask
                };
                _pathHandle = pathJob.Schedule(n, 1);
                _pathBatchCount = n;
                _pathPending = true;
            }

            // 4. Simulation chain; completed in LateUpdate.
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

                var move = new NavMeshMoveAgentsJob
                {
                    dt = dt,
                    hashCellSize = HashCellSize,
                    neighborRadius = neighborRadius,
                    timeHorizon = timeHorizon,
                    maxNeighbors = 8,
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

                var snap = new NavMeshSnapHeightJob
                {
                    active = _active,
                    queries = _queries,
                    positions = _posNext,
                    extents = heightSampleExtents,
                    sampleUpOffset = heightSampleUpOffset,
                    agentTypeId = AgentTypeId,
                    areaMask = AreaMask
                };
                h = snap.Schedule(_agentCount, 64, h);

                _chainHandle = h;
                _chainPending = true;
            }
        }

        void LateUpdate()
        {
            if (!_initialized)
                return;

            // 4+5. Complete the jobs, publish fresh state, write back paths.
            CompletePending();

            // 6. Obstacle-ahead events (per-agent cooldown).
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

                NavMeshPathAgent agent = _agentMap[i];
                if (agent == null)
                    continue;

                int otherIdx = _obstacleAgentIndices[i];
                NavMeshPathAgent other = null;
                Vector3 relVel = Vector3.zero;
                if (otherIdx >= 0 && otherIdx < _agentCount)
                {
                    other = _agentMap[otherIdx];
                    relVel = (Vector3)(_velCur[otherIdx] - _velCur[i]);
                }

                agent.RaiseObstacleAhead(new NavMeshPathAgent.ObstacleInfo
                {
                    other = other,
                    distance = _obstacleDistances[i],
                    side = (ObstacleSide)side,
                    relativeVelocity = relVel
                });
                _cooldownTimers[i] = agent.obstacleEventCooldown;
            }
        }

        /// <summary>
        /// Completes the pending jobs (if any). The simulation chain is
        /// completed first (and the position/velocity double buffers swapped)
        /// because the path write-back touches the waypoint pool that
        /// NavMeshMoveAgentsJob reads.
        /// </summary>
        void CompletePending()
        {
            if (_chainPending)
            {
                _chainHandle.Complete();
                _chainPending = false;
                (_posCur, _posNext) = (_posNext, _posCur);
                (_velCur, _velNext) = (_velNext, _velCur);
            }
            if (_pathPending)
            {
                _pathHandle.Complete();
                _pathPending = false;
                WriteBackPathResults();
            }
        }

        /// <summary>Copies batch waypoints into each agent's fixed pool slot.</summary>
        void WriteBackPathResults()
        {
            for (int r = 0; r < _pathBatchCount; r++)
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
                    // No path / invalid endpoint: stay idle.
                    _pathCount[ai] = 0;
                    _states[ai] = AgentState.Idle;
                }
            }
        }

        // ------------------------------------------------------------------
        // Public API
        // ------------------------------------------------------------------

        /// <summary>Number of path requests still waiting in the queue (debug HUD / tests).</summary>
        public int PendingPathRequests => _initialized ? _pendingRequests.Count : 0;

        /// <summary>Registers an agent; returns a stable index (reused via a free list).</summary>
        public int RegisterAgent(float radius, float speed, float detectRange, Vector3 startPos)
        {
            CompletePending();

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
            _goals[idx] = startPos;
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
            CompletePending();
            _active[agentIndex] = 0;
            _states[agentIndex] = AgentState.Idle;
            _velCur[agentIndex] = float3.zero;
            _velNext[agentIndex] = float3.zero;
            _pathCount[agentIndex] = 0;
            _obstacleSides[agentIndex] = (byte)ObstacleSide.None;
            _agentMap[agentIndex] = null;
            _freeIndices.Add(agentIndex);
        }

        /// <summary>Queues a path request; processed within the next frames (bounded per frame).</summary>
        public void RequestPath(int agentIndex, Vector3 goalWorldPos)
        {
            if (!IsValidAgent(agentIndex))
                return;
            _goals[agentIndex] = goalWorldPos; // main-thread only array: safe without completing jobs
            _pendingRequests.Enqueue(new NavMeshPathRequest { agentIndex = agentIndex, goal = goalWorldPos });
        }

        public Vector3 GetAgentPosition(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return Vector3.zero;
            CompletePending();
            return _posCur[agentIndex];
        }

        public Vector3 GetAgentVelocity(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return Vector3.zero;
            CompletePending();
            return _velCur[agentIndex];
        }

        public bool IsAgentMoving(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return false;
            CompletePending();
            return _states[agentIndex] == AgentState.Moving;
        }

        // ------------------------------------------------------------------
        // Internal API (NavMeshPathAgent)
        // ------------------------------------------------------------------

        internal void BindAgent(int agentIndex, NavMeshPathAgent agent)
        {
            if (agentIndex >= 0 && agentIndex < _agentMap.Length)
                _agentMap[agentIndex] = agent;
        }

        /// <summary>Immediately stops an agent: clears its path and velocity.</summary>
        internal void ClearPath(int agentIndex)
        {
            if (!IsValidAgent(agentIndex))
                return;
            CompletePending();
            _pathCount[agentIndex] = 0;
            _currentWaypoint[agentIndex] = 0;
            _states[agentIndex] = AgentState.Idle;
            _velCur[agentIndex] = float3.zero;
            _velNext[agentIndex] = float3.zero;
            _goals[agentIndex] = _posCur[agentIndex];
        }

        // ------------------------------------------------------------------
        // Internals
        // ------------------------------------------------------------------

        bool IsValidAgent(int agentIndex)
        {
            return _initialized && agentIndex >= 0 && agentIndex < _agentCount && _active[agentIndex] != 0;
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
            _goals = new NativeArray<float3>(capacity, Allocator.Persistent);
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

            _spatialMap.Dispose();
            _spatialMap = new NativeParallelMultiHashMap<int, int>(newCapacity, Allocator.Persistent);

            System.Array.Resize(ref _agentMap, newCapacity);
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
    }
}
