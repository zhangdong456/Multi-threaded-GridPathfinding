using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace GridPathfinding
{
    /// <summary>
    /// Solves a small batch of path requests in one Burst job. Each request r
    /// writes up to maxWaypointsPerRequest world-space XZ waypoints into
    /// waypointPool[r * maxWaypointsPerRequest ..]. Intended to be scheduled and
    /// completed on the spot (batches are capped to a few dozen requests).
    /// </summary>
    [BurstCompile]
    public struct PathfindBatchJob : IJob
    {
        [ReadOnly] public NativeArray<byte> blocked;
        public int width;
        public int height;
        public float cellSize;
        public float2 originXZ;

        [ReadOnly] public NativeArray<PathRequest> requests;
        public NativeArray<PathResult> results;

        // Shared waypoint pool, one fixed slot of maxWaypointsPerRequest per request.
        public NativeArray<float2> waypointPool;
        public int maxWaypointsPerRequest;
        public int requestCount;

        public void Execute()
        {
            // Allocator.Temp on purpose: this job is completed synchronously on
            // the main thread (Schedule().Complete()), and synchronous main
            // thread execution reports IsExecutingJob == false, which makes
            // Allocator.TempJob throw "Jobs can only create Temp memory".
            // Temp works on both worker and main thread job execution and all
            // containers are disposed before Execute returns.
            var raw = new NativeList<int2>(256, Allocator.Temp);
            var withStart = new NativeList<int2>(256, Allocator.Temp);
            var smoothed = new NativeList<int2>(64, Allocator.Temp);

            for (int r = 0; r < requestCount; r++)
            {
                PathRequest req = requests[r];
                int2 startCell = AStarSolver.WorldToCell(req.start, originXZ, cellSize);
                int2 goalCell = AStarSolver.WorldToCell(req.goal, originXZ, cellSize);

                raw.Clear();
                withStart.Clear();
                smoothed.Clear();

                byte status = (byte)AStarSolver.Solve(
                    blocked, width, height, startCell, goalCell, ref raw, Allocator.Temp);

                int count = 0;
                if (status == PathStatus.Success)
                {
                    // Smooth over [startCell, ...route] so the first leg can be
                    // pulled straight as well; drop the start cell afterwards.
                    withStart.Add(startCell);
                    for (int k = 0; k < raw.Length; k++)
                        withStart.Add(raw[k]);

                    AStarSolver.SmoothPath(blocked, width, height, withStart, ref smoothed);

                    int slotBase = r * maxWaypointsPerRequest;
                    count = math.min(smoothed.Length - 1, maxWaypointsPerRequest);
                    for (int k = 0; k < count; k++)
                        waypointPool[slotBase + k] =
                            AStarSolver.CellToWorldCenter(smoothed[k + 1], originXZ, cellSize);
                }

                results[r] = new PathResult
                {
                    agentIndex = req.agentIndex,
                    waypointStart = r * maxWaypointsPerRequest,
                    waypointCount = count,
                    status = status
                };
            }

            smoothed.Dispose();
            withStart.Dispose();
            raw.Dispose();
        }
    }
}
