using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Experimental.AI;

namespace GridPathfinding.NavMesh
{
    /// <summary>
    /// Multi-threaded NavMesh pathfinding. NOT Burst-compiled on purpose:
    /// NavMeshQuery is a native (C++) API and cannot be called from Burst code.
    /// This is the officially supported usage pattern (same as Unity's ECS
    /// NavMesh samples).
    ///
    /// NavMeshQuery instances are NOT thread-safe, so the job indexes a
    /// pre-allocated per-worker-thread query pool with [NativeSetThreadIndex].
    /// Thread index 0 is the main thread, workers start at 1, and a thread
    /// index is unique across all concurrently executing jobs, so two jobs
    /// sharing the same query pool can never touch one query at the same time.
    ///
    /// Per request: MapLocation snaps start/goal onto the NavMesh (a goal that
    /// snaps to nothing is reported InvalidGoal), CalculatePath via
    /// Begin/EndFindPath yields the polygon corridor (partial results are
    /// accepted: the corridor then ends at the reachable polygon closest to an
    /// unreachable goal), GetPortalPoints feeds the funnel algorithm which
    /// writes smooth corner waypoints into this request's slot of the shared
    /// batch waypoint pool. If portal extraction or the funnel fails, the
    /// fallback is a portal-midpoint path (approximate polygon centerline).
    /// </summary>
    public struct NavMeshPathfindJob : IJobParallelFor
    {
        /// <summary>Polygon corridor capacity per path query (scratch slice size).</summary>
        public const int MaxPolygonsPerPath = 256;

        [ReadOnly] public NativeArray<NavMeshPathRequest> requests;

        // One NavMeshQuery per worker thread. NavMeshQuery is itself a native
        // container, so a NativeArray of it counts as a nested container: the
        // safety restriction must be disabled explicitly. Thread safety is
        // guaranteed structurally: each query is only ever touched through its
        // owning thread index ([NativeSetThreadIndex]).
        [ReadOnly]
        [NativeDisableContainerSafetyRestriction]
        public NativeArray<NavMeshQuery> queries;

        public NativeArray<PathResult> results;

        // Request i writes corners to [i * maxWaypoints, (i+1) * maxWaypoints).
        [NativeDisableParallelForRestriction] public NativeArray<float2> waypointPool;

        // Per-thread scratch: thread t uses [t * MaxPolygonsPerPath, ...) and
        // [t * maxWaypoints, ...) respectively. Persistent, owned by the manager.
        [NativeDisableParallelForRestriction] public NativeArray<PolygonId> polygonScratch;
        [NativeDisableParallelForRestriction] public NativeArray<float3> portalLeftScratch;
        [NativeDisableParallelForRestriction] public NativeArray<float3> portalRightScratch;

        public int maxWaypoints;
        public Vector3 mapExtents;
        public int agentTypeId;
        public int areaMask;

        [NativeSetThreadIndex] int _threadIndex;

        public void Execute(int index)
        {
            NavMeshPathRequest req = requests[index];
            var result = new PathResult
            {
                agentIndex = req.agentIndex,
                waypointStart = index * maxWaypoints,
                waypointCount = 0,
                status = PathStatus.NoPath
            };

            NavMeshQuery query = queries[_threadIndex];

            // Snap start/goal onto the NavMesh.
            NavMeshLocation from = query.MapLocation(req.start, mapExtents, agentTypeId, areaMask);
            if (!query.IsValid(from))
            {
                result.status = PathStatus.InvalidStart;
                results[index] = result;
                return;
            }
            NavMeshLocation to = query.MapLocation(req.goal, mapExtents, agentTypeId, areaMask);
            if (!query.IsValid(to))
            {
                result.status = PathStatus.InvalidGoal;
                results[index] = result;
                return;
            }

            // BeginFindPath runs the whole A* search synchronously.
            PathQueryStatus status = query.BeginFindPath(from, to, areaMask);
            if ((status & PathQueryStatus.Failure) != 0)
            {
                results[index] = result;
                return;
            }

            PathQueryStatus endStatus = query.EndFindPath(out int pathSize);
            if ((endStatus & PathQueryStatus.Failure) != 0 || pathSize <= 0)
            {
                results[index] = result;
                return;
            }

            var polys = polygonScratch.GetSubArray(
                _threadIndex * MaxPolygonsPerPath, MaxPolygonsPerPath);
            int polyCount = query.GetPathResult(polys); // clamped to scratch capacity
            if (polyCount <= 0)
            {
                results[index] = result;
                return;
            }

            // Corner output slot for this request.
            var corners = waypointPool.GetSubArray(index * maxWaypoints, maxWaypoints);

            if (polyCount == 1)
            {
                // Start and goal share one polygon: straight line.
                corners[0] = new float2(to.position.x, to.position.z);
                result.waypointCount = 1;
                result.status = PathStatus.Success;
                results[index] = result;
                return;
            }

            // Fetch the portals between consecutive corridor polygons.
            int portalCapacity = math.min(polyCount - 1, maxWaypoints);
            var portalLeft = portalLeftScratch.GetSubArray(_threadIndex * maxWaypoints, portalCapacity);
            var portalRight = portalRightScratch.GetSubArray(_threadIndex * maxWaypoints, portalCapacity);
            int portalCount = 0;
            bool portalsOk = true;
            for (int k = 0; k < portalCapacity; k++)
            {
                if (!query.GetPortalPoints(polys[k], polys[k + 1], out Vector3 left, out Vector3 right))
                {
                    portalsOk = false;
                    break;
                }
                portalLeft[k] = left;
                portalRight[k] = right;
                portalCount++;
            }

            // If the corridor was truncated by the scratch capacity, aim at the
            // last known portal instead of the (far away, off-corridor) goal.
            Vector3 endPos = to.position;
            if (pathSize > polyCount && portalCount > 0)
                endPos = (portalLeft[portalCount - 1] + portalRight[portalCount - 1]) * 0.5f;

            int cornerCount = 0;
            if (portalsOk && portalCount > 0)
            {
                cornerCount = FunnelAlgorithm.Run(from.position, endPos,
                    portalLeft, portalRight, portalCount, corners, maxWaypoints);
            }

            if (cornerCount <= 0)
            {
                // Fallback: portal midpoints (approximate polygon centerline)
                // followed by the effective end point.
                int n = 0;
                for (int k = 0; k < portalCount && n < maxWaypoints - 1; k++)
                {
                    float3 mid = (portalLeft[k] + portalRight[k]) * 0.5f;
                    corners[n++] = new float2(mid.x, mid.z);
                }
                if (n < maxWaypoints)
                    corners[n++] = new float2(endPos.x, endPos.z);
                cornerCount = n;
            }

            if (cornerCount <= 0)
            {
                results[index] = result; // NoPath
                return;
            }

            result.waypointCount = cornerCount;
            result.status = PathStatus.Success;
            results[index] = result;
        }
    }
}
