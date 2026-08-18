using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Experimental.AI;

namespace GridPathfinding.NavMesh
{
    internal static class SpatialHash
    {
        public static int HashCell(int x, int z)
        {
            unchecked
            {
                return (x * 73856093) ^ (z * 19349663);
            }
        }
    }

    /// <summary>
    /// Per-agent path following (pure pursuit), lightweight RVO avoidance and
    /// ahead-blocker side classification. Adapted from the grid system's
    /// MoveAgentsJob: identical math, but without the grid dynamic-obstacle
    /// check (NavMesh has no per-cell blocked state; blocked-waypoint repathing
    /// is driven explicitly by the demo when NavMeshObstacle carving toggles).
    ///
    /// Positions/velocities are double-buffered by the owner: this job reads the
    /// start-of-frame snapshot (positionsIn/velocitiesIn, also used for all
    /// neighbor reads so there are no parallel data races) and writes the new
    /// state into positionsOut/velocitiesOut. Every branch writes both outputs.
    /// Y is never touched here; NavMeshSnapHeightJob owns it.
    /// The spatial hash is built by the grid system's BuildSpatialHashJob,
    /// which is reused as-is.
    /// </summary>
    [BurstCompile]
    public struct NavMeshMoveAgentsJob : IJobParallelFor
    {
        public float dt;
        public float hashCellSize;
        public float neighborRadius;
        public float timeHorizon;
        public int maxNeighbors;

        [ReadOnly] public NativeArray<byte> active;
        [ReadOnly] public NativeArray<float2> waypointPool;  // fixed slot of waypoints per agent
        [ReadOnly] public NativeArray<int> pathOffset;
        [ReadOnly] public NativeArray<int> pathCount;
        [ReadOnly] public NativeArray<float> speeds;
        [ReadOnly] public NativeArray<float> radii;
        [ReadOnly] public NativeArray<float> detectRanges;
        [ReadOnly] public NativeParallelMultiHashMap<int, int> spatialMap;

        [ReadOnly] public NativeArray<float3> positionsIn;
        [ReadOnly] public NativeArray<float3> velocitiesIn;

        public NativeArray<float3> positionsOut;
        public NativeArray<float3> velocitiesOut;
        public NativeArray<int> currentWaypointIndex;
        public NativeArray<byte> states;

        [WriteOnly] public NativeArray<byte> obstacleSides;
        [WriteOnly] public NativeArray<float> obstacleDistances;
        [WriteOnly] public NativeArray<int> obstacleAgentIndices;

        public void Execute(int i)
        {
            float3 pos = positionsIn[i];

            obstacleSides[i] = (byte)ObstacleSide.None;
            obstacleDistances[i] = 0f;
            obstacleAgentIndices[i] = -1;

            bool isActive = active[i] != 0;
            byte state = isActive ? states[i] : AgentState.Idle;

            if (!isActive || state != AgentState.Moving)
            {
                // Idle agents stand still. Outputs must always be written so
                // the double-buffer swap stays coherent.
                positionsOut[i] = pos;
                velocitiesOut[i] = float3.zero;
                return;
            }

            int count = pathCount[i];
            int wpIndex = currentWaypointIndex[i];
            int pathBase = pathOffset[i];
            float speed = speeds[i];
            float radius = radii[i];

            if (count <= 0 || wpIndex >= count)
            {
                states[i] = AgentState.Idle;
                positionsOut[i] = pos;
                velocitiesOut[i] = float3.zero;
                return;
            }

            float2 posXZ = new float2(pos.x, pos.z);

            // Consume waypoints we are already close to (never past the final one).
            float passRadius = math.max(0.5f, radius);
            while (wpIndex < count - 1 &&
                   math.distance(posXZ, waypointPool[pathBase + wpIndex]) < passRadius)
            {
                wpIndex++;
            }
            float2 targetWp = waypointPool[pathBase + wpIndex];

            // Arrival at the final waypoint.
            float arriveRadius = math.max(0.2f, radius);
            if (wpIndex == count - 1 && math.distance(posXZ, targetWp) < arriveRadius)
            {
                states[i] = AgentState.Idle;
                currentWaypointIndex[i] = wpIndex;
                positionsOut[i] = pos;
                velocitiesOut[i] = float3.zero;
                return;
            }

            // Pure pursuit: accumulate distance along the remaining polyline until
            // `lookahead` meters and steer at that point. The lookahead naturally
            // rounds corners, no explicit Bezier/Catmull-Rom pass needed.
            float lookahead = math.max(1.5f, speed * 0.5f);
            float2 pursuit = targetWp;
            {
                float2 prev = posXZ;
                float acc = 0f;
                for (int k = wpIndex; k < count; k++)
                {
                    float2 cur = waypointPool[pathBase + k];
                    float segLen = math.distance(prev, cur);
                    if (acc + segLen >= lookahead && segLen > 1e-5f)
                    {
                        float t = (lookahead - acc) / segLen;
                        pursuit = prev + (cur - prev) * t;
                        break;
                    }
                    acc += segLen;
                    prev = cur;
                    pursuit = cur;
                }
            }

            float2 toPursuit = pursuit - posXZ;
            float toPursuitLen = math.length(toPursuit);
            float2 forward = toPursuitLen > 1e-4f ? toPursuit / toPursuitLen : new float2(0f, 1f);
            float2 desiredVel = forward * speed;

            // ---- Neighbor scan: 3x3 spatial-hash cells around this agent ----
            float2 rvoCorrection = float2.zero;
            int rvoCount = 0;
            int neighbors = 0;
            float neighSq = neighborRadius * neighborRadius;
            // The 3x3 query only guarantees coverage up to one hash cell away.
            float detectRange = math.min(detectRanges[i], hashCellSize);
            float detectSq = detectRange * detectRange;
            int bestObstacle = -1;
            float bestObstacleDistSq = float.MaxValue;

            int cellX = (int)math.floor(posXZ.x / hashCellSize);
            int cellZ = (int)math.floor(posXZ.y / hashCellSize);

            for (int dz = -1; dz <= 1; dz++)
            for (int dx = -1; dx <= 1; dx++)
            {
                int key = SpatialHash.HashCell(cellX + dx, cellZ + dz);
                if (!spatialMap.TryGetFirstValue(key, out int j, out NativeParallelMultiHashMapIterator<int> it))
                    continue;
                do
                {
                    if (j == i || active[j] == 0 || neighbors >= maxNeighbors)
                        continue;
                    float3 oPos = positionsIn[j];
                    float2 oXZ = new float2(oPos.x, oPos.z);
                    float2 relP = oXZ - posXZ;
                    float distSq = math.lengthsq(relP);
                    if (distSq > neighSq)
                        continue;
                    neighbors++;

                    float3 oVel3 = velocitiesIn[j];
                    float2 oVel = new float2(oVel3.x, oVel3.z);

                    // ---- Lightweight RVO ----
                    // Predict the closest approach of the relative trajectory
                    // p(t) = relP + relV * t within the time horizon. If the pair
                    // penetrates the combined-radius disc, push the desired
                    // velocity away from the predicted collision point, weighted
                    // by urgency (1 / tca).
                    float combinedR = radius + radii[j];
                    float2 relV = desiredVel - oVel;
                    float vv = math.dot(relV, relV);
                    float tca = vv > 1e-6f
                        ? math.clamp(-math.dot(relP, relV) / vv, 0f, timeHorizon)
                        : 0f;
                    float2 futureP = relP + relV * tca;
                    float futureDistSq = math.lengthsq(futureP);
                    if (futureDistSq < combinedR * combinedR)
                    {
                        float fd = math.sqrt(futureDistSq);
                        float2 avoidDir = fd > 1e-4f
                            ? -futureP / fd
                            : new float2(-relP.y, relP.x) / math.max(math.sqrt(distSq), 1e-4f);
                        rvoCorrection += avoidDir * ((combinedR - fd) / math.max(tca, 0.1f));
                        rvoCount++;
                    }

                    // ---- Ahead-blocker side classification (agent event) ----
                    if (distSq < detectSq && distSq > 1e-6f)
                    {
                        float d = math.sqrt(distSq);
                        float2 toOther = relP / d;
                        if (math.dot(forward, toOther) > 0.7071f) // +-45 degree cone
                        {
                            // blocking = standing still or moving towards us
                            bool blocking = math.dot(oVel, -toOther) > 0.1f ||
                                            math.lengthsq(oVel) < 0.01f;
                            if (blocking && distSq < bestObstacleDistSq)
                            {
                                bestObstacleDistSq = distSq;
                                bestObstacle = j;
                            }
                        }
                    }
                }
                while (spatialMap.TryGetNextValue(out j, ref it));
            }

            if (rvoCount > 0)
            {
                // Reciprocal principle: each agent takes only half of the full
                // correction; blend 0.5 path / 0.5 avoidance, then clamp speed.
                desiredVel += 0.5f * (rvoCorrection / rvoCount);
                float len = math.length(desiredVel);
                if (len > speed)
                    desiredVel *= speed / len;
            }

            if (bestObstacle >= 0)
            {
                float3 oPos = positionsIn[bestObstacle];
                float2 relP = new float2(oPos.x - pos.x, oPos.z - pos.z);
                float d = math.length(relP);
                // Signed side in the XZ plane: cross(forward, toOther).y.
                // Positive => the blocker is on our right (Unity, Y-up).
                float crossY = forward.y * relP.x - forward.x * relP.y;
                byte side;
                if (math.abs(crossY) < 0.25f * d)
                    side = (byte)ObstacleSide.Center;
                else
                    side = crossY > 0f ? (byte)ObstacleSide.Right : (byte)ObstacleSide.Left;
                obstacleSides[i] = side;
                obstacleDistances[i] = d;
                obstacleAgentIndices[i] = bestObstacle;
            }

            // Integrate XZ; Y stays untouched (owned by NavMeshSnapHeightJob).
            pos.x += desiredVel.x * dt;
            pos.z += desiredVel.y * dt;
            positionsOut[i] = pos;
            velocitiesOut[i] = new float3(desiredVel.x, 0f, desiredVel.y);
            currentWaypointIndex[i] = wpIndex;
        }
    }

    /// <summary>
    /// Snaps each agent's Y onto the baked NavMesh surface via
    /// NavMeshQuery.MapLocation (no physics raycasts). NOT Burst-compiled:
    /// NavMeshQuery is a native API. Shares the per-worker-thread query pool
    /// with NavMeshPathfindJob; thread indices are unique across concurrent
    /// jobs so there is no contention. A failed sample keeps the previous Y.
    /// </summary>
    public struct NavMeshSnapHeightJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<byte> active;

        // Per-worker-thread query pool; see NavMeshPathfindJob for why the
        // container safety restriction is disabled here.
        [ReadOnly]
        [NativeDisableContainerSafetyRestriction]
        public NativeArray<NavMeshQuery> queries;

        public NativeArray<float3> positions;

        public Vector3 extents;
        public float sampleUpOffset;
        public int agentTypeId;
        public int areaMask;

        [NativeSetThreadIndex] int _threadIndex;

        public void Execute(int i)
        {
            if (active[i] == 0)
                return;
            float3 p = positions[i];
            NavMeshQuery query = queries[_threadIndex];
            NavMeshLocation loc = query.MapLocation(
                new Vector3(p.x, p.y + sampleUpOffset, p.z), extents, agentTypeId, areaMask);
            if (!query.IsValid(loc))
                return;
            p.y = loc.position.y;
            positions[i] = p;
        }
    }
}
