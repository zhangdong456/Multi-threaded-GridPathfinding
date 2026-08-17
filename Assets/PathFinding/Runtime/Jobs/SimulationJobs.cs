using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using UnityEngine;

namespace GridPathfinding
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
    /// Rebuilds the spatial hash from the start-of-frame positions.
    /// Neighbor queries are done by scanning the 3x3 cells around the query
    /// position, so hashCellSize must be >= the largest query radius used by
    /// MoveAgentsJob (neighborRadius / detectRange).
    /// </summary>
    [BurstCompile]
    public struct BuildSpatialHashJob : IJob
    {
        [ReadOnly] public NativeArray<float3> positions;
        [ReadOnly] public NativeArray<byte> active;

        public NativeParallelMultiHashMap<int, int> spatialMap;
        public float hashCellSize;

        public void Execute()
        {
            spatialMap.Clear();
            for (int i = 0; i < positions.Length; i++)
            {
                if (active[i] == 0)
                    continue;
                float3 p = positions[i];
                int cx = (int)math.floor(p.x / hashCellSize);
                int cz = (int)math.floor(p.z / hashCellSize);
                spatialMap.Add(SpatialHash.HashCell(cx, cz), i);
            }
        }
    }

    /// <summary>
    /// Per-agent path following (pure pursuit), dynamic-obstacle detection,
    /// lightweight RVO avoidance and ahead-blocker side classification.
    ///
    /// Positions/velocities are double-buffered by the owner: this job reads the
    /// start-of-frame snapshot (positionsIn/velocitiesIn, also used for all
    /// neighbor reads so there are no parallel data races) and writes the new
    /// state into positionsOut/velocitiesOut. Every branch writes both outputs.
    /// Y is never touched here; ApplyGroundJob owns it.
    /// </summary>
    [BurstCompile]
    public struct MoveAgentsJob : IJobParallelFor
    {
        public float dt;
        public int width;
        public int height;
        public float cellSize;
        public float2 originXZ;
        public float hashCellSize;
        public float neighborRadius;
        public float timeHorizon;
        public int maxNeighbors;

        [ReadOnly] public NativeArray<byte> blocked;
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
                // Idle / waiting-for-repath agents stand still. Outputs must
                // always be written so the double-buffer swap stays coherent.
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

            // Dynamic-obstacle check: if the cell holding the next waypoint got
            // blocked at runtime, flag the agent so GridManager re-requests a path.
            float2 targetWp = waypointPool[pathBase + wpIndex];
            int2 wpCell = AStarSolver.WorldToCell(targetWp, originXZ, cellSize);
            if (wpCell.x < 0 || wpCell.x >= width || wpCell.y < 0 || wpCell.y >= height ||
                blocked[wpCell.y * width + wpCell.x] != 0)
            {
                states[i] = AgentState.NeedRepath;
                positionsOut[i] = pos;
                velocitiesOut[i] = float3.zero;
                return;
            }

            // Consume waypoints we are already close to (never past the final one).
            float passRadius = math.max(cellSize * 0.5f, radius);
            while (wpIndex < count - 1 &&
                   math.distance(posXZ, waypointPool[pathBase + wpIndex]) < passRadius)
            {
                wpIndex++;
            }
            targetWp = waypointPool[pathBase + wpIndex];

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
            float lookahead = math.max(cellSize * 2f, speed * 0.5f);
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

                    // ---- Ahead-blocker side classification (NpcAgent event) ----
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

            // Integrate XZ; Y stays untouched (owned by ApplyGroundJob).
            pos.x += desiredVel.x * dt;
            pos.z += desiredVel.y * dt;
            positionsOut[i] = pos;
            velocitiesOut[i] = new float3(desiredVel.x, 0f, desiredVel.y);
            currentWaypointIndex[i] = wpIndex;
        }
    }

    /// <summary>
    /// Fills the batched ground-raycast commands from the post-move positions.
    /// Inactive agents get a degenerate command (no hit possible).
    /// </summary>
    [BurstCompile]
    public struct BuildRaycastCommandsJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<float3> positions;
        [ReadOnly] public NativeArray<byte> active;

        [WriteOnly] public NativeArray<RaycastCommand> commands;

        public int layerMask;
        public float rayStartHeight;
        public float rayDistance;

        public void Execute(int i)
        {
            if (active[i] == 0)
            {
                commands[i] = new RaycastCommand(
                    new float3(0f, -10000f, 0f), new float3(0f, -1f, 0f), 0.01f, layerMask, 1);
                return;
            }
            float3 p = positions[i];
            commands[i] = new RaycastCommand(
                p + new float3(0f, rayStartHeight, 0f),
                new float3(0f, -1f, 0f),
                rayDistance,
                layerMask,
                1);
        }
    }

    /// <summary>
    /// Writes the ground height back into positions.y. A miss (colliderInstanceID
    /// == 0) keeps the previous Y, so agents keep their height if a ray fails.
    /// </summary>
    [BurstCompile]
    public struct ApplyGroundJob : IJobParallelFor
    {
        [ReadOnly] public NativeArray<RaycastHit> hits;
        [ReadOnly] public NativeArray<byte> active;

        public NativeArray<float3> positions;

        public void Execute(int i)
        {
            if (active[i] == 0)
                return;
            RaycastHit hit = hits[i];
            if (hit.colliderInstanceID == 0)
                return;
            float3 p = positions[i];
            p.y = hit.point.y;
            positions[i] = p;
        }
    }
}
