using Unity.Collections;
using Unity.Mathematics;

namespace GridPathfinding
{
    /// <summary>
    /// Burst-compiled 8-direction A* over a flat blocked grid, plus greedy
    /// line-of-sight path smoothing (DDA voxel traversal). No managed types,
    /// no UnityEngine API beyond Unity.Mathematics: everything here is
    /// callable from Burst jobs.
    ///
    /// Note: no [BurstCompile] attributes here on purpose. These methods are
    /// only ever called from Burst-compiled jobs (PathfindBatchJob /
    /// MoveAgentsJob), which compiles them inline. Marking them [BurstCompile]
    /// would also register them as direct-call entry points, and Burst rejects
    /// struct-by-value parameters (NativeArray, int2, NativeList) on those.
    /// </summary>
    public static class AStarSolver
    {
        // First 4 entries orthogonal, last 4 diagonal.
        static readonly int2[] kDirs =
        {
            new int2(1, 0), new int2(-1, 0), new int2(0, 1), new int2(0, -1),
            new int2(1, 1), new int2(1, -1), new int2(-1, 1), new int2(-1, -1)
        };

        static readonly float[] kCosts =
        {
            1f, 1f, 1f, 1f,
            1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f
        };

        public static int2 WorldToCell(float2 worldXZ, float2 originXZ, float cellSize)
        {
            return (int2)math.floor((worldXZ - originXZ) / cellSize);
        }

        public static float2 CellToWorldCenter(int2 cell, float2 originXZ, float cellSize)
        {
            return originXZ + ((float2)cell + 0.5f) * cellSize;
        }

        /// <summary>
        /// 8-direction A*, diagonal moves forbidden across blocked corners.
        /// Invalid start/goal cells are snapped to the nearest walkable cell
        /// (spiral search, radius 8) before failing.
        /// Returns PathStatus semantics: 0 ok, 1 bad start, 2 bad goal, 3 no path.
        /// On success pathCells holds the route from start to goal, excluding the
        /// start cell, including the goal cell.
        /// </summary>
        public static int Solve(
            NativeArray<byte> blocked, int width, int height,
            int2 start, int2 goal,
            ref NativeList<int2> pathCells, Allocator scratchAlloc)
        {
            pathCells.Clear();

            if (!IsWalkable(blocked, width, height, start) &&
                !TryFindNearestWalkable(blocked, width, height, start, 8, out start))
                return PathStatus.InvalidStart;
            if (!IsWalkable(blocked, width, height, goal) &&
                !TryFindNearestWalkable(blocked, width, height, goal, 8, out goal))
                return PathStatus.InvalidGoal;

            if (math.all(start == goal))
                return PathStatus.Success; // already there: empty path

            int n = width * height;
            // Scratch per solve. Allocated with Temp by the caller's job and
            // disposed here before returning; zero-initialized by default.
            var gScore = new NativeArray<float>(n, scratchAlloc);
            var cameFrom = new NativeArray<int>(n, scratchAlloc);
            var nodeState = new NativeArray<byte>(n, scratchAlloc); // 0=unvisited 1=open 2=closed
            var heap = new NativeList<int>(256, scratchAlloc);      // binary min-heap on f = g + h

            int startIdx = start.y * width + start.x;
            int goalIdx = goal.y * width + goal.x;
            gScore[startIdx] = 0f;
            nodeState[startIdx] = 1;
            HeapPush(heap, gScore, goal, width, startIdx);

            bool found = false;
            while (heap.Length > 0)
            {
                int current = HeapPop(heap, gScore, goal, width);
                if (nodeState[current] == 2)
                    continue; // stale heap entry (lazy deletion)
                if (current == goalIdx)
                {
                    found = true;
                    break;
                }
                nodeState[current] = 2;

                int cx = current % width;
                int cz = current / width;
                for (int d = 0; d < 8; d++)
                {
                    int nx = cx + kDirs[d].x;
                    int nz = cz + kDirs[d].y;
                    if (nx < 0 || nx >= width || nz < 0 || nz >= height)
                        continue;
                    int nIdx = nz * width + nx;
                    if (blocked[nIdx] != 0 || nodeState[nIdx] == 2)
                        continue;
                    if (d >= 4)
                    {
                        // No corner cutting: a diagonal step requires both
                        // orthogonal neighbor cells to be walkable.
                        if (blocked[cz * width + nx] != 0 || blocked[nz * width + cx] != 0)
                            continue;
                    }
                    float tentativeG = gScore[current] + kCosts[d];
                    if (nodeState[nIdx] == 0 || tentativeG < gScore[nIdx])
                    {
                        gScore[nIdx] = tentativeG;
                        cameFrom[nIdx] = current;
                        nodeState[nIdx] = 1;
                        HeapPush(heap, gScore, goal, width, nIdx);
                    }
                }
            }

            int result = PathStatus.NoPath;
            if (found)
            {
                // Walk cameFrom goal -> start, then reverse in place.
                int cur = goalIdx;
                while (cur != startIdx)
                {
                    pathCells.Add(new int2(cur % width, cur / width));
                    cur = cameFrom[cur];
                }
                for (int a = 0, b = pathCells.Length - 1; a < b; a++, b--)
                {
                    int2 tmp = pathCells[a];
                    pathCells[a] = pathCells[b];
                    pathCells[b] = tmp;
                }
                result = PathStatus.Success;
            }

            heap.Dispose();
            nodeState.Dispose();
            cameFrom.Dispose();
            gScore.Dispose();
            return result;
        }

        /// <summary>
        /// Greedy string-pulling: from each anchor cell, keep the farthest cell
        /// still connected by grid line-of-sight (Amanatides & Woo DDA).
        /// The output always contains cells[0] and the last cell.
        /// </summary>
        public static void SmoothPath(
            NativeArray<byte> blocked, int width, int height,
            NativeList<int2> cells, ref NativeList<int2> smoothed)
        {
            smoothed.Clear();
            if (cells.Length == 0)
                return;

            smoothed.Add(cells[0]);
            int anchor = 0;
            while (anchor < cells.Length - 1)
            {
                int far = anchor + 1;
                for (int k = cells.Length - 1; k > anchor + 1; k--)
                {
                    if (HasLineOfSight(blocked, width, height, cells[anchor], cells[k]))
                    {
                        far = k;
                        break;
                    }
                }
                smoothed.Add(cells[far]);
                anchor = far;
            }
        }

        static bool IsWalkable(NativeArray<byte> blocked, int width, int height, int2 c)
        {
            return c.x >= 0 && c.x < width && c.y >= 0 && c.y < height &&
                   blocked[c.y * width + c.x] == 0;
        }

        /// <summary>Spiral (ring-by-ring) search for the nearest walkable cell.</summary>
        static bool TryFindNearestWalkable(
            NativeArray<byte> blocked, int width, int height,
            int2 center, int maxRadius, out int2 result)
        {
            result = center;
            float bestSq = float.MaxValue;
            bool found = false;
            for (int r = 1; r <= maxRadius; r++)
            {
                for (int dz = -r; dz <= r; dz++)
                for (int dx = -r; dx <= r; dx++)
                {
                    if (math.max(math.abs(dx), math.abs(dz)) != r)
                        continue; // ring perimeter only
                    int2 c = center + new int2(dx, dz);
                    if (!IsWalkable(blocked, width, height, c))
                        continue;
                    float sq = dx * dx + dz * dz;
                    if (sq < bestSq)
                    {
                        bestSq = sq;
                        result = c;
                        found = true;
                    }
                }
                if (found)
                    return true; // nearest non-empty ring wins
            }
            return false;
        }

        static float FScore(NativeArray<float> gScore, int2 goal, int width, int idx)
        {
            int2 c = new int2(idx % width, idx / width);
            int2 d = math.abs(c - goal);
            // Octile distance heuristic (admissible for 8-dir with sqrt(2) diagonals).
            float h = math.max(d.x, d.y) + 0.41421356f * math.min(d.x, d.y);
            return gScore[idx] + h;
        }

        static void HeapPush(NativeList<int> heap, NativeArray<float> gScore, int2 goal, int width, int node)
        {
            heap.Add(node);
            int c = heap.Length - 1;
            while (c > 0)
            {
                int p = (c - 1) / 2;
                if (FScore(gScore, goal, width, heap[p]) <= FScore(gScore, goal, width, heap[c]))
                    break;
                int tmp = heap[p];
                heap[p] = heap[c];
                heap[c] = tmp;
                c = p;
            }
        }

        static int HeapPop(NativeList<int> heap, NativeArray<float> gScore, int2 goal, int width)
        {
            int top = heap[0];
            int last = heap[heap.Length - 1];
            heap.RemoveAt(heap.Length - 1);
            if (heap.Length > 0)
            {
                heap[0] = last;
                int c = 0;
                for (;;)
                {
                    int l = c * 2 + 1, r = l + 1, smallest = c;
                    if (l < heap.Length && FScore(gScore, goal, width, heap[l]) < FScore(gScore, goal, width, heap[smallest]))
                        smallest = l;
                    if (r < heap.Length && FScore(gScore, goal, width, heap[r]) < FScore(gScore, goal, width, heap[smallest]))
                        smallest = r;
                    if (smallest == c)
                        break;
                    int tmp = heap[c];
                    heap[c] = heap[smallest];
                    heap[smallest] = tmp;
                    c = smallest;
                }
            }
            return top;
        }

        /// <summary>
        /// Grid LOS between two cells via Amanatides & Woo voxel traversal.
        /// Returns false if any entered cell (excluding the start cell) is blocked
        /// or out of bounds. When the ray passes exactly through a grid corner we
        /// step both axes, which keeps the no-corner-cutting policy consistent.
        /// </summary>
        static bool HasLineOfSight(NativeArray<byte> blocked, int width, int height, int2 a, int2 b)
        {
            float2 p0 = new float2(a.x + 0.5f, a.y + 0.5f);
            float2 p1 = new float2(b.x + 0.5f, b.y + 0.5f);
            float2 d = p1 - p0;

            int x = a.x, z = a.y;
            int stepX = d.x > 0f ? 1 : -1;
            int stepZ = d.y > 0f ? 1 : -1;

            float tDeltaX = math.abs(d.x) > 1e-6f ? math.abs(1f / d.x) : float.MaxValue;
            float tDeltaZ = math.abs(d.y) > 1e-6f ? math.abs(1f / d.y) : float.MaxValue;

            float tMaxX = float.MaxValue;
            if (tDeltaX < float.MaxValue)
            {
                float boundary = stepX > 0 ? x + 1f : x;
                tMaxX = (boundary - p0.x) / d.x;
            }
            float tMaxZ = float.MaxValue;
            if (tDeltaZ < float.MaxValue)
            {
                float boundary = stepZ > 0 ? z + 1f : z;
                tMaxZ = (boundary - p0.y) / d.y;
            }

            int guard = 0;
            int maxSteps = width + height + 2;
            while ((x != b.x || z != b.y) && guard++ < maxSteps)
            {
                if (tMaxX < tMaxZ)
                {
                    x += stepX;
                    tMaxX += tDeltaX;
                }
                else if (tMaxZ < tMaxX)
                {
                    z += stepZ;
                    tMaxZ += tDeltaZ;
                }
                else
                {
                    // exact corner crossing: advance both axes
                    x += stepX;
                    z += stepZ;
                    tMaxX += tDeltaX;
                    tMaxZ += tDeltaZ;
                }
                if (x < 0 || x >= width || z < 0 || z >= height)
                    return false;
                if (blocked[z * width + x] != 0)
                    return false;
            }
            return true;
        }
    }
}
