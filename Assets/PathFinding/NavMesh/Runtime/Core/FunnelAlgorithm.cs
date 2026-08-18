using Unity.Collections;
using Unity.Mathematics;

namespace GridPathfinding.NavMesh
{
    /// <summary>
    /// Simple-stupid-funnel (string pulling) over the portal list of a NavMesh
    /// polygon corridor, ported from Mikko Mononen's reference implementation
    /// to the XZ plane. Portals must be ordered left/right relative to the
    /// direction of travel, which is exactly what NavMeshQuery.GetPortalPoints
    /// returns.
    ///
    /// Plain static methods with NO [BurstCompile] attribute: this is called
    /// from NavMeshPathfindJob, which cannot be Burst-compiled anyway
    /// (NavMeshQuery is a native API). Same treatment as v1's AStarSolver.
    /// </summary>
    public static class FunnelAlgorithm
    {
        // 2D cross product (b - a) x (c - a) in the XZ plane.
        static float TriArea2(float2 a, float2 b, float2 c)
        {
            float ax = b.x - a.x, ay = b.y - a.y;
            float bx = c.x - a.x, by = c.y - a.y;
            return bx * ay - ax * by;
        }

        static bool VEqual(float2 a, float2 b)
        {
            return math.distancesq(a, b) < 1e-6f;
        }

        /// <summary>
        /// Runs the funnel from <paramref name="startPos"/> to
        /// <paramref name="endPos"/> through <paramref name="portalCount"/>
        /// portals (portal k sits between corridor polygon k and k+1; only the
        /// XZ components of the float3 portal points are used).
        ///
        /// Writes the corner sequence (excluding start, including end) into
        /// <paramref name="outWaypoints"/> and returns the corner count
        /// (always >= 1 on success). Returns 0 when the output capacity would
        /// be exceeded; the caller then falls back to a portal-midpoint path.
        /// </summary>
        public static int Run(float3 startPos, float3 endPos,
            NativeArray<float3> portalLeft, NativeArray<float3> portalRight, int portalCount,
            NativeArray<float2> outWaypoints, int maxWaypoints)
        {
            float2 start = new float2(startPos.x, startPos.z);
            float2 end = new float2(endPos.x, endPos.z);

            int n = 0;

            // Virtual portal sequence: index 0 = start point (left == right),
            // indices 1..portalCount = fetched portals, index portalCount+1 =
            // end point (left == right).
            float2 portalApex = start;
            float2 portalLeftP = start;
            float2 portalRightP = start;
            int apexIndex = 0, leftIndex = 0, rightIndex = 0;
            int last = portalCount + 1;

            for (int i = 1; i <= last; i++)
            {
                float2 left = i <= portalCount
                    ? new float2(portalLeft[i - 1].x, portalLeft[i - 1].z)
                    : end;
                float2 right = i <= portalCount
                    ? new float2(portalRight[i - 1].x, portalRight[i - 1].z)
                    : end;

                // Update right vertex.
                if (TriArea2(portalApex, portalRightP, right) <= 0f)
                {
                    if (VEqual(portalApex, portalRightP) || TriArea2(portalApex, portalLeftP, right) > 0f)
                    {
                        portalRightP = right;
                        rightIndex = i;
                    }
                    else
                    {
                        // Right crossed over left: left becomes a corner,
                        // restart the scan from there.
                        if (n >= maxWaypoints - 1)
                            return 0; // keep one slot for the end point
                        AppendCorner(outWaypoints, ref n, portalLeftP);
                        portalApex = portalLeftP;
                        apexIndex = leftIndex;
                        portalLeftP = portalApex;
                        portalRightP = portalApex;
                        leftIndex = apexIndex;
                        rightIndex = apexIndex;
                        i = apexIndex;
                        continue;
                    }
                }

                // Update left vertex.
                if (TriArea2(portalApex, portalLeftP, left) >= 0f)
                {
                    if (VEqual(portalApex, portalLeftP) || TriArea2(portalApex, portalRightP, left) < 0f)
                    {
                        portalLeftP = left;
                        leftIndex = i;
                    }
                    else
                    {
                        // Left crossed over right: right becomes a corner.
                        if (n >= maxWaypoints - 1)
                            return 0;
                        AppendCorner(outWaypoints, ref n, portalRightP);
                        portalApex = portalRightP;
                        apexIndex = rightIndex;
                        portalLeftP = portalApex;
                        portalRightP = portalApex;
                        leftIndex = apexIndex;
                        rightIndex = apexIndex;
                        i = apexIndex;
                        continue;
                    }
                }
            }

            if (n >= maxWaypoints)
                return 0;
            AppendCorner(outWaypoints, ref n, end);
            if (n == 0)
            {
                // Degenerate straight corridor: just head for the goal.
                outWaypoints[0] = end;
                n = 1;
            }
            return n;
        }

        static void AppendCorner(NativeArray<float2> output, ref int n, float2 p)
        {
            // Skip near-duplicate consecutive corners (zero-length segments
            // would confuse the pure-pursuit follower).
            if (n > 0 && math.distancesq(output[n - 1], p) < 0.0025f)
                return;
            output[n++] = p;
        }
    }
}
