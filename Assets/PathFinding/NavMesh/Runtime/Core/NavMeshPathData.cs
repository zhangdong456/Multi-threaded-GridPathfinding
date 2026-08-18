using Unity.Mathematics;

namespace GridPathfinding.NavMesh
{
    /// <summary>
    /// A single NavMesh pathfinding request. Unlike the grid system's PathRequest
    /// this carries full 3D world positions: Y is used when snapping start/goal
    /// onto the NavMesh via NavMeshQuery.MapLocation.
    /// Results reuse the grid system's PathResult / PathStatus / ObstacleSide /
    /// AgentState definitions (namespace GridPathfinding).
    /// </summary>
    public struct NavMeshPathRequest
    {
        public int agentIndex;
        public float3 start;
        public float3 goal;
    }
}
