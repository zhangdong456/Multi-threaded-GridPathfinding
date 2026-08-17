using Unity.Mathematics;

namespace GridPathfinding
{
    /// <summary>
    /// A single pathfinding request. <see cref="start"/> and <see cref="goal"/> are
    /// world-space XZ positions (Y is handled by the ground-snap pass).
    /// </summary>
    public struct PathRequest
    {
        public int agentIndex;
        public float2 start;
        public float2 goal;
    }

    /// <summary>
    /// Result of one solved request. waypoints live in a shared pool:
    /// [waypointStart, waypointStart + waypointCount).
    /// status: 0 = success, 1 = invalid start, 2 = invalid goal, 3 = no path found.
    /// </summary>
    public struct PathResult
    {
        public int agentIndex;
        public int waypointStart;
        public int waypointCount;
        public byte status;
    }

    /// <summary>Which side an ahead-blocker is on, relative to the agent's forward.</summary>
    public enum ObstacleSide : byte
    {
        None = 0,
        Left = 1,
        Right = 2,
        Center = 3
    }

    /// <summary>Agent movement states stored in the SoA state array (shared with jobs).</summary>
    public static class AgentState
    {
        public const byte Idle = 0;
        public const byte Moving = 1;
        public const byte NeedRepath = 2;
    }

    /// <summary>PathResult.status codes (mirrors the doc comment on PathResult).</summary>
    public static class PathStatus
    {
        public const byte Success = 0;
        public const byte InvalidStart = 1;
        public const byte InvalidGoal = 2;
        public const byte NoPath = 3;
    }
}
