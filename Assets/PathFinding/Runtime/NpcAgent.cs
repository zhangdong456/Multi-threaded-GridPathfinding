using System;
using UnityEngine;

namespace GridPathfinding
{
    /// <summary>
    /// Business-facing component for one NPC. Registers itself with GridManager
    /// and mirrors the simulated state back to the transform when syncTransform
    /// is enabled.
    ///
    /// Requires a GridManager to exist in the scene. Registration happens in
    /// OnEnable if the manager is already up, otherwise lazily on the first
    /// Update (scene load order between Awake/OnEnable of different objects is
    /// not guaranteed).
    /// </summary>
    public class NpcAgent : MonoBehaviour
    {
        public float radius = 0.25f;
        public float moveSpeed = 2f;
        public float detectRange = 2.5f;

        /// <summary>Minimum seconds between two OnObstacleAhead events (enforced by GridManager).</summary>
        public float obstacleEventCooldown = 0.5f;

        public bool syncTransform = true;
        public float turnSpeedDegPerSec = 720f;

        public struct ObstacleInfo
        {
            /// <summary>The blocking agent; null if it has no NpcAgent component.</summary>
            public NpcAgent other;
            public float distance;
            public ObstacleSide side;
            /// <summary>other velocity - own velocity, world XZ (y = 0).</summary>
            public Vector3 relativeVelocity;
        }

        /// <summary>
        /// Fired (from GridManager.LateUpdate, with per-agent cooldown) when a
        /// blocker stands in the forward cone within detectRange.
        /// </summary>
        public event Action<ObstacleInfo> OnObstacleAhead;

        /// <summary>Stable simulation index, -1 while not registered.</summary>
        public int AgentIndex { get; private set; } = -1;

        public Vector3 Position =>
            AgentIndex >= 0 && GridManager.Instance != null
                ? GridManager.Instance.GetAgentPosition(AgentIndex)
                : transform.position;

        public Vector3 Velocity =>
            AgentIndex >= 0 && GridManager.Instance != null
                ? GridManager.Instance.GetAgentVelocity(AgentIndex)
                : Vector3.zero;

        public bool IsMoving =>
            AgentIndex >= 0 && GridManager.Instance != null &&
            GridManager.Instance.IsAgentMoving(AgentIndex);

        void OnEnable()
        {
            TryRegister();
        }

        void OnDisable()
        {
            if (AgentIndex >= 0 && GridManager.Instance != null)
                GridManager.Instance.UnregisterAgent(AgentIndex);
            AgentIndex = -1;
        }

        void Update()
        {
            if (AgentIndex < 0)
                TryRegister();
        }

        void TryRegister()
        {
            if (AgentIndex >= 0 || GridManager.Instance == null)
                return;
            AgentIndex = GridManager.Instance.RegisterAgent(radius, moveSpeed, detectRange, transform.position);
            GridManager.Instance.BindAgent(AgentIndex, this);
        }

        /// <summary>Commands the agent to path towards a world position.</summary>
        public void SetDestination(Vector3 worldPos)
        {
            if (AgentIndex >= 0 && GridManager.Instance != null)
                GridManager.Instance.RequestPath(AgentIndex, worldPos);
        }

        /// <summary>Immediately stops the agent and clears its current path.</summary>
        public void Stop()
        {
            if (AgentIndex >= 0 && GridManager.Instance != null)
                GridManager.Instance.ClearPath(AgentIndex);
        }

        internal void RaiseObstacleAhead(ObstacleInfo info)
        {
            // Cooldown is handled by GridManager (per-agent timer); this just fans out.
            OnObstacleAhead?.Invoke(info);
        }

        void LateUpdate()
        {
            if (!syncTransform || AgentIndex < 0 || GridManager.Instance == null)
                return;
            // GridManager has DefaultExecutionOrder(-100), so its LateUpdate has
            // already completed the job chain: these reads never race the workers.
            transform.position = GridManager.Instance.GetAgentPosition(AgentIndex);

            Vector3 vel = GridManager.Instance.GetAgentVelocity(AgentIndex);
            var flat = new Vector3(vel.x, 0f, vel.z);
            if (flat.sqrMagnitude > 0.001f)
            {
                Quaternion target = Quaternion.LookRotation(flat.normalized, Vector3.up);
                transform.rotation = Quaternion.RotateTowards(
                    transform.rotation, target, turnSpeedDegPerSec * Time.deltaTime);
            }
        }
    }
}
