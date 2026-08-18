using System.Collections.Generic;
using UnityEngine;

namespace GridPathfinding.NavMesh.Demo
{
    /// <summary>
    /// NavMesh counterpart of the grid system's InstancedNpcRenderer: draws
    /// every registered NPC with a single instanced capsule mesh via
    /// Graphics.DrawMeshInstanced (one draw call per batch of 500), reading
    /// positions/velocities from NavMeshPathManager.
    ///
    /// Per-instance color: tinted by speed normally, flashed for 0.3s when the
    /// agent's OnObstacleAhead event fires (Left = red, Right = yellow,
    /// Center = blue) to visualize the avoidance notifications.
    ///
    /// All buffers are persistent and reused: zero per-frame GC allocations.
    /// </summary>
    public class NavMeshInstancedRenderer : MonoBehaviour
    {
        const int BatchSize = 500; // stays well under the 1023 instancing limit
        const float MeshHeight = 1.8f;
        const float MeshRadius = 0.25f;
        const float FlashDuration = 0.3f;

        static readonly int ColorId = Shader.PropertyToID("_Color");

        readonly List<NavMeshPathAgent> _agents = new List<NavMeshPathAgent>(1024);

        Mesh _mesh;
        Material _material;
        MaterialPropertyBlock _mpb;

        // Persistent per-agent buffers, grown on demand, never per-frame.
        Matrix4x4[] _matrices = new Matrix4x4[0];
        Vector4[] _colors = new Vector4[0];
        float[] _yaws = new float[0];
        float[] _flashTimers = new float[0];
        Color[] _flashColors = new Color[0];

        // Fixed-size batch staging buffers for DrawMeshInstanced.
        Matrix4x4[] _batchMatrices;
        Vector4[] _batchColors;
        Vector4[] _tailColors; // exact-size colors array for a partial tail batch

        void OnEnable()
        {
            if (_mesh == null)
                _mesh = CreateCapsuleMesh();
            if (_material == null)
            {
                _material = new Material(Shader.Find("Standard")) { enableInstancing = true };
            }
            _mpb = new MaterialPropertyBlock();
            _batchMatrices = new Matrix4x4[BatchSize];
            _batchColors = new Vector4[BatchSize];
        }

        /// <summary>Registers an agent for rendering and hooks its obstacle event.</summary>
        public void AddAgent(NavMeshPathAgent agent)
        {
            if (agent == null)
                return;
            int index = _agents.Count;
            _agents.Add(agent);
            agent.OnObstacleAhead += info => OnAgentObstacle(index, info);
        }

        public int AgentCount => _agents.Count;

        void OnAgentObstacle(int index, NavMeshPathAgent.ObstacleInfo info)
        {
            if (index < 0 || index >= _flashTimers.Length)
                return;
            _flashTimers[index] = FlashDuration;
            switch (info.side)
            {
                case ObstacleSide.Left: _flashColors[index] = Color.red; break;
                case ObstacleSide.Right: _flashColors[index] = Color.yellow; break;
                default: _flashColors[index] = Color.blue; break;
            }
        }

        void LateUpdate()
        {
            int count = _agents.Count;
            if (count == 0 || _mesh == null || _material == null)
                return;

            EnsureCapacity(count);

            float dt = Time.deltaTime;
            for (int i = 0; i < count; i++)
            {
                NavMeshPathAgent agent = _agents[i];
                Vector3 pos;
                Vector3 vel;
                if (agent != null && agent.AgentIndex >= 0 && NavMeshPathManager.Instance != null)
                {
                    pos = NavMeshPathManager.Instance.GetAgentPosition(agent.AgentIndex);
                    vel = NavMeshPathManager.Instance.GetAgentVelocity(agent.AgentIndex);
                }
                else if (agent != null)
                {
                    pos = agent.transform.position;
                    vel = Vector3.zero;
                }
                else
                {
                    continue;
                }

                // Heading from velocity yaw; persists when idle.
                Vector2 flat = new Vector2(vel.x, vel.z);
                if (flat.sqrMagnitude > 0.01f)
                    _yaws[i] = Mathf.Atan2(flat.x, flat.y) * Mathf.Rad2Deg;

                pos.y += MeshHeight * 0.5f; // capsule pivot is at its center
                _matrices[i] = Matrix4x4.TRS(
                    pos,
                    Quaternion.Euler(0f, _yaws[i], 0f),
                    new Vector3(MeshRadius * 2f, MeshHeight * 0.5f, MeshRadius * 2f));

                // Color: obstacle flash overrides the speed tint.
                if (_flashTimers[i] > 0f)
                {
                    _flashTimers[i] -= dt;
                    _colors[i] = _flashColors[i];
                }
                else
                {
                    float speedT = Mathf.Clamp01(flat.magnitude / 2.5f);
                    _colors[i] = Color.Lerp(
                        new Color(0.25f, 0.35f, 0.8f),
                        new Color(0.3f, 0.9f, 0.35f),
                        speedT);
                }
            }

            // Submit in fixed-size batches; staging buffers are reused.
            for (int start = 0; start < count; start += BatchSize)
            {
                int batch = Mathf.Min(BatchSize, count - start);
                System.Array.Copy(_matrices, start, _batchMatrices, 0, batch);
                System.Array.Copy(_colors, start, _batchColors, 0, batch);
                // The per-instance color array must match the instance count
                // exactly, so a partial tail batch uses its own cached array.
                Vector4[] colorSrc = _batchColors;
                if (batch != BatchSize)
                {
                    if (_tailColors == null || _tailColors.Length != batch)
                        _tailColors = new Vector4[batch];
                    System.Array.Copy(_colors, start, _tailColors, 0, batch);
                    colorSrc = _tailColors;
                }
                _mpb.SetVectorArray(ColorId, colorSrc);
                Graphics.DrawMeshInstanced(_mesh, 0, _material, _batchMatrices, batch, _mpb);
            }
        }

        void EnsureCapacity(int count)
        {
            if (_matrices.Length >= count)
                return;
            int cap = Mathf.Max(count, _matrices.Length * 2, 128);
            System.Array.Resize(ref _matrices, cap);
            System.Array.Resize(ref _colors, cap);
            System.Array.Resize(ref _yaws, cap);
            System.Array.Resize(ref _flashTimers, cap);
            System.Array.Resize(ref _flashColors, cap);
        }

        /// <summary>
        /// Grabs the built-in capsule mesh (2m tall, r=0.5, pivot at center) by
        /// instantiating and destroying a primitive; the shared mesh persists.
        /// </summary>
        static Mesh CreateCapsuleMesh()
        {
            var temp = GameObject.CreatePrimitive(PrimitiveType.Capsule);
            Mesh mesh = temp.GetComponent<MeshFilter>().sharedMesh;
            if (Application.isPlaying)
                Destroy(temp);
            else
                DestroyImmediate(temp);
            return mesh;
        }
    }
}
