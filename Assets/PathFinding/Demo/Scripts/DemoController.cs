using System.Collections.Generic;
using UnityEngine;

namespace GridPathfinding.Demo
{
    /// <summary>
    /// Demo driver: spawns the NPC crowd, wires random wandering, handles
    /// input (right-click command, drag to paint dynamic obstacles, X toggles
    /// erase, Space = wander), draws the OnGUI debug HUD and drives the RTS
    /// camera (WASD / screen-edge pan, scroll-wheel zoom).
    /// </summary>
    public class DemoController : MonoBehaviour
    {
        [Header("Spawning")]
        public int npcCount = 1000;
        public float wanderIntervalMin = 5f;
        public float wanderIntervalMax = 15f;

        [Header("Obstacle Painting")]
        [Tooltip("Brush radius in cells when painting dynamic obstacles.")]
        public int paintBrushRadius = 2;

        [Header("Camera")]
        public float panSpeed = 25f;
        public float edgeScrollMargin = 12f;
        public float zoomSpeed = 30f;
        public float minCamY = 8f;
        public float maxCamY = 90f;

        readonly List<NpcAgent> _agents = new List<NpcAgent>(1024);
        float[] _wanderTimers = new float[0];
        InstancedNpcRenderer _renderer;
        bool _eraseMode;

        // Sliding-average FPS over a ring buffer (no per-frame GC).
        const int FpsSamples = 60;
        readonly float[] _frameTimes = new float[FpsSamples];
        int _frameCursor;
        int _frameCount;

        void Start()
        {
            // Runtime fallback: the demo scene normally ships its own ground.
            if (GameObject.Find("Ground") == null)
                DemoGround.CreateGround();

            _renderer = GetComponent<InstancedNpcRenderer>();

            SpawnNpcs();
        }

        void SpawnNpcs()
        {
            GridManager gm = GridManager.Instance;
            if (gm == null || gm.config == null)
            {
                Debug.LogError("[GridPathfinding] DemoController needs an active GridManager with a GridConfig.");
                enabled = false;
                return;
            }
            GridConfig config = gm.config;

            _wanderTimers = new float[npcCount];
            for (int i = 0; i < npcCount; i++)
            {
                Vector3 pos = RandomWalkablePosition(config);
                var go = new GameObject("NPC_" + i);
                go.transform.position = pos;
                var agent = go.AddComponent<NpcAgent>();
                agent.syncTransform = false; // rendering is handled by InstancedNpcRenderer
                _agents.Add(agent);
                _renderer?.AddAgent(agent);
                _wanderTimers[i] = Random.Range(0f, wanderIntervalMax); // stagger first orders
            }
        }

        void Update()
        {
            UpdateFps();
            UpdateWander();
            UpdateInput();
            UpdateCamera();
        }

        // ------------------------------------------------------------------
        // Behavior
        // ------------------------------------------------------------------

        void UpdateWander()
        {
            float dt = Time.deltaTime;
            for (int i = 0; i < _agents.Count; i++)
            {
                _wanderTimers[i] -= dt;
                if (_wanderTimers[i] > 0f)
                    continue;
                NpcAgent agent = _agents[i];
                if (agent != null)
                    agent.SetDestination(RandomWalkablePosition(GridManager.Instance.config));
                _wanderTimers[i] = Random.Range(wanderIntervalMin, wanderIntervalMax);
            }
        }

        void CommandAllWander()
        {
            GridConfig config = GridManager.Instance.config;
            for (int i = 0; i < _agents.Count; i++)
            {
                if (_agents[i] != null)
                    _agents[i].SetDestination(RandomWalkablePosition(config));
                _wanderTimers[i] = Random.Range(wanderIntervalMin, wanderIntervalMax);
            }
        }

        Vector3 RandomWalkablePosition(GridConfig config)
        {
            // Rejection-sample a walkable cell; the grid is mostly walkable so
            // this terminates almost immediately.
            for (int attempt = 0; attempt < 32; attempt++)
            {
                int x = Random.Range(0, config.width);
                int z = Random.Range(0, config.height);
                if (!config.IsBlocked(x, z))
                {
                    Vector3 p = config.CellToWorld(x, z);
                    p.y = 2f; // the ground-snap pass pulls agents down to the surface
                    return p;
                }
            }
            return config.CellToWorld(0, 0) + Vector3.up * 2f;
        }

        // ------------------------------------------------------------------
        // Input
        // ------------------------------------------------------------------

        void UpdateInput()
        {
            if (GridManager.Instance == null || Camera.main == null)
                return;

            if (Input.GetKeyDown(KeyCode.X))
                _eraseMode = !_eraseMode;

            if (Input.GetKeyDown(KeyCode.Space))
                CommandAllWander();

            // Right click: command the whole crowd to the clicked point.
            if (Input.GetMouseButtonDown(1) && RaycastGround(out Vector3 target))
            {
                for (int i = 0; i < _agents.Count; i++)
                {
                    if (_agents[i] != null)
                        _agents[i].SetDestination(target);
                }
            }

            // Left / middle drag: paint dynamic obstacles (X toggles erase).
            if ((Input.GetMouseButton(0) || Input.GetMouseButton(2)) && RaycastGround(out Vector3 paintPos))
            {
                PaintObstacles(paintPos, !_eraseMode);
            }
        }

        bool RaycastGround(out Vector3 point)
        {
            point = default;
            Ray ray = Camera.main.ScreenPointToRay(Input.mousePosition);
            if (!Physics.Raycast(ray, out RaycastHit hit, 500f, GridManager.Instance.groundMask))
                return false;
            point = hit.point;
            return true;
        }

        void PaintObstacles(Vector3 worldPos, bool blocked)
        {
            GridManager gm = GridManager.Instance;
            GridConfig config = gm.config;
            if (!config.WorldToCell(worldPos, out int cx, out int cz))
                return;
            int r = paintBrushRadius;
            float rSq = r * r;
            for (int dz = -r; dz <= r; dz++)
            for (int dx = -r; dx <= r; dx++)
            {
                if (dx * dx + dz * dz > rSq)
                    continue;
                int x = cx + dx;
                int z = cz + dz;
                if (config.InBounds(x, z))
                    gm.SetCellBlocked(x, z, blocked);
            }
        }

        // ------------------------------------------------------------------
        // RTS camera
        // ------------------------------------------------------------------

        void UpdateCamera()
        {
            Camera cam = Camera.main;
            if (cam == null)
                return;
            Transform t = cam.transform;
            Vector3 pos = t.position;

            float dt = Time.unscaledDeltaTime;
            float speed = panSpeed * (pos.y / 30f) * dt; // faster pan when zoomed out

            if (Input.GetKey(KeyCode.W)) pos.z += speed;
            if (Input.GetKey(KeyCode.S)) pos.z -= speed;
            if (Input.GetKey(KeyCode.A)) pos.x -= speed;
            if (Input.GetKey(KeyCode.D)) pos.x += speed;

            // Screen-edge scrolling while the cursor is inside the game view.
            Vector3 mouse = Input.mousePosition;
            if (mouse.x >= 0f && mouse.x <= Screen.width && mouse.y >= 0f && mouse.y <= Screen.height)
            {
                if (mouse.x < edgeScrollMargin) pos.x -= speed;
                if (mouse.x > Screen.width - edgeScrollMargin) pos.x += speed;
                if (mouse.y < edgeScrollMargin) pos.z -= speed;
                if (mouse.y > Screen.height - edgeScrollMargin) pos.z += speed;
            }

            // Zoom: move along the camera forward, keeping the RTS pitch.
            float scroll = Input.mouseScrollDelta.y;
            if (Mathf.Abs(scroll) > 0.01f)
            {
                Vector3 next = pos + t.forward * (scroll * zoomSpeed * dt * 10f);
                if (next.y >= minCamY && next.y <= maxCamY)
                    pos = next;
                else
                    pos.y = Mathf.Clamp(next.y, minCamY, maxCamY);
            }

            t.position = pos;
        }

        // ------------------------------------------------------------------
        // Debug HUD
        // ------------------------------------------------------------------

        void UpdateFps()
        {
            _frameTimes[_frameCursor] = Time.unscaledDeltaTime;
            _frameCursor = (_frameCursor + 1) % FpsSamples;
            if (_frameCount < FpsSamples)
                _frameCount++;
        }

        float AverageFps()
        {
            if (_frameCount == 0)
                return 0f;
            float sum = 0f;
            for (int i = 0; i < _frameCount; i++)
                sum += _frameTimes[i];
            return sum > 0f ? _frameCount / sum : 0f;
        }

        void OnGUI()
        {
            GridManager gm = GridManager.Instance;
            int queue = gm != null ? gm.PendingPathRequests : 0;

            GUILayout.BeginArea(new Rect(10f, 10f, 320f, 170f), GUI.skin.box);
            GUILayout.Label($"FPS (avg): {AverageFps():F1}");
            GUILayout.Label($"NPCs: {_agents.Count}");
            GUILayout.Label($"Path queue: {queue}");
            GUILayout.Label($"Obstacle paint mode: {(_eraseMode ? "ERASE" : "BLOCK")}");
            GUILayout.Space(6f);
            GUILayout.Label("Right click: command all NPCs");
            GUILayout.Label("LMB/MMB drag: paint obstacles | X: erase toggle");
            GUILayout.Label("Space: wander | WASD/edge: pan | Wheel: zoom");
            GUILayout.EndArea();
        }
    }
}
