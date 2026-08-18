using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;
using AiNavMesh = UnityEngine.AI.NavMesh;

namespace GridPathfinding.NavMesh.Demo
{
    /// <summary>
    /// Demo driver for the NavMesh subsystem: spawns the NPC crowd, wires
    /// random wandering, handles input (right-click command, Space = wander,
    /// C = toggle NavMeshObstacle carving demo), draws the OnGUI debug HUD and
    /// drives the RTS camera (WASD / screen-edge pan, scroll-wheel zoom).
    ///
    /// The carve demo activates a small number of NavMeshObstacle (carve)
    /// objects. Toggling carving triggers a main-thread partial NavMesh
    /// rebake per obstacle, which is exactly why it is off by default and
    /// limited to a handful of simultaneous obstacles; the HUD says so.
    /// After toggling, all agents are re-issued wander orders so their paths
    /// route around the freshly carved holes.
    /// </summary>
    public class NavMeshDemoController : MonoBehaviour
    {
        [Header("Spawning")]
        public int npcCount = 1000;
        public float wanderIntervalMin = 5f;
        public float wanderIntervalMax = 15f;

        [Header("Carve Obstacle Demo (default off)")]
        public int carveObstacleCount = 4;
        public float carveObstacleSize = 3f;

        [Header("Camera")]
        public float panSpeed = 25f;
        public float edgeScrollMargin = 12f;
        public float zoomSpeed = 30f;
        public float minCamY = 8f;
        public float maxCamY = 90f;

        readonly List<NavMeshPathAgent> _agents = new List<NavMeshPathAgent>(1024);
        float[] _wanderTimers = new float[0];
        NavMeshInstancedRenderer _renderer;

        GameObject[] _carveObstacles = new GameObject[0];
        bool _carveActive;

        // Sliding-average FPS over a ring buffer (no per-frame GC).
        const int FpsSamples = 60;
        readonly float[] _frameTimes = new float[FpsSamples];
        int _frameCursor;
        int _frameCount;

        void Start()
        {
            _renderer = GetComponent<NavMeshInstancedRenderer>();
            SpawnNpcs();
            CreateCarveObstacles();
        }

        void SpawnNpcs()
        {
            if (NavMeshPathManager.Instance == null)
            {
                Debug.LogError("[GridPathfinding.NavMesh] NavMeshDemoController needs an active NavMeshPathManager.");
                enabled = false;
                return;
            }

            _wanderTimers = new float[npcCount];
            for (int i = 0; i < npcCount; i++)
            {
                Vector3 pos = RandomNavMeshPosition();
                var go = new GameObject("NPC_" + i);
                go.transform.position = pos;
                var agent = go.AddComponent<NavMeshPathAgent>();
                agent.syncTransform = false; // rendering is handled by NavMeshInstancedRenderer
                _agents.Add(agent);
                _renderer?.AddAgent(agent);
                _wanderTimers[i] = Random.Range(0f, wanderIntervalMax); // stagger first orders
            }
        }

        void CreateCarveObstacles()
        {
            int count = Mathf.Max(0, carveObstacleCount);
            _carveObstacles = new GameObject[count];
            if (count == 0)
                return;

            var mat = new Material(Shader.Find("Standard"))
            {
                name = "CarveObstacleMat",
                color = new Color(0.85f, 0.3f, 0.25f)
            };
            for (int i = 0; i < count; i++)
            {
                var go = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                go.name = "CarveObstacle_" + i;
                // Visual only: carving is NavMesh-only, no physics involved.
                Destroy(go.GetComponent<Collider>());
                go.transform.localScale = new Vector3(carveObstacleSize, 1.5f, carveObstacleSize);
                go.GetComponent<MeshRenderer>().sharedMaterial = mat;

                var obstacle = go.AddComponent<NavMeshObstacle>();
                obstacle.shape = NavMeshObstacleShape.Box;
                obstacle.size = new Vector3(carveObstacleSize, 3f, carveObstacleSize);
                obstacle.carving = true;
                obstacle.carveOnlyStationary = true;
                obstacle.enabled = false; // parked until the demo is toggled on

                go.transform.position = new Vector3(0f, -100f, 0f);
                _carveObstacles[i] = go;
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
                NavMeshPathAgent agent = _agents[i];
                if (agent != null)
                    agent.SetDestination(RandomNavMeshPosition());
                _wanderTimers[i] = Random.Range(wanderIntervalMin, wanderIntervalMax);
            }
        }

        void CommandAllWander()
        {
            for (int i = 0; i < _agents.Count; i++)
            {
                if (_agents[i] != null)
                    _agents[i].SetDestination(RandomNavMeshPosition());
                _wanderTimers[i] = Random.Range(wanderIntervalMin, wanderIntervalMax);
            }
        }

        /// <summary>Random point on the baked NavMesh inside the terrain bounds.</summary>
        Vector3 RandomNavMeshPosition()
        {
            for (int attempt = 0; attempt < 32; attempt++)
            {
                float x = Random.Range(3f, NavMeshDemoGround.Size - 3f);
                float z = Random.Range(3f, NavMeshDemoGround.Size - 3f);
                float y = NavMeshDemoGround.SampleHeight(x, z);
                if (AiNavMesh.SamplePosition(new Vector3(x, y + 1f, z), out NavMeshHit hit, 4f, AiNavMesh.AllAreas))
                    return hit.position;
            }
            // Fallback near the field center; the manager's snap pass fixes Y.
            return new Vector3(NavMeshDemoGround.Size * 0.5f, 5f, NavMeshDemoGround.Size * 0.5f);
        }

        // ------------------------------------------------------------------
        // Input
        // ------------------------------------------------------------------

        void UpdateInput()
        {
            if (NavMeshPathManager.Instance == null || Camera.main == null)
                return;

            if (Input.GetKeyDown(KeyCode.Space))
                CommandAllWander();

            if (Input.GetKeyDown(KeyCode.C))
                SetCarveActive(!_carveActive);

            // Right click: command the whole crowd to the clicked point.
            if (Input.GetMouseButtonDown(1) && RaycastGround(out Vector3 target))
            {
                for (int i = 0; i < _agents.Count; i++)
                {
                    if (_agents[i] != null)
                        _agents[i].SetDestination(target);
                }
            }
        }

        bool RaycastGround(out Vector3 point)
        {
            point = default;
            Ray ray = Camera.main.ScreenPointToRay(Input.mousePosition);
            // Ground sits on the built-in Default layer (1 << 0).
            if (!Physics.Raycast(ray, out RaycastHit hit, 500f, 1))
                return false;
            point = hit.point;
            return true;
        }

        /// <summary>
        /// Toggles the NavMeshObstacle carving demo. Each enable/disable of a
        /// carving obstacle updates the NavMesh on the MAIN THREAD (partial
        /// rebake) — this is the documented cost of carving, hence the small
        /// fixed obstacle count.
        /// </summary>
        void SetCarveActive(bool active)
        {
            _carveActive = active;
            for (int i = 0; i < _carveObstacles.Length; i++)
            {
                GameObject go = _carveObstacles[i];
                var obstacle = go.GetComponent<NavMeshObstacle>();
                if (active)
                {
                    go.transform.position = RandomNavMeshPosition() + Vector3.up * 1.5f;
                    obstacle.enabled = true;
                }
                else
                {
                    obstacle.enabled = false;
                    go.transform.position = new Vector3(0f, -100f, 0f);
                }
            }

            if (active)
                CommandAllWander(); // repath around the freshly carved holes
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
            NavMeshPathManager gm = NavMeshPathManager.Instance;
            int queue = gm != null ? gm.PendingPathRequests : 0;

            GUILayout.BeginArea(new Rect(10f, 10f, 340f, 190f), GUI.skin.box);
            GUILayout.Label($"FPS (avg): {AverageFps():F1}");
            GUILayout.Label($"NPCs: {_agents.Count}");
            GUILayout.Label($"Path queue: {queue}");
            GUILayout.Label($"Carve obstacles [C]: {(_carveActive ? "ON" : "OFF")}");
            if (_carveActive)
                GUILayout.Label("(carving = main-thread partial NavMesh rebake)");
            GUILayout.Space(6f);
            GUILayout.Label("Right click: command all NPCs");
            GUILayout.Label("Space: wander | C: carve obstacle demo");
            GUILayout.Label("WASD/edge: pan | Wheel: zoom");
            GUILayout.EndArea();
        }
    }
}
