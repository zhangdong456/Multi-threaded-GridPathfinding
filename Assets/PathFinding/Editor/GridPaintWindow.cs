using UnityEditor;
using UnityEngine;

namespace GridPathfinding.EditorTools
{
    /// <summary>
    /// Scene-view brush tool for painting blocked cells into a GridConfig asset.
    ///
    /// Controls (only while this window is open and a GridConfig is assigned):
    ///   Left mouse       paint blocked cells with the brush
    ///   Shift + Left     erase blocked cells
    ///   R                toggle rectangle mode (drag a rect to fill / erase)
    ///   Brush radius     1..10 cells, slider in the window
    ///   Grid Y Offset    raises the hover/drawing plane above the terrain
    ///   Paint Mode       off = scene clicks are not intercepted (free navigation)
    ///   Show Grid        off = nothing is drawn in the scene view
    ///   Show Grid Lines  off = only blocked cells / brush are drawn, no wireframe
    ///
    /// All edits go through Undo.RecordObject and mark the asset dirty.
    /// When no GridConfig is targeted the tool never intercepts scene input.
    /// </summary>
    public class GridPaintWindow : EditorWindow
    {
        GridConfig _config;
        int _brushRadius = 3;
        bool _rectMode;

        // Display / interaction toggles.
        bool _paintEnabled = true;   // false: view-only, scene clicks are not intercepted
        bool _showGrid = true;       // false: draw nothing in the scene view
        bool _showGridLines = true;  // draw the full grid wireframe (follows Y Offset)
        float _yOffset = 0.1f;       // extra height above GridConfig.origin for hover plane + drawing

        // Stroke state (one undo group per stroke).
        bool _painting;
        int _strokeGroup;

        // Rectangle drag state.
        bool _rectDragging;
        int _rectStartX, _rectStartZ;
        int _rectEndX, _rectEndZ;

        // Hovered cell under the mouse (grid coords + validity).
        int _hoverX, _hoverZ;
        bool _hoverValid;

        [MenuItem("GridPathfinding/Grid Painter")]
        static void Open()
        {
            GetWindow<GridPaintWindow>("Grid Painter");
        }

        void OnEnable()
        {
            SceneView.duringSceneGui += OnSceneGUI;
        }

        void OnDisable()
        {
            SceneView.duringSceneGui -= OnSceneGUI;
        }

        void OnGUI()
        {
            EditorGUILayout.LabelField("Target Grid", EditorStyles.boldLabel);
            _config = (GridConfig)EditorGUILayout.ObjectField(
                "Grid Config", _config, typeof(GridConfig), false);

            using (new EditorGUI.DisabledScope(_config != null))
            {
                if (GUILayout.Button("Create New GridConfig"))
                    CreateNewConfig();
            }

            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Display", EditorStyles.boldLabel);
            _paintEnabled = EditorGUILayout.ToggleLeft(
                "Paint Mode (off = free scene navigation)", _paintEnabled);
            _showGrid = EditorGUILayout.ToggleLeft("Show Grid", _showGrid);
            using (new EditorGUI.DisabledScope(!_showGrid))
                _showGridLines = EditorGUILayout.ToggleLeft("Show Grid Lines", _showGridLines);
            _yOffset = EditorGUILayout.Slider("Grid Y Offset", _yOffset, -10f, 50f);

            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Brush", EditorStyles.boldLabel);
            _brushRadius = EditorGUILayout.IntSlider("Radius (cells)", _brushRadius, 1, 10);

            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Mode", _rectMode ? "Rectangle (R to exit)" : "Brush (R for rect)");
            EditorGUILayout.HelpBox(
                "Left mouse: paint blocked\nShift + Left mouse: erase\nR: toggle rectangle mode\nEdits support Undo/Redo.\n\n" +
                "Paint Mode off: scene clicks are not intercepted, use it to inspect the scene freely.\n" +
                "Grid Y Offset: raises the drawing/hover plane above the terrain.",
                MessageType.Info);

            if (_config == null)
                EditorGUILayout.HelpBox("Assign or create a GridConfig to start painting.", MessageType.Warning);

            // Keep the scene preview in sync with slider/mode changes.
            if (GUI.changed)
                SceneView.RepaintAll();
        }

        void CreateNewConfig()
        {
            string path = EditorUtility.SaveFilePanelInProject(
                "Create GridConfig", "GridConfig", "asset", "Choose a location for the new grid config.");
            if (string.IsNullOrEmpty(path))
                return;

            var config = CreateInstance<GridConfig>();
            config.origin = Vector3.zero;
            config.Resize(config.width, config.height); // allocate the blocked array
            AssetDatabase.CreateAsset(config, path);
            AssetDatabase.SaveAssets();
            _config = config;
            Selection.activeObject = config;
        }

        // ------------------------------------------------------------------
        // Scene view handling
        // ------------------------------------------------------------------

        void OnSceneGUI(SceneView view)
        {
            // Never swallow scene input without a valid paint target.
            if (_config == null)
                return;
            if (_config.blocked == null || _config.blocked.Length != _config.width * _config.height)
                return;

            Event e = Event.current;

            // View-only mode: never intercept input, just draw the grid.
            if (!_paintEnabled)
            {
                if (_showGrid && e.type == EventType.Repaint)
                    DrawPreview(view);
                return;
            }

            int controlId = GUIUtility.GetControlID(FocusType.Passive);

            UpdateHover(e);

            switch (e.type)
            {
                case EventType.Layout:
                    // Prevents left-click from selecting scene objects while painting.
                    HandleUtility.AddDefaultControl(controlId);
                    break;

                case EventType.KeyDown:
                    if (e.keyCode == KeyCode.R)
                    {
                        _rectMode = !_rectMode;
                        _rectDragging = false;
                        e.Use();
                        view.Repaint();
                    }
                    break;

                case EventType.MouseDown:
                    if (e.button == 0)
                    {
                        BeginStroke();
                        if (_rectMode)
                        {
                            _rectDragging = true;
                            _rectStartX = _hoverX;
                            _rectStartZ = _hoverZ;
                            _rectEndX = _hoverX;
                            _rectEndZ = _hoverZ;
                        }
                        else
                        {
                            PaintBrush(e.shift);
                        }
                        e.Use();
                    }
                    break;

                case EventType.MouseDrag:
                    if (e.button == 0 && _painting)
                    {
                        if (_rectMode && _rectDragging)
                        {
                            _rectEndX = _hoverX;
                            _rectEndZ = _hoverZ;
                        }
                        else if (!_rectMode)
                        {
                            PaintBrush(e.shift);
                        }
                        e.Use();
                    }
                    break;

                case EventType.MouseUp:
                    if (e.button == 0 && _painting)
                    {
                        if (_rectMode && _rectDragging)
                            ApplyRect(e.shift);
                        EndStroke();
                        e.Use();
                    }
                    break;

                case EventType.Repaint:
                    if (_showGrid)
                        DrawPreview(view);
                    break;
            }

            if (e.type == EventType.MouseMove)
                view.Repaint();
        }

        void UpdateHover(Event e)
        {
            _hoverValid = false;
            Ray ray = HandleUtility.GUIPointToWorldRay(e.mousePosition);
            var plane = new Plane(Vector3.up, _config.origin + Vector3.up * _yOffset);
            if (!plane.Raycast(ray, out float enter))
                return;
            Vector3 hit = ray.GetPoint(enter);
            _hoverValid = _config.WorldToCell(hit, out _hoverX, out _hoverZ);
            // Allow hovering slightly outside the grid: clamp so the brush
            // still works at the borders.
            if (!_hoverValid)
            {
                int cx = Mathf.FloorToInt((hit.x - _config.origin.x) / _config.cellSize);
                int cz = Mathf.FloorToInt((hit.z - _config.origin.z) / _config.cellSize);
                if (cx >= -_brushRadius && cx < _config.width + _brushRadius &&
                    cz >= -_brushRadius && cz < _config.height + _brushRadius)
                {
                    _hoverX = cx;
                    _hoverZ = cz;
                    _hoverValid = true;
                }
            }
        }

        void BeginStroke()
        {
            _painting = true;
            Undo.RecordObject(_config, "Paint Grid Blocked Cells");
            _strokeGroup = Undo.GetCurrentGroup();
            Undo.SetCurrentGroupName("Paint Grid Blocked Cells");
        }

        void EndStroke()
        {
            _painting = false;
            _rectDragging = false;
            Undo.CollapseUndoOperations(_strokeGroup);
            EditorUtility.SetDirty(_config);
        }

        void PaintBrush(bool erase)
        {
            if (!_hoverValid)
                return;
            int r = _brushRadius;
            float rSq = r * r;
            for (int dz = -r; dz <= r; dz++)
            for (int dx = -r; dx <= r; dx++)
            {
                if (dx * dx + dz * dz > rSq)
                    continue;
                int x = _hoverX + dx;
                int z = _hoverZ + dz;
                if (_config.InBounds(x, z))
                    _config.SetBlocked(x, z, !erase);
            }
            EditorUtility.SetDirty(_config);
        }

        void ApplyRect(bool erase)
        {
            int minX = Mathf.Clamp(Mathf.Min(_rectStartX, _rectEndX), 0, _config.width - 1);
            int maxX = Mathf.Clamp(Mathf.Max(_rectStartX, _rectEndX), 0, _config.width - 1);
            int minZ = Mathf.Clamp(Mathf.Min(_rectStartZ, _rectEndZ), 0, _config.height - 1);
            int maxZ = Mathf.Clamp(Mathf.Max(_rectStartZ, _rectEndZ), 0, _config.height - 1);
            for (int z = minZ; z <= maxZ; z++)
            for (int x = minX; x <= maxX; x++)
                _config.SetBlocked(x, z, !erase);
        }

        // ------------------------------------------------------------------
        // Preview rendering
        // ------------------------------------------------------------------

        void DrawPreview(SceneView view)
        {
            float cs = _config.cellSize;
            float y = _config.origin.y + _yOffset;

            // Full grid wireframe (faint), follows the Y offset so it stays
            // visible above the terrain.
            if (_showGridLines)
            {
                Handles.color = new Color(1f, 1f, 1f, 0.12f);
                float ox = _config.origin.x, oz = _config.origin.z;
                float gridW = _config.width * cs;
                float gridH = _config.height * cs;
                for (int x = 0; x <= _config.width; x++)
                    Handles.DrawLine(
                        new Vector3(ox + x * cs, y, oz),
                        new Vector3(ox + x * cs, y, oz + gridH));
                for (int z = 0; z <= _config.height; z++)
                    Handles.DrawLine(
                        new Vector3(ox, y, oz + z * cs),
                        new Vector3(ox + gridW, y, oz + z * cs));
            }

            // All blocked cells, horizontal runs merged into single quads to
            // keep the Handles call count low on dense 200x200 grids.
            Handles.color = new Color(1f, 0.2f, 0.2f, 0.35f);
            for (int z = 0; z < _config.height; z++)
            {
                int runStart = -1;
                for (int x = 0; x <= _config.width; x++)
                {
                    bool blockedHere = x < _config.width && _config.IsBlocked(x, z);
                    if (blockedHere && runStart < 0)
                        runStart = x;
                    else if (!blockedHere && runStart >= 0)
                    {
                        DrawRunSolid(runStart, x - 1, z, cs);
                        runStart = -1;
                    }
                }
            }

            // Brush / rectangle overlays only make sense while painting.
            if (!_paintEnabled || !_hoverValid)
                return;

            Vector3 hoverWorld = _config.CellToWorld(
                Mathf.Clamp(_hoverX, 0, _config.width - 1),
                Mathf.Clamp(_hoverZ, 0, _config.height - 1)) + Vector3.up * _yOffset;

            if (_rectMode)
            {
                // Brush outline circle at hover + the dragged rectangle.
                Handles.color = Color.cyan;
                Handles.DrawWireDisc(hoverWorld, Vector3.up, cs * 0.5f);
                if (_rectDragging)
                {
                    int rMinX = Mathf.Min(_rectStartX, _rectEndX);
                    int rMaxX = Mathf.Max(_rectStartX, _rectEndX);
                    int rMinZ = Mathf.Min(_rectStartZ, _rectEndZ);
                    int rMaxZ = Mathf.Max(_rectStartZ, _rectEndZ);
                    Vector3 a = _config.CellToWorld(
                        Mathf.Clamp(rMinX, 0, _config.width - 1),
                        Mathf.Clamp(rMinZ, 0, _config.height - 1)) - new Vector3(cs * 0.5f, 0f, cs * 0.5f);
                    Vector3 b = _config.CellToWorld(
                        Mathf.Clamp(rMaxX, 0, _config.width - 1),
                        Mathf.Clamp(rMaxZ, 0, _config.height - 1)) + new Vector3(cs * 0.5f, 0f, cs * 0.5f);
                    Handles.color = new Color(0.2f, 1f, 0.6f, 0.9f);
                    float ry = y + 0.1f;
                    Handles.DrawLine(new Vector3(a.x, ry, a.z), new Vector3(b.x, ry, a.z));
                    Handles.DrawLine(new Vector3(b.x, ry, a.z), new Vector3(b.x, ry, b.z));
                    Handles.DrawLine(new Vector3(b.x, ry, b.z), new Vector3(a.x, ry, b.z));
                    Handles.DrawLine(new Vector3(a.x, ry, b.z), new Vector3(a.x, ry, a.z));
                }
            }
            else
            {
                // Brush footprint: tinted cells inside the disc + radius circle.
                Handles.color = new Color(0.2f, 1f, 0.6f, 0.25f);
                int r = _brushRadius;
                float rSq = r * r;
                for (int dz = -r; dz <= r; dz++)
                for (int dx = -r; dx <= r; dx++)
                {
                    if (dx * dx + dz * dz > rSq)
                        continue;
                    int x = _hoverX + dx;
                    int z = _hoverZ + dz;
                    if (_config.InBounds(x, z))
                        DrawCellSolid(x, z, cs);
                }
                Handles.color = new Color(0.2f, 1f, 0.6f, 0.9f);
                Handles.DrawWireDisc(hoverWorld, Vector3.up, r * cs);
            }
        }

        void DrawCellSolid(int x, int z, float cs)
        {
            Vector3 c = _config.CellToWorld(x, z) + Vector3.up * (_yOffset + 0.05f);
            float h = cs * 0.5f;
            var corners = new[]
            {
                c + new Vector3(-h, 0f, -h),
                c + new Vector3(h, 0f, -h),
                c + new Vector3(h, 0f, h),
                c + new Vector3(-h, 0f, h)
            };
            Handles.DrawSolidRectangleWithOutline(corners, Handles.color, Color.clear);
        }

        /// <summary>Draws one merged quad covering blocked cells (x0..x1, z).</summary>
        void DrawRunSolid(int x0, int x1, int z, float cs)
        {
            float y = _config.origin.y + _yOffset + 0.05f;
            float minX = _config.origin.x + x0 * cs;
            float maxX = _config.origin.x + (x1 + 1) * cs;
            float minZ = _config.origin.z + z * cs;
            float maxZ = _config.origin.z + (z + 1) * cs;
            var corners = new[]
            {
                new Vector3(minX, y, minZ),
                new Vector3(maxX, y, minZ),
                new Vector3(maxX, y, maxZ),
                new Vector3(minX, y, maxZ)
            };
            Handles.DrawSolidRectangleWithOutline(corners, Handles.color, Color.clear);
        }
    }
}
