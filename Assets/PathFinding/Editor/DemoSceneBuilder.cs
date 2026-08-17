using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using GridPathfinding.Demo;

namespace GridPathfinding.EditorTools
{
    /// <summary>
    /// One-click builder for the demo scene: RTS camera, directional light,
    /// GridManager (with a DemoGridConfig asset), the procedural ground and the
    /// DemoController + InstancedNpcRenderer rig. Saves the scene under
    /// Assets/PathFinding/Demo/Demo.unity and registers it in Build Settings.
    /// </summary>
    public static class DemoSceneBuilder
    {
        const string DemoFolder = "Assets/PathFinding/Demo";
        const string ScenePath = DemoFolder + "/Demo.unity";
        const string ConfigPath = DemoFolder + "/DemoGridConfig.asset";

        [MenuItem("GridPathfinding/Create Demo Scene")]
        public static void CreateDemoScene()
        {
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // RTS-style camera: high above the field center, ~55 degree pitch.
            var camGo = new GameObject("Main Camera");
            camGo.tag = "MainCamera";
            var cam = camGo.AddComponent<Camera>();
            cam.clearFlags = CameraClearFlags.Skybox;
            camGo.transform.position = new Vector3(50f, 60f, 50f);
            camGo.transform.rotation = Quaternion.Euler(55f, 0f, 0f);
            camGo.AddComponent<AudioListener>();

            // Directional light.
            var lightGo = new GameObject("Directional Light");
            var light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            lightGo.transform.rotation = Quaternion.Euler(50f, -30f, 0f);

            // GridConfig asset (reused if it already exists, so painted data survives).
            EnsureFolder(DemoFolder);
            var config = AssetDatabase.LoadAssetAtPath<GridConfig>(ConfigPath);
            if (config == null)
            {
                config = ScriptableObject.CreateInstance<GridConfig>();
                config.origin = Vector3.zero;
                config.width = 200;
                config.height = 200;
                config.cellSize = 0.5f;
                config.Resize(200, 200); // allocate the blocked array
                AssetDatabase.CreateAsset(config, ConfigPath);
            }

            // GridManager: ground rays hit the built-in Default layer.
            var gmGo = new GameObject("GridManager");
            var gm = gmGo.AddComponent<GridManager>();
            gm.config = config;
            gm.groundMask = 1; // built-in "Default" layer
            gm.maxPathRequestsPerFrame = 64;

            // Procedural ground with hills and a slope (layer 0 / Default).
            DemoGround.CreateGround();

            // Demo rig: spawning, input, debug HUD + instanced rendering.
            var demoGo = new GameObject("Demo");
            demoGo.AddComponent<DemoController>();
            demoGo.AddComponent<InstancedNpcRenderer>();

            // Save scene and register it in Build Settings.
            EditorSceneManager.SaveScene(scene, ScenePath);
            AddSceneToBuildSettings(ScenePath);
            AssetDatabase.SaveAssets();

            Debug.Log("[GridPathfinding] Demo scene created at " + ScenePath);
        }

        static void EnsureFolder(string path)
        {
            if (AssetDatabase.IsValidFolder(path))
                return;
            string parent = Path.GetDirectoryName(path)?.Replace('\\', '/');
            string leaf = Path.GetFileName(path);
            if (!string.IsNullOrEmpty(parent))
                EnsureFolder(parent);
            AssetDatabase.CreateFolder(parent, leaf);
        }

        static void AddSceneToBuildSettings(string scenePath)
        {
            var scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
            foreach (var s in scenes)
            {
                if (s.path == scenePath)
                    return;
            }
            scenes.Add(new EditorBuildSettingsScene(scenePath, true));
            EditorBuildSettings.scenes = scenes.ToArray();
        }
    }
}
