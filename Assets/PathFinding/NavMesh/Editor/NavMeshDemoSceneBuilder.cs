using System.Collections.Generic;
using System.IO;
using Unity.AI.Navigation;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.AI;
using GridPathfinding.NavMesh.Demo;

namespace GridPathfinding.NavMesh.EditorTools
{
    /// <summary>
    /// One-click builder for the NavMesh demo scene: RTS camera, directional
    /// light, a NavMeshSurface root holding the procedural terrain and the
    /// obstacle buildings (baked into a NavMeshData asset), the
    /// NavMeshPathManager and the NavMeshDemoController +
    /// NavMeshInstancedRenderer rig. Saves the scene under
    /// Assets/PathFinding/NavMesh/Demo/NavMeshDemo.unity and registers it in
    /// Build Settings.
    ///
    /// CreateScene is public static parameterless so it can be invoked from
    /// batch mode via -executeMethod.
    /// </summary>
    public static class NavMeshDemoSceneBuilder
    {
        const string DemoFolder = "Assets/PathFinding/NavMesh/Demo";
        const string ScenePath = DemoFolder + "/NavMeshDemo.unity";
        const string NavMeshDataPath = DemoFolder + "/NavMeshDemo-NavMesh.asset";

        [MenuItem("GridPathfinding/Create NavMesh Demo Scene")]
        public static void CreateScene()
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

            // NavMesh bake root: terrain + buildings, collected as render meshes.
            EnsureFolder(DemoFolder);
            var rootGo = new GameObject("NavMeshRoot");
            var surface = rootGo.AddComponent<NavMeshSurface>();
            surface.agentTypeID = 0; // built-in Humanoid (radius 0.5 / height 2)
            surface.collectObjects = CollectObjects.Children;
            surface.useGeometry = NavMeshCollectGeometry.RenderMeshes;
            surface.defaultArea = 0; // built-in "Walkable"

            NavMeshDemoGround.CreateTerrain(rootGo.transform);
            NavMeshDemoGround.CreateBuildings(rootGo.transform);

            // Bake and persist the NavMeshData asset next to the scene so the
            // saved scene references it by GUID.
            surface.BuildNavMesh();
            if (surface.navMeshData != null)
            {
                AssetDatabase.DeleteAsset(NavMeshDataPath);
                AssetDatabase.CreateAsset(surface.navMeshData, NavMeshDataPath);
            }
            else
            {
                Debug.LogError("[GridPathfinding.NavMesh] NavMesh bake produced no data; the demo scene will have no NavMesh.");
            }

            // Central scheduler.
            var gmGo = new GameObject("NavMeshPathManager");
            var gm = gmGo.AddComponent<NavMeshPathManager>();
            gm.maxPathRequestsPerFrame = 64;

            // Demo rig: spawning, input, debug HUD + instanced rendering.
            var demoGo = new GameObject("Demo");
            demoGo.AddComponent<NavMeshDemoController>();
            demoGo.AddComponent<NavMeshInstancedRenderer>();

            // Save scene and register it in Build Settings.
            EditorSceneManager.SaveScene(scene, ScenePath);
            AddSceneToBuildSettings(ScenePath);
            AssetDatabase.SaveAssets();

            Debug.Log("[GridPathfinding.NavMesh] Demo scene created at " + ScenePath);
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
