using Unity.AI.Navigation;
using UnityEngine;

namespace GridPathfinding.NavMesh.Demo
{
    /// <summary>
    /// Procedural demo environment for the NavMesh subsystem: a 100m x 100m
    /// rolling terrain (gentle hills plus one pronounced ramp area) and a set
    /// of static "building" obstacles that are carved out of the NavMesh via
    /// NavMeshModifier (area = Not Walkable).
    ///
    /// Everything is parented under the NavMeshSurface root which collects
    /// render meshes from its children (CollectObjects.Children). The terrain
    /// also carries a MeshCollider so the demo controller can raycast mouse
    /// clicks against it; the simulation itself never uses physics.
    /// </summary>
    public static class NavMeshDemoGround
    {
        public const float Size = 100f;      // terrain spans [0, Size] in X and Z
        public const int Segments = 100;     // 101 x 101 vertices

        /// <summary>Height field shared by the mesh builder (XZ in [0, Size]).</summary>
        public static float SampleHeight(float x, float z)
        {
            // Rolling hills.
            float h = 0.9f * Mathf.Sin(x * 0.12f + 1.3f) * Mathf.Cos(z * 0.1f)
                    + 0.5f * Mathf.Sin(x * 0.04f - z * 0.06f);

            // One obvious slope: a ramp rising 2.5m between x = 5 and x = 17,
            // plateau until x = 29, then back down by x = 37 (z in [55, 90]).
            if (z > 55f && z < 90f)
            {
                float up = Mathf.SmoothStep(0f, 2.5f, Mathf.InverseLerp(5f, 17f, x));
                float down = Mathf.SmoothStep(0f, 2.5f, Mathf.InverseLerp(37f, 29f, x));
                h += Mathf.Min(up, down);
            }
            return h;
        }

        /// <summary>
        /// Creates the "Ground" GameObject (Default layer) with MeshFilter,
        /// MeshRenderer and MeshCollider under the given parent.
        /// </summary>
        public static GameObject CreateTerrain(Transform parent)
        {
            var go = new GameObject("Ground");
            go.layer = 0; // built-in Default layer, used for click raycasts
            go.transform.SetParent(parent, false);

            Mesh mesh = BuildMesh();
            var filter = go.AddComponent<MeshFilter>();
            filter.sharedMesh = mesh;

            var renderer = go.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = BuildMaterial();

            var collider = go.AddComponent<MeshCollider>();
            collider.sharedMesh = mesh;
            return go;
        }

        /// <summary>
        /// Creates the static obstacle buildings (cubes) under the given parent.
        /// Each carries a NavMeshModifier with area = Not Walkable so the
        /// NavMeshSurface bake carves them out. Placement keeps clear of the
        /// ramp area (x &lt; 48, z &gt; 52) and leaves walkable streets.
        /// </summary>
        public static void CreateBuildings(Transform parent)
        {
            var mat = new Material(Shader.Find("Standard"))
            {
                name = "NavMeshDemoBuildingMat",
                color = new Color(0.45f, 0.42f, 0.5f)
            };

            float[] xs = { 18f, 30f, 42f, 58f, 70f, 82f };
            float[] zs = { 22f, 50f };
            int k = 0;
            for (int j = 0; j < zs.Length; j++)
            for (int i = 0; i < xs.Length; i++)
            {
                if ((i + j) % 3 == 2)
                    continue; // leave gaps
                float w = 5f + (k % 3);
                float hgt = 3.5f + (k % 4);
                float d = 5f + ((k + 1) % 3);
                float baseY = SampleHeight(xs[i], zs[j]);

                var b = GameObject.CreatePrimitive(PrimitiveType.Cube);
                b.name = "Building_" + k;
                b.transform.SetParent(parent, false);
                // Sink 0.5m into the terrain so sloped ground never leaks under.
                b.transform.position = new Vector3(xs[i], baseY + hgt * 0.5f - 0.5f, zs[j]);
                b.transform.localScale = new Vector3(w, hgt, d);
                b.GetComponent<MeshRenderer>().sharedMaterial = mat;

                var mod = b.AddComponent<NavMeshModifier>();
                mod.overrideArea = true;
                mod.area = 1; // built-in "Not Walkable" area
                k++;
            }
        }

        static Mesh BuildMesh()
        {
            int vertsPerSide = Segments + 1;
            var vertices = new Vector3[vertsPerSide * vertsPerSide];
            var uvs = new Vector2[vertices.Length];

            float step = Size / Segments;
            for (int z = 0; z < vertsPerSide; z++)
            for (int x = 0; x < vertsPerSide; x++)
            {
                int i = z * vertsPerSide + x;
                float wx = x * step;
                float wz = z * step;
                vertices[i] = new Vector3(wx, SampleHeight(wx, wz), wz);
                uvs[i] = new Vector2(wx / Size, wz / Size);
            }

            var triangles = new int[Segments * Segments * 6];
            int t = 0;
            for (int z = 0; z < Segments; z++)
            for (int x = 0; x < Segments; x++)
            {
                int i0 = z * vertsPerSide + x;
                int i1 = i0 + 1;
                int i2 = i0 + vertsPerSide;
                int i3 = i2 + 1;
                triangles[t++] = i0;
                triangles[t++] = i2;
                triangles[t++] = i1;
                triangles[t++] = i1;
                triangles[t++] = i2;
                triangles[t++] = i3;
            }

            var mesh = new Mesh
            {
                name = "NavMeshDemoGround",
                vertices = vertices,
                uv = uvs,
                triangles = triangles
            };
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }

        static Material BuildMaterial()
        {
            // Built-in Standard shader with a small procedural checker texture.
            var mat = new Material(Shader.Find("Standard"))
            {
                name = "NavMeshDemoGroundMat",
                color = new Color(0.6f, 0.68f, 0.62f)
            };

            const int texSize = 64;
            var tex = new Texture2D(texSize, texSize, TextureFormat.RGBA32, false);
            var pixels = new Color32[texSize * texSize];
            for (int y = 0; y < texSize; y++)
            for (int x = 0; x < texSize; x++)
            {
                bool dark = ((x / 8) + (y / 8)) % 2 == 0;
                byte v = dark ? (byte)165 : (byte)225;
                pixels[y * texSize + x] = new Color32(v, v, v, 255);
            }
            tex.SetPixels32(pixels);
            tex.Apply();
            tex.wrapMode = TextureWrapMode.Repeat;

            mat.mainTexture = tex;
            mat.mainTextureScale = new Vector2(20f, 20f);
            return mat;
        }
    }
}
