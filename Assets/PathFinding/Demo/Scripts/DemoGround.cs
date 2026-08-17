using UnityEngine;

namespace GridPathfinding.Demo
{
    /// <summary>
    /// Procedural 100m x 100m demo ground on the built-in Default layer:
    /// gentle sin/cos rolling hills (amplitude ~1.2m) plus one pronounced
    /// ramp area to demonstrate slope ground-snapping. Carries a MeshCollider
    /// so GridManager's batched RaycastCommands can snap agents to it.
    ///
    /// Used both by the editor DemoSceneBuilder and as a runtime fallback when
    /// the scene has no ground object.
    /// </summary>
    public static class DemoGround
    {
        public const float Size = 100f;      // matches the 200 x 200 x 0.5m grid
        public const int Segments = 100;     // 101 x 101 vertices

        /// <summary>Height field shared by the mesh builder (XZ in [0, Size]).</summary>
        public static float SampleHeight(float x, float z)
        {
            // Rolling hills.
            float h = 0.8f * Mathf.Sin(x * 0.15f) * Mathf.Cos(z * 0.12f)
                    + 0.4f * Mathf.Sin(x * 0.05f + z * 0.07f);

            // One obvious slope: a ramp rising 3m between x = 60 and x = 72,
            // plateau until x = 88, then back down by x = 96 (z in [55, 90]).
            if (z > 55f && z < 90f)
            {
                float up = Mathf.SmoothStep(0f, 3f, Mathf.InverseLerp(60f, 72f, x));
                float down = Mathf.SmoothStep(0f, 3f, Mathf.InverseLerp(96f, 88f, x));
                h += Mathf.Min(up, down);
            }
            return h;
        }

        /// <summary>
        /// Creates the "Ground" GameObject (Default layer) with MeshFilter,
        /// MeshRenderer and MeshCollider. Returns the created object.
        /// </summary>
        public static GameObject CreateGround()
        {
            var go = new GameObject("Ground");
            go.layer = 0; // built-in Default layer, matches GridManager.groundMask

            Mesh mesh = BuildMesh();
            var filter = go.AddComponent<MeshFilter>();
            filter.sharedMesh = mesh;

            var renderer = go.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = BuildMaterial();

            var collider = go.AddComponent<MeshCollider>();
            collider.sharedMesh = mesh;
            return go;
        }

        public static Mesh BuildMesh()
        {
            int vertsPerSide = Segments + 1;
            var vertices = new Vector3[vertsPerSide * vertsPerSide];
            var uvs = new Vector2[vertices.Length];
            var colors = new Color32[vertices.Length];

            float step = Size / Segments;
            for (int z = 0; z < vertsPerSide; z++)
            for (int x = 0; x < vertsPerSide; x++)
            {
                int i = z * vertsPerSide + x;
                float wx = x * step;
                float wz = z * step;
                vertices[i] = new Vector3(wx, SampleHeight(wx, wz), wz);
                uvs[i] = new Vector2(wx / Size, wz / Size);
                // Simple checkered vertex tint (the Standard shader ignores vertex
                // colors, but they are useful if a vertex-color shader is swapped in).
                bool dark = ((x / 4) + (z / 4)) % 2 == 0;
                byte v = dark ? (byte)150 : (byte)200;
                colors[i] = new Color32(v, v, v, 255);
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
                name = "DemoGround",
                vertices = vertices,
                uv = uvs,
                colors32 = colors,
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
                name = "DemoGroundMat",
                color = new Color(0.65f, 0.7f, 0.6f)
            };

            const int texSize = 64;
            var tex = new Texture2D(texSize, texSize, TextureFormat.RGBA32, false);
            var pixels = new Color32[texSize * texSize];
            for (int y = 0; y < texSize; y++)
            for (int x = 0; x < texSize; x++)
            {
                bool dark = ((x / 8) + (y / 8)) % 2 == 0;
                byte v = dark ? (byte)170 : (byte)230;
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
