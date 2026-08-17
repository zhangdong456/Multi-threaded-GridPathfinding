using UnityEngine;

namespace GridPathfinding
{
    /// <summary>
    /// Serializable grid definition. Cell (x, z) maps to a world-space square whose
    /// min corner is origin + (x * cellSize, 0, z * cellSize); the grid extends
    /// towards +X / +Z. blocked uses index z * width + x, true = blocked.
    /// </summary>
    [CreateAssetMenu(fileName = "GridConfig", menuName = "GridPathfinding/Grid Config")]
    public class GridConfig : ScriptableObject
    {
        public int width = 200;
        public int height = 200;
        public float cellSize = 0.5f;

        /// <summary>World position of the corner of cell (0, 0).</summary>
        public Vector3 origin;

        /// <summary>Length width * height, index z * width + x, true = blocked.</summary>
        public bool[] blocked;

        public int Index(int x, int z)
        {
            return z * width + x;
        }

        public bool InBounds(int x, int z)
        {
            return x >= 0 && x < width && z >= 0 && z < height;
        }

        public bool IsBlocked(int x, int z)
        {
            return InBounds(x, z) && blocked != null && blocked[Index(x, z)];
        }

        public void SetBlocked(int x, int z, bool value)
        {
            if (!InBounds(x, z))
                return;
            EnsureSize();
            blocked[Index(x, z)] = value;
        }

        /// <summary>World-space center of the cell, y = origin.y.</summary>
        public Vector3 CellToWorld(int x, int z)
        {
            return new Vector3(
                origin.x + (x + 0.5f) * cellSize,
                origin.y,
                origin.z + (z + 0.5f) * cellSize);
        }

        public bool WorldToCell(Vector3 worldPos, out int x, out int z)
        {
            x = Mathf.FloorToInt((worldPos.x - origin.x) / cellSize);
            z = Mathf.FloorToInt((worldPos.z - origin.z) / cellSize);
            return InBounds(x, z);
        }

        /// <summary>Resize the grid, preserving overlapping blocked data.</summary>
        public void Resize(int w, int h)
        {
            w = Mathf.Max(1, w);
            h = Mathf.Max(1, h);
            bool[] next = new bool[w * h];
            if (blocked != null)
            {
                int copyW = Mathf.Min(width, w);
                int copyH = Mathf.Min(height, h);
                for (int z = 0; z < copyH; z++)
                    for (int x = 0; x < copyW; x++)
                        next[z * w + x] = blocked[z * width + x];
            }
            width = w;
            height = h;
            blocked = next;
        }

        void EnsureSize()
        {
            if (blocked == null || blocked.Length != width * height)
                Resize(width, height);
        }

        void OnValidate()
        {
            width = Mathf.Max(1, width);
            height = Mathf.Max(1, height);
            cellSize = Mathf.Max(0.01f, cellSize);
            EnsureSize();
        }
    }
}
