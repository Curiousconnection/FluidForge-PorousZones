using System;
using System.Collections.Generic;
using System.Numerics;
using FluidForge.Core;

namespace FluidForge.Kernels.PicoGk.InternalFlow
{
    /// <summary>
    /// Removes "dust" from voxel-derived surface meshes: closed connected components whose enclosed volume is below a
    /// threshold (marching-cubes artefacts of about one voxel at masked junction closings, plan 9.8 item 4). Components
    /// are found over shared vertex positions (voxel meshes share exact vertex coordinates).
    /// </summary>
    public static class StlComponentFilter
    {
        /// <summary>Default dust threshold in mm³.</summary>
        public const float DefaultMinComponentVolumeMm3 = 1.0f;

        /// <summary>Returns the triangles of all components with |enclosed volume| ≥ <paramref name="minVolumeMm3"/>.</summary>
        public static List<StlTriangle> RemoveDust(
            IReadOnlyList<StlTriangle> triangles, float minVolumeMm3, out int removedComponents)
        {
            ArgumentNullException.ThrowIfNull(triangles);
            removedComponents = 0;
            int n = triangles.Count;
            if (n == 0) return new List<StlTriangle>();

            var vertexIds = new Dictionary<Vector3, int>(n);
            var parent = new List<int>(n);
            int Id(Vector3 v)
            {
                if (vertexIds.TryGetValue(v, out int id)) return id;
                id = parent.Count; vertexIds[v] = id; parent.Add(id); return id;
            }
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b); }

            var triVertex = new int[n];
            for (int i = 0; i < n; i++)
            {
                StlTriangle t = triangles[i];
                int a = Id(t.A), b = Id(t.B), c = Id(t.C);
                Union(a, b); Union(b, c); triVertex[i] = a;
            }

            var volume = new Dictionary<int, double>();
            for (int i = 0; i < n; i++)
            {
                StlTriangle t = triangles[i];
                int root = Find(triVertex[i]);
                double v = Vector3.Dot(t.A, Vector3.Cross(t.B, t.C)) / 6.0;
                volume[root] = volume.TryGetValue(root, out double acc) ? acc + v : v;
            }

            var keep = new HashSet<int>();
            foreach (var kv in volume)
            {
                if (Math.Abs(kv.Value) >= minVolumeMm3) keep.Add(kv.Key);
                else removedComponents++;
            }

            var result = new List<StlTriangle>(n);
            for (int i = 0; i < n; i++)
                if (keep.Contains(Find(triVertex[i]))) result.Add(triangles[i]);
            return result;
        }
    }
}
