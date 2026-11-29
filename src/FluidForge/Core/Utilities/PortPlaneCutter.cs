using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Core
{
    /// <summary>
    /// Cuts the overhang of a tube off a closed triangle mesh with a plane and closes the cut with a flat cap.
    /// Cutting the voxel field instead rounds every port rim inwards by about 0.3 mm, which throttles small outlets.
    /// </summary>
    public static class PortPlaneCutter
    {
        // Intersection points keep this distance from the mesh vertices (fraction of the edge), so no needle triangles arise.
        private const float MinEdgeFraction = 0.01f;

        /// <summary>
        /// Removes everything beyond the plane through <paramref name="center"/> that lies within
        /// <paramref name="localRadius"/> of its axis and <paramref name="depth"/> of the plane. Throws when the removed part
        /// touches other geometry or when the cut is not a set of closed, star-shaped loops.
        /// </summary>
        public static List<StlTriangle> Cut(
            IReadOnlyList<StlTriangle> closed, Vector3 center, Vector3 outwardNormal, float localRadius, float depth)
        {
            ArgumentNullException.ThrowIfNull(closed);
            Vector3 n = Vector3.Normalize(outwardNormal);
            bool Beyond(Vector3 p, out float s)
            {
                Vector3 d = p - center;
                s = Vector3.Dot(d, n);
                return s > 0f && s < depth && (d - s * n).Length() < localRadius;
            }

            var result = new List<StlTriangle>(closed.Count);
            var onEdge = new Dictionary<(Vector3, Vector3), Vector3>();
            var next = new Dictionary<Vector3, Vector3>();
            Vector3 Split(Vector3 inside, float sIn, Vector3 outside, float sOut)
            {
                if (sIn > 0f) throw new InvalidOperationException("Port plane cut: the port overhang touches other geometry.");
                if (onEdge.TryGetValue((inside, outside), out Vector3 p)) return p;
                p = Vector3.Lerp(inside, outside, Math.Clamp(sIn / (sIn - sOut), MinEdgeFraction, 1f - MinEdgeFraction));
                onEdge[(inside, outside)] = p;
                return p;
            }

            var v = new Vector3[3];
            var beyond = new bool[3];
            var dist = new float[3];
            foreach (StlTriangle t in closed)
            {
                v[0] = t.A; v[1] = t.B; v[2] = t.C;
                int removed = 0;
                for (int i = 0; i < 3; i++)
                {
                    beyond[i] = Beyond(v[i], out dist[i]);
                    if (beyond[i]) removed++;
                }
                if (removed == 0) result.Add(t);
                if (removed is 0 or 3) continue;

                // Corner a is the only one on its side of the plane.
                int a = Array.FindIndex(beyond, x => x == (removed == 1)), b = (a + 1) % 3, c = (a + 2) % 3;
                Vector3 pb, pc;
                if (removed == 2)
                {
                    pb = Split(v[a], dist[a], v[b], dist[b]);
                    pc = Split(v[a], dist[a], v[c], dist[c]);
                    result.Add(new StlTriangle(v[a], pb, pc));
                }
                else
                {
                    pb = Split(v[b], dist[b], v[a], dist[a]);
                    pc = Split(v[c], dist[c], v[a], dist[a]);
                    result.Add(new StlTriangle(pb, v[b], v[c]));
                    result.Add(new StlTriangle(pb, v[c], pc));
                }

                // The cap runs against the open edge of the kept part.
                (Vector3 from, Vector3 to) = removed == 2 ? (pc, pb) : (pb, pc);
                if (!next.TryAdd(from, to)) throw new InvalidOperationException("Port plane cut: branching cut loop.");
            }

            if (next.Count < 3) throw new InvalidOperationException("Port plane cut: the plane does not cross the mesh.");
            while (next.Count > 0)
            {
                var loop = new List<Vector3>();
                Vector3 p = default;
                foreach (Vector3 key in next.Keys) { p = key; break; }
                while (next.Remove(p, out Vector3 q)) { loop.Add(p); p = q; }
                if (loop.Count < 3 || p != loop[0]) throw new InvalidOperationException("Port plane cut: open cut loop.");

                Vector3 mid = Vector3.Zero;
                foreach (Vector3 q in loop) mid += q;
                mid /= loop.Count;
                float forward = 0f, backward = 0f;
                for (int i = 0; i < loop.Count; i++)
                {
                    Vector3 q0 = loop[i], q1 = loop[(i + 1) % loop.Count];
                    float area = Vector3.Dot(Vector3.Cross(q0 - mid, q1 - mid), n);
                    if (area > 0f) forward += area; else backward -= area;
                    result.Add(new StlTriangle(mid, q0, q1));
                }
                if (backward > 0.005f * forward) throw new InvalidOperationException("Port plane cut: the cut loop is not star-shaped.");
            }
            return result;
        }
    }
}
