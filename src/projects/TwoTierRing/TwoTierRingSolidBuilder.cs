using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Kernels.PicoGk;
using FluidForge.Kernels.PicoGk.InternalFlow;
using FluidForge.Kernels.Vascular;
using Leap71.ShapeKernel;
using PicoGK;

namespace FluidForge.Projects.TwoTierRing
{
    /// <summary>
    /// Builds the complete printable part around a vascular network: sealing flange with two O-ring grooves, four bolt domes,
    /// hexagonal inlet boss (SW 22, G3/8 core bore), outlet nozzles, and 45 degree arches on slender pillars under every flat
    /// channel, merged organically by voxel closing (<c>voxOverOffset</c>) and smoothing. Must run inside a PicoGK library scope.
    /// </summary>
    public static class TwoTierRingSolidBuilder
    {
        private const float FlangeInner = 33f, FlangeOuter = 75f, FlangeHeight = 6f;
        private const float HexFaceX = -101f, HexLength = 9f, HexInscribed = 11f, BossRadius = 10.4f, InletBoreRadius = 7.5f;
        private const float NozzleLength = 8f, NozzleRadius = 5.2f, PillarRadius = 2f, PillarPitch = 18f;
        private const float BoltHoleRadius = 2.75f, ToolRadius = 5f, BoltSeatZ = 7f, ConduitPlay = 1f;
        private const float PortOverhang = 10f, ClosingMm = 3f, SmoothMm = 0.6f;
        private static readonly float[] GrooveRadii = { 42f, 61f };

        /// <summary>Builds the part and writes it as one binary STL; returns the solid volume in mm³.</summary>
        public static float BuildAndExport(VascularTopologyGraph graph, VascularProblemSpec spec, TwoTierRingLayout layout, string stlPath)
        {
            ArgumentNullException.ThrowIfNull(graph);
            ArgumentNullException.ThrowIfNull(spec);
            ArgumentNullException.ThrowIfNull(layout);
            ArgumentException.ThrowIfNullOrWhiteSpace(stlPath);

            using Voxels fluid = VascularVoxelBuilder.BuildFluidVoxels(graph, spec, VascularVoxelBuildOptions.FluidDefault with { PortOverhangMm = PortOverhang });
            Voxels solid = VascularVoxelBuilder.BuildShellVoxels(graph, spec, VascularVoxelBuildOptions.ShellDefault with { PortOverhangMm = 0.5f });
            try
            {
                AddFlangeAndDomes(solid, layout);
                AddNozzles(solid, spec);
                AddInletBoss(solid, layout);

                var supports = new Lattice();
                AddNozzleSupports(supports, spec, layout);
                AddChannelArches(supports, graph, spec, layout);
                MergeSupports(solid, supports, layout);

                Voxels closed = solid.voxOverOffset(ClosingMm, 0f);
                solid.Dispose();
                solid = closed.voxSmoothen(SmoothMm);
                closed.Dispose();

                AddHexagon(solid, layout);
                CutFunctionalFaces(solid, layout, spec);

                // Material that would start in mid-air (cut or unsupported spots) gets its own pillar.
                for (int pass = 0; pass < 6; pass++)
                {
                    List<Vector3> starts = FindFloatingStarts(solid);
                    if (starts.Count == 0) break;
                    var extra = new Lattice();
                    foreach (Vector3 s in starts)
                        AddPillar(extra, s + new Vector3(0f, 0f, 1.2f), layout);
                    MergeSupports(solid, extra, layout);
                    CutFunctionalFaces(solid, layout, spec);
                }

                solid.BoolSubtract(fluid);
                CutInletBore(solid, layout);
                return Export(solid, stlPath);
            }
            finally
            {
                solid.Dispose();
            }
        }

        /// <summary>Exports the conduits (obstacles that cross the ring) for pictures.</summary>
        public static void ExportConduits(TwoTierRingLayout layout, string stlPath)
        {
            ArgumentNullException.ThrowIfNull(layout);
            using Voxels env = new();
            foreach ((Vector3 a, Vector3 b) in layout.Conduits)
            {
                using Voxels v = Rod(a, b, layout.ConduitRadius);
                env.BoolAdd(v);
            }
            Export(env, stlPath);
        }

        private static Voxels Rod(Vector3 a, Vector3 b, float r0, float r1 = -1f)
        {
            var l = new Lattice();
            l.AddBeam(a, b, r0, r1 > 0f ? r1 : r0, false);
            return new Voxels(l);
        }

        private static void AddBox(Voxels target, Vector3 baseCenter, Vector3 up, Vector3 side, float height, float width, float depth)
        {
            var box = new BaseBox(new LocalFrame(baseCenter, up, side), height, width, depth);
            using Voxels v = box.voxConstruct();
            target.BoolAdd(v);
        }

        private static void AddFlangeAndDomes(Voxels solid, TwoTierRingLayout layout)
        {
            var flange = new BasePipe(new LocalFrame(Vector3.Zero, Vector3.UnitZ), FlangeHeight, FlangeInner, FlangeOuter);
            flange.SetPolarSteps(180);
            using Voxels v = flange.voxConstruct();
            solid.BoolAdd(v);
            foreach (float deg in layout.BoltAnglesDeg)
            {
                using Voxels d = Rod(TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 0f), TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 12f), 7.8f);
                solid.BoolAdd(d);
            }
        }

        private static IEnumerable<(Vector3 Position, Vector3 Outward)> UpperPorts(VascularProblemSpec spec)
            => spec.Outlets.Where(p => MathF.Abs(p.InwardTangent.Z) < 0.95f).Select(p => (p.Position, -Vector3.Normalize(p.InwardTangent)));

        private static void AddNozzles(Voxels solid, VascularProblemSpec spec)
        {
            foreach ((Vector3 pos, Vector3 outward) in UpperPorts(spec))
            {
                using Voxels v = Rod(pos - outward * 6f, pos + outward * NozzleLength, NozzleRadius + 0.4f, NozzleRadius);
                solid.BoolAdd(v);
            }
        }

        private static void AddInletBoss(Voxels solid, TwoTierRingLayout layout)
        {
            float z = layout.InletZ, wallRadius = layout.InletRadius + 3f;
            using Voxels core = Rod(new Vector3(HexFaceX, 0f, z), new Vector3(layout.InletX + 4f, 0f, z), BossRadius);
            solid.BoolAdd(core);
            using Voxels cone = Rod(new Vector3(layout.InletX + 4f, 0f, z), new Vector3(layout.InletX + 14f, 0f, z), BossRadius, wallRadius);
            solid.BoolAdd(cone);
            AddBox(solid, new Vector3(0.5f * (HexFaceX + -66f), 0f, 0f), Vector3.UnitZ, Vector3.UnitX, z, -66f - HexFaceX, 8.5f);
        }

        private static void AddHexagon(Voxels solid, TwoTierRingLayout layout)
        {
            var hex = new BaseCylinder(new LocalFrame(new Vector3(HexFaceX, 0f, layout.InletZ), Vector3.UnitX, Vector3.UnitZ), HexLength, HexInscribed);
            hex.SetPolarSteps(180);
            hex.SetLengthSteps(8);
            hex.SetRadius(new SurfaceModulation((phi, _) =>
            {
                const float Sector = MathF.PI / 3f;
                float w = (((phi + 0.5f * Sector) % Sector) + Sector) % Sector - 0.5f * Sector;
                return HexInscribed / MathF.Cos(w);
            }));
            using Voxels v = hex.voxConstruct();
            solid.BoolAdd(v);
            AddBox(solid, new Vector3(HexFaceX + 0.5f * HexLength, 0f, 0f), Vector3.UnitZ, Vector3.UnitX, layout.InletZ - 5f, HexLength, 12.6f);
        }

        private static void AddNozzleSupports(Lattice l, VascularProblemSpec spec, TwoTierRingLayout layout)
        {
            foreach ((Vector3 pos, Vector3 outward) in UpperPorts(spec))
            {
                var radial = Vector3.Normalize(new Vector3(pos.X, pos.Y, 0f));
                if (MathF.Abs(outward.Z) < 0.2f)
                {
                    // Horizontal nozzle: a 45 degree gusset from the tip back to a pillar that stands on the flange.
                    Vector3 tip = pos + outward * (NozzleLength - NozzleRadius * 0.75f) - Vector3.UnitZ * 1.2f;
                    float back = new Vector2(tip.X, tip.Y).Length() - 70.5f;
                    Vector3 foot = tip - radial * back - Vector3.UnitZ * (back * 1.1f);
                    l.AddBeam(tip, foot, 3.8f, 2.8f, true);
                    AddPillar(l, foot, layout);
                }
                else if (outward.Z < 0f)
                {
                    // Lowest rim point of a nozzle that points down: a straight pillar stands right under it.
                    Vector3 rim = pos + outward * (NozzleLength - 0.5f) - Vector3.Normalize(radial + Vector3.UnitZ) * (NozzleRadius - 0.8f);
                    rim = radial * MathF.Min(72.2f, Vector3.Dot(rim, radial)) + new Vector3(0f, 0f, rim.Z + 1f);
                    l.AddBeam(rim, rim - Vector3.UnitZ * 6f, 3.6f, PillarRadius, true);
                    AddPillar(l, rim - Vector3.UnitZ * 4f, layout);
                }
                else
                {
                    Vector3 root = pos - outward * 5f;
                    root = radial * MathF.Min(70.5f, Vector3.Dot(root, radial)) + new Vector3(0f, 0f, root.Z - 2f);
                    l.AddBeam(pos - outward * 2f, root - Vector3.UnitZ * 5f, 3.4f, 2.8f, true);
                    AddPillar(l, root - Vector3.UnitZ * 3f, layout);
                }
            }
        }

        /// <summary>45 degree spandrels from every flat channel section to pillars at a regular pitch (pointed arches).</summary>
        private static void AddChannelArches(Lattice l, VascularTopologyGraph graph, VascularProblemSpec spec, TwoTierRingLayout layout)
        {
            foreach (VascularGraphEdge e in graph.Edges)
            {
                int n = e.Points.Count;
                if (n < 2) continue;
                var cum = new float[n];
                for (int k = 1; k < n; k++) cum[k] = cum[k - 1] + Vector3.Distance(e.Points[k], e.Points[k - 1]);
                int arches = Math.Max(1, (int)MathF.Round(cum[^1] / PillarPitch));
                float step = cum[^1] / arches;
                for (int j = 0; j < arches; j++)
                {
                    int kc = Array.FindIndex(cum, c => c >= (j + 0.5f) * step);
                    Vector3 center = e.Points[kc < 0 ? n - 1 : kc];
                    float low = float.PositiveInfinity;
                    for (int k = 1; k < n; k++)
                    {
                        if (cum[k] < j * step - 0.6f || cum[k] > (j + 1) * step + 0.6f) continue;
                        Vector3 t = e.Points[k] - e.Points[k - 1];
                        if (t.LengthSquared() < 1e-8f || MathF.Abs(Vector3.Normalize(t).Z) > 0.75f) continue;
                        Vector3 q = e.Points[k];
                        float r = e.RadiiMm[k] + spec.EvaluateWallThickness(e.RadiiMm[k]);
                        float dh = new Vector2(q.X - center.X, q.Y - center.Y).Length();
                        var foot = new Vector3(center.X, center.Y, MathF.Max(3f, q.Z - dh * 1.05f - r * 0.3f));
                        low = MathF.Min(low, foot.Z);
                        l.AddBeam(q - Vector3.UnitZ * r * 0.3f, foot, 0.66f * r, MathF.Min(0.66f * r, 2.2f), true);
                    }
                    if (float.IsFinite(low)) AddPillar(l, new Vector3(center.X, center.Y, low), layout);
                }
            }
        }

        /// <summary>Vertical pillar from <paramref name="top"/> to the flange; splits into a pointed arch above a crossing conduit.</summary>
        private static void AddPillar(Lattice l, Vector3 top, TwoTierRingLayout layout)
        {
            foreach ((Vector3 a, Vector3 b) in layout.Conduits)
            {
                Vector3 ax = Vector3.Normalize(b - a);
                float hl = new Vector2(ax.X, ax.Y).Length();
                var h = new Vector2(ax.X / hl, ax.Y / hl);
                var rel = new Vector2(top.X - a.X, top.Y - a.Y);
                float along = Vector2.Dot(rel, h), side = Vector2.Dot(rel, new Vector2(-h.Y, h.X));
                float zc = a.Z + along * ax.Z / hl, w = layout.ConduitRadius + ConduitPlay + PillarRadius + 0.4f;
                if (MathF.Abs(side) > w || top.Z < zc) continue;

                var n = new Vector3(-h.Y, h.X, 0f);
                var axis = new Vector3(a.X + h.X * along, a.Y + h.Y * along, zc);
                var apex = new Vector3(axis.X, axis.Y, zc + w * 1.45f);
                l.AddBeam(top, apex, PillarRadius, PillarRadius + 0.4f, true);
                foreach (float s in new[] { -1f, 1f })
                {
                    Vector3 knee = axis + n * (s * w) + Vector3.UnitZ * (w * 0.4f);
                    l.AddBeam(apex, knee, PillarRadius + 0.4f, PillarRadius, true);
                    AddStraightPillar(l, knee);
                }
                return;
            }
            AddStraightPillar(l, top);
        }

        private static void AddStraightPillar(Lattice l, Vector3 top)
        {
            // The foot must stand on the flange; a top outside its rim leans in at 45 degrees first.
            float r = new Vector2(top.X, top.Y).Length();
            float target = Math.Clamp(r, FlangeInner + 3f, FlangeOuter - 2.5f);
            if (MathF.Abs(target - r) > 0.05f && top.X > -70f)
            {
                Vector3 next = new Vector3(top.X, top.Y, 0f) * (target / MathF.Max(r, 1e-3f)) + Vector3.UnitZ * (top.Z - MathF.Abs(target - r) * 1.1f);
                l.AddBeam(top, next, PillarRadius, PillarRadius, true);
                top = next;
            }
            if (top.Z > 9f) l.AddBeam(top, new Vector3(top.X, top.Y, 9f), PillarRadius, PillarRadius, true);
            l.AddBeam(new Vector3(top.X, top.Y, MathF.Min(MathF.Max(top.Z, 3.1f), 10f)), new Vector3(top.X, top.Y, 3f), PillarRadius, 3.4f, true);
        }

        private static void MergeSupports(Voxels solid, Lattice supports, TwoTierRingLayout layout)
        {
            using Voxels v = new(supports);
            // Conduit holes get a 45 degree roof in the supports only (never in channel walls).
            float hole = layout.ConduitRadius + ConduitPlay;
            foreach ((Vector3 a, Vector3 b) in layout.Conduits)
                for (float h = 0f; h < hole * 1.414f - 0.8f; h += 1f)
                {
                    using Voxels cut = Rod(a + Vector3.UnitZ * h, b + Vector3.UnitZ * h, hole - h / 1.414f);
                    v.BoolSubtract(cut);
                }
            solid.BoolAdd(v);
        }

        private static void CutFunctionalFaces(Voxels solid, TwoTierRingLayout layout, VascularProblemSpec spec)
        {
            foreach ((Vector3 a, Vector3 b) in layout.Conduits)
            {
                using Voxels c = Rod(a, b, layout.ConduitRadius + ConduitPlay);
                solid.BoolSubtract(c);
            }
            foreach (float deg in layout.BoltAnglesDeg)
            {
                using Voxels hole = Rod(TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, -2f), TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 20f), BoltHoleRadius);
                solid.BoolSubtract(hole);
                using Voxels tool = Rod(TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, BoltSeatZ), TwoTierRingLayout.Cylindrical(layout.BoltCircleRadius, deg, 75f), ToolRadius);
                solid.BoolSubtract(tool);
            }
            if (layout.HasRib)
            {
                Vector3 radial = TwoTierRingLayout.Radial(layout.RibAngleDeg);
                var slot = new BaseBox(new LocalFrame(radial * 60f + Vector3.UnitZ * layout.RibMinZ, Vector3.UnitZ, radial), 80f, 80f, layout.RibThickness + 2f * layout.RibClearance);
                using Voxels sv = slot.voxConstruct();
                solid.BoolSubtract(sv);
            }
            foreach (float g in GrooveRadii)
            {
                var groove = new BasePipe(new LocalFrame(new Vector3(0f, 0f, -1f), Vector3.UnitZ), 3f, g - 1.5f, g + 1.5f);
                groove.SetPolarSteps(180);
                using Voxels gv = groove.voxConstruct();
                solid.BoolSubtract(gv);
            }
            CutHalfSpace(solid, Vector3.Zero, -Vector3.UnitZ, 260f);
            CutHalfSpace(solid, new Vector3(HexFaceX, 0f, 0f), -Vector3.UnitX, 120f);
            foreach ((Vector3 pos, Vector3 outward) in UpperPorts(spec))
                CutHalfSpace(solid, pos + outward * NozzleLength, outward, 2f * (NozzleRadius + 1.8f), 5f);
        }

        private static void CutHalfSpace(Voxels solid, Vector3 point, Vector3 outward, float width, float depth = 24f)
        {
            var box = new BaseBox(new LocalFrame(point, outward), depth, width, width);
            using Voxels v = box.voxConstruct();
            solid.BoolSubtract(v);
        }

        private static void CutInletBore(Voxels solid, TwoTierRingLayout layout)
        {
            float z = layout.InletZ;
            using Voxels bore = Rod(new Vector3(HexFaceX - 3f, 0f, z), new Vector3(layout.InletX - 3f, 0f, z), InletBoreRadius);
            solid.BoolSubtract(bore);
            using Voxels cone = Rod(new Vector3(layout.InletX - 3.1f, 0f, z), new Vector3(layout.InletX + 0.5f, 0f, z), InletBoreRadius, layout.InletRadius);
            solid.BoolSubtract(cone);
        }

        /// <summary>Downward facing local minima of the outer surface above the print bed (material that would start in mid-air).</summary>
        private static List<Vector3> FindFloatingStarts(Voxels solid)
        {
            using Mesh mesh = new(solid);
            var index = new Dictionary<(int, int, int), int>();
            var pos = new List<Vector3>();
            var minNeighbour = new List<float>();
            var down = new List<float>();
            int Id(Vector3 p)
            {
                var key = ((int)MathF.Round(p.X * 200f), (int)MathF.Round(p.Y * 200f), (int)MathF.Round(p.Z * 200f));
                if (index.TryGetValue(key, out int i)) return i;
                index[key] = pos.Count;
                pos.Add(p);
                minNeighbour.Add(float.PositiveInfinity);
                down.Add(0f);
                return pos.Count - 1;
            }
            foreach (StlTriangle t in PicoGkMeshMetrics.ToTriangles(mesh))
            {
                int a = Id(t.A), b = Id(t.B), c = Id(t.C);
                if (a == b || b == c || a == c) continue;
                float nz = Vector3.Cross(t.B - t.A, t.C - t.A).Z;
                foreach ((int i, int j, int k) in new[] { (a, b, c), (b, c, a), (c, a, b) })
                {
                    down[i] += nz;
                    minNeighbour[i] = MathF.Min(minNeighbour[i], MathF.Min(pos[j].Z, pos[k].Z));
                }
            }
            var starts = new List<Vector3>();
            for (int i = 0; i < pos.Count; i++)
                if (pos[i].Z > 0.8f && down[i] < 0f && minNeighbour[i] > pos[i].Z + 1e-4f
                    && !starts.Any(s => Vector3.DistanceSquared(s, pos[i]) < 4f)
                    && !(pos[i].Z < 3f && MathF.Abs(new Vector2(pos[i].X, pos[i].Y).Length() - 51.5f) < 12f)) // groove ceilings bridge
                    starts.Add(pos[i]);
            return starts;
        }

        private static float Export(Voxels vox, string stlPath)
        {
            using Mesh mesh = new(vox);
            List<StlTriangle> tris = StlComponentFilter.RemoveDust(
                PicoGkMeshMetrics.ToTriangles(mesh).Where(t => t.A != t.B && t.B != t.C && t.C != t.A).ToList(),
                StlComponentFilter.DefaultMinComponentVolumeMm3, out _);
            if (tris.Count == 0) return 0f;
            StlWriter.WriteBinary(stlPath, tris);
            return MeshMetrics.Measure(tris).Volume;
        }
    }
}
