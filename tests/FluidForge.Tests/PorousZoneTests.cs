using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json.Nodes;
using System.Text.RegularExpressions;
using FluidForge.Core;
using RegexMatch = System.Text.RegularExpressions.Match;
using FluidForge.Solvers.OpenFoam;
using Moq;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>
    /// Porous zones in OpenFOAM cases (fork extension <c>feature/porous-zones</c>, see <c>README_FORK.md</c>):
    /// configuration, generated <c>topoSetDict</c> / <c>fvOptions</c>, and the <c>topoSet</c> step of the mesher.
    /// </summary>
    [Collection(ProcessWideStateCollection.Name)]
    public sealed class PorousZoneTests : TempDirectoryTest
    {
        private const string SnappyOutput = "wall 1200 5.0 0.001 100.0\n";
        private const string CheckMeshOutput = "cells: 15000\nMesh OK.\n";

        /// <summary>Honeycomb-like zone inside the 100 mm x 20 mm x 20 mm test duct (axis along x).</summary>
        private static PorousZoneOptions DuctZone() => new()
        {
            Name = "regenerator",
            Point1Mm = new[] { 20f, 0f, 0f },
            Point2Mm = new[] { 80f, 0f, 0f },
            RadiusMm = 8f,
            DarcyAxial = 5.7e6f
        };

        private static OpenFoamOptions OptionsWith(params PorousZoneOptions[] zones)
            => new() { PorousZones = zones.ToList() };

        // ------------------------------------------------------------------
        // Configuration
        // ------------------------------------------------------------------

        [Fact]
        public void Clone_Copies_Porous_Zones_Deeply()
        {
            OpenFoamOptions options = OptionsWith(DuctZone());
            OpenFoamOptions clone = options.Clone();

            clone.PorousZones[0].Point1Mm[0] = -1f;
            clone.PorousZones[0].RadiusMm = 1f;
            clone.PorousZones.Add(DuctZone());

            Assert.Single(options.PorousZones);
            Assert.Equal(20f, options.PorousZones[0].Point1Mm[0]);
            Assert.Equal(8f, options.PorousZones[0].RadiusMm);
        }

        public static IEnumerable<object[]> InvalidZones() => new[]
        {
            new object[] { "name", (Action<PorousZoneOptions>)(z => z.Name = "") },
            new object[] { "name", (Action<PorousZoneOptions>)(z => z.Name = "1st zone") },
            new object[] { "shape", (Action<PorousZoneOptions>)(z => z.Shape = "Box") },
            new object[] { "point1", (Action<PorousZoneOptions>)(z => z.Point1Mm = new[] { 0f, 0f }) },
            new object[] { "point2", (Action<PorousZoneOptions>)(z => z.Point2Mm = new[] { 0f, float.NaN, 0f }) },
            new object[] { "axis", (Action<PorousZoneOptions>)(z => z.Point2Mm = (float[])z.Point1Mm.Clone()) },
            new object[] { "radius", (Action<PorousZoneOptions>)(z => z.RadiusMm = 0f) },
            new object[] { "negative", (Action<PorousZoneOptions>)(z => z.DarcyTransverse = -1f) },
            new object[] { "no resistance", (Action<PorousZoneOptions>)(z => z.DarcyAxial = 0f) },
        };

        [Theory]
        [MemberData(nameof(InvalidZones))]
        public void Mesher_Rejects_Invalid_Zones_At_Startup(string label, Action<PorousZoneOptions> breakZone)
        {
            PorousZoneOptions zone = DuctZone();
            breakZone(zone);

            var ex = Assert.Throws<InvalidOperationException>(() => new OpenFoamSnappyMesher(OptionsWith(zone)));
            Assert.StartsWith(OutputConventions.ConfigTag, ex.Message);
            Assert.Contains("PorousZones[0]", ex.Message);
            Assert.False(string.IsNullOrEmpty(label));
        }

        [Fact]
        public void Mesher_Rejects_Duplicate_Zone_Names()
        {
            var ex = Assert.Throws<InvalidOperationException>(() => new OpenFoamSnappyMesher(OptionsWith(DuctZone(), DuctZone())));
            Assert.Contains("PorousZones[1].Name", ex.Message);
        }

        [Fact]
        public void ConfigSchema_Validates_Keys_Inside_PorousZones()
        {
            JsonObject overlay = JsonNode.Parse(@"{
                ""PorousZones"": [ { ""Name"": ""regenerator"", ""Radius"": 72.5 } ]
            }")!.AsObject();

            var ex = Assert.Throws<InvalidOperationException>(() =>
                ConfigSchema.Validate(typeof(OpenFoamOptions), overlay, "solvers/openfoam.json"));
            Assert.Contains("PorousZones[0].Radius", ex.Message);
            Assert.Contains("RadiusMm", ex.Message);
        }

        [Fact]
        public void Json_Loader_Reads_Porous_Zones()
        {
            string file = Path.Combine(Sub("json"), "openfoam.json");
            File.WriteAllText(file, @"{
                // honeycomb heat exchanger
                ""PorousZones"": [
                    { ""Name"": ""regenerator"", ""Point1Mm"": [0, 0, 0], ""Point2Mm"": [0, 0, 80],
                      ""RadiusMm"": 72.5, ""DarcyAxial"": 5.7e6 }
                ]
            }");

            OpenFoamOptions options = JsonConfigLoader.Load(new OpenFoamOptions(), file);

            PorousZoneOptions zone = Assert.Single(options.PorousZones);
            Assert.Equal("regenerator", zone.Name);
            Assert.Equal(new[] { 0f, 0f, 80f }, zone.Point2Mm);
            Assert.Equal(72.5f, zone.RadiusMm);
            Assert.Equal(5.7e6f, zone.DarcyAxial);
            Assert.Equal(0f, zone.DarcyTransverse);
            Assert.Equal(PorousZoneOptions.CylinderShape, zone.Shape);
        }

        // ------------------------------------------------------------------
        // Generated dictionaries
        // ------------------------------------------------------------------

        [Fact]
        public void Case_Generator_Writes_TopoSetDict_And_FvOptions_In_Meters()
        {
            GeometryResult geo = WriteDuctGeometry(Sub("gen_geom"));
            string caseDir = Path.Combine(Sub("gen_work"), "case");
            var request = new MeshRequest(geo.StlPath, 1, 1, new SimulationConfig { MpiCores = 1 }, 1.0f, Root, Geometry: geo);

            OpenFoamCaseGenerator.Generate(caseDir, request, OptionsWith(DuctZone()));

            string topo = File.ReadAllText(Path.Combine(caseDir, "system", "topoSetDict"));
            Assert.Contains("source  cylinderToCell;", topo);
            Assert.Contains("name    regeneratorCells;", topo);
            Assert.Contains("source  setToCellZone;", topo);
            Assert.Equal(new Vector3(0.02f, 0f, 0f), ReadVector(topo, "point1"));
            Assert.Equal(new Vector3(0.08f, 0f, 0f), ReadVector(topo, "point2"));
            Assert.Equal(0.008f, ReadScalar(topo, "radius"), 6);

            string fv = File.ReadAllText(Path.Combine(caseDir, "constant", "fvOptions"));
            Assert.Contains("type            explicitPorositySource;", fv);
            Assert.Contains("cellZone        regenerator;", fv);
            Assert.Contains("type            DarcyForchheimer;", fv);
            Assert.Equal(new Vector3(5.7e6f, 5.7e9f, 5.7e9f), ReadVector(fv, "d"));
            Assert.Equal(Vector3.Zero, ReadVector(fv, "f"));
            Assert.Equal(Vector3.UnitX, ReadVector(fv, "e1"));
            Assert.Equal(new Vector3(0.02f, 0f, 0f), ReadVector(fv, "origin"));
        }

        [Fact]
        public void Explicit_Transverse_Coefficients_Are_Kept()
        {
            Vector3 d = OpenFoamPorousZones.LocalCoefficients(axial: 100f, transverse: 100f);
            Assert.Equal(new Vector3(100f, 100f, 100f), d);
            Assert.Equal(new Vector3(100f, 1e5f, 1e5f), OpenFoamPorousZones.LocalCoefficients(axial: 100f, transverse: 0f));
        }

        [Fact]
        public void Local_Frame_Is_Orthonormal_For_An_Oblique_Axis()
        {
            PorousZoneOptions zone = DuctZone();
            zone.Point1Mm = new[] { 0f, 0f, 0f };
            zone.Point2Mm = new[] { 0f, 40f, 69.282f }; // 60 deg against the y axis

            (Vector3 e1, Vector3 e2) = OpenFoamPorousZones.ResolveAxes(zone);

            Assert.Equal(1f, e1.Length(), 4);
            Assert.Equal(1f, e2.Length(), 4);
            Assert.Equal(0f, Vector3.Dot(e1, e2), 4);
            Assert.Equal(0.5f, e1.Y, 4);
        }

        [Fact]
        public void Case_Generator_Removes_Stale_Zone_Files_When_No_Zone_Is_Configured()
        {
            GeometryResult geo = WriteDuctGeometry(Sub("stale_geom"));
            string caseDir = Path.Combine(Sub("stale_work"), "case");
            var request = new MeshRequest(geo.StlPath, 1, 1, new SimulationConfig { MpiCores = 1 }, 1.0f, Root, Geometry: geo);

            OpenFoamCaseGenerator.Generate(caseDir, request, OptionsWith(DuctZone()));
            Assert.True(File.Exists(Path.Combine(caseDir, "constant", "fvOptions")));

            OpenFoamCaseGenerator.Generate(caseDir, request, new OpenFoamOptions());
            Assert.False(File.Exists(Path.Combine(caseDir, "constant", "fvOptions")));
            Assert.False(File.Exists(Path.Combine(caseDir, "system", "topoSetDict")));
        }

        // ------------------------------------------------------------------
        // Mesher: topoSet step
        // ------------------------------------------------------------------

        [Fact]
        public void Mesher_Runs_TopoSet_After_CheckMesh_And_Publishes_The_Cell_Count()
        {
            var commands = new List<string>();
            OpenFoamSnappyMesher mesher = CreateMesher(OptionsWith(DuctZone()), commands,
                "    cellSet regeneratorCells now size 4321\n    cellZoneSet regenerator now size 4321\n", exitCode: 0);

            mesher.GenerateMesh(CreateRequest("run"));

            int check = commands.FindLastIndex(c => c.StartsWith("checkMesh", StringComparison.Ordinal));
            int topo = commands.FindIndex(c => c.StartsWith("topoSet", StringComparison.Ordinal));
            Assert.True(check >= 0 && topo > check, string.Join(" | ", commands));
            Assert.Equal(4321f, mesher.LastMeshMetrics[OpenFoamPorousZones.CellCountKeyPrefix + "regenerator"]);
        }

        [Fact]
        public void Mesher_Fails_When_A_Zone_Contains_No_Cells()
        {
            OpenFoamSnappyMesher mesher = CreateMesher(OptionsWith(DuctZone()), new List<string>(),
                "    cellSet regeneratorCells now size 0\n    cellZoneSet regenerator now size 0\n", exitCode: 0);

            var ex = Assert.Throws<MeshGenerationException>(() => mesher.GenerateMesh(CreateRequest("empty")));
            Assert.Contains("regenerator", ex.Message);
        }

        [Fact]
        public void Mesher_Fails_When_TopoSet_Fails()
        {
            OpenFoamSnappyMesher mesher = CreateMesher(OptionsWith(DuctZone()), new List<string>(),
                "--> FOAM FATAL IO ERROR:\nkeyword point1 is undefined\n", exitCode: 1);

            var ex = Assert.Throws<MeshGenerationException>(() => mesher.GenerateMesh(CreateRequest("fail")));
            Assert.Contains("topoSet", ex.Message);
        }

        [Fact]
        public void Mesher_Without_Zones_Does_Not_Run_TopoSet()
        {
            var commands = new List<string>();
            OpenFoamSnappyMesher mesher = CreateMesher(new OpenFoamOptions(), commands, "", exitCode: 0);

            string caseDir = mesher.GenerateMesh(CreateRequest("none"));

            Assert.DoesNotContain(commands, c => c.StartsWith("topoSet", StringComparison.Ordinal));
            Assert.False(File.Exists(Path.Combine(caseDir, "constant", "fvOptions")));
            Assert.DoesNotContain(mesher.LastMeshMetrics.Keys, k => k.StartsWith(OpenFoamPorousZones.CellCountKeyPrefix, StringComparison.Ordinal));
        }

        [Fact]
        public void TopoSet_Output_Parser_Keeps_The_Last_Size_Per_Set()
        {
            Dictionary<string, int> sizes = OpenFoamPorousZones.ParseSetSizes(
                "Created cellSet aCells\n    cellSet aCells now size 10\n    cellSet aCells now size 12\n"
                + "Created cellZoneSet a\n    cellZoneSet a now size 12\n");

            Assert.Equal(12, sizes["aCells"]);
            Assert.Equal(12, sizes["a"]);
            Assert.Empty(OpenFoamPorousZones.ParseSetSizes(""));
        }

        // ------------------------------------------------------------------
        // Helpers
        // ------------------------------------------------------------------

        private OpenFoamSnappyMesher CreateMesher(OpenFoamOptions options, List<string> commands, string topoSetOutput, int exitCode)
        {
            var runner = new Mock<IOpenFoamCommandRunner>();
            runner.Setup(r => r.Run(It.IsAny<string>(), It.IsAny<string>(), It.IsAny<OpenFoamOptions>(), It.IsAny<int>()))
                .Returns((string _, string cmd, OpenFoamOptions _, int _) =>
                {
                    commands.Add(cmd);
                    if (cmd.StartsWith("checkMesh", StringComparison.Ordinal))
                        return new OpenFoamCommandResult(0, CheckMeshOutput, "");
                    if (cmd.StartsWith("topoSet", StringComparison.Ordinal))
                        return new OpenFoamCommandResult(exitCode, topoSetOutput, "");
                    return new OpenFoamCommandResult(0, SnappyOutput, "");
                });
            return new OpenFoamSnappyMesher(options, runner.Object);
        }

        private MeshRequest CreateRequest(string tag)
        {
            GeometryResult geo = WriteDuctGeometry(Sub($"{tag}_geom"));
            string workDir = Sub($"{tag}_work");
            return new MeshRequest(geo.StlPath, 1, 1, new SimulationConfig { MpiCores = 1 }, 1.0f, workDir, Geometry: geo);
        }

        /// <summary>Straight square duct along x: 100 mm long, 20 mm x 20 mm, inlet at x = 0, outlet at x = 100.</summary>
        private static GeometryResult WriteDuctGeometry(string dir)
        {
            var min = new Vector3(0f, -10f, -10f);
            var max = new Vector3(100f, 10f, 10f);
            var p000 = new Vector3(min.X, min.Y, min.Z);
            var p100 = new Vector3(max.X, min.Y, min.Z);
            var p110 = new Vector3(max.X, max.Y, min.Z);
            var p010 = new Vector3(min.X, max.Y, min.Z);
            var p001 = new Vector3(min.X, min.Y, max.Z);
            var p101 = new Vector3(max.X, min.Y, max.Z);
            var p111 = new Vector3(max.X, max.Y, max.Z);
            var p011 = new Vector3(min.X, max.Y, max.Z);

            StlTriangle[] inlet = { new(p000, p011, p010), new(p000, p001, p011) };
            StlTriangle[] outlet = { new(p100, p110, p111), new(p100, p111, p101) };
            StlTriangle[] wall =
            {
                new(p000, p100, p101), new(p000, p101, p001),
                new(p010, p111, p110), new(p010, p011, p111),
                new(p000, p010, p110), new(p000, p110, p100),
                new(p001, p111, p011), new(p001, p101, p111)
            };

            string combined = Path.Combine(dir, "duct.stl");
            StlWriter.WriteBinary(combined, inlet.Concat(outlet).Concat(wall).ToList());
            var geo = new GeometryResult
            {
                Kind = GeometryKind.SurfaceStl,
                StlPath = combined,
                FluidSeedPoint = new Vector3(50f, 0f, 0f),
                MeshUnit = "mm"
            };
            foreach ((string name, StlTriangle[] tris) in new[] { ("inlet", inlet), ("outlet", outlet), ("wall", wall) })
            {
                string path = Path.Combine(dir, $"duct_{name}.stl");
                StlWriter.WriteBinary(path, tris);
                geo.AddSurfacePatch(name, path);
            }
            return geo;
        }

        private static Vector3 ReadVector(string dict, string key)
        {
            RegexMatch m = Regex.Match(dict, $@"(?m)^\s*{Regex.Escape(key)}\s+\(([^)]*)\);");
            Assert.True(m.Success, $"'{key}' not found");
            float[] v = m.Groups[1].Value.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                .Select(s => float.Parse(s, CultureInfo.InvariantCulture)).ToArray();
            return new Vector3(v[0], v[1], v[2]);
        }

        private static float ReadScalar(string dict, string key)
        {
            RegexMatch m = Regex.Match(dict, $@"(?m)^\s*{Regex.Escape(key)}\s+([^;\s]+);");
            Assert.True(m.Success, $"'{key}' not found");
            return float.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
        }
    }
}
