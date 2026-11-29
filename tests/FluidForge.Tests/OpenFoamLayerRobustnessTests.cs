using System;
using System.Numerics;
using FluidForge.Core;
using FluidForge.Solvers.OpenFoam;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>
    /// snappyHexMesh robustness: first-layer : surface-cell ratio limit (effective y+), layer re-planning, and the
    /// layer-coverage gate (Off / Warn / Fail) on the snappyHexMesh layer table.
    /// </summary>
    public class OpenFoamLayerRobustnessTests
    {
        private const string CheckMeshOk = "    cells:            120000\nMesh OK.\n";

        private static string SnappyLog(float coveragePercent) => $@"
patch faces        layers        overall thickness
              target   mesh     [m]       [%]
----- -----    -----    ----     ---       ---
wall 3075     21       12.4     0.0021    {coveragePercent.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture)}
";

        private static OpenFoamMeshGateResult Gate(float coverage, string mode, float minCoverage = 50f)
        {
            var options = new OpenFoamOptions { AddLayers = true, LayerCoverageGate = mode, MinLayerCoveragePercent = minCoverage };
            OpenFoamMeshQualityReport report = OpenFoamMeshQualityParser.Parse(CheckMeshOk, SnappyLog(coverage), "wall");
            return OpenFoamMeshQualityParser.EvaluateGates(report, options);
        }

        // ---------------------------------------------------------------------------------------------
        // (i) first layer : surface cell ratio
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void YPlus_Is_Raised_Until_The_First_Layer_Reaches_The_Minimum_Ratio()
        {
            // Run 2 (SUBOFF): first layer ~10 um at TargetYPlus 5 on a 0.7 mm surface cell (1:70).
            float raised = OpenFoamCaseGenerator.RaiseYPlusForFirstLayerRatio(5f, 10e-6f, 0.7e-3f, 1f / 30f);

            Assert.Equal(5f * (0.7e-3f / 30f) / 10e-6f, raised, 3);
            Assert.InRange(raised, 11.5f, 11.8f);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-3)]
        [InlineData(1e3)]
        public void Raised_YPlus_Is_Scale_Invariant(double scale)
        {
            float s = (float)scale;
            float raised = OpenFoamCaseGenerator.RaiseYPlusForFirstLayerRatio(5f, 10e-6f * s, 0.7e-3f * s, 1f / 30f);

            Assert.Equal(11.667f, raised, 2);
        }

        [Theory]
        [InlineData(30e-6f, 0.7e-3f, 1f / 30f)]  // 1:23 - already thick enough
        [InlineData(10e-6f, 0.7e-3f, 0f)]        // limit disabled
        [InlineData(10e-6f, 0f, 1f / 30f)]       // no surface cell size known
        public void YPlus_Is_Unchanged_When_The_Ratio_Holds_Or_The_Limit_Is_Off(float firstLayer, float surface, float minRatio)
        {
            Assert.Equal(5f, OpenFoamCaseGenerator.RaiseYPlusForFirstLayerRatio(5f, firstLayer, surface, minRatio));
        }

        [Fact]
        public void Layers_Are_Replanned_For_A_Total_Thickness_Of_One_Surface_Cell()
        {
            float surface = 0.7e-3f;
            float first = surface / 30f;

            (int layers, float ratio) = OpenFoamCaseGenerator.PlanLayersForTotalThickness(first, surface, 1.2f);

            Assert.InRange(layers, 3, 12);
            Assert.InRange(ratio, 1.05f, 1.3f);
            float total = first * (MathF.Pow(ratio, layers) - 1f) / (ratio - 1f);
            Assert.InRange(total, surface * 0.99f, surface * 1.4f); // reaches one surface cell without overshooting wildly
            Assert.Equal((11, 1.2f), (layers, ratio));              // 1.2 suffices: no need to steepen the expansion
        }

        [Fact]
        public void Expansion_Is_Steepened_But_Capped_And_Layers_Are_Capped_At_Twelve()
        {
            // 1:200 would need 20 layers at 1.2 and 16 at 1.3: capped at 12 layers / 1.3.
            (int layers, float ratio) = OpenFoamCaseGenerator.PlanLayersForTotalThickness(1e-3f / 200f, 1e-3f, 1.2f);

            Assert.Equal(12, layers);
            Assert.Equal(1.3f, ratio, 3);

            // Moderate case: needs a steeper expansion to stay within 12 layers.
            (int n2, float r2) = OpenFoamCaseGenerator.PlanLayersForTotalThickness(1e-3f / 60f, 1e-3f, 1.2f);
            Assert.InRange(n2, 3, 12);
            Assert.InRange(r2, 1.2f, 1.3f);
        }

        [Fact]
        public void Very_Thin_Total_Thickness_Still_Gets_At_Least_Three_Layers()
        {
            (int layers, _) = OpenFoamCaseGenerator.PlanLayersForTotalThickness(1e-4f, 1.5e-4f, 1.2f);

            Assert.Equal(3, layers);
        }

        private static OpenFoamMeshPlan Plan(OpenFoamOptions options, int cellsPerLength)
        {
            options.DomainMode = "External3D";
            options.AddLayers = true;
            options.TargetYPlus = 5f;
            options.BoundaryLayerLayers = 0;
            options.BaseCellSizeMm = 0f;
            options.CellsPerCharacteristicLength = cellsPerLength;
            options.Density = 1000f;
            options.DynamicViscosity = 1e-3f;
            options.InletVelocity = 10f;

            var request = new MeshRequest("model.stl", 1, 1, new SimulationConfig(), 1.0f, Environment.CurrentDirectory);
            return OpenFoamCaseGenerator.ResolveMeshPlan(
                request, options, isExternal: true, new Vector3(0, -1, -1), new Vector3(1, 1, 1), inletAreaM2: 1f);
        }

        [Fact]
        public void MeshPlan_Raises_YPlus_For_A_Coarse_Surface_And_Plans_A_Robust_Layer_Stack()
        {
            OpenFoamMeshPlan plan = Plan(new OpenFoamOptions(), cellsPerLength: 300); // 3.3 mm surface cell, ~28 um first layer

            Assert.True(plan.EffectiveTargetYPlus > 5f, "y+ must be raised");
            Assert.Equal(plan.TargetSurfaceCellSizeM / 30f, plan.FirstLayerThicknessM, 6);
            Assert.InRange(plan.EffectiveLayers, 3, 12);
            Assert.InRange(plan.EffectiveExpansionRatio, 1.05f, 1.3f);
        }

        [Theory]
        [InlineData(0f, 0.013f / 32f)]      // off: inlet diameter decides
        [InlineData(8f, 0.013f / 32f)]      // 4 mm / 8 is coarser than the inlet rule
        [InlineData(16f, 0.004f / 16f)]     // smallest port decides
        public void MeshPlan_Follows_The_Smallest_Port_Only_When_It_Is_Finer(float cellsPerSmallestPort, float expectedSurfaceCellM)
        {
            var options = new OpenFoamOptions
            {
                DomainMode = "Internal3D", BaseCellSizeMm = 0f, CellsPerCharacteristicLength = 32f, CellsPerSmallestPort = cellsPerSmallestPort,
                SurfaceRefinementLevelMin = 2, SurfaceRefinementLevelMax = 2, Density = 992f, DynamicViscosity = 6.5e-4f, InletVelocity = 6f, TargetYPlus = 30f
            };
            var request = new MeshRequest("model.stl", 1, 1, new SimulationConfig(), 1.0f, Environment.CurrentDirectory);
            OpenFoamMeshPlan plan = OpenFoamCaseGenerator.ResolveMeshPlan(
                request, options, isExternal: false, Vector3.Zero, new Vector3(0.2f, 0.2f, 0.06f),
                inletAreaM2: MathF.PI * 0.0065f * 0.0065f, smallestPortAreaM2: MathF.PI * 0.002f * 0.002f);

            Assert.Equal(expectedSurfaceCellM, plan.TargetSurfaceCellSizeM, 6);
        }

        [Fact]
        public void MeshPlan_Keeps_TargetYPlus_When_The_Ratio_Already_Holds()
        {
            OpenFoamMeshPlan plan = Plan(new OpenFoamOptions(), cellsPerLength: 3000); // 0.33 mm surface cell

            Assert.Equal(0f, plan.EffectiveTargetYPlus);
            Assert.True(plan.FirstLayerThicknessM >= plan.TargetSurfaceCellSizeM / 30f);
        }

        [Fact]
        public void MeshPlan_Limit_Can_Be_Disabled()
        {
            OpenFoamMeshPlan plan = Plan(new OpenFoamOptions { MinFirstLayerToSurfaceCellRatio = 0f }, cellsPerLength: 300);

            Assert.Equal(0f, plan.EffectiveTargetYPlus);
        }

        // ---------------------------------------------------------------------------------------------
        // (ii) layer coverage gate
        // ---------------------------------------------------------------------------------------------

        [Fact]
        public void Coverage_Is_Parsed_From_The_Snappy_Layer_Table()
        {
            OpenFoamMeshQualityReport report = OpenFoamMeshQualityParser.Parse(CheckMeshOk, SnappyLog(71.0f), "wall");

            Assert.Equal(71.0f, report.LayerCoveragePercent, 2);
        }

        [Fact]
        public void Run2_Coverage_Of_71_Percent_Fails_The_Mesh_Stage_With_Reason_Code()
        {
            OpenFoamMeshGateResult gate = Gate(71f, "Fail");

            Assert.False(gate.Passed);
            Assert.Contains(OpenFoamMeshQualityParser.LayerCoverageReasonCode, gate.ReasonCodes!);
            Assert.Contains(gate.Violations, v => v.Contains("[LayerCoverage]", StringComparison.Ordinal));
        }

        [Fact]
        public void Coverage_Between_85_And_95_Percent_Passes_With_A_Warning()
        {
            OpenFoamMeshGateResult gate = Gate(90f, "Fail");

            Assert.True(gate.Passed);
            Assert.Single(gate.Warnings!);
            Assert.Empty(gate.ReasonCodes!);
        }

        [Fact]
        public void Coverage_Of_95_Percent_Or_More_Is_Silent()
        {
            OpenFoamMeshGateResult gate = Gate(97f, "Fail");

            Assert.True(gate.Passed);
            Assert.Empty(gate.Warnings!);
        }

        [Fact]
        public void Warn_Mode_Never_Fails_On_Coverage_Above_The_Collapse_Limit()
        {
            OpenFoamMeshGateResult gate = Gate(71f, "Warn");

            Assert.True(gate.Passed);
            Assert.Single(gate.Warnings!);
        }

        [Fact]
        public void Off_Mode_Is_Silent_But_The_Collapse_Limit_Still_Applies()
        {
            OpenFoamMeshGateResult quiet = Gate(71f, "Off");
            Assert.True(quiet.Passed);
            Assert.Empty(quiet.Warnings!);

            OpenFoamMeshGateResult collapsed = Gate(40f, "Off");
            Assert.False(collapsed.Passed);
        }

        [Fact]
        public void Gate_Is_Fail_By_Default_And_Ignores_Coverage_Without_Layers()
        {
            Assert.Equal("Fail", new OpenFoamOptions().LayerCoverageGate);

            var options = new OpenFoamOptions { AddLayers = false };
            OpenFoamMeshQualityReport report = OpenFoamMeshQualityParser.Parse(CheckMeshOk, SnappyLog(10f), "wall");
            Assert.True(OpenFoamMeshQualityParser.EvaluateGates(report, options).Passed);
        }

        [Fact]
        public void MeshGenerationException_Carries_The_Reason_Code()
        {
            Assert.Equal("LayerCoverage", new MeshGenerationException("x", "LayerCoverage").ReasonCode);
            Assert.Null(new MeshGenerationException("x").ReasonCode);
        }
    }
}
