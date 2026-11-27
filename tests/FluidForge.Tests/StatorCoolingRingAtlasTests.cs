using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using FluidForge.Core;
using FluidForge.Projects.StatorCoolingRing;
using Xunit;
using Xunit.Abstractions;

namespace FluidForge.Tests
{
    /// <summary>
    /// v4.2 feasibility atlas runs (plan B0/R.0). Not part of the standard run:
    /// <c>dotnet test --filter "Category=Atlas"</c>. Output label via env <c>FF_ATLAS_LABEL</c> (default <c>current</c>),
    /// cross-section profile override via env <c>FF_ATLAS_PROFILE</c> (0 = teardrop, 1 = circular, 2 = elliptical).
    /// </summary>
    [Trait("Category", "Atlas")]
    public sealed class StatorCoolingRingAtlasTests
    {
        private readonly ITestOutputHelper _output;

        public StatorCoolingRingAtlasTests(ITestOutputHelper output)
        {
            _output = output;
        }

        internal static ProjectConfig LoadProjectWithProfileOverride()
        {
            string? dir = ProjectPaths.ResolveProjectDirectory("StatorCoolingRing");
            Assert.NotNull(dir);
            var def = new StatorCoolingRingProject();
            ProjectConfig project = JsonConfigLoader.Load(
                ProjectConfigDto.FromProjectConfig(def.CreateDefaults()),
                Path.Combine(dir!, ProjectPaths.ManifestFileName)).ToProjectConfig();

            string? profile = Environment.GetEnvironmentVariable("FF_ATLAS_PROFILE");
            if (!string.IsNullOrWhiteSpace(profile) && float.TryParse(profile, out float prof))
            {
                var targets = new Dictionary<string, float>(project.OptimizationTargets, StringComparer.Ordinal)
                {
                    ["CrossSectionProfile"] = prof
                };
                project.OptimizationTargets = targets;
                // Non-circular profiles re-activate the aspect axis (11D).
                if (prof != 1f && !project.ParameterBounds.ContainsKey("CrossSectionAspect"))
                {
                    var bounds = new Dictionary<string, (float Min, float Max)>(project.ParameterBounds, StringComparer.Ordinal)
                    {
                        ["CrossSectionAspect"] = (0.80f, 1.25f)
                    };
                    project.ParameterBounds = bounds;
                }
                if (prof != 1f && !project.BaseParameters.ContainsKey("CrossSectionAspect"))
                    project.BaseParameters = new Dictionary<string, float>(project.BaseParameters, StringComparer.Ordinal) { ["CrossSectionAspect"] = 1.0f };
            }
            return project;
        }

        private static string Label => Environment.GetEnvironmentVariable("FF_ATLAS_LABEL") is { Length: > 0 } l ? l : "current";

        [Fact]
        public void DiversityBaseline_Halton200()
        {
            ProjectConfig project = LoadProjectWithProfileOverride();
            var rows = StatorCoolingRingAtlas.Evaluate(project, StatorCoolingRingAtlas.BuildHalton(project, 200));
            _output.WriteLine(StatorCoolingRingAtlas.DiversitySummary(rows));
        }

        [Fact]
        public void FeasibilityAtlas_Halton2000_BaseMid_Random200()
        {
            ProjectConfig project = LoadProjectWithProfileOverride();
            string[] names = project.ParameterBounds.Keys.ToArray();

            var samples = StatorCoolingRingAtlas.BuildBaseAndMid(project);
            samples.AddRange(StatorCoolingRingAtlas.BuildHalton(project, 2000));
            samples.AddRange(StatorCoolingRingAtlas.BuildRandom(project, 200, seed: 42));

            StatorCoolingRingAtlas.HomotopyBase = StatorCoolingRingParams.Read(project.BaseParameters);
            var rows = StatorCoolingRingAtlas.Evaluate(project, samples);
            string path = StatorCoolingRingAtlas.WriteCsv(Label, "atlas.csv", rows, names);
            _output.WriteLine($"CSV: {path}");
            _output.WriteLine(StatorCoolingRingAtlas.Summarize("Base+Mid", rows.Where(r => r.Set is "Base" or "Mid").ToList()));
            _output.WriteLine(StatorCoolingRingAtlas.Summarize("Halton-2000", rows.Where(r => r.Set == "Halton").ToList()));
            _output.WriteLine(StatorCoolingRingAtlas.Summarize("Random-200 (seed 42)", rows.Where(r => r.Set == "Random").ToList()));
            _output.WriteLine(StatorCoolingRingAtlas.DiversitySummary(rows.Where(r => r.Set == "Halton").Take(200).ToList()));
            Assert.True(rows.Length == samples.Count);
        }

        [Fact]
        public void FeasibilityAtlas_AllCorners()
        {
            ProjectConfig project = LoadProjectWithProfileOverride();
            string[] names = project.ParameterBounds.Keys.ToArray();
            var samples = StatorCoolingRingAtlas.BuildCorners(project);
            var rows = StatorCoolingRingAtlas.Evaluate(project, samples);
            string path = StatorCoolingRingAtlas.WriteCsv(Label, "atlas_corners.csv", rows, names);
            _output.WriteLine($"CSV: {path}");
            _output.WriteLine(StatorCoolingRingAtlas.Summarize($"Corners-{samples.Count}", rows));
            Assert.True(rows.Length == samples.Count);
        }
    }
}
