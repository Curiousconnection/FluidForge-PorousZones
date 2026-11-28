using System;
using System.Collections.Generic;
using System.IO;
using FluidForge.Core;
using FluidForge.Solvers.OpenFoam;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>
    /// Internal3D <c>PressureDrop</c> as mass-flux weighted total pressure (with the area-mean definition kept as
    /// <c>PressureDropAreaMean</c>) and the Reynolds length from the auto-mesher's hydraulic diameter.
    /// </summary>
    [Collection(ProcessWideStateCollection.Name)]
    public class OpenFoamMassFluxPressureTests : IDisposable
    {
        private readonly string _root = Path.Combine(Path.GetTempPath(), "ofmf_" + Guid.NewGuid().ToString("N"));

        public void Dispose()
        {
            if (Directory.Exists(_root)) Directory.Delete(_root, recursive: true);
        }

        private string Case(string name)
        {
            string dir = Path.Combine(_root, name);
            Directory.CreateDirectory(dir);
            return dir;
        }

        private static void Dat(string caseDir, string func, string content)
        {
            string dir = Path.Combine(caseDir, "postProcessing", func, "0");
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "surfaceFieldValue.dat"), content);
        }

        // Developed profile: area-mean velocity 1 m/s, but |U|^2 flux average 1.2 (non-uniform profile).
        private void WriteLegacyAndMassFlux(string caseDir, bool withMassFlux)
        {
            Dat(caseDir, "pressure_inlet", "# Time areaAverage(p) areaAverage(U)\n99 0.50 (1.0 0 0)\n100 0.50 (1.0 0 0)\n");
            Dat(caseDir, "pressure_outlet", "# Time areaAverage(p) areaAverage(U)\n99 0.0 (1.0 0 0)\n100 0.0 (1.0 0 0)\n");
            Dat(caseDir, "flow_inlet", "# Time sum(phi)\n99 -1.0\n100 -1.0\n");
            Dat(caseDir, "flow_outlet", "# Time sum(phi)\n99 1.0\n100 1.0\n");

            if (withMassFlux)
            {
                Dat(caseDir, "totalPressure_inlet", "# Time weightedAverage(p) weightedAverage(magSqrU)\n99 0.50 1.2\n100 0.50 1.2\n");
                Dat(caseDir, "totalPressure_outlet", "# Time weightedAverage(p) weightedAverage(magSqrU)\n99 0.0 1.6\n100 0.0 1.6\n");
            }
        }

        [Fact]
        public void PressureDrop_Is_The_Mass_Flux_Weighted_Total_Pressure_Drop()
        {
            string caseDir = Case("mf");
            WriteLegacyAndMassFlux(caseDir, withMassFlux: true);

            OpenFoamPostProcessResult res = OpenFoamPostProcessor.Evaluate(caseDir, new OpenFoamOptions { Density = 1000f });

            // rho * ((0.5 + 0.5*1.2) - (0.0 + 0.5*1.6)) = 1000 * (1.1 - 0.8) = 300 Pa
            Assert.Equal(300f, res.Metrics["PressureDrop"], 1);
            // legacy area-mean: rho * ((0.5 + 0.5) - (0 + 0.5)) = 500 Pa, still reported for comparison
            Assert.Equal(500f, res.Metrics["PressureDropAreaMean"], 1);
            Assert.Equal(500f, res.Metrics["PressureDropStatic"], 1);
            Assert.All(res.MonitoredSeries["PressureDrop"], v => Assert.Equal(300f, v, 1));
        }

        [Fact]
        public void Outlets_Are_Weighted_By_Their_Mass_Flux()
        {
            string caseDir = Case("mf_multi");
            Dat(caseDir, "pressure_inlet", "# Time areaAverage(p) areaAverage(U)\n100 1.0 (1.0 0 0)\n");
            Dat(caseDir, "pressure_outlet1", "# Time areaAverage(p) areaAverage(U)\n100 0.0 (1.0 0 0)\n");
            Dat(caseDir, "pressure_outlet2", "# Time areaAverage(p) areaAverage(U)\n100 0.0 (1.0 0 0)\n");
            Dat(caseDir, "flow_inlet", "# Time sum(phi)\n100 -1.0\n");
            Dat(caseDir, "flow_outlet1", "# Time sum(phi)\n100 0.75\n");
            Dat(caseDir, "flow_outlet2", "# Time sum(phi)\n100 0.25\n");
            Dat(caseDir, "totalPressure_inlet", "# Time weightedAverage(p) weightedAverage(magSqrU)\n100 1.0 2.0\n");
            Dat(caseDir, "totalPressure_outlet1", "# Time weightedAverage(p) weightedAverage(magSqrU)\n100 0.0 2.0\n");
            Dat(caseDir, "totalPressure_outlet2", "# Time weightedAverage(p) weightedAverage(magSqrU)\n100 0.4 2.0\n");

            OpenFoamPostProcessResult res = OpenFoamPostProcessor.Evaluate(caseDir, new OpenFoamOptions { Density = 1.0f });

            // p0_in = 2.0; p0_out = 0.75 * 1.0 + 0.25 * 1.4 = 1.1 => 0.9
            Assert.Equal(0.9f, res.Metrics["PressureDrop"], 4);
        }

        [Fact]
        public void Missing_Mass_Flux_Data_Falls_Back_To_The_Area_Mean_Definition()
        {
            string caseDir = Case("legacy");
            WriteLegacyAndMassFlux(caseDir, withMassFlux: false);

            OpenFoamPostProcessResult res = OpenFoamPostProcessor.Evaluate(caseDir, new OpenFoamOptions { Density = 1000f });

            Assert.Equal(500f, res.Metrics["PressureDrop"], 1);
            Assert.False(res.Metrics.ContainsKey("PressureDropAreaMean"));
        }

        [Fact]
        public void Incomplete_Outlet_Data_Falls_Back_To_The_Area_Mean_Definition()
        {
            string caseDir = Case("partial");
            WriteLegacyAndMassFlux(caseDir, withMassFlux: false);
            Dat(caseDir, "totalPressure_inlet", "# Time weightedAverage(p) weightedAverage(magSqrU)\n100 0.50 1.2\n");

            OpenFoamPostProcessResult res = OpenFoamPostProcessor.Evaluate(caseDir, new OpenFoamOptions { Density = 1000f });

            Assert.Equal(500f, res.Metrics["PressureDrop"], 1);
        }

        [Fact]
        public void ParseTotalPressureDat_Reads_Time_Pressure_And_MagSqrU()
        {
            string caseDir = Case("parse");
            Dat(caseDir, "totalPressure_inlet", "# Region type : patch inlet\n# Time weightedAverage(p) weightedAverage(magSqrU)\n1 0.5 4.0\n2 0.6 4.5\n");

            var samples = OpenFoamPostProcessor.ParseTotalPressureDat(
                Path.Combine(caseDir, "postProcessing", "totalPressure_inlet", "0", "surfaceFieldValue.dat"), out bool nonFinite);

            Assert.False(nonFinite);
            Assert.Equal(2, samples.Count);
            Assert.Equal(0.6f, samples[1].KinematicPressure, 5);
            Assert.Equal(4.5f, samples[1].MagSqrVelocity, 5);
        }

        [Fact]
        public void Reynolds_Length_Prefers_Configured_Then_Mesher_Hydraulic_Diameter_Then_ReferenceLength()
        {
            var record = new ModelRecord();
            record.PassiveParameters[OpenFoamSnappyMesher.HydraulicDiameterKey] = 0.02f;

            var internalOpts = new OpenFoamOptions { DomainMode = "Internal3D", ReferenceLength = 0.1f };
            Assert.Equal(0.02f, OpenFoamSimpleSolver.ResolveReynoldsLength(internalOpts, record));

            internalOpts.HydraulicDiameter = 0.05f;
            Assert.Equal(0.05f, OpenFoamSimpleSolver.ResolveReynoldsLength(internalOpts, record));

            Assert.Equal(0.1f, OpenFoamSimpleSolver.ResolveReynoldsLength(
                new OpenFoamOptions { DomainMode = "Internal3D", ReferenceLength = 0.1f }, new ModelRecord()));

            // External flows keep the reference length (the mesher does not publish a D_h for them).
            Assert.Equal(0.1f, OpenFoamSimpleSolver.ResolveReynoldsLength(
                new OpenFoamOptions { DomainMode = "External3D", ReferenceLength = 0.1f }, record));
        }
    }
}
