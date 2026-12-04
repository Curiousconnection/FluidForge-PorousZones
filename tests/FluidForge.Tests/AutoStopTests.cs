using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Moq;
using FluidForge.Core;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>
    /// Automatic optimization termination (AutoStop, 2026-11-09): the pure decision rule.
    /// </summary>
    public class AutoStopDecisionTests
    {
        private static List<ModelRecord> History(params float[] fitness)
            => fitness.Select((f, i) => new ModelRecord { Iteration = 1, Variant = i + 1, Fitness = f }).ToList();

        private static AutoStopConfig On(float minImprovement = 0.01f, int window = 3)
            => new AutoStopConfig { Mode = "On", MinImprovement = minImprovement, WindowVariants = window };

        [Fact]
        public void Does_Not_Stop_Before_There_Is_A_Reference_Before_The_Window()
        {
            // 3 variants, window 3: there is no "before".
            var decision = AutoStop.Evaluate(History(5f, 5f, 5f), On(window: 3));

            Assert.False(decision.Stop);
            Assert.Null(decision.Improvement);
        }

        [Fact]
        public void Stops_When_The_Best_Value_Stagnates_Inside_The_Window()
        {
            // before: best value 10. Window (3): 9, 10.05, 8 -> best value 10.05 = +0.5% < 1%.
            var decision = AutoStop.Evaluate(History(4f, 10f, 9f, 10.05f, 8f), On(window: 3));

            Assert.True(decision.Stop);
            Assert.Equal(0.005, decision.Improvement!.Value, 4);
        }

        [Fact]
        public void Continues_When_The_Window_Brings_Enough_Improvement()
        {
            // before 10, now 10.2 = +2% >= 1%.
            var decision = AutoStop.Evaluate(History(10f, 9f, 10.2f, 9f), On(window: 3));

            Assert.False(decision.Stop);
            Assert.Equal(0.02, decision.Improvement!.Value, 4);
        }

        [Fact]
        public void Only_The_Last_Window_Counts_Not_Earlier_Progress()
        {
            // Early big jump (1 -> 10), then stagnation across the entire window.
            var decision = AutoStop.Evaluate(History(1f, 10f, 10f, 10f, 10f), On(window: 3));

            Assert.True(decision.Stop);
            Assert.Equal(0.0, decision.Improvement!.Value, 6);
        }

        [Fact]
        public void Failed_Variants_Count_In_The_Window_But_Never_Provide_The_Best_Value()
        {
            var history = History(10f, 50f, 9f, 9f);
            history[1].SimulationFailed = true; // carries a fitness value, but never counts as best

            // before (2 variants): only 10 counts. Window: 9, 9 -> no improvement.
            var decision = AutoStop.Evaluate(history, On(window: 2));

            Assert.True(decision.Stop);
            Assert.Equal(0.0, decision.Improvement!.Value, 6);
        }

        [Fact]
        public void Does_Not_Stop_When_No_Valid_Variant_Exists_Before_The_Window()
        {
            var history = History(10f, 10f, 10f);
            history[0].SimulationFailed = true;

            Assert.False(AutoStop.Evaluate(history, On(window: 2)).Stop);
        }

        [Fact]
        public void Does_Not_Stop_When_The_Reference_Is_Zero()
        {
            Assert.False(AutoStop.Evaluate(History(0f, 0f, 0f), On(window: 2)).Stop);
        }

        [Fact]
        public void Works_With_Negative_Fitness_Values()
        {
            // -10 -> -9.95: 0.5% better relative to |before|.
            var decision = AutoStop.Evaluate(History(-10f, -12f, -9.95f), On(window: 2));

            Assert.True(decision.Stop);
            Assert.Equal(0.005, decision.Improvement!.Value, 4);
        }

        [Theory]
        [InlineData("Off", false)]
        [InlineData("off", false)]
        [InlineData("On", true)]
        [InlineData(" ON ", true)]
        public void Mode_Is_Read_Case_Insensitive(string mode, bool expected)
        {
            Assert.Equal(expected, AutoStop.IsEnabled(new AutoStopConfig { Mode = mode }));
        }

        [Fact]
        public void Default_Is_Off()
        {
            Assert.False(AutoStop.IsEnabled(new SimulationConfig().AutoStop));
        }

        [Theory]
        [InlineData("Auto", 0.01f, 20, 0)]
        [InlineData("On", -0.01f, 20, 0)]
        [InlineData("On", 0.01f, 0, 0)]
        [InlineData("On", 0.01f, 20, -1)]
        public void Nonsense_Values_Are_A_Configuration_Error(string mode, float minImprovement, int window, int minInitial)
        {
            var config = new AutoStopConfig
            {
                Mode = mode,
                MinImprovement = minImprovement,
                WindowVariants = window,
                MinInitialVariants = minInitial
            };

            var ex = Assert.Throws<InvalidOperationException>(() => AutoStop.IsEnabled(config));
            Assert.Contains("AutoStop", ex.Message);
        }

        [Fact]
        public void Failed_And_Infeasible_Variants_Do_Not_Advance_Or_Trigger_Window()
        {
            // 1 valid variant + 3 failed/infeasible variants with window = 2:
            // validHistory has only 1 record -> must NOT stop.
            var history = new List<ModelRecord>
            {
                new() { Iteration = 1, Variant = 1, Fitness = 10f },
                new() { Iteration = 1, Variant = 2, Fitness = 50f, SimulationFailed = true },
                new() { Iteration = 1, Variant = 3, Fitness = 50f, Feasible = false },
                new() { Iteration = 1, Variant = 4, Fitness = 50f, Disqualified = true }
            };

            var decision = AutoStop.Evaluate(history, On(window: 2));
            Assert.False(decision.Stop);
            Assert.Null(decision.Improvement);

            // Adding 1 more valid variant still gives only 2 valid variants (< 1 + window = 3).
            history.Add(new ModelRecord { Iteration = 2, Variant = 1, Fitness = 9f });
            Assert.False(AutoStop.Evaluate(history, On(window: 2)).Stop);

            // Adding a 3rd valid variant reaches 1 + window = 3 with no improvement -> stops.
            history.Add(new ModelRecord { Iteration = 2, Variant = 2, Fitness = 9f });
            var stopDecision = AutoStop.Evaluate(history, On(window: 2));
            Assert.True(stopDecision.Stop);
            Assert.Equal(0.0, stopDecision.Improvement!.Value, 6);
        }

        [Fact]
        public void ColdStart_Protection_Prevents_Stopping_Before_MinInitial_Plus_Window()
        {
            // 5 stagnating valid variants, window = 2, minInitialValidVariants = 4 -> need 6 valid variants.
            var history = History(10f, 10f, 10f, 10f, 10f);
            var decisionBefore = AutoStop.Evaluate(history, On(window: 2), minInitialValidVariants: 4);
            Assert.False(decisionBefore.Stop);
            Assert.Null(decisionBefore.Improvement);

            // 6th valid variant reaches 4 + 2 = 6 -> now stops.
            history.Add(new ModelRecord { Iteration = 2, Variant = 1, Fitness = 10f });
            var decisionAt = AutoStop.Evaluate(history, On(window: 2), minInitialValidVariants: 4);
            Assert.True(decisionAt.Stop);
            Assert.Equal(0.0, decisionAt.Improvement!.Value, 6);

            // Explicit AutoStopConfig.MinInitialVariants overrides minInitialValidVariants.
            var cfgOverride = new AutoStopConfig { Mode = "On", MinImprovement = 0.01f, WindowVariants = 2, MinInitialVariants = 5 };
            Assert.False(AutoStop.Evaluate(history, cfgOverride, minInitialValidVariants: 4).Stop);
        }

        [Fact]
        public void TwoObjective_Pareto_Improvement_Continues_Even_When_Scalar_Fitness_Stagnates()
        {
            static ModelRecord Make2Obj(int iter, int varIdx, float fitness, float dp, float imbalance) => new()
            {
                Iteration = iter,
                Variant = varIdx,
                Fitness = fitness,
                Objectives = new List<ObjectiveValue>
                {
                    new("PressureDrop", dp, OptimizationDirection.Minimize),
                    new("Imbalance", imbalance, OptimizationDirection.Minimize)
                }
            };

            // Scalar fitness stays flat at 10.0 across all variants,
            // but variant 5 discovers a new non-dominated Pareto trade-off (lower Imbalance).
            var history = new List<ModelRecord>
            {
                Make2Obj(1, 1, 10f, 100f, 0.20f),
                Make2Obj(1, 2, 10f, 95f,  0.22f),
                Make2Obj(1, 3, 10f, 105f, 0.18f),
                Make2Obj(2, 1, 10f, 102f, 0.19f),
                Make2Obj(2, 2, 10f, 80f,  0.05f) // strong Pareto improvement
            };

            var decision = AutoStop.Evaluate(history, On(minImprovement: 0.01f, window: 2), minInitialValidVariants: 3);
            Assert.False(decision.Stop);
            Assert.NotNull(decision.Improvement);
            Assert.True(decision.Improvement!.Value > 0.05);
            Assert.Contains("2D hypervolume", decision.Message);
        }

        [Fact]
        public void TwoObjective_Hypervolume_Stagnation_Triggers_Stop_Deterministically_On_Replay()
        {
            static ModelRecord Make2Obj(int iter, int varIdx, float dp, float efficiency) => new()
            {
                Iteration = iter,
                Variant = varIdx,
                Fitness = 10f,
                Objectives = new List<ObjectiveValue>
                {
                    new("PressureDrop", dp, OptimizationDirection.Minimize),
                    new("Efficiency", efficiency, OptimizationDirection.Maximize)
                }
            };

            // Initial 3 anchor points establish the front; last 2 points are dominated.
            var history = new List<ModelRecord>
            {
                Make2Obj(1, 1, 100f, 0.80f),
                Make2Obj(1, 2, 90f,  0.75f),
                Make2Obj(1, 3, 110f, 0.85f),
                Make2Obj(2, 1, 105f, 0.78f), // dominated
                Make2Obj(2, 2, 102f, 0.79f)  // dominated
            };

            var cfg = new AutoStopConfig { Mode = "On", MinImprovement = 0.01f, WindowVariants = 2, MinInitialVariants = 3 };
            var first = AutoStop.Evaluate(history, cfg);
            var replay = AutoStop.Evaluate(history, cfg);

            Assert.True(first.Stop);
            Assert.Equal(0.0, first.Improvement!.Value, 8);
            Assert.Equal(first.Stop, replay.Stop);
            Assert.Equal(first.Improvement, replay.Improvement);
            Assert.Equal(first.Message, replay.Message);
        }

        [Fact]
        public void ThreeOrMore_Objectives_Fall_Back_To_Scalar_Fitness_With_Explanatory_Note()
        {
            static ModelRecord Make3Obj(int idx, float fitness) => new()
            {
                Iteration = 1,
                Variant = idx,
                Fitness = fitness,
                Objectives = new List<ObjectiveValue>
                {
                    new("Obj1", 10f, OptimizationDirection.Minimize),
                    new("Obj2", 20f, OptimizationDirection.Minimize),
                    new("Obj3", 30f, OptimizationDirection.Maximize)
                }
            };

            var history = new List<ModelRecord>
            {
                Make3Obj(1, 10f),
                Make3Obj(2, 10f),
                Make3Obj(3, 10f)
            };

            var decision = AutoStop.Evaluate(history, On(window: 2));
            Assert.True(decision.Stop);
            Assert.Equal(0.0, decision.Improvement!.Value, 6);
            Assert.Contains("3 objectives", decision.Message);
            Assert.Contains("2 objectives", decision.Message);
        }
    }

    /// <summary>
    /// AutoStop in the real <see cref="WorkflowController"/> flow, using mocks instead of geometry and solver.
    /// </summary>
    public class AutoStopWorkflowTests : IDisposable
    {
        private readonly string _workingDirectory;

        public AutoStopWorkflowTests()
        {
            _workingDirectory = Path.Combine(Path.GetTempPath(), "autostop_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(_workingDirectory);
        }

        public void Dispose()
        {
            if (Directory.Exists(_workingDirectory)) Directory.Delete(_workingDirectory, recursive: true);
        }

        /// <summary>
        /// Each round returns the same fitness values (= variant number), so nothing ever improves.
        /// Optionally, a jump is injected in one round.
        /// </summary>
        private (SimulationContext Context, WorkflowController Controller) Build(
            int iterations, int variants, AutoStopConfig autoStop, int? jumpInIteration = null)
        {
            var config = new SimulationConfig
            {
                MaxIterations = iterations,
                VariantsPerIteration = variants,
                UseRubberBandScaler = false,
                ChampionVerification = new ChampionVerificationConfig { Mode = "Off" },
                AutoStop = autoStop
            };
            var project = new ProjectConfig
            {
                ProjectName = "Test",
                BaseParameters = new Dictionary<string, float> { { "Length", 100f } },
                MaxDeviations = new Dictionary<string, float> { { "Length", 5f } },
                ParameterBounds = new Dictionary<string, (float Min, float Max)> { { "Length", (30f, 200f) } }
            };
            var context = new SimulationContext(config, project, _workingDirectory);

            var geometry = new Mock<IGeometryGenerator>();
            geometry.Setup(g => g.GenerateAndExport(
                    It.IsAny<int>(), It.IsAny<int>(), It.IsAny<Dictionary<string, float>>(),
                    It.IsAny<string>(), It.IsAny<SimulationConfig>()))
                .Returns((int i, int v, Dictionary<string, float> p, string d, SimulationConfig c)
                    => new GeometryResult { StlPath = $"model_{i}_{v}.stl" });

            var mesher = new Mock<IMeshGenerator>();
            mesher.Setup(m => m.GenerateMesh(It.IsAny<MeshRequest>()))
                .Returns((MeshRequest r) => $"mesh_{r.Iteration}_{r.Variant}.su2");

            var solver = new Mock<ISimulationSolver>();
            solver.SetupGet(s => s.Name).Returns("Solver");

            var optimizer = new Mock<IOptimizationAlgorithm>();
            optimizer.SetupGet(o => o.Name).Returns("Test-Optimizer");
            optimizer.Setup(o => o.GenerateParameters(
                    It.IsAny<SimulationContext>(), It.IsAny<int>(), It.IsAny<int>(), It.IsAny<int>()))
                .Returns((SimulationContext c, int i, int v, int max) => new Dictionary<string, float> { { "Length", 100f + v } });
            optimizer.Setup(o => o.EvaluateAndSelectBest(It.IsAny<List<ModelRecord>>(), It.IsAny<SimulationContext>()))
                .Returns((List<ModelRecord> records, SimulationContext c) =>
                {
                    foreach (var r in records)
                        r.Fitness = r.Variant + (jumpInIteration.HasValue && r.Iteration >= jumpInIteration.Value ? 10f : 0f);
                    return records.OrderByDescending(r => r.Fitness).First();
                });

            var validator = new Mock<IModelValidator>();
            validator.Setup(v => v.ValidateChampion(
                    It.IsAny<List<ModelRecord>>(), It.IsAny<SimulationConfig>(),
                    It.IsAny<Func<Dictionary<string, float>, ModelRecord>>()))
                .Returns((List<ModelRecord> c, SimulationConfig cfg, Func<Dictionary<string, float>, ModelRecord> re)
                    => c.OrderByDescending(r => r.Fitness).First());

            var controller = new WorkflowController(
                geometry.Object, new[] { new SolverStage(mesher.Object, solver.Object) },
                validator.Object, optimizer.Object, context);
            return (context, controller);
        }

        [Fact]
        public void Off_Runs_The_Full_Length()
        {
            var (context, controller) = Build(5, 2, new AutoStopConfig { Mode = "Off" });

            controller.RunOptimization();

            Assert.Equal(10, context.History.Count);
        }

        [Fact]
        public void On_Ends_After_The_First_Iteration_Without_Improvement()
        {
            // Window 2 = one round. After round 1 there is no "before", after round 2 nothing improved.
            var (context, controller) = Build(5, 2, new AutoStopConfig { Mode = "On", MinImprovement = 0.01f, WindowVariants = 2 });

            controller.RunOptimization();

            Assert.Equal(4, context.History.Count);
            Assert.Equal(2, context.History.Max(r => r.Iteration));
        }

        [Fact]
        public void An_Improvement_Keeps_The_Run_Going_Until_It_Stagnates_Again()
        {
            // Window 4 = two rounds, jump from 2 to 12 in round 3.
            // After round 2: no "before" yet. After round 3 and 4: before 2, now 12 -> continue.
            // After round 5: before (rounds 1-3) 12, now 12 -> stop.
            var (context, controller) = Build(8, 2,
                new AutoStopConfig { Mode = "On", MinImprovement = 0.01f, WindowVariants = 4 }, jumpInIteration: 3);

            controller.RunOptimization();

            Assert.Equal(5, context.History.Max(r => r.Iteration));
        }

        [Fact]
        public void The_Upper_Limit_Still_Applies()
        {
            // Window larger than the whole run: automatic stop never triggers, MaxIterations limits.
            var (context, controller) = Build(3, 2, new AutoStopConfig { Mode = "On", WindowVariants = 50 });

            controller.RunOptimization();

            Assert.Equal(6, context.History.Count);
        }

        [Fact]
        public void Invalid_Settings_Abort_Before_The_First_Variant()
        {
            var (context, controller) = Build(3, 2, new AutoStopConfig { Mode = "Maybe" });

            Assert.Throws<InvalidOperationException>(() => controller.RunOptimization());
            Assert.Empty(context.History);
        }
    }
}
