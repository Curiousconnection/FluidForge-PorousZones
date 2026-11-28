using System.Linq;
using Xunit;

namespace FluidForge.Tests
{
    /// <summary>Unit test of the K4 sweep metric (plan section 7, definition of 28.11.2026) on synthetic 41-point responses.</summary>
    public sealed class VascularK4MetricTests
    {
        private static VascularAtlasRunner.K4Point[] Series(System.Func<int, float> dp, System.Func<int, bool>? feasible = null) =>
            Enumerable.Range(0, 41).Select(k => new VascularAtlasRunner.K4Point(k, k / 40f, feasible?.Invoke(k) ?? true, dp(k), 0.3f, "s", "")).ToArray();

        [Fact]
        public void Smooth_Response_Has_No_Jumps()
        {
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => 1000f + 10f * k), out _, out _);
            Assert.Equal(0, r.Jumps);
            Assert.True(r.Pass);
            Assert.False(r.Ordinal);
        }

        [Fact]
        public void Step_Counts_As_Jump_And_Height_Is_Relative_To_The_Smaller_Value()
        {
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k < 20 ? 1000f + k : 1200f + k), out var jump, out _);
            Assert.Equal(1, r.Jumps);
            Assert.True(jump[20]);
            Assert.InRange(r.MeanJumpPct, 19.0, 20.0);   // (1220-1019)/1019 = 19.7 %
            Assert.True(r.Pass);
            var big = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k < 20 ? 1000f : 1300f + k), out _, out _);
            Assert.False(big.Pass);                        // mean jump height > 20 %
        }

        [Fact]
        public void Spike_Is_A_Jump_That_Returns_Within_Two_Grid_Points()
        {
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k is 10 or 11 ? 1500f : 1000f + k), out _, out var spike);
            Assert.Equal(1, r.Spikes);
            Assert.True(spike[10]);
            Assert.False(r.Pass);
            var wide = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k is >= 10 and <= 12 ? 1100f : 1000f), out _, out _);
            Assert.Equal(0, wide.Jumps);                  // 10 % steps are no jumps at all
        }

        [Fact]
        public void Step_Just_Above_The_Threshold_Is_No_Spike()
        {
            // Measured on the Stator sweep: 1019 -> 1183 (+16 %) -> 1171 -> 1188 stays on the new level (a topology step).
            float[] v = { 1019f, 1019f, 1183f, 1171f, 1188f };
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k < 10 ? 1019f : v[System.Math.Min(4, k - 8)]), out var jump, out var spike);
            Assert.Equal(1, r.Jumps);
            Assert.Equal(0, r.Spikes);
            Assert.DoesNotContain(true, spike);
        }

        [Fact]
        public void Piecewise_Constant_Response_Is_Ordinal_And_Passes_With_One_Jump_Per_State_Change()
        {
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => 1000f + 180f * (k / 8)), out _, out _);
            Assert.True(r.Ordinal);
            Assert.Equal(6, r.States);
            Assert.True(r.Jumps <= r.States - 1);
            Assert.True(r.Pass);
        }

        [Fact]
        public void Infeasible_Points_Are_Not_Compared()
        {
            var r = VascularAtlasRunner.AnalyzeK4("T", "Base", "a", Series(k => k == 15 ? 5000f : 1000f, k => k != 15), out _, out _);
            Assert.Equal(0, r.Jumps);
            Assert.Equal(2, r.FeasibilityFlips);
        }
    }
}
