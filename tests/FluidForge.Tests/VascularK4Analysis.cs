using System;
using System.Collections.Generic;
using System.Linq;

namespace FluidForge.Tests
{
    /// <summary>K4 sweep metric of the vascular plan (jumps and spikes of a 41-point parameter sweep).</summary>
    internal static class VascularK4Analysis
    {
        internal const int K4SweepPoints = 41;
        internal const double K4JumpThreshold = 0.15, K4MaxMeanJump = 0.20;
        internal const int K4MaxJumps = 10, K4SpikeWindow = 2;

        internal sealed record K4Point(int Step, float Value, bool Feasible, float PressureDropPa, float Cv, string Signature, string WorstGate);

        internal sealed record K4SweepResult(string Domain, string Anchor, string Axis, int Points, int FeasibleCount, int FeasibilityFlips,
            int Jumps, double MeanJumpPct, double MaxJumpPct, int Spikes, int TopologyJumps, bool Ordinal, int States, bool Pass);

        private static double RelStep(float a, float b) => Math.Abs(a - b) / Math.Max(1e-6, Math.Min(a, b));

        internal static K4SweepResult AnalyzeK4(string domain, string anchor, string axis, IReadOnlyList<K4Point> p, out bool[] isJump, out bool[] isSpike)
        {
            int n = p.Count;
            isJump = new bool[n]; isSpike = new bool[n];
            bool Ok(int k) => p[k].Feasible && float.IsFinite(p[k].PressureDropPa) && p[k].PressureDropPa > 0f;
            int feas = 0, flips = 0, topo = 0, validPairs = 0, identical = 0, changes = 0;
            var steps = new List<double>();
            for (int k = 0; k < n; k++)
            {
                if (p[k].Feasible) feas++;
                if (k == 0) continue;
                if (p[k].Feasible != p[k - 1].Feasible) flips++;
                if (!string.Equals(p[k].Signature, p[k - 1].Signature, StringComparison.Ordinal)) topo++;
                if (!Ok(k) || !Ok(k - 1)) continue;
                validPairs++;
                if (p[k].PressureDropPa == p[k - 1].PressureDropPa) identical++; else changes++;
                double rel = RelStep(p[k].PressureDropPa, p[k - 1].PressureDropPa);
                if (rel > K4JumpThreshold) { isJump[k] = true; steps.Add(100.0 * rel); }
            }
            // Spike = jump AND return: within 2 grid points a jump of > 15 % in the opposite direction brings the value back to
            // within 15 % of the pre-jump level (a step that merely stays within 15 % of the old level is not a return).
            int spikes = 0;
            for (int k = 1; k < n; k++)
            {
                if (!isJump[k]) continue;
                float before = p[k - 1].PressureDropPa, peak = p[k].PressureDropPa;
                for (int m = 1; m <= K4SpikeWindow && k + m < n; m++)
                {
                    if (!Ok(k + m)) continue;
                    float after = p[k + m].PressureDropPa;
                    bool reverse = Math.Sign(after - peak) == -Math.Sign(peak - before) && RelStep(after, peak) > K4JumpThreshold;
                    if (reverse && RelStep(after, before) <= K4JumpThreshold) { isSpike[k] = true; spikes++; break; }
                }
            }
            bool ordinal = validPairs >= 10 && identical >= 0.6 * validPairs;
            int states = 1 + changes;
            double mean = steps.Count > 0 ? steps.Average() : 0.0, max = steps.Count > 0 ? steps.Max() : 0.0;
            bool pass = ordinal
                ? spikes == 0 && steps.Count <= Math.Max(0, states - 1)
                : spikes == 0 && steps.Count <= K4MaxJumps && mean <= 100.0 * K4MaxMeanJump;
            return new K4SweepResult(domain, anchor, axis, n, feas, flips, steps.Count, Math.Round(mean, 2), Math.Round(max, 2), spikes, topo, ordinal, states, pass);
        }
    }
}
