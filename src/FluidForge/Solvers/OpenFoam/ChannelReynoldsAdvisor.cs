using System;
using System.Collections.Generic;
using System.Globalization;
using FluidForge.Core;

namespace FluidForge.Solvers.OpenFoam
{
    /// <summary>Channel Reynolds numbers converted to the fluid and flow rate of the CFD case.</summary>
    /// <param name="Min">Smallest channel Reynolds number.</param>
    /// <param name="Max">Largest channel Reynolds number.</param>
    /// <param name="FlowParameterM"><c>density * volume flow / viscosity</c> of the CFD case in meters.</param>
    /// <param name="FlowRatio">Flow parameter of the CFD case divided by that of the 1D calculation.</param>
    public readonly record struct ChannelReynoldsRange(float Min, float Max, float FlowParameterM, float FlowRatio);

    /// <summary>
    /// Checks whether turbulence model and wall treatment fit the Reynolds numbers of the individual channels.
    /// Advisory only: never aborts a run.
    /// </summary>
    public static class ChannelReynoldsAdvisor
    {
        /// <summary>Below this channel Reynolds number the flow may be laminar or transitional.</summary>
        public const float MinTurbulentReynolds = 4000f;

        /// <summary>Below this channel Reynolds number a wall-function cell is large compared to the channel radius.</summary>
        public const float MinWallFunctionReynolds = 10000f;

        /// <summary>Relative deviation of the flow parameter above which 1D calculation and CFD case count as inconsistent.</summary>
        public const float FlowParameterTolerance = 0.05f;

        /// <summary>
        /// Reads the 1D Reynolds numbers from <paramref name="geometryMetrics"/> and scales them to the CFD case.
        /// Returns <c>null</c> when the project publishes none or the case is incomplete.
        /// </summary>
        public static ChannelReynoldsRange? Resolve(
            IReadOnlyDictionary<string, float>? geometryMetrics, OpenFoamOptions options, float volumeFlowM3s)
        {
            ArgumentNullException.ThrowIfNull(options);
            if (geometryMetrics == null
                || !TryPositive(geometryMetrics, ChannelReynoldsMetrics.MaxKey, out float max)
                || !TryPositive(geometryMetrics, ChannelReynoldsMetrics.FlowParameterKey, out float flow1D)
                || !geometryMetrics.TryGetValue(ChannelReynoldsMetrics.MinKey, out float min)
                || !float.IsFinite(min) || min < 0f)
                return null;

            float flowCase = options.DynamicViscosity > 0f ? options.Density * volumeFlowM3s / options.DynamicViscosity : 0f;
            if (!float.IsFinite(flowCase) || flowCase <= 0f) return null;

            float ratio = flowCase / flow1D;
            return new ChannelReynoldsRange(min * ratio, max * ratio, flowCase, ratio);
        }

        /// <summary>Warnings for <paramref name="range"/>; empty when the settings fit.</summary>
        public static IReadOnlyList<string> Check(ChannelReynoldsRange range, OpenFoamOptions options)
        {
            ArgumentNullException.ThrowIfNull(options);
            var warnings = new List<string>();
            string min = range.Min.ToString("0", CultureInfo.InvariantCulture);
            string model = (options.TurbulenceModel ?? "kOmegaSST").Trim();
            bool turbulent = !model.Equals("laminar", StringComparison.OrdinalIgnoreCase);

            if (turbulent && range.Min < MinTurbulentReynolds)
                warnings.Add(
                    $"Smallest channel Reynolds number is {min} (< 4000): the flow there may be laminar or transitional, but "
                    + $"turbulence model {model} treats it as fully turbulent. The pressure losses of these channels are not validated.");

            if (turbulent && options.TargetYPlus >= OpenFoamCaseGenerator.WallFunctionYPlus && range.Min < MinWallFunctionReynolds)
                warnings.Add(
                    $"Smallest channel Reynolds number is {min} (< 10000): with wall functions (TargetYPlus "
                    + $"{options.TargetYPlus.ToString("0.#", CultureInfo.InvariantCulture)}) the first cell is large compared to the channel radius.");

            if (MathF.Abs(range.FlowRatio - 1f) > FlowParameterTolerance)
                warnings.Add(
                    $"The 1D network calculation uses another fluid or flow rate than solvers/openfoam.json (density * flow / viscosity "
                    + $"differs by a factor of {range.FlowRatio.ToString("0.###", CultureInfo.InvariantCulture)}). Reynolds numbers are converted, "
                    + "but pre-balancing and the predicted pressure drop do not match the CFD case.");

            return warnings;
        }

        private static bool TryPositive(IReadOnlyDictionary<string, float> metrics, string key, out float value)
            => metrics.TryGetValue(key, out value) && float.IsFinite(value) && value > 0f;
    }
}
