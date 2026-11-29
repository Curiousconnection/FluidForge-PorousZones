using System;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Kernels.PicoGk.InternalFlow
{
    /// <summary>Publishes the 1D channel Reynolds numbers of a vascular network as geometry metrics.</summary>
    public static class ChannelReynoldsGeometryMetrics
    {
        /// <summary>Adds the <see cref="ChannelReynoldsMetrics"/> to <paramref name="result"/>.</summary>
        public static void AddChannelReynolds(this GeometryResult result, VascularChannelReynolds reynolds)
        {
            ArgumentNullException.ThrowIfNull(result);
            result.AddMetric(ChannelReynoldsMetrics.MinKey, reynolds.Min);
            result.AddMetric(ChannelReynoldsMetrics.MaxKey, reynolds.Max);
            result.AddMetric(ChannelReynoldsMetrics.FlowParameterKey, reynolds.FlowParameterM);
        }
    }
}
