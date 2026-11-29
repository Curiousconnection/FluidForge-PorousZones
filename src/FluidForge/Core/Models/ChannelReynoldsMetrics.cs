namespace FluidForge.Core
{
    /// <summary>
    /// Metric keys of the per-channel Reynolds numbers of a 1D network calculation. Geometry generators publish them for the
    /// fluid and flow rate of the 1D calculation; the CFD mesher converts them to the fluid and flow rate of the CFD case.
    /// </summary>
    public static class ChannelReynoldsMetrics
    {
        /// <summary>Smallest length-averaged Reynolds number of all channels.</summary>
        public const string MinKey = "ChannelReynoldsMin";

        /// <summary>Largest length-averaged Reynolds number of all channels.</summary>
        public const string MaxKey = "ChannelReynoldsMax";

        /// <summary>
        /// <c>density * total volume flow / dynamic viscosity</c> (meters) the published Reynolds numbers were calculated with.
        /// Every channel Reynolds number is proportional to it as long as the flow split stays the same.
        /// </summary>
        public const string FlowParameterKey = "ChannelReynoldsFlowParameterM";
    }
}
