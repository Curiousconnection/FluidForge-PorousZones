using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Minimal 3D geodesic clearance-field contract used by topology synthesizers.
    /// </summary>
    public interface IVascularGeodesicField
    {
        float CellSizeMm { get; }
        IReadOnlyList<Vector3> FindPath(Vector3 start, Vector3 end, float requiredClearanceMm, float overpassBias = 0f);
        GeodesicDistanceField ComputeDistanceField(IReadOnlyList<Vector3> sources, float requiredClearanceMm, float overpassBias = 0f);
        Vector3 ProjectToClearSpace(Vector3 pos, float requiredClearanceMm);
        bool HasClearLineOfSight(Vector3 a, Vector3 b, float requiredClearanceMm);
    }

    /// <summary>
    /// Pluggable 3D vascular topology synthesizer (supports tree-based and cyclic network generators).
    /// </summary>
    public interface IVascularTopologySynthesizer
    {
        VascularTopologyGraph Synthesize(
            VascularProblemSpec problem,
            VascularSynthesisOptions options,
            IVascularGeodesicField geodesicField);
    }
}
