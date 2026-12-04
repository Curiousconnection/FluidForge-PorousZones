using System;

namespace FluidForge.Solvers.OpenFoam
{
    /// <summary>
    /// Porous resistance zone (Darcy-Forchheimer) inside the fluid domain of an OpenFOAM case, for example a honeycomb
    /// heat exchanger, a filter mat or a screen (<see cref="OpenFoamOptions.PorousZones"/>).
    /// After meshing, <c>topoSet</c> collects every cell whose centre lies inside the zone into a <c>cellZone</c>, and an
    /// <c>explicitPorositySource</c> in <c>constant/fvOptions</c> adds the momentum sink
    /// <c>S = -(mu * d + rho * |U| * f / 2) * U</c> (superficial velocity) to that zone.
    /// </summary>
    /// <remarks>
    /// Coordinates are in millimetres in the unscaled coordinate frame of the generated geometry (the frame of the fluid
    /// STL before conversion to metres). The zone is fixed in space: the geometry generator has to place the porous body
    /// at this position. Fork extension, see <c>README_FORK.md</c>.
    /// </remarks>
    public sealed class PorousZoneOptions
    {
        /// <summary>Supported zone shape (currently only <c>"Cylinder"</c>).</summary>
        public const string CylinderShape = "Cylinder";

        /// <summary>
        /// Name of the zone; becomes the OpenFOAM <c>cellZone</c> and the fvOptions entry (letters, digits and
        /// underscores, starting with a letter).
        /// </summary>
        public string Name { get; set; } = "";

        /// <summary>Zone shape. Only <c>"Cylinder"</c> is implemented (<c>topoSet cylinderToCell</c>).</summary>
        public string Shape { get; set; } = CylinderShape;

        /// <summary>Centre of the first end face of the cylinder axis, <c>[x, y, z]</c> in mm.</summary>
        public float[] Point1Mm { get; set; } = Array.Empty<float>();

        /// <summary>Centre of the second end face of the cylinder axis, <c>[x, y, z]</c> in mm.</summary>
        public float[] Point2Mm { get; set; } = Array.Empty<float>();

        /// <summary>Cylinder radius in mm.</summary>
        public float RadiusMm { get; set; } = 0f;

        /// <summary>Darcy coefficient <c>d</c> along the cylinder axis in 1/m² (viscous, linear in velocity).</summary>
        public float DarcyAxial { get; set; } = 0f;

        /// <summary>
        /// Darcy coefficient <c>d</c> across the axis in 1/m². <c>0</c> = 1000 x <see cref="DarcyAxial"/>
        /// (straight channels without cross flow, e.g. a honeycomb). Set it equal to <see cref="DarcyAxial"/> for an
        /// isotropic medium.
        /// </summary>
        public float DarcyTransverse { get; set; } = 0f;

        /// <summary>Forchheimer coefficient <c>f</c> along the cylinder axis in 1/m (inertial, quadratic in velocity).</summary>
        public float ForchheimerAxial { get; set; } = 0f;

        /// <summary>
        /// Forchheimer coefficient <c>f</c> across the axis in 1/m. <c>0</c> = 1000 x <see cref="ForchheimerAxial"/>.
        /// </summary>
        public float ForchheimerTransverse { get; set; } = 0f;

        /// <summary>Creates a deep copy.</summary>
        public PorousZoneOptions Clone()
        {
            var copy = (PorousZoneOptions)MemberwiseClone();
            copy.Point1Mm = Point1Mm != null ? (float[])Point1Mm.Clone() : Array.Empty<float>();
            copy.Point2Mm = Point2Mm != null ? (float[])Point2Mm.Clone() : Array.Empty<float>();
            return copy;
        }
    }
}
