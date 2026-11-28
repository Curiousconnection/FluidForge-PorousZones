using System;
using System.Collections.Generic;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.PlateSpreader1to16
{
    /// <summary>
    /// Pre-CFD hard constraints of <c>PlateSpreader1to16</c>: every kernel hard gate
    /// (<see cref="VascularQualityEvaluator.HardGateNames"/>) as a normalized margin &gt;= 0, so infeasible designs skip
    /// meshing and CFD and the optimizer still sees a continuous constraint value. A missing gate metric counts as violated.
    /// </summary>
    public sealed class PlateSpreader1to16GeometryConstraints : IGeometryConstraintEvaluator
    {
        /// <inheritdoc />
        public IReadOnlyList<ConstraintEvaluation> EvaluateGeometryConstraints(ModelRecord record, ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(record);
            var constraints = new List<ConstraintEvaluation>(VascularQualityEvaluator.HardGateNames.Count);
            foreach (string gate in VascularQualityEvaluator.HardGateNames)
            {
                string name = PlateSpreader1to16GeometryGenerator.GateMetricName(gate);
                float margin = record.PassiveParameters.TryGetValue(name, out float v) ? v : float.NaN;
                constraints.Add(ConstraintEvaluation.AtLeast(name, margin, 0f, isPreSolve: true));
            }
            return constraints;
        }
    }
}
