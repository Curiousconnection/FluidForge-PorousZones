using System;
using System.Collections.Generic;
using FluidForge.Core;
using FluidForge.Kernels.Vascular;

namespace FluidForge.Projects.MyVascularProject
{
    /// <summary>
    /// Pre-CFD hard constraints of <c>MyVascularProject</c>: every kernel hard gate
    /// (<see cref="VascularQualityEvaluator.HardGateNames"/>) as a normalized margin &gt;= 0, so infeasible designs skip
    /// meshing and CFD and the optimizer still sees a continuous constraint value. A missing gate metric counts as violated.
    /// </summary>
    public sealed class MyVascularProjectGeometryConstraints : IGeometryConstraintEvaluator
    {
        /// <inheritdoc />
        public IReadOnlyList<ConstraintEvaluation> EvaluateGeometryConstraints(ModelRecord record, ProjectConfig project)
        {
            ArgumentNullException.ThrowIfNull(record);
            var constraints = new List<ConstraintEvaluation>(VascularQualityEvaluator.HardGateNames.Count);
            foreach (string gate in VascularQualityEvaluator.HardGateNames)
            {
                string name = MyVascularProjectGeometryGenerator.GateMetricName(gate);
                float margin = record.PassiveParameters.TryGetValue(name, out float v) ? v : float.NaN;
                constraints.Add(ConstraintEvaluation.AtLeast(name, margin, 0f, isPreSolve: true));
            }
            return constraints;
        }
    }
}
