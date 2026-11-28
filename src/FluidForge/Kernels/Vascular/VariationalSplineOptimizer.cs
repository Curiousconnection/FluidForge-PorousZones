using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Variational 3D elastic cubic B-spline optimizer using deterministic L-BFGS (m = 7)
    /// and a 3-stage Augmented Lagrangian Method (ALM) over a single differentiable energy.
    /// </summary>
    public static partial class VariationalSplineOptimizer
    {
        private const int LbfgsHistory = 7, ChunkSize = 4;
        /// <summary>Constraint quadrature spacing: coarse (4.5 mm) samples let curves tunnel between them past the evaluator's gates.</summary>
        private const double QuadSpacingMm = 1.5;
        private const double DegToRad = Math.PI / 180.0;
        private const double FdEps = 1e-3, SdfBufferMm = 0.65, SepBufferMm = 0.90;

        public static VascularTopologyGraph Optimize(VascularTopologyGraph initialGraph, VascularProblemSpec problem, VascularSynthesisOptions? options = null)
        {
            ArgumentNullException.ThrowIfNull(initialGraph); ArgumentNullException.ThrowIfNull(problem);
            options ??= VascularSynthesisOptions.Default; if (initialGraph.Edges.Count == 0) return initialGraph;
            var opt = SplineOptimizationProblem.Build(initialGraph, problem, options); double[] z = (double[])opt.InitialZ.Clone();
            // L-BFGS with feasibility filter; between rounds the ALM multipliers and the lagged coefficients (arc-length radii,
            // obstacle culling) are refreshed so the optimizer constrains exactly what the evaluator measures; short polish.
            RunLbfgs(opt, z, 28); opt.RefreshRadiiFromArcLength(z);
            if (opt.UpdateMultipliers(z, 5.0, true, false))
            {
                RunLbfgs(opt, z, 28); opt.RefreshRadiiFromArcLength(z);
                if (opt.UpdateMultipliers(z, 4.0, true, true)) { RunLbfgs(opt, z, 30); opt.RefreshRadiiFromArcLength(z); }
            }
            RunLbfgs(opt, z, 12);
            return opt.BuildFinalGraph(z);
        }
        public static (double Energy, double[] Gradient, double[] InitialZ) CreateAndEvaluateForTest(VascularTopologyGraph initialGraph, VascularProblemSpec problem, VascularSynthesisOptions? options = null)
        {
            var opt = SplineOptimizationProblem.Build(initialGraph, problem, options ?? VascularSynthesisOptions.Default);
            double[] z = (double[])opt.InitialZ.Clone(); var grad = new double[opt.DofCount]; return (opt.Evaluate(z, grad), grad, z);
        }
        public static double EvaluateObjectiveAndGradientForTest(VascularTopologyGraph initialGraph, VascularProblemSpec problem, VascularSynthesisOptions options, double[] z, double[] gradOut)
            => SplineOptimizationProblem.Build(initialGraph, problem, options).Evaluate(z, gradOut);

        private static void RunLbfgs(SplineOptimizationProblem opt, double[] z, int maxIter)
        {
            int n = z.Length; if (n == 0 || maxIter <= 0) return;
            var g = new double[n]; var gN = new double[n]; var zN = new double[n]; var p = new double[n]; var q = new double[n];
            var sH = new double[LbfgsHistory][]; var yH = new double[LbfgsHistory][]; var rhoH = new double[LbfgsHistory]; var alpH = new double[LbfgsHistory];
            for (int i = 0; i < LbfgsHistory; i++) { sH[i] = new double[n]; yH[i] = new double[n]; }
            int hCnt = 0, hHead = 0; double f = opt.Evaluate(z, g), viol = opt.LastViolation;
            for (int iter = 0; iter < maxIter; iter++)
            {
                double gInf = 0.0; for (int i = 0; i < n; i++) gInf = Math.Max(gInf, Math.Abs(g[i])); if (gInf < 1e-3) break;
                Array.Copy(g, q, n);
                for (int k = hCnt - 1; k >= 0; k--) { int idx = (hHead - hCnt + k + LbfgsHistory) % LbfgsHistory; alpH[k] = rhoH[idx] * Dot(sH[idx], q); Axpy(q, -alpH[k], yH[idx]); }
                double gam = 1.0; if (hCnt > 0) { int last = (hHead - 1 + LbfgsHistory) % LbfgsHistory; double yy = Dot(yH[last], yH[last]); if (yy > 1e-18) gam = Math.Clamp(Dot(sH[last], yH[last]) / yy, 1e-6, 1e4); }
                for (int i = 0; i < n; i++) p[i] = gam * q[i];
                for (int k = 0; k < hCnt; k++) { int idx = (hHead - hCnt + k + LbfgsHistory) % LbfgsHistory; Axpy(p, alpH[k] - rhoH[idx] * Dot(yH[idx], p), sH[idx]); }
                for (int i = 0; i < n; i++) p[i] = -p[i];
                double dg = Dot(p, g); if (!double.IsFinite(dg) || dg >= -1e-14) { hCnt = 0; for (int i = 0; i < n; i++) p[i] = -g[i]; dg = Dot(p, g); if (dg >= -1e-14) break; }
                double step = opt.ComputeSafeStep(p, hCnt == 0), fN = f; bool ok = false;
                for (int ls = 0; ls < 10; ls++) { for (int i = 0; i < n; i++) zN[i] = z[i] + step * p[i]; fN = opt.Evaluate(zN, gN); if (double.IsFinite(fN) && fN <= f + 1e-4 * step * dg && opt.LastViolation <= viol + 1e-4) { ok = true; break; } step *= 0.5; }
                if (!ok) { if (hCnt > 0) { hCnt = 0; continue; } break; }
                double sy = 0.0, ss = 0.0, yy2 = 0.0; double[] sc = sH[hHead], yc = yH[hHead];
                for (int i = 0; i < n; i++) { double si = zN[i] - z[i], yi = gN[i] - g[i]; sc[i] = si; yc[i] = yi; sy += si * yi; ss += si * si; yy2 += yi * yi; }
                Array.Copy(zN, z, n); Array.Copy(gN, g, n); f = fN; viol = opt.LastViolation;
                if (sy > 1e-12 * Math.Sqrt(ss * yy2)) { rhoH[hHead] = 1.0 / sy; hHead = (hHead + 1) % LbfgsHistory; if (hCnt < LbfgsHistory) hCnt++; }
                if (ss < 1e-12) break;
            }
        }

        private static double Dot(double[] a, double[] b) { double s = 0.0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }
        private static void Axpy(double[] y, double a, double[] x) { for (int i = 0; i < y.Length; i++) y[i] += a * x[i]; }
        private static double AlmPen(double v, double rho, double lam, double c3, out double dEdv) { double r3 = c3 * rho; dEdv = rho * v + lam + r3 * v * v; return 0.5 * rho * v * v + lam * v + (1.0 / 3.0) * r3 * v * v * v; }

        public sealed class SplineOptimizationProblem
        {
            private readonly VascularTopologyGraph _graph; private readonly VascularProblemSpec _problem;
            private readonly VascularSynthesisOptions _options; private readonly VascularHardLimits _limits;
            private readonly int[] _posOff, _tanOff; private readonly int _obsCount;
            private readonly Vec3d[] _fixPos, _fixTan, _nodeX, _nodeT, _gNodeX, _gNodeT, _edgeMin, _edgeMax;
            private readonly double[] _nodeDNorm, _lamKeep, _rhoKeep, _lamObs, _rhoObs, _lamCurv, _rhoCurv, _lamCurvH, _rhoCurvH;
            private readonly EdgeData[] _edges; private readonly JunctionData[] _junctions;
            private readonly Dictionary<long, double> _sepPairRho = new(64), _sepSegLam = new(128);
            private readonly HashSet<long> _sepPairHit = new(32); private double _rhoSepBase = 78.0;
            private readonly Vec3d[][] _ctrl, _gCtrl, _pos, _vel, _acc, _tan, _gPos, _gVel, _gAcc, _chMin, _chMax;
            private readonly double[][] _speed, _arcQ; private readonly double[] _arcLen; private bool _refreshArcs;
            private readonly Vec3d[] _eDir, _gEDir; private readonly double[] _eDirN; private readonly float[] _nodeR; private readonly ulong[] _obsMask;
            public int DofCount { get; } public double[] InitialZ { get; }
            /// <summary>Sum of hard-limit violations (buffers excluded) measured by the last <see cref="Evaluate"/> call; drives the feasibility filter.</summary>
            public double LastViolation { get; private set; }
            private double _viol;
            private readonly double[] _boreLen;
            private SplineOptimizationProblem(VascularTopologyGraph graph, VascularProblemSpec problem, VascularSynthesisOptions options, int dofCount, double[] initialZ, int[] posOff, int[] tanOff, Vec3d[] fixPos, Vec3d[] fixTan, EdgeData[] edges, JunctionData[] junctions, int totalSamples, double[] boreLen)
            {
                _graph = graph; _boreLen = boreLen; _problem = problem; _options = options; _limits = problem.Limits ?? VascularHardLimits.Default;
                DofCount = dofCount; InitialZ = initialZ; _posOff = posOff; _tanOff = tanOff; _fixPos = fixPos; _fixTan = fixTan;
                _edges = edges; _junctions = junctions; _obsCount = problem.Obstacles?.Count ?? 0; int totalH = totalSamples + edges.Length;
                _eDir = new Vec3d[edges.Length]; _gEDir = new Vec3d[edges.Length]; _eDirN = new double[edges.Length]; _nodeR = VascularQualityEvaluator.NodeRadii(graph);
                _obsMask = new ulong[edges.Length]; for (int e = 0; e < edges.Length; e++) _obsMask[e] = edges[e].ObsMask;
                _lamKeep = new double[totalSamples]; _rhoKeep = new double[totalSamples]; _lamObs = new double[totalSamples * Math.Max(1, _obsCount)];
                _rhoObs = new double[totalSamples * Math.Max(1, _obsCount)]; _lamCurv = new double[totalSamples]; _rhoCurv = new double[totalSamples]; _lamCurvH = new double[totalH]; _rhoCurvH = new double[totalH];
                Array.Fill(_rhoKeep, 72.0); Array.Fill(_rhoObs, 55.0); Array.Fill(_rhoCurv, 180.0); Array.Fill(_rhoCurvH, 180.0);
                int nc = graph.Nodes.Count, ec = edges.Length;
                _nodeX = new Vec3d[nc]; _nodeT = new Vec3d[nc]; _nodeDNorm = new double[nc]; _gNodeX = new Vec3d[nc]; _gNodeT = new Vec3d[nc];
                _edgeMin = new Vec3d[ec]; _edgeMax = new Vec3d[ec]; _ctrl = new Vec3d[ec][]; _gCtrl = new Vec3d[ec][]; _pos = new Vec3d[ec][];
                _vel = new Vec3d[ec][]; _acc = new Vec3d[ec][]; _tan = new Vec3d[ec][]; _speed = new double[ec][]; _arcQ = new double[ec][]; _arcLen = new double[ec];
                _gPos = new Vec3d[ec][]; _gVel = new Vec3d[ec][]; _gAcc = new Vec3d[ec][]; _chMin = new Vec3d[ec][]; _chMax = new Vec3d[ec][];
                for (int e = 0; e < ec; e++)
                {
                    int nC = edges[e].NCtrl, m = edges[e].M, nCh = (m + ChunkSize - 1) / ChunkSize;
                    _ctrl[e] = new Vec3d[nC]; _gCtrl[e] = new Vec3d[nC]; _pos[e] = new Vec3d[m]; _vel[e] = new Vec3d[m]; _acc[e] = new Vec3d[m];
                    _tan[e] = new Vec3d[m]; _speed[e] = new double[m]; _arcQ[e] = new double[m]; _gPos[e] = new Vec3d[m]; _gVel[e] = new Vec3d[m]; _gAcc[e] = new Vec3d[m];
                    _chMin[e] = new Vec3d[nCh]; _chMax[e] = new Vec3d[nCh];
                }
            }

            public static SplineOptimizationProblem Build(VascularTopologyGraph graph, VascularProblemSpec problem, VascularSynthesisOptions options)
            {
                VascularHardLimits limits = problem.Limits ?? VascularHardLimits.Default;
                int nc = graph.Nodes.Count, ec = graph.Edges.Count;
                var posOff = new int[nc]; var tanOff = new int[nc]; var fixPos = new Vec3d[nc]; var fixTan = new Vec3d[nc];
                var zInit = new List<double>(nc * 6 + ec * 20);
                var juncInTan = new Vec3d?[nc];
                for (int e = 0; e < ec; e++)
                {
                    VascularGraphEdge ge = graph.Edges[e]; if (graph.Nodes[ge.EndNodeId].Kind != VascularNodeKind.Junction) continue;
                    double rN = Math.Max(0.5, 0.5 * (ge.StartRadiusMm + ge.EndRadiusMm)); juncInTan[ge.EndNodeId] = PolylineEndDirection(ge.Points, false, Math.Max(4.0, 2.0 * rN));
                }
                for (int i = 0; i < nc; i++)
                {
                    VascularGraphNode node = graph.Nodes[i]; fixPos[i] = Vec3d.From(node.Position); fixTan[i] = (juncInTan[i] ?? Vec3d.From(node.Tangent)).NormalizedOr(Vec3d.From(node.Tangent).NormalizedOr(new Vec3d(1, 0, 0)));
                    if (node.Kind == VascularNodeKind.Junction) { posOff[i] = zInit.Count; zInit.Add(fixPos[i].X); zInit.Add(fixPos[i].Y); zInit.Add(fixPos[i].Z); tanOff[i] = zInit.Count; zInit.Add(fixTan[i].X); zInit.Add(fixTan[i].Y); zInit.Add(fixTan[i].Z); }
                    else { posOff[i] = -1; tanOff[i] = -1; }
                }
                double[] boreLen = ComputePortBores(graph, problem);
                for (int i = 0; i < nc; i++) if (boreLen[i] > 0.0) fixPos[i] = fixPos[i] + boreLen[i] * fixTan[i];
                var edges = new EdgeData[ec]; var t0 = new double[10]; var t1 = new double[10]; var t2 = new double[10]; int sampleOff = 0;
                for (int e = 0; e < ec; e++)
                {
                    VascularGraphEdge ge = graph.Edges[e]; VascularGraphNode uN = graph.Nodes[ge.StartNodeId], vN = graph.Nodes[ge.EndNodeId];
                    double boreS = boreLen[ge.StartNodeId], boreE = boreLen[ge.EndNodeId];
                    double lInit = Math.Max(1.0, ComputePolylineLength(ge.Points) - boreS - boreE), rNom = Math.Max(0.5, 0.5 * (ge.StartRadiusMm + ge.EndRadiusMm)), wallNom = problem.EvaluateWallThickness((float)rNom);
                    bool hasIn = uN.Kind == VascularNodeKind.Inlet && uN.PortIndex >= 0 && uN.PortIndex < problem.Inlets.Count;
                    bool hasOut = vN.Kind == VascularNodeKind.Outlet && vN.PortIndex >= 0 && vN.PortIndex < problem.Outlets.Count;
                    double inLead = hasIn ? problem.Inlets[uN.PortIndex].StraightLeadInMm : 0.0, outLead = hasOut ? problem.Outlets[vN.PortIndex].StraightLeadInMm : 0.0;
                    Vector3 inTan = hasIn ? Vector3.Normalize(problem.Inlets[uN.PortIndex].InwardTangent) : Vector3.UnitX;
                    Vector3 outTan = hasOut ? Vector3.Normalize(problem.Outlets[vN.PortIndex].InwardTangent) : Vector3.UnitZ;
                    VascularPortOpening inOpen = hasIn ? VascularPortOpening.Create(problem.Inlets[uN.PortIndex], problem.KeepIn) : default;
                    VascularPortOpening outOpen = hasOut ? VascularPortOpening.Create(problem.Outlets[vN.PortIndex], problem.KeepIn) : default;

                    double hBase = Math.Min(0.25 * lInit, Math.Max(1.5, 0.5 * rNom));
                    double h0Min = inLead > 0.0 ? Math.Min(0.35 * lInit, Math.Max(hBase, 0.5 * inLead)) : hBase, h1Min = outLead > 0.0 ? Math.Min(0.35 * lInit, Math.Max(hBase, 0.5 * outLead)) : hBase;
                    if (h0Min + h1Min > 0.60 * lInit) { double sc = 0.60 * lInit / (h0Min + h1Min); h0Min *= sc; h1Min *= sc; }
                    double h0Max = Math.Max(h0Min + 1.0, 0.42 * lInit), h1Max = Math.Max(h1Min + 1.0, 0.42 * lInit);
                    int kFree = Math.Clamp((int)(lInit / 25.0) + 1, 2, 5), nCtrl = kFree + 4, mQuad = Math.Clamp((int)Math.Ceiling(lInit / QuadSpacingMm), 10, 80);
                    double sSign = uN.Kind == VascularNodeKind.Outlet ? -1.0 : 1.0, eSign = vN.Kind == VascularNodeKind.Outlet ? 1.0 : -1.0;
                    double hGrev = lInit / (3.0 * (kFree + 1));
                    double h0I = Math.Clamp(hGrev, h0Min + 0.10 * (h0Max - h0Min), h0Max - 0.10 * (h0Max - h0Min));
                    double h1I = Math.Clamp(hGrev, h1Min + 0.10 * (h1Max - h1Min), h1Max - 0.10 * (h1Max - h1Min));
                    // Junction peel-off: every child owns its own start direction (BOT / Murray branching geometry), parent keeps G1 to the node tangent
                    bool ownDir = uN.Kind == VascularNodeKind.Junction;
                    Vec3d sDir = ownDir ? PolylineEndDirection(ge.Points, true, Math.Max(4.0, 2.0 * rNom)) : fixTan[ge.StartNodeId];
                    Vec3d c0 = fixPos[ge.StartNodeId], c1 = c0 + (sSign * h0I) * sDir, cN1 = fixPos[ge.EndNodeId], cN2 = cN1 + (eSign * h1I) * fixTan[ge.EndNodeId];
                    Vec3d[] qInit = FitInteriorControlPoints(ge.Points, nCtrl, kFree, c0, c1, cN2, cN1);
                    bool hasBal = options.PathBalanceWeight > 1e-4f && ge.TargetLengthMm > 1.03 * lInit;
                    if (hasBal) ApplyInitialBalanceDeflection(qInit, c0, cN1, ge.TargetLengthMm, lInit, problem);
                    int hOff = zInit.Count; zInit.Add(InvSigmoid((h0I - h0Min) / (h0Max - h0Min))); zInit.Add(InvSigmoid((h1I - h1Min) / (h1Max - h1Min)));
                    int qOff = zInit.Count; for (int i = 0; i < kFree; i++) { zInit.Add(qInit[i].X); zInit.Add(qInit[i].Y); zInit.Add(qInit[i].Z); }
                    int dOff = -1; if (ownDir) { dOff = zInit.Count; zInit.Add(sDir.X); zInit.Add(sDir.Y); zInit.Add(sDir.Z); }

                    var b0 = new double[mQuad * nCtrl]; var b1 = new double[mQuad * nCtrl]; var b2 = new double[mQuad * nCtrl]; var b1H = new double[(mQuad + 1) * nCtrl]; var b2H = new double[(mQuad + 1) * nCtrl];
                    var uQ = new double[mQuad]; var rQ = new float[mQuad]; var wQ = new double[mQuad]; var fQ = new float[mQuad]; var pZone = new byte[mQuad];
                    for (int k = 0; k < mQuad; k++)
                    {
                        double u = k / (double)(mQuad - 1); uQ[k] = u;
                        EvaluateCubicBSplineBasis(nCtrl, u, t0.AsSpan(0, nCtrl), t1.AsSpan(0, nCtrl), t2.AsSpan(0, nCtrl));
                        for (int i = 0; i < nCtrl; i++) { b0[k * nCtrl + i] = t0[i]; b1[k * nCtrl + i] = t1[i]; b2[k * nCtrl + i] = t2[i]; }
                        rQ[k] = SampleFloatList(ge.RadiiMm, u, (float)rNom); wQ[k] = problem.EvaluateWallThickness(rQ[k]); fQ[k] = SampleFloatList(ge.EndCircularFades, u, 1.0f);
                        double outerEst = rQ[k] * problem.CrossSection.MaxRadiusFactor + wQ[k];
                        if (hasIn && u * lInit + boreS <= inOpen.EntryLength((float)inLead, (float)outerEst) - 0.5) pZone[k] = 1;
                        else if (hasOut && (1.0 - u) * lInit + boreE <= outOpen.EntryLength((float)outLead, (float)outerEst) - 0.5) pZone[k] = 2;
                    }
                    for (int k = 0; k < mQuad - 1; k++) { EvaluateCubicBSplineBasis(nCtrl, (k + 0.5) / (mQuad - 1), t0.AsSpan(0, nCtrl), t1.AsSpan(0, nCtrl), t2.AsSpan(0, nCtrl)); for (int i = 0; i < nCtrl; i++) { b1H[k * nCtrl + i] = t1[i]; b2H[k * nCtrl + i] = t2[i]; } }
                    ulong obsMask = 0; int oCnt = problem.Obstacles?.Count ?? 0;
                    for (int o = 0; o < oCnt; o++) { if (o >= 64) { obsMask = ulong.MaxValue; break; } var obs = problem.Obstacles![o]; float thr = (float)(rNom * problem.CrossSection.MaxRadiusFactor + wallNom + obs.RequiredClearanceMm + 22.0); for (int pk = 0; pk < ge.Points.Count; pk += Math.Max(1, ge.Points.Count / 6)) if (obs.Sdf.EvaluateDistanceAndGradient(ge.Points[pk], out _) < thr) { obsMask |= 1UL << o; break; } }
                    double minBendArc = Math.PI * Math.Max(limits.MinBendRadiusRatio * 2.0 * rNom, rNom + wallNom) + 2.0;
                    double rMid = ge.RadiiMm.Count > 2 ? ge.RadiiMm[ge.RadiiMm.Count / 2] : rNom;
                    double lMinTaper = (Math.Abs(ge.StartRadiusMm - rMid) + Math.Abs(rMid - ge.EndRadiusMm)) / Math.Max(0.05, 0.88 * limits.MaxTaperSlope);
                    edges[e] = new EdgeData(e, ge.StartNodeId, ge.EndNodeId, ge.FlowWeight, ge.StartRadiusMm, ge.EndRadiusMm, rNom, wallNom,
                        lInit, ge.TargetLengthMm, lMinTaper, hasBal, inTan, outTan, h0Min, h0Max, h1Min, h1Max, sSign, eSign, kFree, nCtrl, mQuad,
                        hOff, qOff, sampleOff, uQ, b0, b1, b2, b1H, b2H, rQ, wQ, fQ, pZone, minBendArc, obsMask, dOff, inOpen, outOpen);
                    sampleOff += mQuad;
                }
                var jList = new List<JunctionData>(); double jAlpha = JunctionExponent(options.TargetBranchAngleDeg);
                for (int i = 0; i < nc; i++)
                {
                    VascularGraphNode node = graph.Nodes[i]; if (node.Kind != VascularNodeKind.Junction || node.IncidentEdgeIds.Count < 2) continue;
                    var inc = new List<int>(2); var outg = new List<int>(4);
                    foreach (int eId in node.IncidentEdgeIds) { if (eId < 0 || eId >= ec) continue; if (edges[eId].EndNodeId == i) inc.Add(eId); else if (edges[eId].StartNodeId == i) outg.Add(eId); }
                    if (outg.Count == 0) continue;
                    var wOut = new double[outg.Count]; double wSum = 0.0;
                    for (int oi = 0; oi < outg.Count; oi++) { wOut[oi] = Math.Pow(Math.Max(1e-3, edges[outg[oi]].FlowWeight), jAlpha); wSum += wOut[oi]; }
                    double wIn = inc.Count > 0 ? Math.Pow(Math.Max(1e-3, edges[inc[0]].FlowWeight), jAlpha) : wSum;
                    jList.Add(new JunctionData(i, inc.Count > 0, outg.ToArray(), wOut, wIn));
                }
                var prob = new SplineOptimizationProblem(graph, problem, options, zInit.Count, zInit.ToArray(), posOff, tanOff, fixPos, fixTan, edges, jList.ToArray(), sampleOff, boreLen);
                prob.RefreshLaggedArcs(prob.InitialZ);
                return prob;
            }

            public double Evaluate(double[] z, double[] gradOut) => EvaluateCore(z, gradOut, false, 1.0, false, false, out _);
            public bool UpdateMultipliers(double[] z, double rhoScale, bool localOnly, bool hardOnly = false) { EvaluateCore(z, null, true, rhoScale, localOnly, hardOnly, out bool any); return any; }
            public double ComputeSafeStep(double[] p, bool first)
            {
                double s = 1.0, lp = first ? 1.5 : 3.5, lt = first ? 0.20 : 0.35;
                for (int i = 0; i < p.Length; i++) { double a = Math.Abs(p[i]); if (a > lp) s = Math.Min(s, lp / a); }
                for (int i = 0; i < _tanOff.Length; i++) { int t = _tanOff[i]; if (t >= 0) { double a = Math.Max(Math.Abs(p[t]), Math.Max(Math.Abs(p[t + 1]), Math.Abs(p[t + 2]))); if (a > lt) s = Math.Min(s, lt / a); } }
                for (int e = 0; e < _edges.Length; e++) { int t = _edges[e].StartDirOff; if (t >= 0) { double a = Math.Max(Math.Abs(p[t]), Math.Max(Math.Abs(p[t + 1]), Math.Abs(p[t + 2]))); if (a > lt) s = Math.Min(s, lt / a); } }
                return s;
            }

            private double EvaluateCore(double[] z, double[]? gradOut, bool updateAlm, double rhoScale, bool localOnly, bool hardOnly, out bool anyViolated)
            {
                if (gradOut != null) Array.Clear(gradOut, 0, gradOut.Length);
                anyViolated = false; int nc = _graph.Nodes.Count, ec = _edges.Length; double energy = 0.0; _viol = 0.0; double kGateInv = 1.0 / Math.Max(0.25, _limits.MinBendRadiusRatio);
                for (int i = 0; i < nc; i++)
                {
                    _gNodeX[i] = default; _gNodeT[i] = default; int pOff = _posOff[i];
                    if (pOff >= 0)
                    {
                        _nodeX[i] = new Vec3d(z[pOff], z[pOff + 1], z[pOff + 2]); int tOff = _tanOff[i];
                        var d = new Vec3d(z[tOff], z[tOff + 1], z[tOff + 2]); double dSq = d.LengthSquared(), dN = Math.Sqrt(dSq + 1e-12);
                        _nodeDNorm[i] = dN; _nodeT[i] = d / dN;
                        if (gradOut != null) { double diff = dSq - 1.0, gN = 2.0e-2 * diff; energy += 0.5e-2 * diff * diff; gradOut[tOff] += gN * d.X; gradOut[tOff + 1] += gN * d.Y; gradOut[tOff + 2] += gN * d.Z; }
                    }
                    else { _nodeX[i] = _fixPos[i]; _nodeT[i] = _fixTan[i]; _nodeDNorm[i] = 1.0; }
                }

                for (int e = 0; e < ec; e++)
                {
                    _gEDir[e] = default; int dOff = _edges[e].StartDirOff;
                    if (dOff < 0) { _eDir[e] = _nodeT[_edges[e].StartNodeId]; _eDirN[e] = 1.0; continue; }
                    var d = new Vec3d(z[dOff], z[dOff + 1], z[dOff + 2]); double dSq = d.LengthSquared(), dN = Math.Sqrt(dSq + 1e-12);
                    _eDirN[e] = dN; _eDir[e] = d / dN;
                    if (gradOut != null) { double diff = dSq - 1.0, gN = 2.0e-2 * diff; energy += 0.5e-2 * diff * diff; gradOut[dOff] += gN * d.X; gradOut[dOff + 1] += gN * d.Y; gradOut[dOff + 2] += gN * d.Z; }
                }

                double alpha = Math.Clamp(_options.BranchingAlpha, 0.15, 1.20), wLen = 0.05, wBend = 0.45, wCurvSoft = 2.0, wBal = 0.20 * Math.Clamp(_options.PathBalanceWeight, 0.0, 1.0);
                double kSoftInv = 1.0 / Math.Max(0.95, _options.MinBendRadiusRatio), kHardInv = 1.0 / Math.Max(0.88, _limits.MinBendRadiusRatio * 1.35);

                for (int e = 0; e < ec; e++)
                {
                    EdgeData ed = _edges[e]; Vec3d[] c = _ctrl[e], gc = _gCtrl[e]; Array.Clear(gc, 0, ed.NCtrl);
                    double sig0 = Sigmoid(z[ed.HandleOff]), sig1 = Sigmoid(z[ed.HandleOff + 1]);
                    double h0 = ed.H0Min + (ed.H0Max - ed.H0Min) * sig0, h1 = ed.H1Min + (ed.H1Max - ed.H1Min) * sig1;
                    c[0] = _nodeX[ed.StartNodeId]; c[1] = c[0] + (ed.StartSign * h0) * _eDir[e];
                    for (int i = 0; i < ed.KFree; i++) { int off = ed.QOff + 3 * i; c[i + 2] = new Vec3d(z[off], z[off + 1], z[off + 2]); }
                    c[ed.NCtrl - 1] = _nodeX[ed.EndNodeId]; c[ed.NCtrl - 2] = c[ed.NCtrl - 1] + (ed.EndSign * h1) * _nodeT[ed.EndNodeId];
                    int m = ed.M, nCtrl = ed.NCtrl; double du = 1.0 / (m - 1), wCurvAlm = 2.5 * du;
                    double cStr = (ed.HasBalanceTarget ? 0.15 * wLen : wLen) * Math.Pow(Math.Max(1e-3, ed.FlowWeight), alpha) / ed.LInit;
                    double dEdge = 2.0 * ed.RNom, dSqE = dEdge * dEdge;
                    Vec3d eMin = new(double.MaxValue, double.MaxValue, double.MaxValue), eMax = new(double.MinValue, double.MinValue, double.MinValue);
                    for (int ch = 0; ch < _chMin[e].Length; ch++) { _chMin[e][ch] = eMin; _chMax[e][ch] = eMax; }
                    double lenE = 0.0;
                    for (int k = 0; k < m; k++)
                    {
                        double wq = (k == 0 || k == m - 1) ? 0.5 * du : du;
                        Vec3d p = default, v = default, a = default; int row = k * nCtrl;
                        for (int i = 0; i < nCtrl; i++) { p += ed.B0[row + i] * c[i]; v += ed.B1[row + i] * c[i]; a += ed.B2[row + i] * c[i]; }
                        _pos[e][k] = p; _vel[e][k] = v; _acc[e][k] = a;
                        double vSq = v.LengthSquared(), spd = Math.Sqrt(vSq + 1e-8); _speed[e][k] = spd; _tan[e][k] = v / spd; lenE += spd * wq;
                        eMin = Vec3d.Min(eMin, p); eMax = Vec3d.Max(eMax, p);
                        int ch = k / ChunkSize; _chMin[e][ch] = Vec3d.Min(_chMin[e][ch], p); _chMax[e][ch] = Vec3d.Max(_chMax[e][ch], p);
                        if (k > 0 && (k % ChunkSize) == 0) { _chMin[e][ch - 1] = Vec3d.Min(_chMin[e][ch - 1], p); _chMax[e][ch - 1] = Vec3d.Max(_chMax[e][ch - 1], p); }
                        Vec3d cr = Vec3d.Cross(v, a);
                        double c2 = cr.LengthSquared(), s2 = vSq + 1e-4, sSqrt = Math.Sqrt(s2), sInv15 = 1.0 / (s2 * sSqrt);
                        double cNorm = Math.Sqrt(c2 + 1e-8), kappa = cNorm * sInv15, kd = dEdge * kappa; int sIdx = ed.SampleOffset + k;
                        if (updateAlm)
                        {
                            double cThr = hardOnly ? Math.Max(0.04, 1.25 - kHardInv) : 0.03;
                            if (kd > kHardInv + cThr) { anyViolated = true; _lamCurv[sIdx] = Math.Min(1e4, _lamCurv[sIdx] + _rhoCurv[sIdx] * (kd - kHardInv)); _rhoCurv[sIdx] = Math.Min(1e4, _rhoCurv[sIdx] * rhoScale); }
                            else if (!localOnly) _rhoCurv[sIdx] = Math.Min(1e4, _rhoCurv[sIdx] * rhoScale);
                            continue;
                        }
                        energy += cStr * wq * vSq; Vec3d gVk = (2.0 * cStr * wq) * v, gAk = default;
                        double sInv25 = sInv15 / s2, bendC = wBend * dSqE * wq; energy += bendC * c2 * sInv25;
                        gVk += bendC * (2.0 * sInv25 * Vec3d.Cross(a, cr) - 5.0 * c2 * (sInv25 / s2) * v); gAk += bendC * (2.0 * sInv25 * Vec3d.Cross(cr, v));
                        double dEdK = 0.0;
                        if (kd > kSoftInv) { double ex = kd - kSoftInv; energy += 0.5 * wCurvSoft * wq * ex * ex; dEdK += wCurvSoft * wq * dEdge * ex; }
                        if (kd > kGateInv) _viol += kd - kGateInv;
                        if (kd > kHardInv) { double wk = (k == 0 || k == m - 1) ? 3.2 * du : wCurvAlm; energy += wk * AlmPen(kd - kHardInv, _rhoCurv[sIdx], _lamCurv[sIdx], 0.5, out double dk); dEdK += wk * dEdge * dk; }
                        if (dEdK != 0.0) { gVk += dEdK * ((sInv15 / cNorm) * Vec3d.Cross(a, cr) - (3.0 * kappa / s2) * v); gAk += dEdK * ((sInv15 / cNorm) * Vec3d.Cross(cr, v)); }
                        _gPos[e][k] = default; _gVel[e][k] = gVk; _gAcc[e][k] = gAk;
                    }
                    double cThrH = hardOnly ? Math.Max(0.04, 1.25 - kHardInv) : 0.03;
                    for (int k = 0; k < m - 1; k++)
                    {
                        Vec3d vh = default, ah = default; int row = k * nCtrl; for (int i = 0; i < nCtrl; i++) { vh += ed.B1H[row + i] * c[i]; ah += ed.B2H[row + i] * c[i]; }
                        Vec3d crh = Vec3d.Cross(vh, ah); double c2h = crh.LengthSquared(), s2h = vh.LengthSquared() + 1e-4, sInv15h = 1.0 / (s2h * Math.Sqrt(s2h)), cNh = Math.Sqrt(c2h + 1e-8), kh = cNh * sInv15h, kdh = dEdge * kh;
                        if (kdh <= kHardInv) continue; int sIdx = ed.SampleOffset + e + k;
                        if (updateAlm) { if (kdh > kHardInv + cThrH) { anyViolated = true; _lamCurvH[sIdx] = Math.Min(1e4, _lamCurvH[sIdx] + _rhoCurvH[sIdx] * (kdh - kHardInv)); _rhoCurvH[sIdx] = Math.Min(1e4, _rhoCurvH[sIdx] * rhoScale); } continue; }
                        if (kdh > kGateInv) _viol += kdh - kGateInv;
                        energy += wCurvAlm * AlmPen(kdh - kHardInv, _rhoCurvH[sIdx], _lamCurvH[sIdx], 0.5, out double dkh); double dEdKh = wCurvAlm * dEdge * dkh;
                        Vec3d gVh = dEdKh * ((sInv15h / cNh) * Vec3d.Cross(ah, crh) - (3.0 * kh / s2h) * vh), gAh = dEdKh * ((sInv15h / cNh) * Vec3d.Cross(crh, vh));
                        for (int i = 0; i < nCtrl; i++) gc[i] += ed.B1H[row + i] * gVh + ed.B2H[row + i] * gAh;
                    }
                    _edgeMin[e] = eMin; _edgeMax[e] = eMax;
                    // True running arc length at the quadrature samples (B-spline parameter u is not arc-length): the junction
                    // blend exemption must cover exactly the region the evaluator exempts. Lagged like the radii (refreshed
                    // between L-BFGS rounds) so the energy stays continuous within a round.
                    if (_refreshArcs) { _arcQ[e][0] = 0.0; for (int k = 1; k < m; k++) _arcQ[e][k] = _arcQ[e][k - 1] + 0.5 * (_speed[e][k - 1] + _speed[e][k]) * du; _arcLen[e] = _arcQ[e][m - 1]; }
                    if (!updateAlm && ed.HasBalanceTarget && wBal > 0.0) { double diff = lenE - ed.TargetLengthMm, fac = wBal * diff; energy += 0.5 * wBal * diff * diff; for (int k = 0; k < m; k++) { double wq = (k == 0 || k == m - 1) ? 0.5 * du : du; _gVel[e][k] += (fac * wq / _speed[e][k]) * _vel[e][k]; } }
                    if (!updateAlm && ed.LMinTaper > 0.0 && lenE < ed.LMinTaper) { double dl = ed.LMinTaper - lenE, fac = -25.0 * dl; energy += 12.5 * dl * dl; for (int k = 0; k < m; k++) { double wq = (k == 0 || k == m - 1) ? 0.5 * du : du; _gVel[e][k] += (fac * wq / _speed[e][k]) * _vel[e][k]; } }
                    energy += EvaluateSdfTerms(e, ed, updateAlm, rhoScale, localOnly, hardOnly, ref anyViolated);
                }

                energy += EvaluateJunctionTerms(updateAlm, rhoScale, localOnly, ref anyViolated);
                energy += EvaluateSeparationTerms(updateAlm, rhoScale, localOnly, hardOnly, ref anyViolated);
                if (!updateAlm) LastViolation = _viol;
                if (gradOut == null) return energy;

                for (int e = 0; e < ec; e++)
                {
                    EdgeData ed = _edges[e]; Vec3d[] gc = _gCtrl[e]; int m = ed.M, nCtrl = ed.NCtrl;
                    for (int k = 0; k < m; k++) { Vec3d gp = _gPos[e][k], gv = _gVel[e][k], ga = _gAcc[e][k]; int row = k * nCtrl; for (int i = 0; i < nCtrl; i++) gc[i] += ed.B0[row + i] * gp + ed.B1[row + i] * gv + ed.B2[row + i] * ga; }
                    double sig0 = Sigmoid(z[ed.HandleOff]), sig1 = Sigmoid(z[ed.HandleOff + 1]);
                    double h0 = ed.H0Min + (ed.H0Max - ed.H0Min) * sig0, h1 = ed.H1Min + (ed.H1Max - ed.H1Min) * sig1;
                    _gNodeX[ed.StartNodeId] += gc[0] + gc[1];
                    if (ed.StartDirOff >= 0) _gEDir[e] += (ed.StartSign * h0) * gc[1]; else _gNodeT[ed.StartNodeId] += (ed.StartSign * h0) * gc[1];
                    gradOut[ed.HandleOff] += Vec3d.Dot(gc[1], ed.StartSign * _eDir[e]) * (ed.H0Max - ed.H0Min) * sig0 * (1.0 - sig0);
                    for (int i = 0; i < ed.KFree; i++) { int off = ed.QOff + 3 * i; Vec3d gq = gc[i + 2]; gradOut[off] += gq.X; gradOut[off + 1] += gq.Y; gradOut[off + 2] += gq.Z; }
                    _gNodeX[ed.EndNodeId] += gc[nCtrl - 1] + gc[nCtrl - 2]; _gNodeT[ed.EndNodeId] += (ed.EndSign * h1) * gc[nCtrl - 2];
                    gradOut[ed.HandleOff + 1] += Vec3d.Dot(gc[nCtrl - 2], ed.EndSign * _nodeT[ed.EndNodeId]) * (ed.H1Max - ed.H1Min) * sig1 * (1.0 - sig1);
                    if (ed.StartDirOff >= 0) { Vec3d gt = _gEDir[e], t = _eDir[e], gd = (gt - Vec3d.Dot(gt, t) * t) / _eDirN[e]; gradOut[ed.StartDirOff] += gd.X; gradOut[ed.StartDirOff + 1] += gd.Y; gradOut[ed.StartDirOff + 2] += gd.Z; }
                }
                for (int i = 0; i < nc; i++)
                {
                    int pOff = _posOff[i]; if (pOff < 0) continue;
                    Vec3d gx = _gNodeX[i]; gradOut[pOff] += gx.X; gradOut[pOff + 1] += gx.Y; gradOut[pOff + 2] += gx.Z;
                    int tOff = _tanOff[i]; Vec3d gt = _gNodeT[i], t = _nodeT[i], gd = (gt - Vec3d.Dot(gt, t) * t) / _nodeDNorm[i];
                    gradOut[tOff] += gd.X; gradOut[tOff + 1] += gd.Y; gradOut[tOff + 2] += gd.Z;
                }
                return energy;
            }

            private double EvaluateSdfTerms(int e, EdgeData ed, bool updateAlm, double rhoScale, bool localOnly, bool hardOnly, ref bool anyViolated)
            {
                double energy = 0.0, keepM = _limits.MinKeepInClearanceMm + SdfBufferMm, vThr = hardOnly ? 0.18 : 0.03;
                bool nonCirc = _problem.CrossSection.Profile != CrossSectionProfile.Circular;
                for (int k = 0; k < ed.M; k++)
                {
                    if ((k == 0 && _posOff[ed.StartNodeId] < 0) || (k == ed.M - 1 && _posOff[ed.EndNodeId] < 0)) continue;
                    Vec3d p = _pos[e][k], t = _tan[e][k]; Vector3 pf = p.ToVector3(), tf = t.ToVector3();
                    Vec3d dpSub = p - Vec3d.From(pf); float rf = ed.RQuad[k], fade = ed.FadeQuad[k]; double wall = ed.WQuad[k]; int sIdx = ed.SampleOffset + k;
                    if (_problem.KeepIn != null)
                    {
                        float dF = _problem.KeepIn.EvaluateDistanceAndGradient(pf, out Vector3 grad);
                        double d = dF + Vec3d.Dot(dpSub, Vec3d.From(grad));
                        bool inZ = ed.PortZone[k] == 1 && Vector3.Dot(grad, ed.InletPortTan) > 0.5f, outZ = ed.PortZone[k] == 2 && Vector3.Dot(grad, ed.OutletPortTan) > 0.5f, pSc = inZ || outZ;
                        double outerR = _problem.CrossSection.Radius(rf, -grad, tf, fade) + wall;
                        double dotNT = pSc ? Math.Clamp(Vec3d.Dot(Vec3d.From(grad), t), -1.0, 1.0) : 0.0, sinT = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - dotNT * dotNT) + 1e-4) : 1.0;
                        VascularPortOpening? open = inZ ? ed.InOpen : outZ ? ed.OutOpen : null;
                        double v = outerR * sinT + keepM - d - (open is { } op ? op.Allowance((float)outerR, op.Depth(pf), (float)PortBufferCredit(keepM)) : 0.0);
                        if (updateAlm) { if (v > (open is { SinTilt: > 1e-3f } ? PortZoneViolationThresholdMm : vThr)) { anyViolated = true; _lamKeep[sIdx] = Math.Min(1e4, _lamKeep[sIdx] + _rhoKeep[sIdx] * v); _rhoKeep[sIdx] = Math.Min(1e4, _rhoKeep[sIdx] * rhoScale); } else if (!localOnly) _rhoKeep[sIdx] = Math.Min(1e4, _rhoKeep[sIdx] * rhoScale); }
                        else if (v > 0.0) { _viol += Math.Max(0.0, v - SdfBufferMm); energy += AlmPen(v, _rhoKeep[sIdx], _lamKeep[sIdx], 0.5, out double dEdv); AccumSdfGrad(e, k, p, t, rf, fade, wall, keepM, grad, dEdv, nonCirc, true, -1, pSc, outerR, dotNT, sinT, open); }
                    }
                    for (int o = 0; o < _obsCount; o++)
                    {
                        if (o < 64 && (_obsMask[e] & (1UL << o)) == 0) continue;
                        VascularObstacleSpec obs = _problem.Obstacles[o]; float dF = obs.Sdf.EvaluateDistanceAndGradient(pf, out Vector3 grad);
                        double d = dF + Vec3d.Dot(dpSub, Vec3d.From(grad)), margin = obs.RequiredClearanceMm + SdfBufferMm;
                        double v = _problem.CrossSection.Radius(rf, -grad, tf, fade) + wall + margin - d; int oIdx = sIdx * _obsCount + o;
                        if (updateAlm) { if (v > vThr) { anyViolated = true; _lamObs[oIdx] = Math.Min(1e4, _lamObs[oIdx] + _rhoObs[oIdx] * v); _rhoObs[oIdx] = Math.Min(1e4, _rhoObs[oIdx] * rhoScale); } else if (!localOnly) _rhoObs[oIdx] = Math.Min(1e4, _rhoObs[oIdx] * rhoScale); }
                        else if (v > 0.0) { _viol += Math.Max(0.0, v - SdfBufferMm); energy += AlmPen(v, _rhoObs[oIdx], _lamObs[oIdx], 0.5, out double dEdv); AccumSdfGrad(e, k, p, t, rf, fade, wall, margin, grad, dEdv, nonCirc, false, o, false, 0.0, 0.0, 1.0); }
                    }
                }
                return energy;
            }

            private void AccumSdfGrad(int e, int k, Vec3d p, Vec3d t, float rf, float fade, double wall, double margin, Vector3 gradSdf, double dEdv, bool nonCirc, bool isKeepIn, int obsIdx, bool pSc, double outerR, double dotNT, double sinT, VascularPortOpening? open = null)
            {
                if (!nonCirc)
                {
                    Vec3d n = Vec3d.From(gradSdf); _gPos[e][k] += (-dEdv) * n;
                    if (pSc) { Vec3d gT = (dEdv * outerR * (-dotNT / sinT)) * n; _gVel[e][k] += (gT - Vec3d.Dot(gT, t) * t) / _speed[e][k]; }
                    // Port opening credit A = max(0, R sinθp - s cosθp - c): dA/dp = -cosθp * T_port while active
                    if (open is { } op && op.Allowance((float)outerR, op.Depth(p.ToVector3()), (float)PortBufferCredit(margin)) > 0f) _gPos[e][k] += (dEdv * Math.Max(0.0, op.CosTilt)) * Vec3d.From(op.Tangent);
                    return;
                }
                Vector3 tf = t.ToVector3(), negG = -gradSdf; Vec3d gN = Vec3d.From(gradSdf);
                _gPos[e][k] += dEdv * CentralFd3(p, xp => { Vector3 xpf = xp.ToVector3(); float dF = isKeepIn ? _problem.KeepIn.EvaluateDistanceAndGradient(xpf, out Vector3 g) : _problem.Obstacles[obsIdx].Sdf.EvaluateDistanceAndGradient(xpf, out g); double d = dF + Vec3d.Dot(xp - Vec3d.From(xpf), Vec3d.From(g)); double st = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - Math.Pow(Math.Clamp(Vec3d.Dot(Vec3d.From(g), t), -1.0, 1.0), 2)) + 1e-4) : 1.0; double rO = _problem.CrossSection.Radius(rf, -g, tf, fade) + wall; return rO * st + margin - d - (open is { } o2 ? o2.Allowance((float)rO, o2.Depth(xpf), (float)PortBufferCredit(margin)) : 0.0); });
                Vec3d gT2 = dEdv * CentralFd3(t, tp => { Vec3d tu = tp.NormalizedOr(t); double st = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - Math.Pow(Math.Clamp(Vec3d.Dot(gN, tu), -1.0, 1.0), 2)) + 1e-4) : 1.0; return (_problem.CrossSection.Radius(rf, negG, tu.ToVector3(), fade) + wall) * st; });
                _gVel[e][k] += (gT2 - Vec3d.Dot(gT2, t) * t) / _speed[e][k];
            }

            /// <summary>
            /// Soft junction energy on the exact peel-off directions (no hard angle constraints):
            /// (1) force balance  |sum_c Q_c^a t_c - Q_p^a T_v|^2 / Q_p^2a  (stationarity of the branched transport cost, the
            ///     Murray / BOT junction law); its exponent a comes from TargetBranchAngleDeg = opening angle of a symmetric
            ///     split (<see cref="JunctionExponent"/>), so asymmetric splits follow the same physical law automatically;
            /// (2) soft anti-collapse below 14 deg sibling spread and soft anti-hook above 75 deg parent turn.
            /// </summary>
            private double EvaluateJunctionTerms(bool updateAlm, double rhoScale, bool localOnly, ref bool anyViolated)
            {
                if (updateAlm) return 0.0;
                const double kFb = 2.0, kMin = 25.0, kTurn = 2.0, cosMin = 0.9702957262759965, cosTurn75 = 0.25881904510252074;
                double energy = 0.0;
                for (int ji = 0; ji < _junctions.Length; ji++)
                {
                    JunctionData jd = _junctions[ji]; int[] outE = jd.OutEdgeIds; int nOut = outE.Length;
                    Vec3d tV = _nodeT[jd.NodeId];
                    if (jd.HasIncoming)
                    {
                        Vec3d f = (-jd.InWeight) * tV; for (int oi = 0; oi < nOut; oi++) f += jd.OutWeights[oi] * _eDir[outE[oi]];
                        double inv = 1.0 / (jd.InWeight * jd.InWeight); energy += kFb * inv * f.LengthSquared();
                        Vec3d gF = (2.0 * kFb * inv) * f; _gNodeT[jd.NodeId] += (-jd.InWeight) * gF;
                        for (int oi = 0; oi < nOut; oi++) _gEDir[outE[oi]] += jd.OutWeights[oi] * gF;
                        for (int oi = 0; oi < nOut; oi++)
                        {
                            double ct = Vec3d.Dot(tV, _eDir[outE[oi]]); if (ct >= cosTurn75) continue;
                            double v = cosTurn75 - ct; energy += kTurn * v * v; _gNodeT[jd.NodeId] += (-2.0 * kTurn * v) * _eDir[outE[oi]]; _gEDir[outE[oi]] += (-2.0 * kTurn * v) * tV;
                        }
                    }
                    for (int a = 0; a < nOut; a++)
                        for (int b = a + 1; b < nOut; b++)
                        {
                            Vec3d ta = _eDir[outE[a]], tb = _eDir[outE[b]]; double cab = Vec3d.Dot(ta, tb), dEdC = 0.0;
                            if (cab <= cosMin) continue;
                            if (cab > cosMin) { double v = cab - cosMin; energy += kMin * v * v; dEdC += 2.0 * kMin * v; }
                            _gEDir[outE[a]] += dEdC * tb; _gEDir[outE[b]] += dEdC * ta;
                        }
                }
                return energy;
            }

            private double EvaluateSeparationTerms(bool updateAlm, double rhoScale, bool localOnly, bool hardOnly, ref bool anyViolated)
            {
                if (updateAlm) { _sepPairHit.Clear(); if (!localOnly) _rhoSepBase = Math.Min(1e4, _rhoSepBase * rhoScale); }
                bool nonCirc = _problem.CrossSection.Profile != CrossSectionProfile.Circular; int ec = _edges.Length;
                double energy = 0.0, maxRF = _problem.CrossSection.MaxRadiusFactor, gapTgt = _limits.MinUnbundledGapMm + (nonCirc ? 1.15 : SepBufferMm), sThr = hardOnly ? (nonCirc ? 0.85 : 0.45) : 0.03;
                for (int i = 0; i < ec; i++)
                {
                    EdgeData ea = _edges[i]; int ma = ea.M - 1, caCnt = _chMin[i].Length; double selfPad = 2.0 * ea.RNom * maxRF + gapTgt + 2.0;
                    for (int ca = 0; ca < caCnt; ca++)
                        for (int cb = ca; cb < caCnt; cb++)
                        {
                            if (cb > ca && !AabbOverlaps(_chMin[i][ca], _chMax[i][ca], _chMin[i][cb], _chMax[i][cb], selfPad)) continue;
                            int a0 = ca * ChunkSize, a1 = Math.Min(ma, a0 + ChunkSize), b0 = cb * ChunkSize, b1 = Math.Min(ma, b0 + ChunkSize);
                            for (int ka = a0; ka < a1; ka++) for (int kb = Math.Max(b0, ka + 2); kb < b1; kb++)
                                if (_arcQ[i][kb] - _arcQ[i][ka] > ea.MinBendArcThresh) energy += EvalPairSep(i, ka, i, kb, gapTgt, nonCirc, updateAlm, sThr, ref anyViolated);
                        }
                    for (int j = i + 1; j < ec; j++)
                    {
                        EdgeData eb = _edges[j]; double pairPad = (ea.RNom + eb.RNom) * maxRF + gapTgt + 2.0;
                        if (!AabbOverlaps(_edgeMin[i], _edgeMax[i], _edgeMin[j], _edgeMax[j], pairPad)) continue;
                        bool shS = ea.StartNodeId == eb.StartNodeId, shE = ea.EndNodeId == eb.EndNodeId, eS = ea.EndNodeId == eb.StartNodeId, sE = eb.EndNodeId == ea.StartNodeId;
                        double rSum = ea.RNom + eb.RNom, rtSum = rSum + ea.WallNom + eb.WallNom;
                        double sibC = 0.85 * VascularQualityEvaluator.JunctionBlendRadiusMm(_nodeR[ea.StartNodeId], (float)Math.Min(ea.RNom, eb.RNom), _limits.MinUnbundledGapMm), chC = 0.85 * 1.5 * rtSum;
                        int mb = eb.M - 1, cbCnt = _chMin[j].Length;
                        for (int ca = 0; ca < caCnt; ca++)
                            for (int cb = 0; cb < cbCnt; cb++)
                            {
                                if (!AabbOverlaps(_chMin[i][ca], _chMax[i][ca], _chMin[j][cb], _chMax[j][cb], pairPad)) continue;
                                int a0 = ca * ChunkSize, a1 = Math.Min(ma, a0 + ChunkSize), b0 = cb * ChunkSize, b1 = Math.Min(mb, b0 + ChunkSize);
                                for (int ka = a0; ka < a1; ka++)
                                {
                                    double arcA = 0.5 * (_arcQ[i][ka] + _arcQ[i][ka + 1]), arcAE = _arcLen[i] - arcA;
                                    for (int kb = b0; kb < b1; kb++)
                                    {
                                        double arcB = 0.5 * (_arcQ[j][kb] + _arcQ[j][kb + 1]), arcBE = _arcLen[j] - arcB;
                                        if ((shS && arcA <= sibC && arcB <= sibC) || (shE && arcAE <= sibC && arcBE <= sibC) || (eS && arcAE <= chC && arcB <= chC) || (sE && arcA <= chC && arcBE <= chC)) continue;
                                        energy += EvalPairSep(i, ka, j, kb, gapTgt, nonCirc, updateAlm, sThr, ref anyViolated);
                                    }
                                }
                            }
                    }
                }
                if (updateAlm) foreach (long pk in _sepPairHit) { double r = _sepPairRho.TryGetValue(pk, out double cur) ? cur : _rhoSepBase; _sepPairRho[pk] = Math.Min(1e4, r * rhoScale); }
                return energy;
            }

            private double EvalPairSep(int eaI, int ka, int ebI, int kb, double gapTgt, bool nonCirc, bool updateAlm, double sThr, ref bool anyViolated)
            {
                Vec3d a0 = _pos[eaI][ka], a1 = _pos[eaI][ka + 1], b0 = _pos[ebI][kb], b1 = _pos[ebI][kb + 1];
                EdgeData ea = _edges[eaI], eb = _edges[ebI]; float rA = 0.5f * (ea.RQuad[ka] + ea.RQuad[ka + 1]), rB = 0.5f * (eb.RQuad[kb] + eb.RQuad[kb + 1]);
                double rMax = (rA + rB) * _problem.CrossSection.MaxRadiusFactor + gapTgt;
                if (Math.Max(a0.X, a1.X) + rMax < Math.Min(b0.X, b1.X) || Math.Min(a0.X, a1.X) - rMax > Math.Max(b0.X, b1.X) || Math.Max(a0.Y, a1.Y) + rMax < Math.Min(b0.Y, b1.Y) || Math.Min(a0.Y, a1.Y) - rMax > Math.Max(b0.Y, b1.Y) || Math.Max(a0.Z, a1.Z) + rMax < Math.Min(b0.Z, b1.Z) || Math.Min(a0.Z, a1.Z) - rMax > Math.Max(b0.Z, b1.Z)) return 0.0;
                ClosestSegmentParams(a0, a1, b0, b1, out double s, out double t);
                Vec3d pA = a0 + s * (a1 - a0), pB = b0 + t * (b1 - b0), diff = pB - pA; double dSq = diff.LengthSquared();
                if (dSq >= rMax * rMax) return 0.0;
                double d = Math.Sqrt(dSq + 1e-8); Vec3d dir = diff / d, tA = _tan[eaI][ka], tB = _tan[ebI][kb];
                Vec3d midDiff = 0.5 * (b0 + b1 - a0 - a1); double midD = Math.Sqrt(midDiff.LengthSquared() + 1e-8); Vec3d midDir = midDiff / midD;
                float fA = 0.5f * (ea.FadeQuad[ka] + ea.FadeQuad[ka + 1]), fB = 0.5f * (eb.FadeQuad[kb] + eb.FadeQuad[kb + 1]);
                double rEffA = nonCirc ? _problem.CrossSection.Radius(rA, midDir.ToVector3(), tA.ToVector3(), fA) : rA;
                double rEffB = nonCirc ? _problem.CrossSection.Radius(rB, (-midDir).ToVector3(), tB.ToVector3(), fB) : rB;
                double v = rEffA + rEffB + gapTgt - d; if (v <= 0.0) return 0.0;
                long pairKey = PackSepKey(eaI, ebI), segKey = PackSepKey(ea.SampleOffset + ka, eb.SampleOffset + kb);
                double rho = _sepPairRho.TryGetValue(pairKey, out double pr) ? pr : _rhoSepBase, lam = _sepSegLam.TryGetValue(segKey, out double sl) ? sl : 0.0;
                if (updateAlm) { if (v > sThr) { anyViolated = true; _sepSegLam[segKey] = Math.Min(1e4, lam + rho * v); _sepPairHit.Add(pairKey); } return 0.0; }
                _viol += Math.Max(0.0, v - (gapTgt - _limits.MinUnbundledGapMm));
                double energy = AlmPen(v, rho, lam, 0.5, out double dEdv);
                Vec3d push = dEdv * dir; _gPos[eaI][ka] += (1.0 - s) * push; _gPos[eaI][ka + 1] += s * push; _gPos[ebI][kb] -= (1.0 - t) * push; _gPos[ebI][kb + 1] -= t * push;
                if (nonCirc)
                {
                    Vector3 tAf = tA.ToVector3(), tBf = tB.ToVector3(), dirF = midDir.ToVector3(), negDirF = (-midDir).ToVector3();
                    Vec3d gMid = 0.5 * dEdv * CentralFd3(midDiff, df => { Vector3 dr = (df / Math.Sqrt(df.LengthSquared() + 1e-8)).ToVector3(); return _problem.CrossSection.Radius(rA, dr, tAf, fA) + _problem.CrossSection.Radius(rB, -dr, tBf, fB); });
                    _gPos[ebI][kb] += gMid; _gPos[ebI][kb + 1] += gMid; _gPos[eaI][ka] -= gMid; _gPos[eaI][ka + 1] -= gMid;
                    Vec3d gTA = dEdv * CentralFd3(tA, tp => _problem.CrossSection.Radius(rA, dirF, tp.ToVector3(), fA)); _gVel[eaI][ka] += (gTA - Vec3d.Dot(gTA, tA) * tA) / _speed[eaI][ka];
                    Vec3d gTB = dEdv * CentralFd3(tB, tp => _problem.CrossSection.Radius(rB, negDirF, tp.ToVector3(), fB)); _gVel[ebI][kb] += (gTB - Vec3d.Dot(gTB, tB) * tB) / _speed[ebI][kb];
                }
                return energy;
            }

            /// <summary>
            /// Lagged-coefficient update: re-derives the quadrature radii, walls and end fades from the current true arc
            /// length with exactly the radius law of the final geometry, so the constraints the optimizer sees are the ones
            /// the evaluator will measure (the spline parameter u is not arc length and drifts during optimisation).
            /// </summary>
            private void RefreshLaggedArcs(double[] z) { _refreshArcs = true; EvaluateCore(z, null, false, 1.0, false, false, out _); _refreshArcs = false; }

            public void RefreshRadiiFromArcLength(double[] z)
            {
                RefreshLaggedArcs(z);
                for (int e = 0; e < _edges.Length; e++)
                {
                    EdgeData ed = _edges[e];
                    bool fadeS = _graph.Nodes[ed.StartNodeId].Kind == VascularNodeKind.Inlet, fadeE = _graph.Nodes[ed.EndNodeId].Kind == VascularNodeKind.Outlet;
                    double boreS = _boreLen[ed.StartNodeId], boreE = _boreLen[ed.EndNodeId];
                    var law = new RadiusLaw(ed, _graph.Edges[e], (float)(_arcLen[e] + boreS + boreE), fadeS, fadeE, _limits.MaxTaperSlope);
                    for (int k = 0; k < ed.M; k++)
                    {
                        float r = law.Evaluate((float)(_arcQ[e][k] + boreS), out float f);
                        ed.RQuad[k] = r; ed.FadeQuad[k] = f; ed.WQuad[k] = _problem.EvaluateWallThickness(r);
                    }
                    // Obstacle culling must follow the curve: an edge that moved near an obstacle has to see it.
                    for (int o = 0; o < Math.Min(64, _obsCount); o++)
                    {
                        VascularObstacleSpec obs = _problem.Obstacles[o];
                        for (int k = 0; k < ed.M; k++)
                        {
                            float thr = (float)(ed.RQuad[k] * _problem.CrossSection.MaxRadiusFactor + ed.WQuad[k] + obs.RequiredClearanceMm + 12.0);
                            if (obs.Sdf.EvaluateDistanceAndGradient(_pos[e][k].ToVector3(), out _) < thr) { _obsMask[e] |= 1UL << o; break; }
                        }
                    }
                }
            }

            public VascularTopologyGraph BuildFinalGraph(double[] z)
            {
                EvaluateCore(z, null, false, 1.0, false, false, out _);
                int nc = _graph.Nodes.Count, ec = _edges.Length; var finalNodes = new VascularGraphNode[nc];
                for (int i = 0; i < nc; i++) finalNodes[i] = _posOff[i] >= 0 ? _graph.Nodes[i] with { Position = _nodeX[i].ToVector3(), Tangent = _nodeT[i].ToVector3() } : _graph.Nodes[i];
                var b0 = new double[10]; var b1 = new double[10]; var b2 = new double[10]; var finalEdges = new VascularGraphEdge[ec];
                for (int e = 0; e < ec; e++)
                {
                    EdgeData ed = _edges[e]; VascularGraphEdge orig = _graph.Edges[e]; Vec3d[] c = _ctrl[e]; int nCtrl = ed.NCtrl;
                    const int probeN = 32; var wArr = new double[probeN]; var cum = new double[probeN];
                    double dsMax = Math.Min(0.5, Math.Max(0.15, Math.Max(0.5, Math.Min(ed.StartRadiusMm, Math.Min(ed.EndRadiusMm, ed.RNom))) / 8.0));
                    for (int j = 0; j < probeN; j++)
                    {
                        EvaluateCubicBSplineBasis(nCtrl, j / (double)(probeN - 1), b0.AsSpan(0, nCtrl), b1.AsSpan(0, nCtrl), b2.AsSpan(0, nCtrl));
                        Vec3d v = default, a = default; for (int i = 0; i < nCtrl; i++) { v += b1[i] * c[i]; a += b2[i] * c[i]; }
                        double spd = Math.Sqrt(v.LengthSquared() + 1e-8), kappa = Vec3d.Cross(v, a).Length() / (spd * spd * spd + 1e-8);
                        wArr[j] = spd * (1.0 + 0.35 * 2.0 * ed.RNom * kappa); if (j > 0) cum[j] = cum[j - 1] + 0.5 * (wArr[j - 1] + wArr[j]) / (probeN - 1);
                    }
                    double totalW = cum[^1]; int nPts = Math.Clamp((int)Math.Ceiling(totalW / dsMax) + 1, 24, 240);
                    var pts = new Vector3[nPts]; var arcs = new float[nPts]; float totalLen = 0f;
                    for (int k = 0, seg = 0; k < nPts; k++)
                    {
                        double target = totalW * (k / (double)(nPts - 1)); while (seg < probeN - 2 && cum[seg + 1] < target) seg++;
                        double span = cum[seg + 1] - cum[seg], u = (seg + (span > 1e-9 ? Math.Clamp((target - cum[seg]) / span, 0.0, 1.0) : 0.0)) / (probeN - 1);
                        EvaluateCubicBSplineBasis(nCtrl, u, b0.AsSpan(0, nCtrl), b1.AsSpan(0, nCtrl), b2.AsSpan(0, nCtrl));
                        Vec3d p = default; for (int i = 0; i < nCtrl; i++) p += b0[i] * c[i];
                        pts[k] = p.ToVector3(); if (k > 0) { totalLen += Vector3.Distance(pts[k - 1], pts[k]); arcs[k] = totalLen; }
                    }
                    double boreS = _boreLen[ed.StartNodeId], boreE = _boreLen[ed.EndNodeId];
                    pts[0] = boreS > 0.0 ? _fixPos[ed.StartNodeId].ToVector3() : finalNodes[ed.StartNodeId].Position;
                    pts[^1] = boreE > 0.0 ? _fixPos[ed.EndNodeId].ToVector3() : finalNodes[ed.EndNodeId].Position;
                    if (boreS > 0.0 || boreE > 0.0)
                    {
                        pts = AddStraightPortBores(pts, finalNodes[ed.StartNodeId].Position, boreS, finalNodes[ed.EndNodeId].Position, boreE, dsMax);
                        nPts = pts.Length; arcs = new float[nPts]; totalLen = 0f;
                        for (int k = 1; k < nPts; k++) { totalLen += Vector3.Distance(pts[k - 1], pts[k]); arcs[k] = totalLen; }
                    }
                    var radii = new float[nPts]; var fades = new float[nPts];
                    bool fadeS = finalNodes[ed.StartNodeId].Kind == VascularNodeKind.Inlet, fadeE = finalNodes[ed.EndNodeId].Kind == VascularNodeKind.Outlet;
                    var law = new RadiusLaw(ed, orig, totalLen, fadeS, fadeE, _limits.MaxTaperSlope);
                    for (int k = 0; k < nPts; k++) radii[k] = law.Evaluate(arcs[k], out fades[k]);
                    finalEdges[e] = orig with { Points = pts, RadiiMm = radii, EndCircularFades = fades };
                }
                return new VascularTopologyGraph(finalNodes, finalEdges, _graph.IsTree);
            }
        }
    }
}
