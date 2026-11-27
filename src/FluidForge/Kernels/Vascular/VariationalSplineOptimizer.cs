using System;
using System.Collections.Generic;
using System.Numerics;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>
    /// Variational 3D elastic cubic B-spline optimizer using deterministic L-BFGS (m = 7)
    /// and a 3-stage Augmented Lagrangian Method (ALM) over a single differentiable energy.
    /// </summary>
    public static class VariationalSplineOptimizer
    {
        private const int LbfgsHistory = 7, ChunkSize = 4;
        private const double DegToRad = Math.PI / 180.0, Cos19Deg = 0.9455185755993168;
        private const double FdEps = 1e-3, SdfBufferMm = 0.65, SepBufferMm = 0.90;

        public static VascularTopologyGraph Optimize(VascularTopologyGraph initialGraph, VascularProblemSpec problem, VascularSynthesisOptions? options = null)
        {
            ArgumentNullException.ThrowIfNull(initialGraph); ArgumentNullException.ThrowIfNull(problem);
            options ??= VascularSynthesisOptions.Default; if (initialGraph.Edges.Count == 0) return initialGraph;
            var opt = SplineOptimizationProblem.Build(initialGraph, problem, options); double[] z = (double[])opt.InitialZ.Clone();
            RunLbfgs(opt, z, 28);
            if (opt.UpdateMultipliers(z, 5.0, true, false)) { RunLbfgs(opt, z, 28); if (opt.UpdateMultipliers(z, 4.0, true, true)) RunLbfgs(opt, z, 30); }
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
            int hCnt = 0, hHead = 0; double f = opt.Evaluate(z, g);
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
                for (int ls = 0; ls < 10; ls++) { for (int i = 0; i < n; i++) zN[i] = z[i] + step * p[i]; fN = opt.Evaluate(zN, gN); if (double.IsFinite(fN) && fN <= f + 1e-4 * step * dg) { ok = true; break; } step *= 0.5; }
                if (!ok) { if (hCnt > 0) { hCnt = 0; continue; } break; }
                double sy = 0.0, ss = 0.0, yy2 = 0.0; double[] sc = sH[hHead], yc = yH[hHead];
                for (int i = 0; i < n; i++) { double si = zN[i] - z[i], yi = gN[i] - g[i]; sc[i] = si; yc[i] = yi; sy += si * yi; ss += si * si; yy2 += yi * yi; }
                Array.Copy(zN, z, n); Array.Copy(gN, g, n); f = fN;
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
            private readonly double[] _nodeDNorm, _lamKeep, _rhoKeep, _lamObs, _rhoObs, _lamCurv, _rhoCurv, _lamCurvH, _rhoCurvH, _lamJunc, _rhoJunc;
            private readonly EdgeData[] _edges; private readonly JunctionData[] _junctions;
            private readonly Dictionary<long, double> _sepPairRho = new(64), _sepSegLam = new(128);
            private readonly HashSet<long> _sepPairHit = new(32); private double _rhoSepBase = 78.0;
            private readonly Vec3d[][] _ctrl, _gCtrl, _pos, _vel, _acc, _tan, _gPos, _gVel, _gAcc, _chMin, _chMax;
            private readonly double[][] _speed;
            private readonly Vec3d[] _jTOut = new Vec3d[16], _jGTOut = new Vec3d[16]; private readonly double[] _jNOut = new double[16];
            public int DofCount { get; } public double[] InitialZ { get; }
            private SplineOptimizationProblem(VascularTopologyGraph graph, VascularProblemSpec problem, VascularSynthesisOptions options, int dofCount, double[] initialZ, int[] posOff, int[] tanOff, Vec3d[] fixPos, Vec3d[] fixTan, EdgeData[] edges, JunctionData[] junctions, int totalSamples)
            {
                _graph = graph; _problem = problem; _options = options; _limits = problem.Limits ?? VascularHardLimits.Default;
                DofCount = dofCount; InitialZ = initialZ; _posOff = posOff; _tanOff = tanOff; _fixPos = fixPos; _fixTan = fixTan;
                _edges = edges; _junctions = junctions; _obsCount = problem.Obstacles?.Count ?? 0; int totalH = totalSamples + edges.Length;
                _lamKeep = new double[totalSamples]; _rhoKeep = new double[totalSamples]; _lamObs = new double[totalSamples * Math.Max(1, _obsCount)];
                _rhoObs = new double[totalSamples * Math.Max(1, _obsCount)]; _lamCurv = new double[totalSamples]; _rhoCurv = new double[totalSamples]; _lamCurvH = new double[totalH]; _rhoCurvH = new double[totalH];
                Array.Fill(_rhoKeep, 72.0); Array.Fill(_rhoObs, 55.0); Array.Fill(_rhoCurv, 180.0); Array.Fill(_rhoCurvH, 180.0);
                int jCnt = 0; for (int i = 0; i < junctions.Length; i++) jCnt += junctions[i].ConstraintCount;
                _lamJunc = new double[Math.Max(1, jCnt)]; _rhoJunc = new double[Math.Max(1, jCnt)]; Array.Fill(_rhoJunc, 180.0);
                int nc = graph.Nodes.Count, ec = edges.Length;
                _nodeX = new Vec3d[nc]; _nodeT = new Vec3d[nc]; _nodeDNorm = new double[nc]; _gNodeX = new Vec3d[nc]; _gNodeT = new Vec3d[nc];
                _edgeMin = new Vec3d[ec]; _edgeMax = new Vec3d[ec]; _ctrl = new Vec3d[ec][]; _gCtrl = new Vec3d[ec][]; _pos = new Vec3d[ec][];
                _vel = new Vec3d[ec][]; _acc = new Vec3d[ec][]; _tan = new Vec3d[ec][]; _speed = new double[ec][];
                _gPos = new Vec3d[ec][]; _gVel = new Vec3d[ec][]; _gAcc = new Vec3d[ec][]; _chMin = new Vec3d[ec][]; _chMax = new Vec3d[ec][];
                for (int e = 0; e < ec; e++)
                {
                    int nC = edges[e].NCtrl, m = edges[e].M, nCh = (m + ChunkSize - 1) / ChunkSize;
                    _ctrl[e] = new Vec3d[nC]; _gCtrl[e] = new Vec3d[nC]; _pos[e] = new Vec3d[m]; _vel[e] = new Vec3d[m]; _acc[e] = new Vec3d[m];
                    _tan[e] = new Vec3d[m]; _speed[e] = new double[m]; _gPos[e] = new Vec3d[m]; _gVel[e] = new Vec3d[m]; _gAcc[e] = new Vec3d[m];
                    _chMin[e] = new Vec3d[nCh]; _chMax[e] = new Vec3d[nCh];
                }
            }

            public static SplineOptimizationProblem Build(VascularTopologyGraph graph, VascularProblemSpec problem, VascularSynthesisOptions options)
            {
                VascularHardLimits limits = problem.Limits ?? VascularHardLimits.Default;
                int nc = graph.Nodes.Count, ec = graph.Edges.Count;
                var posOff = new int[nc]; var tanOff = new int[nc]; var fixPos = new Vec3d[nc]; var fixTan = new Vec3d[nc];
                var zInit = new List<double>(nc * 6 + ec * 17);
                for (int i = 0; i < nc; i++)
                {
                    VascularGraphNode node = graph.Nodes[i]; fixPos[i] = Vec3d.From(node.Position); fixTan[i] = Vec3d.From(node.Tangent).NormalizedOr(new Vec3d(1, 0, 0));
                    if (node.Kind == VascularNodeKind.Junction) { posOff[i] = zInit.Count; zInit.Add(fixPos[i].X); zInit.Add(fixPos[i].Y); zInit.Add(fixPos[i].Z); tanOff[i] = zInit.Count; zInit.Add(fixTan[i].X); zInit.Add(fixTan[i].Y); zInit.Add(fixTan[i].Z); }
                    else { posOff[i] = -1; tanOff[i] = -1; }
                }
                var edges = new EdgeData[ec]; var t0 = new double[10]; var t1 = new double[10]; var t2 = new double[10]; int sampleOff = 0;
                for (int e = 0; e < ec; e++)
                {
                    VascularGraphEdge ge = graph.Edges[e]; VascularGraphNode uN = graph.Nodes[ge.StartNodeId], vN = graph.Nodes[ge.EndNodeId];
                    double lInit = Math.Max(1.0, ComputePolylineLength(ge.Points)), rNom = Math.Max(0.5, 0.5 * (ge.StartRadiusMm + ge.EndRadiusMm)), wallNom = problem.EvaluateWallThickness((float)rNom);
                    bool hasIn = uN.Kind == VascularNodeKind.Inlet && uN.PortIndex >= 0 && uN.PortIndex < problem.Inlets.Count;
                    bool hasOut = vN.Kind == VascularNodeKind.Outlet && vN.PortIndex >= 0 && vN.PortIndex < problem.Outlets.Count;
                    double inLead = hasIn ? problem.Inlets[uN.PortIndex].StraightLeadInMm : 0.0, outLead = hasOut ? problem.Outlets[vN.PortIndex].StraightLeadInMm : 0.0;
                    Vector3 inTan = hasIn ? Vector3.Normalize(problem.Inlets[uN.PortIndex].InwardTangent) : Vector3.UnitX;
                    Vector3 outTan = hasOut ? Vector3.Normalize(problem.Outlets[vN.PortIndex].InwardTangent) : Vector3.UnitZ;

                    double hBase = Math.Min(0.25 * lInit, Math.Max(1.5, 0.5 * rNom));
                    double h0Min = inLead > 0.0 ? Math.Min(0.35 * lInit, Math.Max(hBase, 0.5 * inLead)) : hBase, h1Min = outLead > 0.0 ? Math.Min(0.35 * lInit, Math.Max(hBase, 0.5 * outLead)) : hBase;
                    if (h0Min + h1Min > 0.60 * lInit) { double sc = 0.60 * lInit / (h0Min + h1Min); h0Min *= sc; h1Min *= sc; }
                    double h0Max = Math.Max(h0Min + 1.0, 0.42 * lInit), h1Max = Math.Max(h1Min + 1.0, 0.42 * lInit);
                    int kFree = Math.Clamp((int)(lInit / 25.0) + 1, 2, 5), nCtrl = kFree + 4, mQuad = Math.Clamp((int)Math.Ceiling(lInit / 4.5), 10, 20);
                    double sSign = uN.Kind == VascularNodeKind.Outlet ? -1.0 : 1.0, eSign = vN.Kind == VascularNodeKind.Outlet ? 1.0 : -1.0;
                    double hGrev = lInit / (3.0 * (kFree + 1));
                    double h0I = Math.Clamp(hGrev, h0Min + 0.10 * (h0Max - h0Min), h0Max - 0.10 * (h0Max - h0Min));
                    double h1I = Math.Clamp(hGrev, h1Min + 0.10 * (h1Max - h1Min), h1Max - 0.10 * (h1Max - h1Min));
                    Vec3d c0 = fixPos[ge.StartNodeId], c1 = c0 + (sSign * h0I) * fixTan[ge.StartNodeId], cN1 = fixPos[ge.EndNodeId], cN2 = cN1 + (eSign * h1I) * fixTan[ge.EndNodeId];
                    Vec3d[] qInit = FitInteriorControlPoints(ge.Points, nCtrl, kFree, c0, c1, cN2, cN1);
                    bool hasBal = options.PathBalanceWeight > 1e-4f && ge.TargetLengthMm > 1.03 * lInit;
                    if (hasBal) ApplyInitialBalanceDeflection(qInit, c0, cN1, ge.TargetLengthMm, lInit, problem);
                    int hOff = zInit.Count; zInit.Add(InvSigmoid((h0I - h0Min) / (h0Max - h0Min))); zInit.Add(InvSigmoid((h1I - h1Min) / (h1Max - h1Min)));
                    int qOff = zInit.Count; for (int i = 0; i < kFree; i++) { zInit.Add(qInit[i].X); zInit.Add(qInit[i].Y); zInit.Add(qInit[i].Z); }

                    var b0 = new double[mQuad * nCtrl]; var b1 = new double[mQuad * nCtrl]; var b2 = new double[mQuad * nCtrl]; var b1H = new double[(mQuad + 1) * nCtrl]; var b2H = new double[(mQuad + 1) * nCtrl];
                    var uQ = new double[mQuad]; var rQ = new float[mQuad]; var wQ = new double[mQuad]; var fQ = new float[mQuad]; var pZone = new byte[mQuad];
                    for (int k = 0; k < mQuad; k++)
                    {
                        double u = k / (double)(mQuad - 1); uQ[k] = u;
                        EvaluateCubicBSplineBasis(nCtrl, u, t0.AsSpan(0, nCtrl), t1.AsSpan(0, nCtrl), t2.AsSpan(0, nCtrl));
                        for (int i = 0; i < nCtrl; i++) { b0[k * nCtrl + i] = t0[i]; b1[k * nCtrl + i] = t1[i]; b2[k * nCtrl + i] = t2[i]; }
                        rQ[k] = SampleFloatList(ge.RadiiMm, u, (float)rNom); wQ[k] = problem.EvaluateWallThickness(rQ[k]); fQ[k] = SampleFloatList(ge.EndCircularFades, u, 1.0f);
                        double outerEst = rQ[k] * problem.CrossSection.MaxRadiusFactor + wQ[k];
                        if (hasIn && u * lInit <= Math.Max(inLead, outerEst) - 0.5) pZone[k] = 1;
                        else if (hasOut && (1.0 - u) * lInit <= Math.Max(outLead, outerEst) - 0.5) pZone[k] = 2;
                    }
                    for (int k = 0; k < mQuad - 1; k++) { EvaluateCubicBSplineBasis(nCtrl, (k + 0.5) / (mQuad - 1), t0.AsSpan(0, nCtrl), t1.AsSpan(0, nCtrl), t2.AsSpan(0, nCtrl)); for (int i = 0; i < nCtrl; i++) { b1H[k * nCtrl + i] = t1[i]; b2H[k * nCtrl + i] = t2[i]; } }
                    ulong obsMask = 0; int oCnt = problem.Obstacles?.Count ?? 0;
                    for (int o = 0; o < oCnt; o++) { if (o >= 64) { obsMask = ulong.MaxValue; break; } var obs = problem.Obstacles![o]; float thr = (float)(rNom * problem.CrossSection.MaxRadiusFactor + wallNom + obs.RequiredClearanceMm + 22.0); for (int pk = 0; pk < ge.Points.Count; pk += Math.Max(1, ge.Points.Count / 6)) if (obs.Sdf.EvaluateDistanceAndGradient(ge.Points[pk], out _) < thr) { obsMask |= 1UL << o; break; } }
                    double minBendArc = Math.PI * Math.Max(limits.MinBendRadiusRatio * 2.0 * rNom, rNom + wallNom) + 2.0;
                    double rMid = ge.RadiiMm.Count > 2 ? ge.RadiiMm[ge.RadiiMm.Count / 2] : rNom;
                    double lMinTaper = (Math.Abs(ge.StartRadiusMm - rMid) + Math.Abs(rMid - ge.EndRadiusMm)) / Math.Max(0.05, 0.88 * limits.MaxTaperSlope);
                    edges[e] = new EdgeData(e, ge.StartNodeId, ge.EndNodeId, ge.FlowWeight, ge.StartRadiusMm, ge.EndRadiusMm, rNom, wallNom,
                        lInit, ge.TargetLengthMm, lMinTaper, hasBal, inTan, outTan, h0Min, h0Max, h1Min, h1Max, sSign, eSign, kFree, nCtrl, mQuad,
                        hOff, qOff, sampleOff, uQ, b0, b1, b2, b1H, b2H, rQ, wQ, fQ, pZone, minBendArc, obsMask);
                    sampleOff += mQuad;
                }
                var jList = new List<JunctionData>(); int jOff = 0;
                for (int i = 0; i < nc; i++)
                {
                    VascularGraphNode node = graph.Nodes[i]; if (node.Kind != VascularNodeKind.Junction || node.IncidentEdgeIds.Count < 2) continue;
                    var inc = new List<int>(2); var outg = new List<int>(4);
                    foreach (int eId in node.IncidentEdgeIds) { if (eId < 0 || eId >= ec) continue; if (edges[eId].EndNodeId == i) inc.Add(eId); else if (edges[eId].StartNodeId == i) outg.Add(eId); }
                    if (outg.Count == 0) continue;
                    double refR = inc.Count > 0 ? edges[inc[0]].RNom : 3.0; var outB1 = new double[outg.Count][];
                    for (int oi = 0; oi < outg.Count; oi++) { EdgeData ce = edges[outg[oi]]; double uP = Math.Clamp(Math.Min(0.45 * ce.LInit, Math.Max(2.0 * refR, 6.0)) / ce.LInit, 0.08, 0.45); var row = new double[ce.NCtrl]; EvaluateCubicBSplineBasis(ce.NCtrl, uP, t0.AsSpan(0, ce.NCtrl), row, t2.AsSpan(0, ce.NCtrl)); outB1[oi] = row; }
                    int cCnt = outg.Count * (outg.Count - 1) / 2 + (inc.Count > 0 ? outg.Count : 0);
                    jList.Add(new JunctionData(i, inc.Count > 0, outg.ToArray(), outB1, jOff, cCnt)); jOff += cCnt;
                }
                return new SplineOptimizationProblem(graph, problem, options, zInit.Count, zInit.ToArray(), posOff, tanOff, fixPos, fixTan, edges, jList.ToArray(), sampleOff);
            }

            public double Evaluate(double[] z, double[] gradOut) => EvaluateCore(z, gradOut, false, 1.0, false, false, out _);
            public bool UpdateMultipliers(double[] z, double rhoScale, bool localOnly, bool hardOnly = false) { EvaluateCore(z, null, true, rhoScale, localOnly, hardOnly, out bool any); return any; }
            public double ComputeSafeStep(double[] p, bool first)
            {
                double s = 1.0, lp = first ? 1.5 : 3.5, lt = first ? 0.20 : 0.35;
                for (int i = 0; i < p.Length; i++) { double a = Math.Abs(p[i]); if (a > lp) s = Math.Min(s, lp / a); }
                for (int i = 0; i < _tanOff.Length; i++) { int t = _tanOff[i]; if (t >= 0) { double a = Math.Max(Math.Abs(p[t]), Math.Max(Math.Abs(p[t + 1]), Math.Abs(p[t + 2]))); if (a > lt) s = Math.Min(s, lt / a); } }
                return s;
            }

            private double EvaluateCore(double[] z, double[]? gradOut, bool updateAlm, double rhoScale, bool localOnly, bool hardOnly, out bool anyViolated)
            {
                if (gradOut != null) Array.Clear(gradOut, 0, gradOut.Length);
                anyViolated = false; int nc = _graph.Nodes.Count, ec = _edges.Length; double energy = 0.0;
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

                double alpha = Math.Clamp(_options.BranchingAlpha, 0.15, 1.20), wLen = 0.05, wBend = 0.45, wCurvSoft = 2.0, wBal = 0.20 * Math.Clamp(_options.PathBalanceWeight, 0.0, 1.0);
                double kSoftInv = 1.0 / Math.Max(0.95, _options.MinBendRadiusRatio), kHardInv = 1.0 / Math.Max(0.88, _limits.MinBendRadiusRatio * 1.35);

                for (int e = 0; e < ec; e++)
                {
                    EdgeData ed = _edges[e]; Vec3d[] c = _ctrl[e], gc = _gCtrl[e]; Array.Clear(gc, 0, ed.NCtrl);
                    double sig0 = Sigmoid(z[ed.HandleOff]), sig1 = Sigmoid(z[ed.HandleOff + 1]);
                    double h0 = ed.H0Min + (ed.H0Max - ed.H0Min) * sig0, h1 = ed.H1Min + (ed.H1Max - ed.H1Min) * sig1;
                    c[0] = _nodeX[ed.StartNodeId]; c[1] = c[0] + (ed.StartSign * h0) * _nodeT[ed.StartNodeId];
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
                        energy += wCurvAlm * AlmPen(kdh - kHardInv, _rhoCurvH[sIdx], _lamCurvH[sIdx], 0.5, out double dkh); double dEdKh = wCurvAlm * dEdge * dkh;
                        Vec3d gVh = dEdKh * ((sInv15h / cNh) * Vec3d.Cross(ah, crh) - (3.0 * kh / s2h) * vh), gAh = dEdKh * ((sInv15h / cNh) * Vec3d.Cross(crh, vh));
                        for (int i = 0; i < nCtrl; i++) gc[i] += ed.B1H[row + i] * gVh + ed.B2H[row + i] * gAh;
                    }
                    _edgeMin[e] = eMin; _edgeMax[e] = eMax;
                    if (!updateAlm && ed.HasBalanceTarget && wBal > 0.0) { double diff = lenE - ed.TargetLengthMm, fac = wBal * diff; energy += 0.5 * wBal * diff * diff; for (int k = 0; k < m; k++) { double wq = (k == 0 || k == m - 1) ? 0.5 * du : du; _gVel[e][k] += (fac * wq / _speed[e][k]) * _vel[e][k]; } }
                    if (!updateAlm && ed.LMinTaper > 0.0 && lenE < ed.LMinTaper) { double dl = ed.LMinTaper - lenE, fac = -25.0 * dl; energy += 12.5 * dl * dl; for (int k = 0; k < m; k++) { double wq = (k == 0 || k == m - 1) ? 0.5 * du : du; _gVel[e][k] += (fac * wq / _speed[e][k]) * _vel[e][k]; } }
                    energy += EvaluateSdfTerms(e, ed, updateAlm, rhoScale, localOnly, hardOnly, ref anyViolated);
                }

                energy += EvaluateJunctionTerms(updateAlm, rhoScale, localOnly, ref anyViolated);
                energy += EvaluateSeparationTerms(updateAlm, rhoScale, localOnly, hardOnly, ref anyViolated);
                if (gradOut == null) return energy;

                for (int e = 0; e < ec; e++)
                {
                    EdgeData ed = _edges[e]; Vec3d[] gc = _gCtrl[e]; int m = ed.M, nCtrl = ed.NCtrl;
                    for (int k = 0; k < m; k++) { Vec3d gp = _gPos[e][k], gv = _gVel[e][k], ga = _gAcc[e][k]; int row = k * nCtrl; for (int i = 0; i < nCtrl; i++) gc[i] += ed.B0[row + i] * gp + ed.B1[row + i] * gv + ed.B2[row + i] * ga; }
                    double sig0 = Sigmoid(z[ed.HandleOff]), sig1 = Sigmoid(z[ed.HandleOff + 1]);
                    double h0 = ed.H0Min + (ed.H0Max - ed.H0Min) * sig0, h1 = ed.H1Min + (ed.H1Max - ed.H1Min) * sig1;
                    _gNodeX[ed.StartNodeId] += gc[0] + gc[1]; _gNodeT[ed.StartNodeId] += (ed.StartSign * h0) * gc[1];
                    gradOut[ed.HandleOff] += Vec3d.Dot(gc[1], ed.StartSign * _nodeT[ed.StartNodeId]) * (ed.H0Max - ed.H0Min) * sig0 * (1.0 - sig0);
                    for (int i = 0; i < ed.KFree; i++) { int off = ed.QOff + 3 * i; Vec3d gq = gc[i + 2]; gradOut[off] += gq.X; gradOut[off + 1] += gq.Y; gradOut[off + 2] += gq.Z; }
                    _gNodeX[ed.EndNodeId] += gc[nCtrl - 1] + gc[nCtrl - 2]; _gNodeT[ed.EndNodeId] += (ed.EndSign * h1) * gc[nCtrl - 2];
                    gradOut[ed.HandleOff + 1] += Vec3d.Dot(gc[nCtrl - 2], ed.EndSign * _nodeT[ed.EndNodeId]) * (ed.H1Max - ed.H1Min) * sig1 * (1.0 - sig1);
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
                        bool pSc = (ed.PortZone[k] == 1 && Vector3.Dot(grad, ed.InletPortTan) > 0.5f) || (ed.PortZone[k] == 2 && Vector3.Dot(grad, ed.OutletPortTan) > 0.5f);
                        double outerR = _problem.CrossSection.Radius(rf, -grad, tf, fade) + wall;
                        double dotNT = pSc ? Math.Clamp(Vec3d.Dot(Vec3d.From(grad), t), -1.0, 1.0) : 0.0, sinT = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - dotNT * dotNT) + 1e-4) : 1.0;
                        double v = outerR * sinT + keepM - d;
                        if (updateAlm) { if (v > vThr) { anyViolated = true; _lamKeep[sIdx] = Math.Min(1e4, _lamKeep[sIdx] + _rhoKeep[sIdx] * v); _rhoKeep[sIdx] = Math.Min(1e4, _rhoKeep[sIdx] * rhoScale); } else if (!localOnly) _rhoKeep[sIdx] = Math.Min(1e4, _rhoKeep[sIdx] * rhoScale); }
                        else if (v > 0.0) { energy += AlmPen(v, _rhoKeep[sIdx], _lamKeep[sIdx], 0.5, out double dEdv); AccumSdfGrad(e, k, p, t, rf, fade, wall, keepM, grad, dEdv, nonCirc, true, -1, pSc, outerR, dotNT, sinT); }
                    }
                    for (int o = 0; o < _obsCount; o++)
                    {
                        if (o < 64 && (ed.ObsMask & (1UL << o)) == 0) continue;
                        VascularObstacleSpec obs = _problem.Obstacles[o]; float dF = obs.Sdf.EvaluateDistanceAndGradient(pf, out Vector3 grad);
                        double d = dF + Vec3d.Dot(dpSub, Vec3d.From(grad)), margin = obs.RequiredClearanceMm + SdfBufferMm;
                        double v = _problem.CrossSection.Radius(rf, -grad, tf, fade) + wall + margin - d; int oIdx = sIdx * _obsCount + o;
                        if (updateAlm) { if (v > vThr) { anyViolated = true; _lamObs[oIdx] = Math.Min(1e4, _lamObs[oIdx] + _rhoObs[oIdx] * v); _rhoObs[oIdx] = Math.Min(1e4, _rhoObs[oIdx] * rhoScale); } else if (!localOnly) _rhoObs[oIdx] = Math.Min(1e4, _rhoObs[oIdx] * rhoScale); }
                        else if (v > 0.0) { energy += AlmPen(v, _rhoObs[oIdx], _lamObs[oIdx], 0.5, out double dEdv); AccumSdfGrad(e, k, p, t, rf, fade, wall, margin, grad, dEdv, nonCirc, false, o, false, 0.0, 0.0, 1.0); }
                    }
                }
                return energy;
            }

            private void AccumSdfGrad(int e, int k, Vec3d p, Vec3d t, float rf, float fade, double wall, double margin, Vector3 gradSdf, double dEdv, bool nonCirc, bool isKeepIn, int obsIdx, bool pSc, double outerR, double dotNT, double sinT)
            {
                if (!nonCirc)
                {
                    Vec3d n = Vec3d.From(gradSdf); _gPos[e][k] += (-dEdv) * n;
                    if (pSc) { Vec3d gT = (dEdv * outerR * (-dotNT / sinT)) * n; _gVel[e][k] += (gT - Vec3d.Dot(gT, t) * t) / _speed[e][k]; }
                    return;
                }
                Vector3 tf = t.ToVector3(), negG = -gradSdf; Vec3d gN = Vec3d.From(gradSdf);
                _gPos[e][k] += dEdv * CentralFd3(p, xp => { Vector3 xpf = xp.ToVector3(); float dF = isKeepIn ? _problem.KeepIn.EvaluateDistanceAndGradient(xpf, out Vector3 g) : _problem.Obstacles[obsIdx].Sdf.EvaluateDistanceAndGradient(xpf, out g); double d = dF + Vec3d.Dot(xp - Vec3d.From(xpf), Vec3d.From(g)); double st = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - Math.Pow(Math.Clamp(Vec3d.Dot(Vec3d.From(g), t), -1.0, 1.0), 2)) + 1e-4) : 1.0; return (_problem.CrossSection.Radius(rf, -g, tf, fade) + wall) * st + margin - d; });
                Vec3d gT2 = dEdv * CentralFd3(t, tp => { Vec3d tu = tp.NormalizedOr(t); double st = pSc ? Math.Sqrt(Math.Max(0.0, 1.0 - Math.Pow(Math.Clamp(Vec3d.Dot(gN, tu), -1.0, 1.0), 2)) + 1e-4) : 1.0; return (_problem.CrossSection.Radius(rf, negG, tu.ToVector3(), fade) + wall) * st; });
                _gVel[e][k] += (gT2 - Vec3d.Dot(gT2, t) * t) / _speed[e][k];
            }

            private double EvaluateJunctionTerms(bool updateAlm, double rhoScale, bool localOnly, ref bool anyViolated)
            {
                double energy = 0.0, cosTgt = Math.Cos(Math.Clamp(_options.TargetBranchAngleDeg, 22.0, 85.0) * DegToRad);
                for (int ji = 0; ji < _junctions.Length; ji++)
                {
                    JunctionData jd = _junctions[ji]; int outCnt = Math.Min(_jTOut.Length, jd.OutEdgeIds.Length);
                    for (int oi = 0; oi < outCnt; oi++) { EdgeData ce = _edges[jd.OutEdgeIds[oi]]; Vec3d vp = default; for (int i = 0; i < ce.NCtrl; i++) vp += jd.OutPeelB1[oi][i] * _ctrl[ce.Id][i]; double norm = Math.Sqrt(vp.LengthSquared() + 1e-8); _jTOut[oi] = vp / norm; _jNOut[oi] = norm; _jGTOut[oi] = default; }
                    int cIdx = jd.ConstraintOffset;
                    for (int a = 0; a < outCnt; a++)
                        for (int b = a + 1; b < outCnt; b++, cIdx++)
                        {
                            double cosAB = Vec3d.Dot(_jTOut[a], _jTOut[b]), vMin = cosAB - Cos19Deg;
                            if (updateAlm) { if (vMin > 0.01) { anyViolated = true; _lamJunc[cIdx] = Math.Min(1e4, _lamJunc[cIdx] + _rhoJunc[cIdx] * vMin); _rhoJunc[cIdx] *= rhoScale; } else if (!localOnly) _rhoJunc[cIdx] *= rhoScale; continue; }
                            double diff = cosAB - cosTgt, dEdC = 1.0 * diff; energy += 0.5 * diff * diff;
                            if (vMin > 0.0) { energy += AlmPen(vMin, _rhoJunc[cIdx], _lamJunc[cIdx], 2.0, out double dc); dEdC += dc; }
                            _jGTOut[a] += dEdC * _jTOut[b]; _jGTOut[b] += dEdC * _jTOut[a];
                        }
                    if (jd.HasIncoming)
                    {
                        Vec3d tIn = _nodeT[jd.NodeId];
                        for (int oi = 0; oi < outCnt; oi++, cIdx++)
                        {
                            double cosTurn = Vec3d.Dot(tIn, _jTOut[oi]), v90 = 0.087 - cosTurn;
                            if (updateAlm) { if (v90 > 0.01) { anyViolated = true; _lamJunc[cIdx] = Math.Min(1e4, _lamJunc[cIdx] + _rhoJunc[cIdx] * v90); _rhoJunc[cIdx] *= rhoScale; } else if (!localOnly) _rhoJunc[cIdx] *= rhoScale; continue; }
                            double dEdC = 0.0;
                            if (cosTurn < 0.5) { double v60 = 0.5 - cosTurn; energy += 1.0 * v60 * v60; dEdC -= 2.0 * v60; }
                            if (v90 > 0.0) { energy += AlmPen(v90, _rhoJunc[cIdx], _lamJunc[cIdx], 0.5, out double dc); dEdC -= dc; }
                            _gNodeT[jd.NodeId] += dEdC * _jTOut[oi]; _jGTOut[oi] += dEdC * tIn;
                        }
                    }
                    if (!updateAlm)
                        for (int oi = 0; oi < outCnt; oi++) { EdgeData ce = _edges[jd.OutEdgeIds[oi]]; Vec3d gV = (_jGTOut[oi] - Vec3d.Dot(_jGTOut[oi], _jTOut[oi]) * _jTOut[oi]) / _jNOut[oi]; for (int i = 0; i < ce.NCtrl; i++) _gCtrl[ce.Id][i] += jd.OutPeelB1[oi][i] * gV; }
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
                                if ((ea.UQuad[kb] - ea.UQuad[ka]) * ea.LInit > ea.MinBendArcThresh) energy += EvalPairSep(i, ka, i, kb, gapTgt, nonCirc, updateAlm, sThr, ref anyViolated);
                        }
                    for (int j = i + 1; j < ec; j++)
                    {
                        EdgeData eb = _edges[j]; double pairPad = (ea.RNom + eb.RNom) * maxRF + gapTgt + 2.0;
                        if (!AabbOverlaps(_edgeMin[i], _edgeMax[i], _edgeMin[j], _edgeMax[j], pairPad)) continue;
                        bool shS = ea.StartNodeId == eb.StartNodeId, shE = ea.EndNodeId == eb.EndNodeId, eS = ea.EndNodeId == eb.StartNodeId, sE = eb.EndNodeId == ea.StartNodeId;
                        double rSum = ea.RNom + eb.RNom, rtSum = rSum + ea.WallNom + eb.WallNom;
                        double sibC = 0.85 * Math.Max(2.5 * rSum, 1.25 * Math.Sqrt(2.0 * Math.Max(1.0, _limits.MinBendRadiusRatio * 2.0 * Math.Min(ea.RNom, eb.RNom)) * rtSum)), chC = 0.85 * 1.5 * rtSum;
                        int mb = eb.M - 1, cbCnt = _chMin[j].Length;
                        for (int ca = 0; ca < caCnt; ca++)
                            for (int cb = 0; cb < cbCnt; cb++)
                            {
                                if (!AabbOverlaps(_chMin[i][ca], _chMax[i][ca], _chMin[j][cb], _chMax[j][cb], pairPad)) continue;
                                int a0 = ca * ChunkSize, a1 = Math.Min(ma, a0 + ChunkSize), b0 = cb * ChunkSize, b1 = Math.Min(mb, b0 + ChunkSize);
                                for (int ka = a0; ka < a1; ka++)
                                {
                                    double arcA = 0.5 * (ea.UQuad[ka] + ea.UQuad[ka + 1]) * ea.LInit, arcAE = ea.LInit - arcA;
                                    for (int kb = b0; kb < b1; kb++)
                                    {
                                        double arcB = 0.5 * (eb.UQuad[kb] + eb.UQuad[kb + 1]) * eb.LInit, arcBE = eb.LInit - arcB;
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

            public VascularTopologyGraph BuildFinalGraph(double[] z)
            {
                EvaluateCore(z, null, false, 1.0, false, false, out _);
                int nc = _graph.Nodes.Count, ec = _edges.Length; var finalNodes = new VascularGraphNode[nc];
                for (int i = 0; i < nc; i++) finalNodes[i] = _posOff[i] >= 0 ? _graph.Nodes[i] with { Position = _nodeX[i].ToVector3(), Tangent = _nodeT[i].ToVector3() } : _graph.Nodes[i];
                var b0 = new double[10]; var b1 = new double[10]; var b2 = new double[10]; var finalEdges = new VascularGraphEdge[ec]; float slopeSafe = 0.90f * _limits.MaxTaperSlope;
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
                    pts[0] = finalNodes[ed.StartNodeId].Position; pts[^1] = finalNodes[ed.EndNodeId].Position;
                    var radii = new float[nPts]; var fades = new float[nPts];
                    float safeLen = MathF.Max(1e-3f, totalLen), rStart = (float)ed.StartRadiusMm, rEnd = (float)ed.EndRadiusMm;
                    float rNom = orig.RadiiMm.Count > 2 ? orig.RadiiMm[orig.RadiiMm.Count / 2] : (float)ed.RNom;
                    float drS = MathF.Abs(rStart - rNom), drE = MathF.Abs(rNom - rEnd);
                    float lS = drS > 1e-4f ? MathF.Max(1.8f * rNom, (1.5f / slopeSafe) * drS) : 0f, lE = drE > 1e-4f ? MathF.Max(1.8f * rEnd, (1.5f / slopeSafe) * drE) : 0f;
                    if (lS + lE > 0.98f * safeLen && drS + drE > 1e-4f) { lS = 0.98f * safeLen * (drS / (drS + drE)); lE = 0.98f * safeLen - lS; }
                    bool linS = lS > 1e-4f && 1.5f * drS / lS > _limits.MaxTaperSlope * 0.95f, linE = lE > 1e-4f && 1.5f * drE / lE > _limits.MaxTaperSlope * 0.95f;
                    bool fadeS = finalNodes[ed.StartNodeId].Kind == VascularNodeKind.Inlet, fadeE = finalNodes[ed.EndNodeId].Kind == VascularNodeKind.Outlet;
                    for (int k = 0; k < nPts; k++)
                    {
                        float s = arcs[k], r = rNom;
                        if (lS > 1e-4f && s < lS) { float t = Math.Clamp(s / lS, 0f, 1f); r = rStart + (rNom - rStart) * (linS ? t : CrossSectionSpec.SmoothStep(t)); }
                        else if (lE > 1e-4f && safeLen - s < lE) { float t = Math.Clamp((s - (safeLen - lE)) / lE, 0f, 1f); r = rNom + (rEnd - rNom) * (linE ? t : CrossSectionSpec.SmoothStep(t)); }
                        radii[k] = r; float uN = s / safeLen;
                        fades[k] = (fadeS ? CrossSectionSpec.SmoothStep(uN / 0.12f) : 1.0f) * (fadeE ? 1.0f - CrossSectionSpec.SmoothStep((uN - 0.82f) / 0.18f) : 1.0f);
                    }
                    finalEdges[e] = orig with { Points = pts, RadiiMm = radii, EndCircularFades = fades };
                }
                return new VascularTopologyGraph(finalNodes, finalEdges, _graph.IsTree);
            }
        }

        private static void ClosestSegmentParams(Vec3d p1, Vec3d q1, Vec3d p2, Vec3d q2, out double s, out double t)
        {
            Vec3d d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2; double a = d1.LengthSquared(), e = d2.LengthSquared(), f = Vec3d.Dot(d2, r);
            if (a <= 1e-12 && e <= 1e-12) { s = 0.0; t = 0.0; return; }
            if (a <= 1e-12) { s = 0.0; t = Math.Clamp(f / e, 0.0, 1.0); return; }
            double c = Vec3d.Dot(d1, r); if (e <= 1e-12) { t = 0.0; s = Math.Clamp(-c / a, 0.0, 1.0); return; }
            double b = Vec3d.Dot(d1, d2), denom = a * e - b * b; s = denom > 1e-12 ? Math.Clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0; t = (b * s + f) / e;
            if (t < 0.0) { t = 0.0; s = Math.Clamp(-c / a, 0.0, 1.0); } else if (t > 1.0) { t = 1.0; s = Math.Clamp((b - c) / a, 0.0, 1.0); }
        }
        private static Vec3d CentralFd3(Vec3d x, Func<Vec3d, double> fn) => new((fn(x + new Vec3d(FdEps, 0, 0)) - fn(x - new Vec3d(FdEps, 0, 0))) / (2.0 * FdEps), (fn(x + new Vec3d(0, FdEps, 0)) - fn(x - new Vec3d(0, FdEps, 0))) / (2.0 * FdEps), (fn(x + new Vec3d(0, 0, FdEps)) - fn(x - new Vec3d(0, 0, FdEps))) / (2.0 * FdEps));
        private static void EvaluateCubicBSplineBasis(int nCtrl, double u, Span<double> b0, Span<double> b1, Span<double> b2)
        {
            const int p = 3; int nKnots = nCtrl + p + 1, nSpans = nCtrl - p; Span<double> t = stackalloc double[nKnots];
            for (int i = 0; i <= p; i++) t[i] = 0.0; for (int i = 1; i < nSpans; i++) t[p + i] = i / (double)nSpans; for (int i = nCtrl; i < nKnots; i++) t[i] = 1.0;
            Span<double> n0 = stackalloc double[nCtrl + 3]; Span<double> n1 = stackalloc double[nCtrl + 2]; Span<double> n2 = stackalloc double[nCtrl + 1]; Span<double> d1N2 = stackalloc double[nCtrl + 1];
            n0.Clear(); n1.Clear(); n2.Clear(); b0.Clear(); b1.Clear(); b2.Clear();
            double uc = Math.Clamp(u, 0.0, 1.0); n0[uc >= 1.0 ? nCtrl - 1 : p + Math.Min(nSpans - 1, (int)(uc * nSpans))] = 1.0;
            for (int i = 0; i < nCtrl + 2; i++) { double d1 = t[i + 1] - t[i], d2 = t[i + 2] - t[i + 1]; n1[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n0[i] : 0.0) + (d2 > 0.0 ? (t[i + 2] - uc) / d2 * n0[i + 1] : 0.0); }
            for (int i = 0; i < nCtrl + 1; i++) { double d1 = t[i + 2] - t[i], d2 = t[i + 3] - t[i + 1]; n2[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n1[i] : 0.0) + (d2 > 0.0 ? (t[i + 3] - uc) / d2 * n1[i + 1] : 0.0); d1N2[i] = 2.0 * ((d1 > 0.0 ? n1[i] / d1 : 0.0) - (d2 > 0.0 ? n1[i + 1] / d2 : 0.0)); }
            for (int i = 0; i < nCtrl; i++) { double d1 = t[i + 3] - t[i], d2 = t[i + 4] - t[i + 1]; b0[i] = (d1 > 0.0 ? (uc - t[i]) / d1 * n2[i] : 0.0) + (d2 > 0.0 ? (t[i + 4] - uc) / d2 * n2[i + 1] : 0.0); b1[i] = 3.0 * ((d1 > 0.0 ? n2[i] / d1 : 0.0) - (d2 > 0.0 ? n2[i + 1] / d2 : 0.0)); b2[i] = 3.0 * ((d1 > 0.0 ? d1N2[i] / d1 : 0.0) - (d2 > 0.0 ? d1N2[i + 1] / d2 : 0.0)); }
        }
        private static Vec3d[] FitInteriorControlPoints(IReadOnlyList<Vector3> pts, int nCtrl, int kFree, Vec3d c0, Vec3d c1, Vec3d cN2, Vec3d cN1)
        {
            const int S = 20; var ata = new double[kFree, kFree]; var bx = new double[kFree]; var by = new double[kFree]; var bz = new double[kFree];
            Span<double> b0 = stackalloc double[nCtrl]; Span<double> b1 = stackalloc double[nCtrl]; Span<double> b2 = stackalloc double[nCtrl];
            for (int s = 0; s < S; s++)
            {
                double u = (s + 0.5) / S; EvaluateCubicBSplineBasis(nCtrl, u, b0, b1, b2);
                Vec3d tgt = SamplePolyline(pts, u) - (b0[0] * c0 + b0[1] * c1 + b0[nCtrl - 2] * cN2 + b0[nCtrl - 1] * cN1);
                for (int r = 0; r < kFree; r++) { double br = b0[r + 2]; bx[r] += br * tgt.X; by[r] += br * tgt.Y; bz[r] += br * tgt.Z; for (int col = 0; col < kFree; col++) ata[r, col] += br * b0[col + 2]; }
            }
            for (int r = 0; r < kFree; r++) ata[r, r] += 1e-4;
            double[] qx = SolveLinear(ata, bx), qy = SolveLinear(ata, by), qz = SolveLinear(ata, bz);
            var res = new Vec3d[kFree]; for (int i = 0; i < kFree; i++) res[i] = new Vec3d(qx[i], qy[i], qz[i]); return res;
        }
        private static void ApplyInitialBalanceDeflection(Vec3d[] qInit, Vec3d c0, Vec3d cN1, double tgtL, double lInit, VascularProblemSpec problem)
        {
            Vec3d chord = (cN1 - c0).NormalizedOr(new Vec3d(1, 0, 0)), up = Vec3d.From(problem.RoutingUpAxis).NormalizedOr(new Vec3d(0, 0, 1));
            Vec3d lat1 = Vec3d.Cross(chord, up); if (lat1.LengthSquared() < 1e-4) lat1 = Vec3d.Cross(chord, new Vec3d(0, 1, 0));
            lat1 = lat1.NormalizedOr(new Vec3d(0, 1, 0)); Vec3d lat2 = Vec3d.Cross(chord, lat1).NormalizedOr(new Vec3d(0, 0, 1)), mid = 0.5 * (c0 + cN1), bestDir = lat1;
            float bestClr = float.NegativeInfinity; Span<Vec3d> cand = stackalloc Vec3d[] { lat1, -lat1, lat2, -lat2 };
            for (int i = 0; i < cand.Length; i++)
            {
                Vector3 pr = (mid + 3.0 * cand[i]).ToVector3(); float clr = problem.KeepIn != null ? problem.KeepIn.EvaluateDistanceAndGradient(pr, out _) : 100f;
                for (int o = 0; o < problem.Obstacles.Count; o++) clr = MathF.Min(clr, problem.Obstacles[o].Sdf.EvaluateDistanceAndGradient(pr, out _) - problem.Obstacles[o].RequiredClearanceMm);
                if (clr > bestClr) { bestClr = clr; bestDir = cand[i]; }
            }
            double amp = Math.Min(4.0, 0.18 * Math.Sqrt(Math.Max(0.0, tgtL * tgtL - lInit * lInit)));
            for (int i = 0; i < qInit.Length; i++) qInit[i] += (amp * Math.Sin(Math.PI * (i + 1) / (qInit.Length + 1))) * bestDir;
        }
        private static double[] SolveLinear(double[,] aIn, double[] bIn)
        {
            int n = bIn.Length; var a = (double[,])aIn.Clone(); var b = (double[])bIn.Clone();
            for (int k = 0; k < n; k++)
            {
                int piv = k; for (int i = k + 1; i < n; i++) if (Math.Abs(a[i, k]) > Math.Abs(a[piv, k])) piv = i;
                if (piv != k) { for (int j = k; j < n; j++) (a[k, j], a[piv, j]) = (a[piv, j], a[k, j]); (b[k], b[piv]) = (b[piv], b[k]); }
                double diag = Math.Abs(a[k, k]) > 1e-12 ? a[k, k] : 1e-12;
                for (int i = k + 1; i < n; i++) { double f = a[i, k] / diag; for (int j = k + 1; j < n; j++) a[i, j] -= f * a[k, j]; b[i] -= f * b[k]; }
            }
            var x = new double[n]; for (int i = n - 1; i >= 0; i--) { double s = b[i]; for (int j = i + 1; j < n; j++) s -= a[i, j] * x[j]; x[i] = s / (Math.Abs(a[i, i]) > 1e-12 ? a[i, i] : 1e-12); }
            return x;
        }
        private static double ComputePolylineLength(IReadOnlyList<Vector3> pts) { double s = 0.0; for (int i = 1; i < pts.Count; i++) s += Vector3.Distance(pts[i - 1], pts[i]); return s; }
        private static Vec3d SamplePolyline(IReadOnlyList<Vector3> pts, double u) { if (pts.Count == 0) return default; if (pts.Count == 1) return Vec3d.From(pts[0]); double total = ComputePolylineLength(pts); if (total <= 1e-6) return Vec3d.From(pts[0]); double target = Math.Clamp(u, 0.0, 1.0) * total, acc = 0.0; for (int i = 1; i < pts.Count; i++) { double ds = Vector3.Distance(pts[i - 1], pts[i]); if (acc + ds >= target && ds > 1e-6) return Vec3d.From(Vector3.Lerp(pts[i - 1], pts[i], (float)((target - acc) / ds))); acc += ds; } return Vec3d.From(pts[^1]); }
        private static float SampleFloatList(IReadOnlyList<float> vals, double u, float fallback) { if (vals == null || vals.Count == 0) return fallback; if (vals.Count == 1) return vals[0]; double pos = Math.Clamp(u, 0.0, 1.0) * (vals.Count - 1); int i0 = Math.Min(vals.Count - 2, (int)pos); return vals[i0] + (float)(pos - i0) * (vals[i0 + 1] - vals[i0]); }
        private static double Sigmoid(double x) => x >= 0.0 ? 1.0 / (1.0 + Math.Exp(-x)) : Math.Exp(x) / (1.0 + Math.Exp(x));
        private static double InvSigmoid(double p) { double c = Math.Clamp(p, 1e-4, 1.0 - 1e-4); return Math.Log(c / (1.0 - c)); }
        private static long PackSepKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
        private static bool AabbOverlaps(Vec3d a0, Vec3d a1, Vec3d b0, Vec3d b1, double p) => a0.X - p <= b1.X && a1.X + p >= b0.X && a0.Y - p <= b1.Y && a1.Y + p >= b0.Y && a0.Z - p <= b1.Z && a1.Z + p >= b0.Z;
        private sealed record EdgeData(int Id, int StartNodeId, int EndNodeId, double FlowWeight, double StartRadiusMm, double EndRadiusMm, double RNom, double WallNom,
            double LInit, double TargetLengthMm, double LMinTaper, bool HasBalanceTarget, Vector3 InletPortTan, Vector3 OutletPortTan,
            double H0Min, double H0Max, double H1Min, double H1Max, double StartSign, double EndSign, int KFree, int NCtrl, int M,
            int HandleOff, int QOff, int SampleOffset, double[] UQuad, double[] B0, double[] B1, double[] B2, double[] B1H, double[] B2H, float[] RQuad, double[] WQuad, float[] FadeQuad, byte[] PortZone, double MinBendArcThresh, ulong ObsMask);
        private sealed record JunctionData(int NodeId, bool HasIncoming, int[] OutEdgeIds, double[][] OutPeelB1, int ConstraintOffset, int ConstraintCount);
        private readonly struct Vec3d
        {
            public readonly double X, Y, Z; public Vec3d(double x, double y, double z) { X = x; Y = y; Z = z; }
            public static Vec3d From(Vector3 v) => new(v.X, v.Y, v.Z); public Vector3 ToVector3() => new((float)X, (float)Y, (float)Z);
            public double LengthSquared() => X * X + Y * Y + Z * Z; public double Length() => Math.Sqrt(LengthSquared());
            public Vec3d NormalizedOr(Vec3d fb) { double l = Length(); return l > 1e-12 ? this / l : fb; }
            public static double Dot(Vec3d a, Vec3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            public static Vec3d Cross(Vec3d a, Vec3d b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
            public static Vec3d Min(Vec3d a, Vec3d b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
            public static Vec3d Max(Vec3d a, Vec3d b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
            public static Vec3d operator +(Vec3d a, Vec3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z); public static Vec3d operator -(Vec3d a, Vec3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Vec3d operator -(Vec3d a) => new(-a.X, -a.Y, -a.Z); public static Vec3d operator *(double s, Vec3d a) => new(s * a.X, s * a.Y, s * a.Z); public static Vec3d operator /(Vec3d a, double s) => new(a.X / s, a.Y / s, a.Z / s);
        }
    }
}
