using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading.Tasks;

namespace FluidForge.Kernels.Vascular
{
    /// <summary>Snapshot of a multi-source geodesic distance field for fast distance, nearest-source, and path queries.</summary>
    public sealed class GeodesicDistanceField
    {
        private readonly VascularGeodesicField _owner;
        private readonly Vector3[] _sources;
        private readonly float[] _distances;
        private readonly int[] _nearestSource, _parent;
        private readonly Vector3 _origin;
        private readonly float _invH;
        private readonly int _nx, _ny, _nz;

        internal GeodesicDistanceField(
            VascularGeodesicField owner, Vector3[] sources, float[] distances, int[] nearestSource, int[] parent,
            Vector3 origin, float cellSizeMm, int nx, int ny, int nz)
        {
            _owner = owner; _sources = sources; _distances = distances; _nearestSource = nearestSource; _parent = parent;
            _origin = origin; _invH = 1.0f / cellSizeMm; _nx = nx; _ny = ny; _nz = nz;
        }

        public float SampleDistance(Vector3 pos) => _distances[ToCellIndex(pos)];
        public int NearestSourceIndex(Vector3 pos) => _nearestSource[ToCellIndex(pos)];

        /// <summary>Extracts a string-pulled 3D geodesic from the nearest source to <paramref name="target"/> without re-running Dijkstra.</summary>
        public IReadOnlyList<Vector3> ExtractPathTo(Vector3 target, float requiredClearanceMm)
        {
            int goalIdx = ToCellIndex(target), srcIdx = _nearestSource[goalIdx];
            if (srcIdx < 0 || !float.IsFinite(_distances[goalIdx]))
                return _sources.Length > 0 ? new[] { _sources[0], target } : new[] { target };
            var raw = new List<Vector3>(64);
            for (int trace = goalIdx; trace >= 0; trace = _parent[trace]) raw.Add(_owner.CellPos(trace));
            raw.Reverse();
            if (raw.Count < 2) return new[] { _sources[srcIdx], target };
            raw[0] = _sources[srcIdx]; raw[^1] = target;
            return _owner.ProjectAndStringPull(raw, requiredClearanceMm);
        }

        private int ToCellIndex(Vector3 pos) =>
            (Math.Clamp((int)MathF.Round((pos.Z - _origin.Z) * _invH), 0, _nz - 1) * _ny +
             Math.Clamp((int)MathF.Round((pos.Y - _origin.Y) * _invH), 0, _ny - 1)) * _nx +
             Math.Clamp((int)MathF.Round((pos.X - _origin.X) * _invH), 0, _nx - 1);
    }

    /// <summary>Adaptive 3D clearance grid with 26-neighbor A* / multi-source Dijkstra and analytic 3D string-pulling.</summary>
    public sealed class VascularGeodesicField : IVascularGeodesicField
    {
        private readonly VascularProblemSpec _problem;
        private readonly VascularObstacleSpec[] _obstacles;
        private readonly ISdfCostModifier[] _modifiers;
        private readonly Vector3 _origin;
        private readonly float _h, _invH;
        private readonly int _nx, _ny, _nz, _nxy, _total;
        private readonly (int Dx, int Dy, int Dz, int DeltaIdx, float StepDist)[] _neighbors26;
        private readonly float[] _phiObs, _phiClear, _costMod, _upNorm, _gScore, _cellCost, _heapKey;
        private readonly int[] _visitStamp, _closedStamp, _costStamp, _parent, _sourceIdx, _heapIdx, _heapPos;
        private int _stamp, _heapCount;

        public float CellSizeMm => _h;

        public VascularGeodesicField(VascularProblemSpec problem)
        {
            _problem = problem ?? throw new ArgumentNullException(nameof(problem));
            _obstacles = problem.Obstacles is { Count: > 0 } oList ? CopyToArray(oList) : Array.Empty<VascularObstacleSpec>();
            _modifiers = problem.CostModifiers is { Count: > 0 } mList ? CopyToArray(mList) : Array.Empty<ISdfCostModifier>();

            VascularBounds3 rawBounds = problem.KeepIn.Bounds;
            _h = Math.Clamp(rawBounds.DiagonalLength / 75.0f, 2.0f, 4.5f);
            _invH = 1.0f / _h;

            VascularBounds3 padded = rawBounds.Expand(_h);
            _origin = padded.Min;
            _nx = Math.Max(2, (int)MathF.Ceiling(padded.Size.X * _invH) + 1);
            _ny = Math.Max(2, (int)MathF.Ceiling(padded.Size.Y * _invH) + 1);
            _nz = Math.Max(2, (int)MathF.Ceiling(padded.Size.Z * _invH) + 1);
            _nxy = _nx * _ny;
            _total = _nxy * _nz;
            _neighbors26 = BuildNeighbors26(_nx, _nxy, _h);

            _phiObs = new float[_total]; _phiClear = new float[_total];
            _costMod = new float[_total]; _upNorm = new float[_total]; _gScore = new float[_total];
            _cellCost = new float[_total]; _heapKey = new float[_total];
            _visitStamp = new int[_total]; _closedStamp = new int[_total]; _costStamp = new int[_total];
            _parent = new int[_total]; _sourceIdx = new int[_total]; _heapIdx = new int[_total]; _heapPos = new int[_total];

            Vector3 upAxis = problem.RoutingUpAxis.LengthSquared() > 1e-8f ? Vector3.Normalize(problem.RoutingUpAxis) : Vector3.UnitZ;
            Vector3 domainCenter = rawBounds.Center;
            float invUpSpan = 1.0f / MathF.Max(1.0f, 0.5f * (
                MathF.Abs(upAxis.X) * rawBounds.Size.X + MathF.Abs(upAxis.Y) * rawBounds.Size.Y + MathF.Abs(upAxis.Z) * rawBounds.Size.Z));

            int obsCount = _obstacles.Length, modCount = _modifiers.Length;
            ISdfKeepIn keepIn = problem.KeepIn;

            Parallel.For(0, _nz, iz =>
            {
                float z = _origin.Z + iz * _h;
                int zOff = iz * _ny;
                for (int iy = 0; iy < _ny; iy++)
                {
                    float y = _origin.Y + iy * _h;
                    int zyOff = (zOff + iy) * _nx;
                    for (int ix = 0; ix < _nx; ix++)
                    {
                        int idx = zyOff + ix;
                        Vector3 p = new(_origin.X + ix * _h, y, z);
                        float phiK = keepIn.EvaluateDistanceAndGradient(p, out _);
                        if (phiK < -_h) { _phiObs[idx] = -1e4f; _phiClear[idx] = phiK; continue; }

                        _upNorm[idx] = Math.Clamp(Vector3.Dot(p - domainCenter, upAxis) * invUpSpan, -1f, 1f);
                        float phiO = 1e4f;
                        for (int o = 0; o < obsCount; o++)
                        {
                            float d = _obstacles[o].Sdf.EvaluateDistanceAndGradient(p, out _) - _obstacles[o].RequiredClearanceMm;
                            if (d < phiO) phiO = d;
                        }
                        _phiObs[idx] = phiO;
                        _phiClear[idx] = MathF.Min(phiK, phiO);

                        float cMod = 0f;
                        for (int m = 0; m < modCount; m++) cMod += MathF.Max(0f, _modifiers[m].EvaluateCostMultiplier(p));
                        _costMod[idx] = cMod;
                    }
                }
            });
        }

        public IReadOnlyList<Vector3> FindPath(Vector3 start, Vector3 end, float requiredClearanceMm, float overpassBias = 0f)
        {
            float bias = Math.Clamp(overpassBias, -1f, 1f);
            bool hasBias = MathF.Abs(bias) > 1e-4f;
            if (HasClearLineOfSight(start, end, requiredClearanceMm) && (MathF.Abs(bias) < 0.05f || !HasNearbyObstacle(start, end, 22.0f)))
                return new[] { start, end };

            int startIdx = WorldToCellIndex(start), goalIdx = WorldToCellIndex(end);
            if (startIdx == goalIdx) return new[] { start, end };

            int stamp = NextStamp();
            _heapCount = 0;
            _visitStamp[startIdx] = stamp; _gScore[startIdx] = 0f; _parent[startIdx] = -1;

            float minCostMul = hasBias ? 0.25f : 1.0f;
            float invSafeReq = 1.0f / MathF.Max(1.0f, requiredClearanceMm);
            float inv3SafeReq = invSafeReq * (1.0f / 3.0f);
            float blockThresh = -0.5f * _h;
            float hMul = 1.25f * minCostMul * _h;
            IndexToCoords(goalIdx, out int gx, out int gy, out int gz);
            HeapPushOrDecrease(startIdx, minCostMul * Vector3.Distance(CellPos(startIdx), CellPos(gx, gy, gz)), isNew: true);

            bool found = false;
            var neighbors = _neighbors26;
            while (_heapCount > 0)
            {
                int cur = HeapPop();
                _closedStamp[cur] = stamp;
                if (cur == goalIdx) { found = true; break; }

                float curG = _gScore[cur];
                IndexToCoords(cur, out int cx, out int cy, out int cz);
                for (int n = 0; n < 26; n++)
                {
                    var (dx, dy, dz, deltaIdx, stepDist) = neighbors[n];
                    int nx = cx + dx, ny = cy + dy, nz = cz + dz;
                    if ((uint)nx >= (uint)_nx || (uint)ny >= (uint)_ny || (uint)nz >= (uint)_nz) continue;

                    int next = cur + deltaIdx;
                    if (_closedStamp[next] == stamp) continue;
                    if (next != goalIdx && _phiClear[next] <= blockThresh) continue;

                    float candG = curG + stepDist * GetCachedCellCost(next, stamp, requiredClearanceMm, invSafeReq, inv3SafeReq, hasBias, bias);
                    bool isNew = _visitStamp[next] != stamp;
                    if (isNew || candG < _gScore[next])
                    {
                        _visitStamp[next] = stamp; _gScore[next] = candG; _parent[next] = cur;
                        float ddx = nx - gx, ddy = ny - gy, ddz = nz - gz;
                        HeapPushOrDecrease(next, candG + hMul * MathF.Sqrt(ddx * ddx + ddy * ddy + ddz * ddz), isNew);
                    }
                }
            }

            if (!found) return new[] { start, end };
            var raw = new List<Vector3>(64);
            for (int trace = goalIdx; trace >= 0; trace = _parent[trace]) raw.Add(CellPos(trace));
            raw.Reverse();
            raw[0] = start; raw[^1] = end;
            return ProjectAndStringPull(raw, requiredClearanceMm);
        }

        public GeodesicDistanceField ComputeDistanceField(IReadOnlyList<Vector3> sources, float requiredClearanceMm, float overpassBias = 0f)
        {
            ArgumentNullException.ThrowIfNull(sources);

            int stamp = NextStamp();
            _heapCount = 0;
            float bias = Math.Clamp(overpassBias, -1f, 1f);
            bool hasBias = MathF.Abs(bias) > 1e-4f;
            float invSafeReq = 1.0f / MathF.Max(1.0f, requiredClearanceMm);
            float inv3SafeReq = invSafeReq * (1.0f / 3.0f);
            float blockThresh = -0.5f * _h;

            var srcArr = new Vector3[sources.Count];
            for (int s = 0; s < sources.Count; s++)
            {
                srcArr[s] = sources[s];
                int idx = WorldToCellIndex(sources[s]);
                if (_visitStamp[idx] != stamp)
                {
                    _visitStamp[idx] = stamp; _gScore[idx] = 0f; _sourceIdx[idx] = s; _parent[idx] = -1;
                    HeapPushOrDecrease(idx, 0f, isNew: true);
                }
            }

            var neighbors = _neighbors26;
            while (_heapCount > 0)
            {
                int cur = HeapPop();
                _closedStamp[cur] = stamp;

                float curG = _gScore[cur];
                int curSrc = _sourceIdx[cur];
                IndexToCoords(cur, out int cx, out int cy, out int cz);
                for (int n = 0; n < 26; n++)
                {
                    var (dx, dy, dz, deltaIdx, stepDist) = neighbors[n];
                    int nx = cx + dx, ny = cy + dy, nz = cz + dz;
                    if ((uint)nx >= (uint)_nx || (uint)ny >= (uint)_ny || (uint)nz >= (uint)_nz) continue;

                    int next = cur + deltaIdx;
                    if (_closedStamp[next] == stamp || _phiClear[next] <= blockThresh) continue;

                    float candG = curG + stepDist * GetCachedCellCost(next, stamp, requiredClearanceMm, invSafeReq, inv3SafeReq, hasBias, bias);
                    bool isNew = _visitStamp[next] != stamp;
                    if (isNew || candG < _gScore[next])
                    {
                        _visitStamp[next] = stamp; _gScore[next] = candG; _sourceIdx[next] = curSrc; _parent[next] = cur;
                        HeapPushOrDecrease(next, candG, isNew);
                    }
                }
            }

            var distCopy = new float[_total];
            var srcCopy = new int[_total];
            var parentCopy = new int[_total];
            for (int i = 0; i < _total; i++)
            {
                bool visited = _visitStamp[i] == stamp;
                distCopy[i] = visited ? _gScore[i] : float.PositiveInfinity;
                srcCopy[i] = visited ? _sourceIdx[i] : -1;
                parentCopy[i] = visited ? _parent[i] : -1;
            }
            return new GeodesicDistanceField(this, srcArr, distCopy, srcCopy, parentCopy, _origin, _h, _nx, _ny, _nz);
        }

        public Vector3 ProjectToClearSpace(Vector3 pos, float requiredClearanceMm)
        {
            Vector3 cur = pos;
            int obsCount = _obstacles.Length;
            for (int iter = 0; iter < 16; iter++)
            {
                Vector3 push = Vector3.Zero;
                float worstDeficit = 0f;
                float dK = _problem.KeepIn.EvaluateDistanceAndGradient(cur, out Vector3 gK);
                if (dK < requiredClearanceMm) { float def = requiredClearanceMm - dK; push += def * gK; worstDeficit = def; }
                for (int o = 0; o < obsCount; o++)
                {
                    float dO = _obstacles[o].Sdf.EvaluateDistanceAndGradient(cur, out Vector3 gO) - _obstacles[o].RequiredClearanceMm;
                    if (dO < requiredClearanceMm) { float def = requiredClearanceMm - dO; push += def * gO; if (def > worstDeficit) worstDeficit = def; }
                }
                if (worstDeficit <= 1e-3f) break;
                float pushLen = push.Length();
                if (pushLen <= 1e-6f) break;
                cur += (push / pushLen) * MathF.Min(pushLen, MathF.Max(1.0f, 1.15f * worstDeficit));
            }
            return cur;
        }

        public bool HasClearLineOfSight(Vector3 a, Vector3 b, float requiredClearanceMm)
        {
            Vector3 ab = b - a;
            float dist = ab.Length();
            bool hasMods = _modifiers.Length > 0;
            if (dist <= 1e-4f)
                return EvaluateAnalyticClearance(a) >= requiredClearanceMm && (!hasMods || EvaluateCostModifiers(a) <= 0.5f);

            Vector3 mid = 0.5f * (a + b);
            if (EvaluateAnalyticClearance(mid) < requiredClearanceMm || (hasMods && EvaluateCostModifiers(mid) > 0.5f))
                return false;

            Vector3 dir = ab / dist;
            float maxStep = hasMods ? 2.5f : 6.0f;
            float s = MathF.Min(1.0f, 0.5f * dist), endS = dist - 0.5f;
            while (s < endS)
            {
                Vector3 p = a + s * dir;
                float clr = EvaluateAnalyticClearance(p);
                if (clr < requiredClearanceMm || (hasMods && EvaluateCostModifiers(p) > 0.5f)) return false;
                s += Math.Clamp(0.65f * (clr - requiredClearanceMm), 1.0f, maxStep);
            }
            return true;
        }

        internal List<Vector3> ProjectAndStringPull(List<Vector3> raw, float requiredClearanceMm)
        {
            for (int i = 1; i < raw.Count - 1; i++)
                if (EvaluateAnalyticClearance(raw[i]) < requiredClearanceMm)
                    raw[i] = ProjectToClearSpace(raw[i], requiredClearanceMm);

            if (raw.Count <= 2) return raw;
            var pulled = new List<Vector3>(raw.Count) { raw[0] };
            int cur = 0, last = raw.Count - 1;
            while (cur < last)
            {
                int lo = cur + 1;
                if (lo < last && HasClearLineOfSight(raw[cur], raw[last], requiredClearanceMm)) { pulled.Add(raw[last]); break; }
                int step = 2;
                while (cur + step < last && HasClearLineOfSight(raw[cur], raw[cur + step], requiredClearanceMm)) { lo = cur + step; step <<= 1; }
                int hi = Math.Min(last, cur + step);
                while (hi - lo > 1) { int mid = (lo + hi) >> 1; if (HasClearLineOfSight(raw[cur], raw[mid], requiredClearanceMm)) lo = mid; else hi = mid; }
                pulled.Add(raw[lo]);
                cur = lo;
            }
            return pulled;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private float GetCachedCellCost(int cellIdx, int stamp, float requiredClearanceMm, float invSafeReq, float inv3SafeReq, bool hasBias, float bias)
        {
            if (_costStamp[cellIdx] == stamp) return _cellCost[cellIdx];
            float phiC = _phiClear[cellIdx];
            float clrNorm = MathF.Max(0f, 1.0f - (phiC - requiredClearanceMm) * inv3SafeReq);
            float clrMul = 1.0f + 2.5f * clrNorm * clrNorm;
            if (phiC < requiredClearanceMm) { float def = (requiredClearanceMm - phiC) * invSafeReq; clrMul += 25.0f * def * def; }
            float overpassMul = hasBias && _phiObs[cellIdx] < 22.0f ? Math.Clamp(1.0f - 0.55f * bias * _upNorm[cellIdx], 0.25f, 3.0f) : 1.0f;
            float cost = clrMul * overpassMul * (1.0f + _costMod[cellIdx]);
            _costStamp[cellIdx] = stamp;
            _cellCost[cellIdx] = cost;
            return cost;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private void HeapPushOrDecrease(int cellIdx, float key, bool isNew)
        {
            int pos = isNew ? _heapCount++ : _heapPos[cellIdx];
            while (pos > 0)
            {
                int parent = (pos - 1) >> 1;
                if (_heapKey[parent] <= key) break;
                int pCell = _heapIdx[parent];
                _heapIdx[pos] = pCell; _heapKey[pos] = _heapKey[parent]; _heapPos[pCell] = pos;
                pos = parent;
            }
            _heapIdx[pos] = cellIdx; _heapKey[pos] = key; _heapPos[cellIdx] = pos;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private int HeapPop()
        {
            int top = _heapIdx[0];
            int last = --_heapCount;
            if (last > 0)
            {
                int cell = _heapIdx[last];
                float key = _heapKey[last];
                int pos = 0;
                while (true)
                {
                    int left = (pos << 1) + 1;
                    if (left >= last) break;
                    int right = left + 1;
                    int best = right < last && _heapKey[right] < _heapKey[left] ? right : left;
                    if (_heapKey[best] >= key) break;
                    int bCell = _heapIdx[best];
                    _heapIdx[pos] = bCell; _heapKey[pos] = _heapKey[best]; _heapPos[bCell] = pos;
                    pos = best;
                }
                _heapIdx[pos] = cell; _heapKey[pos] = key; _heapPos[cell] = pos;
            }
            return top;
        }

        private float EvaluateAnalyticClearance(Vector3 p)
        {
            float minClr = _problem.KeepIn.EvaluateDistanceAndGradient(p, out _);
            for (int o = 0; o < _obstacles.Length; o++)
            {
                float d = _obstacles[o].Sdf.EvaluateDistanceAndGradient(p, out _) - _obstacles[o].RequiredClearanceMm;
                if (d < minClr) minClr = d;
            }
            return minClr;
        }

        private float EvaluateCostModifiers(Vector3 p)
        {
            float sum = 0f;
            for (int m = 0; m < _modifiers.Length; m++) sum += MathF.Max(0f, _modifiers[m].EvaluateCostMultiplier(p));
            return sum;
        }

        private bool HasNearbyObstacle(Vector3 a, Vector3 b, float radiusMm)
        {
            if (_obstacles.Length == 0) return false;
            int steps = Math.Max(2, (int)MathF.Ceiling(Vector3.Distance(a, b) / 4.0f));
            for (int i = 0; i <= steps; i++)
            {
                Vector3 p = Vector3.Lerp(a, b, i / (float)steps);
                for (int o = 0; o < _obstacles.Length; o++)
                    if (_obstacles[o].Sdf.EvaluateDistanceAndGradient(p, out _) - _obstacles[o].RequiredClearanceMm < radiusMm) return true;
            }
            return false;
        }

        private int NextStamp()
        {
            if (++_stamp == int.MaxValue) { Array.Clear(_visitStamp); Array.Clear(_closedStamp); Array.Clear(_costStamp); _stamp = 1; }
            return _stamp;
        }

        private int WorldToCellIndex(Vector3 pos) =>
            (Math.Clamp((int)MathF.Round((pos.Z - _origin.Z) * _invH), 0, _nz - 1) * _ny +
             Math.Clamp((int)MathF.Round((pos.Y - _origin.Y) * _invH), 0, _ny - 1)) * _nx +
             Math.Clamp((int)MathF.Round((pos.X - _origin.X) * _invH), 0, _nx - 1);

        private void IndexToCoords(int idx, out int ix, out int iy, out int iz)
        {
            iz = idx / _nxy; int rem = idx - iz * _nxy; iy = rem / _nx; ix = rem - iy * _nx;
        }

        internal Vector3 CellPos(int idx) { IndexToCoords(idx, out int ix, out int iy, out int iz); return CellPos(ix, iy, iz); }
        private Vector3 CellPos(int ix, int iy, int iz) => new(_origin.X + ix * _h, _origin.Y + iy * _h, _origin.Z + iz * _h);

        private static T[] CopyToArray<T>(IReadOnlyList<T> src) { var arr = new T[src.Count]; for (int i = 0; i < src.Count; i++) arr[i] = src[i]; return arr; }

        private static (int Dx, int Dy, int Dz, int DeltaIdx, float StepDist)[] BuildNeighbors26(int nx, int nxy, float h)
        {
            var list = new (int, int, int, int, float)[26];
            int k = 0;
            for (int dz = -1; dz <= 1; dz++)
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                        if (dx != 0 || dy != 0 || dz != 0)
                            list[k++] = (dx, dy, dz, dz * nxy + dy * nx + dx, h * MathF.Sqrt(dx * dx + dy * dy + dz * dz));
            return list;
        }
    }
}
