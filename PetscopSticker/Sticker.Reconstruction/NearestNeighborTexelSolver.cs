using Sticker.Core;
using Sticker.Geometry;

namespace Sticker.Reconstruction;

public sealed record TexelLatticeConfig(
    float PitchX,
    float PitchY,
    float PhaseX,
    float PhaseY,
    int TexWidth,
    int TexHeight,
    int OvalTexWidth,
    int OvalTexHeight);

public sealed record TexelReconstructionResult(
    TexelLatticeConfig Config,
    float[] TexelY,
    float[] TexelCb,
    float[] TexelCr,
    float[] Ortho4xY,
    float[] Ortho4xCb,
    float[] Ortho4xCr,
    float TrainRmse,
    float HeldOutRmse,
    float HeldOutNcc,
    IReadOnlyList<(TexelLatticeConfig Config, float HeldOutRmse, float HeldOutNcc)> TopCandidates);

/// <summary>
/// Recovers a discrete nearest-neighbor sampled texture lattice (TexWidth x TexHeight)
/// directly from observed 240p/720p frames under the calibrated PSF B_H264 * U_3xNN * B_h * NN_Sample,
/// sweeping texel pitch and sub-texel grid phase by held-out observation-space cross-validation.
/// </summary>
public sealed class NearestNeighborTexelSolver
{
    private readonly MapSuperResolver _mapSolver;

    private sealed class FramePrecomp
    {
        public required MapSuperResolver.FrameOperatorCache Cache { get; init; }
        public required float[] CenteredOx { get; init; }
        public required float[] CenteredOy { get; init; }
        public required bool[] SolveMask { get; init; }
        public required bool[] EvalMask { get; init; }
        public required bool IsHeldOut { get; init; }
    }

    public NearestNeighborTexelSolver(MapSuperResolver? mapSolver = null)
    {
        _mapSolver = mapSolver ?? new MapSuperResolver();
    }

    public TexelReconstructionResult SweepAndSolve(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        OrthoRectifier ortho,
        float ovalWorldWidthHr = 344.0f,
        float ovalWorldHeightHr = 244.0f)
    {
        var caches = _mapSolver.BuildFrameCaches(frames, template, rectifier);
        var precomps = BuildPrecomps(caches, ortho);

        var train = precomps.Where(p => !p.IsHeldOut).ToList();
        var val = precomps.Where(p => p.IsHeldOut).ToList();
        if (val.Count < 4)
        {
            // Synthetic tiny dataset fallback
            train = precomps;
            val = precomps;
        }

        // 1. Coarse grid over isotropic pitch [4.0..14.0] ortho-HR px and 4x4 phase (parallel over candidates)
        float[] pitches = [4.0f, 4.5f, 5.0f, 5.5f, 6.0f, 6.5f, 7.0f, 7.5f, 8.0f, 8.5f, 9.0f, 9.5f, 10.0f, 10.5f, 11.0f, 11.5f, 12.0f, 13.0f, 14.0f];
        float[] phases = [0.0f, 0.25f, 0.50f, 0.75f];

        var gridConfigs = new List<TexelLatticeConfig>(pitches.Length * 16);
        foreach (float p in pitches)
        foreach (float phX in phases)
        foreach (float phY in phases)
        {
            gridConfigs.Add(MakeConfig(p, p, phX, phY, ortho.Width, ortho.Height, ovalWorldWidthHr, ovalWorldHeightHr));
        }

        var scored = new (TexelLatticeConfig Config, float HeldOutRmse, float HeldOutNcc, float MdlScore)[gridConfigs.Count];
        Parallel.For(0, gridConfigs.Count, idx =>
        {
            TexelLatticeConfig cfg = gridConfigs[idx];
            float[] solved = SolveHuberIrlsCg(train, cfg, outers: 2, cgIters: 12, parallelFrames: false);
            (float rmse, float ncc) = EvaluateRmseAndNcc(val, cfg, solved);
            scored[idx] = (cfg, rmse, ncc, ComputeMdlScore(rmse, cfg));
        });

        var candidates = scored.Select(s => (s.Config, s.HeldOutRmse, s.HeldOutNcc)).ToList();
        var ordered = scored.OrderBy(c => c.MdlScore).ToList();
        TexelLatticeConfig bestCfg = ordered[0].Config;
        float bestMdlScore = ordered[0].MdlScore;

        // 2. Separable refinement around top 3 MDL winners (3x3 pitch then 3x3 phase)
        foreach (var seed in ordered.Take(3))
        {
            float px = seed.Config.PitchX;
            float py = seed.Config.PitchY;
            float phX = seed.Config.PhaseX;
            float phY = seed.Config.PhaseY;

            void RefineStep(float dp, float dph)
            {
                float[] pSteps = [-dp, 0.0f, dp];
                float[] phSteps = [-dph, 0.0f, dph];

                // First optimize (PitchX, PitchY)
                (float bPx, float bPy) = (px, py);
                float curBest = bestMdlScore;
                foreach (float dpx in pSteps)
                foreach (float dpy in pSteps)
                {
                    float cpx = Math.Clamp(px + dpx, 3.0f, 18.0f);
                    float cpy = Math.Clamp(py + dpy, 3.0f, 18.0f);
                    TexelLatticeConfig cfg = MakeConfig(cpx, cpy, phX, phY, ortho.Width, ortho.Height, ovalWorldWidthHr, ovalWorldHeightHr);
                    float[] solved = SolveHuberIrlsCg(train, cfg, outers: 2, cgIters: 14, parallelFrames: false);
                    (float rmse, _) = EvaluateRmseAndNcc(val, cfg, solved);
                    float score = ComputeMdlScore(rmse, cfg);
                    if (score < curBest) { curBest = score; bPx = cpx; bPy = cpy; }
                }
                px = bPx; py = bPy;

                // Then optimize (PhaseX, PhaseY)
                (float bPhX, float bPhY) = (phX, phY);
                foreach (float dx in phSteps)
                foreach (float dy in phSteps)
                {
                    float cphX = Wrap01(phX + dx);
                    float cphY = Wrap01(phY + dy);
                    TexelLatticeConfig cfg = MakeConfig(px, py, cphX, cphY, ortho.Width, ortho.Height, ovalWorldWidthHr, ovalWorldHeightHr);
                    float[] solved = SolveHuberIrlsCg(train, cfg, outers: 2, cgIters: 14, parallelFrames: false);
                    (float rmse, _) = EvaluateRmseAndNcc(val, cfg, solved);
                    float score = ComputeMdlScore(rmse, cfg);
                    if (score < curBest) { curBest = score; bPhX = cphX; bPhY = cphY; }
                }
                phX = bPhX; phY = bPhY;

                if (curBest < bestMdlScore)
                {
                    bestMdlScore = curBest;
                    bestCfg = MakeConfig(px, py, phX, phY, ortho.Width, ortho.Height, ovalWorldWidthHr, ovalWorldHeightHr);
                }
            }

            RefineStep(0.35f, 0.16f);
            RefineStep(0.15f, 0.08f);
        }

        // 3. Final high-precision solve on ALL frames (both Y and Chroma Cb/Cr)
        float[] finalTexY = SolveHuberIrlsCg(precomps, bestCfg, outers: 3, cgIters: 28, parallelFrames: true);
        (float trainRmse, _) = EvaluateRmseAndNcc(train, bestCfg, finalTexY);
        (float finalValRmse, float finalValNcc) = EvaluateRmseAndNcc(val, bestCfg, finalTexY);

        (float[] texCb, float[] texCr) = SolveTexelChroma(frames, template, rectifier, ortho, bestCfg);

        float[] ortho4xY = RenderTexelsToOrthoNearest(finalTexY, bestCfg, ortho.Width, ortho.Height);
        float[] ortho4xCb = RenderTexelsToOrthoNearest(texCb, bestCfg, ortho.Width, ortho.Height);
        float[] ortho4xCr = RenderTexelsToOrthoNearest(texCr, bestCfg, ortho.Width, ortho.Height);

        return new TexelReconstructionResult(
            bestCfg,
            finalTexY,
            texCb,
            texCr,
            ortho4xY,
            ortho4xCb,
            ortho4xCr,
            trainRmse,
            finalValRmse,
            finalValNcc,
            ordered.Select(o => (o.Config, o.HeldOutRmse, o.HeldOutNcc)).Take(12).ToList());
    }

    public static float ComputeMdlScore(float heldOutRmse, TexelLatticeConfig cfg) =>
        heldOutRmse * (1.0f + 0.03f * (cfg.TexWidth * cfg.TexHeight) / 2500.0f);

    public float[] SolveFixedLattice(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        OrthoRectifier ortho,
        TexelLatticeConfig config)
    {
        var caches = _mapSolver.BuildFrameCaches(frames, template, rectifier);
        var precomps = BuildPrecomps(caches, ortho);
        return SolveHuberIrlsCg(precomps, config, outers: 3, cgIters: 28, parallelFrames: true);
    }

    public static TexelLatticeConfig MakeConfig(
        float pitchX,
        float pitchY,
        float phaseX,
        float phaseY,
        int orthoW,
        int orthoH,
        float ovalWorldWidthHr = 344.0f,
        float ovalWorldHeightHr = 244.0f)
    {
        int texW = Math.Max(8, (int)MathF.Ceiling(orthoW / pitchX) + 2);
        int texH = Math.Max(8, (int)MathF.Ceiling(orthoH / pitchY) + 2);
        int ovalW = Math.Max(1, (int)MathF.Round(ovalWorldWidthHr / pitchX));
        int ovalH = Math.Max(1, (int)MathF.Round(ovalWorldHeightHr / pitchY));
        return new TexelLatticeConfig(pitchX, pitchY, phaseX, phaseY, texW, texH, ovalW, ovalH);
    }

    public static (int Tx, int Ty) MapCoordToTexel(float centeredOx, float centeredOy, TexelLatticeConfig cfg)
    {
        int tcx = cfg.TexWidth / 2;
        int tcy = cfg.TexHeight / 2;
        int tx = (int)MathF.Floor(centeredOx / cfg.PitchX + cfg.PhaseX) + tcx;
        int ty = (int)MathF.Floor(centeredOy / cfg.PitchY + cfg.PhaseY) + tcy;
        return (tx, ty);
    }

    public static float[] RenderTexelsToOrthoNearest(float[] texelPlane, TexelLatticeConfig cfg, int orthoW, int orthoH)
    {
        float[] dst = new float[orthoW * orthoH];
        float ocx = orthoW * 0.5f;
        float ocy = orthoH * 0.5f;

        for (int y = 0; y < orthoH; y++)
        {
            float cy = y - ocy;
            for (int x = 0; x < orthoW; x++)
            {
                (int txRaw, int tyRaw) = MapCoordToTexel(x - ocx, cy, cfg);
                int tx = Math.Clamp(txRaw, 0, cfg.TexWidth - 1);
                int ty = Math.Clamp(tyRaw, 0, cfg.TexHeight - 1);
                dst[y * orthoW + x] = texelPlane[ty * cfg.TexWidth + tx];
            }
        }
        return dst;
    }

    private float[] SolveHuberIrlsCg(
        IReadOnlyList<FramePrecomp> frames,
        TexelLatticeConfig cfg,
        int outers,
        int cgIters,
        bool parallelFrames = false)
    {
        int texLen = cfg.TexWidth * cfg.TexHeight;
        float[] x = ComputeInitialTexelPull(frames, cfg, out _);
        float[] prior = (float[])x.Clone();

        float[][] obsWeights = new float[frames.Count][];
        int[][] texIdxMaps = new int[frames.Count][];

        for (int fi = 0; fi < frames.Count; fi++)
        {
            FramePrecomp fp = frames[fi];
            texIdxMaps[fi] = BuildFrameTexelMap(fp, cfg);
            float[] w = new float[fp.Cache.RoiW * fp.Cache.RoiH];
            for (int i = 0; i < w.Length; i++)
            {
                w[i] = fp.SolveMask[i] ? fp.Cache.Weight : 0.0f;
            }
            obsWeights[fi] = w;
        }

        const float priorReg = 2e-3f;
        const float huberDelta = 0.05f;

        for (int outer = 0; outer < outers; outer++)
        {
            if (outer > 0)
            {
                void UpdateFrameW(int fi)
                {
                    FramePrecomp fp = frames[fi];
                    float[] pred = ForwardFrameTexel(x, fp, texIdxMaps[fi]);
                    float[] w = obsWeights[fi];
                    for (int i = 0; i < w.Length; i++)
                    {
                        if (!fp.SolveMask[i]) { w[i] = 0.0f; continue; }
                        float absR = MathF.Abs(pred[i] - fp.Cache.ObsNormY[i]);
                        w[i] = fp.Cache.Weight * (absR <= huberDelta ? 1.0f : huberDelta / absR);
                    }
                }
                if (parallelFrames) Parallel.For(0, frames.Count, UpdateFrameW);
                else for (int fi = 0; fi < frames.Count; fi++) UpdateFrameW(fi);
            }

            // Build RHS b = A^T W obs + priorReg * prior, and diagonal preconditioner diag
            float[] b = new float[texLen];
            float[] diag = new float[texLen];
            Array.Fill(diag, priorReg);
            for (int j = 0; j < texLen; j++) b[j] = priorReg * prior[j];

            void AccumulateFrameBAndDiag(int fi, float[] locB, float[] locD)
            {
                FramePrecomp fp = frames[fi];
                float[] weightedObs = new float[fp.Cache.RoiW * fp.Cache.RoiH];
                float[] w = obsWeights[fi];
                for (int i = 0; i < weightedObs.Length; i++)
                {
                    if (w[i] > 0.0f) weightedObs[i] = w[i] * fp.Cache.ObsNormY[i];
                }

                float[] dNat = new float[fp.Cache.RoiW * fp.Cache.NatH];
                _mapSolver.ApplySensorBlurAdjoint(weightedObs, fp.Cache.RoiW, fp.Cache.NatH, fp.Cache.RoiH, dNat);

                int[] map = texIdxMaps[fi];
                for (int i = 0; i < dNat.Length; i++)
                {
                    int tj = map[i];
                    if (tj >= 0) locB[tj] += dNat[i];
                }

                for (int ny = 0; ny < fp.Cache.NatH; ny++)
                {
                    int wRow = (ny * CalibratedConstants.ScaleFactor + CalibratedConstants.VerticalScanlineCenterPhase) * fp.Cache.RoiW;
                    int nRow = ny * fp.Cache.RoiW;
                    for (int px = 0; px < fp.Cache.RoiW; px++)
                    {
                        int tj = map[nRow + px];
                        if (tj >= 0 && w[wRow + px] > 0.0f) locD[tj] += w[wRow + px] * 1.5f;
                    }
                }
            }

            if (parallelFrames)
            {
                object mergeLock = new();
                Parallel.For(0, frames.Count, () => (B: new float[texLen], D: new float[texLen]), (fi, _, acc) =>
                {
                    AccumulateFrameBAndDiag(fi, acc.B, acc.D);
                    return acc;
                }, acc =>
                {
                    lock (mergeLock)
                    {
                        for (int j = 0; j < texLen; j++) { b[j] += acc.B[j]; diag[j] += acc.D[j]; }
                    }
                });
            }
            else
            {
                for (int fi = 0; fi < frames.Count; fi++) AccumulateFrameBAndDiag(fi, b, diag);
            }

            // Solve (A^T W A + priorReg I) x = b via preconditioned Conjugate Gradient
            float[] ax = ApplyNormalMatrix(x, frames, texIdxMaps, obsWeights, texLen, priorReg, parallelFrames);
            float[] r = new float[texLen];
            float[] z = new float[texLen];
            float[] p = new float[texLen];
            double rzOld = 0.0;
            for (int j = 0; j < texLen; j++)
            {
                r[j] = b[j] - ax[j];
                z[j] = r[j] / MathF.Max(diag[j], 1e-4f);
                p[j] = z[j];
                rzOld += r[j] * (double)z[j];
            }

            for (int cg = 0; cg < cgIters; cg++)
            {
                if (rzOld < 1e-10) break;
                float[] ap = ApplyNormalMatrix(p, frames, texIdxMaps, obsWeights, texLen, priorReg, parallelFrames);
                double pAp = 0.0;
                for (int j = 0; j < texLen; j++) pAp += p[j] * (double)ap[j];
                if (pAp <= 1e-12) break;

                float alpha = (float)(rzOld / pAp);
                double rzNew = 0.0;
                for (int j = 0; j < texLen; j++)
                {
                    x[j] += alpha * p[j];
                    r[j] -= alpha * ap[j];
                    z[j] = r[j] / MathF.Max(diag[j], 1e-4f);
                    rzNew += r[j] * (double)z[j];
                }

                float beta = (float)(rzNew / rzOld);
                for (int j = 0; j < texLen; j++) p[j] = z[j] + beta * p[j];
                rzOld = rzNew;
            }
        }

        for (int j = 0; j < texLen; j++) x[j] = Math.Clamp(x[j], -0.10f, 1.20f);
        return x;
    }

    private float[] ApplyNormalMatrix(
        float[] v,
        IReadOnlyList<FramePrecomp> frames,
        int[][] texIdxMaps,
        float[][] obsWeights,
        int texLen,
        float reg,
        bool parallelFrames)
    {
        float[] y = new float[texLen];
        for (int j = 0; j < texLen; j++) y[j] = reg * v[j];

        void AccumFrame(int fi, float[] locY)
        {
            FramePrecomp fp = frames[fi];
            float[] pred = ForwardFrameTexel(v, fp, texIdxMaps[fi]);
            float[] w = obsWeights[fi];
            for (int i = 0; i < pred.Length; i++) pred[i] *= w[i];

            float[] dNat = new float[fp.Cache.RoiW * fp.Cache.NatH];
            _mapSolver.ApplySensorBlurAdjoint(pred, fp.Cache.RoiW, fp.Cache.NatH, fp.Cache.RoiH, dNat);

            int[] map = texIdxMaps[fi];
            for (int i = 0; i < dNat.Length; i++)
            {
                int tj = map[i];
                if (tj >= 0) locY[tj] += dNat[i];
            }
        }

        if (parallelFrames)
        {
            object mergeLock = new();
            Parallel.For(0, frames.Count, () => new float[texLen], (fi, _, localY) =>
            {
                AccumFrame(fi, localY);
                return localY;
            }, localY =>
            {
                lock (mergeLock)
                {
                    for (int j = 0; j < texLen; j++) y[j] += localY[j];
                }
            });
        }
        else
        {
            for (int fi = 0; fi < frames.Count; fi++) AccumFrame(fi, y);
        }

        return y;
    }

    private float[] ForwardFrameTexel(float[] texVec, FramePrecomp fp, int[] texMap)
    {
        var c = fp.Cache;
        float[] nat = new float[c.RoiW * c.NatH];
        for (int i = 0; i < nat.Length; i++)
        {
            int tj = texMap[i];
            if (tj >= 0) nat[i] = texVec[tj];
        }
        float[] pred = new float[c.RoiW * c.RoiH];
        _mapSolver.ApplySensorBlur(nat, c.RoiW, c.NatH, c.RoiH, pred);
        return pred;
    }

    private (float Rmse, float Ncc) EvaluateRmseAndNcc(IReadOnlyList<FramePrecomp> frames, TexelLatticeConfig cfg, float[] texVec)
    {
        double wSq = 0, wSum = 0;
        double sumP = 0, sumO = 0, sumPP = 0, sumOO = 0, sumPO = 0;

        foreach (FramePrecomp fp in frames)
        {
            int[] map = BuildFrameTexelMap(fp, cfg);
            float[] pred = ForwardFrameTexel(texVec, fp, map);
            var c = fp.Cache;
            for (int i = 0; i < pred.Length; i++)
            {
                if (!fp.EvalMask[i]) continue;
                float o = c.ObsNormY[i];
                float p = pred[i];
                float diff = p - o;
                double w = c.Weight;
                wSq += w * diff * diff;
                wSum += w;
                sumP += w * p;
                sumO += w * o;
                sumPP += w * p * p;
                sumOO += w * o * o;
                sumPO += w * p * o;
            }
        }

        if (wSum <= 1e-6) return (1.0f, 0.0f);
        float rmse = (float)Math.Sqrt(wSq / wSum);
        double mP = sumP / wSum;
        double mO = sumO / wSum;
        double cov = sumPO / wSum - mP * mO;
        double vP = Math.Max(sumPP / wSum - mP * mP, 0.0);
        double vO = Math.Max(sumOO / wSum - mO * mO, 0.0);
        double denom = Math.Sqrt(vP * vO);
        float ncc = denom > 1e-6 ? (float)(cov / denom) : 0.0f;
        return (rmse, ncc);
    }

    private float[] ComputeInitialTexelPull(IReadOnlyList<FramePrecomp> frames, TexelLatticeConfig cfg, out float[] hitWeights)
    {
        int texLen = cfg.TexWidth * cfg.TexHeight;
        double[] acc = new double[texLen];
        double[] wsum = new double[texLen];
        hitWeights = new float[texLen];

        foreach (FramePrecomp fp in frames)
        {
            int[] map = BuildFrameTexelMap(fp, cfg);
            var c = fp.Cache;
            for (int ny = 0; ny < c.NatH; ny++)
            {
                int vidRow = (ny * CalibratedConstants.ScaleFactor + CalibratedConstants.VerticalScanlineCenterPhase) * c.RoiW;
                int natRow = ny * c.RoiW;
                for (int px = 0; px < c.RoiW; px++)
                {
                    int vIdx = vidRow + px;
                    if (!c.ValidMask[vIdx]) continue;
                    int tj = map[natRow + px];
                    if (tj < 0) continue;
                    acc[tj] += c.Weight * c.ObsNormY[vIdx];
                    wsum[tj] += c.Weight;
                }
            }
        }

        float[] init = new float[texLen];
        for (int j = 0; j < texLen; j++)
        {
            hitWeights[j] = (float)wsum[j];
            init[j] = wsum[j] > 1e-5 ? (float)(acc[j] / wsum[j]) : 0.25f;
        }
        return init;
    }

    private static (float[] Cb, float[] Cr) SolveTexelChroma(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        OrthoRectifier ortho,
        TexelLatticeConfig cfg)
    {
        int texLen = cfg.TexWidth * cfg.TexHeight;
        double[] accCb = new double[texLen];
        double[] accCr = new double[texLen];
        double[] wsum = new double[texLen];
        float ocx = ortho.Width * 0.5f;
        float ocy = ortho.Height * 0.5f;

        foreach (AlignedFrame af in frames)
        {
            if (!HomographyTracker.TryInvertHomography(af.Homography, out double[] invH)) continue;

            for (int fy = 0; fy < af.Frame.Height; fy += 2)
            {
                for (int fx = 0; fx < af.Frame.Width; fx += 2)
                {
                    (float u, float v) = HomographyTracker.WarpPoint(invH, fx, fy);
                    if (MathF.Abs(u) > template.HalfWidth || MathF.Abs(v) > template.HalfHeight) continue;

                    (float hx, float hy) = rectifier.TemplateToHr(u, v);
                    (float ox, float oy) = ortho.CanonicalToOrtho(hx, hy);
                    (int tx, int ty) = MapCoordToTexel(ox - ocx, oy - ocy, cfg);
                    if (tx < 0 || tx >= cfg.TexWidth || ty < 0 || ty >= cfg.TexHeight) continue;

                    int tidx = ty * cfg.TexWidth + tx;
                    accCb[tidx] += af.Weight * af.Frame.SampleCbBilinear(fx, fy);
                    accCr[tidx] += af.Weight * af.Frame.SampleCrBilinear(fx, fy);
                    wsum[tidx] += af.Weight;
                }
            }
        }

        float[] cb = new float[texLen];
        float[] cr = new float[texLen];
        for (int j = 0; j < texLen; j++)
        {
            if (wsum[j] > 1e-6)
            {
                cb[j] = (float)(accCb[j] / wsum[j]);
                cr[j] = (float)(accCr[j] / wsum[j]);
            }
        }
        return (cb, cr);
    }

    private static int[] BuildFrameTexelMap(FramePrecomp fp, TexelLatticeConfig cfg)
    {
        int n = fp.Cache.RoiW * fp.Cache.NatH;
        int[] map = new int[n];

        for (int i = 0; i < n; i++)
        {
            if (!fp.Cache.SampleInBounds[i])
            {
                map[i] = -1;
                continue;
            }
            (int tx, int ty) = MapCoordToTexel(fp.CenteredOx[i], fp.CenteredOy[i], cfg);
            map[i] = (tx >= 0 && tx < cfg.TexWidth && ty >= 0 && ty < cfg.TexHeight)
                ? (ty * cfg.TexWidth + tx)
                : -1;
        }
        return map;
    }

    private static List<FramePrecomp> BuildPrecomps(IReadOnlyList<MapSuperResolver.FrameOperatorCache> caches, OrthoRectifier ortho)
    {
        var list = new List<FramePrecomp>(caches.Count);
        float ocx = ortho.Width * 0.5f;
        float ocy = ortho.Height * 0.5f;

        for (int idx = 0; idx < caches.Count; idx++)
        {
            var c = caches[idx];
            int natLen = c.RoiW * c.NatH;
            float[] cxArr = new float[natLen];
            float[] cyArr = new float[natLen];
            for (int i = 0; i < natLen; i++)
            {
                if (!c.SampleInBounds[i]) continue;
                (float ox, float oy) = ortho.CanonicalToOrtho(c.SampleHx[i], c.SampleHy[i]);
                cxArr[i] = ox - ocx;
                cyArr[i] = oy - ocy;
            }

            bool[] solveMask = new bool[c.RoiW * c.RoiH];
            bool[] evalMask = new bool[c.RoiW * c.RoiH];
            for (int y = 0; y < c.RoiH; y++)
            {
                int ny = y / CalibratedConstants.ScaleFactor;
                for (int x = 0; x < c.RoiW; x++)
                {
                    int vIdx = y * c.RoiW + x;
                    if (!c.ValidMask[vIdx]) continue;
                    int nIdx = ny * c.RoiW + x;
                    if (!c.SampleInBounds[nIdx]) continue;
                    solveMask[vIdx] = true;
                    // Focus held-out evaluation tightly on sticker oval + ring + interior
                    if (MathF.Abs(cxArr[nIdx]) <= 190.0f && MathF.Abs(cyArr[nIdx]) <= 135.0f)
                    {
                        evalMask[vIdx] = true;
                    }
                }
            }

            list.Add(new FramePrecomp
            {
                Cache = c,
                CenteredOx = cxArr,
                CenteredOy = cyArr,
                SolveMask = solveMask,
                EvalMask = evalMask,
                IsHeldOut = idx % 5 == 0,
            });
        }
        return list;
    }

    private static float Wrap01(float x)
    {
        float r = x - MathF.Floor(x);
        return r < 0 ? r + 1.0f : r;
    }
}

