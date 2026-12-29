package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * v11.0.0 self-contained Java rotation-only camera-IMU hand-eye estimator for on-device use.
 *
 * Inputs: camera T_wc trajectory (timestamps in seconds, R_wc[3][3], t_wc[3]) and raw gyro
 * samples (SensorEvent.timestamp in seconds, rad/s, absolute elapsedRealtime timebase).
 * Outputs: R_cam_imu (cam<-imu; p_cam = R_CI * p_imu), Euler xyz deg, time offset td
 * (t_imu = t_cam_stamp + td), gyro bias, residual statistics and split-half stability.
 *
 * Algorithm (same formulation as vio_calib/scripts/calibrate_dynamic_capture.py handeye):
 *  - gyro bias initialised from the quietest 1 s window; accel/gyro excitation stats for QC;
 *  - camera relative rotations A_k = R_wc_i^T R_wc_j for pairs ~0.2 s apart (1.5..45 deg);
 *  - GyroIntegrator cumulative trapezoid + linear interpolation; td grid [-30..30] ms / 1 ms;
 *  - for each td: closed-form Kabsch initial R_CI from rotation vectors, then iterated
 *    Gauss-Newton (numeric Jacobian + soft_l1 IRLS) over R (rotvec) and gyro bias;
 *  - joint refine over R, bias and td; residual = |Log((R_CI B R_CI^T)^T A)| (deg);
 *  - split-half (first/second half pairs) R difference; td from angular speed magnitude.
 *
 * NOT ported: scipy least_squares trust-region details; this is a real, self-contained
 * implementation with the same model/units (not a placeholder). t_cam_imu is NOT estimated
 * (monocular unknown scale). No GT is used anywhere in this class.
 */
public final class OnDeviceHandEye {
    public static final double LAG_S = 0.20;
    public static final double TD_MAX_MS = 30.0;
    public static final double TD_STEP_MS = 1.0;
    public static double F_SCALE = 0.02; // rad, soft_l1 scale; v14: Activity sets 0.002 for gated KLT run (align with B10 f_scale_rad=0.002), 0.02 for v13 comparison/other modes

    public static final class Out {
        public boolean ok = false;
        public String fail = "";
        public String impl = "xunjing OnDeviceHandEye.java (self-contained rotation-only hand-eye; Gauss-Newton+soft_l1+td grid; NOT the vio_calib C++ B10 library)";
        public int nPairs = 0, nPoses = 0;
        public double[][] R = null;
        public double[] eulerDeg = null;
        public double tdMs = 0, tdNormMs = 0;
        public double[] tdCiMs = null;
        public double[] bias = new double[3];
        public double[] staticBias = new double[3];
        public double staticWindowStart = 0;
        public int staticWindowIndex = -1;
        public double resMedian = 0, resMean = 0, resP90 = 0, resMax = 0, resFracLt2 = 0;
        public double splitRDiff = 0;
        public double[] halfMedians = new double[]{0, 0};
        public double tdGridSpanMs = 0;
        public boolean converged = false;
        public int iterations = 0;
        public double cost = 0;
        public JSONObject stats = new JSONObject(); // gyro/accel excitation stats + pair info
        public JSONArray grid = new JSONArray();
        public JSONObject toJson() {
            JSONObject o = new JSONObject();
            try {
                o.put("ok", ok); if (!fail.isEmpty()) o.put("fail", fail);
                o.put("n_pairs", nPairs); o.put("n_cam_poses_used", nPoses); o.put("lag_s", LAG_S);
                if (R != null) {
                    JSONArray ra = new JSONArray(); for (double[] row : R) ra.put(new JSONArray().put(row[0]).put(row[1]).put(row[2]));
                    o.put("R_cam_imu", ra);
                    o.put("R_cam_imu_euler_xyz_deg", new JSONArray().put(eulerDeg[0]).put(eulerDeg[1]).put(eulerDeg[2]));
                    o.put("td_est_ms", tdMs); o.put("td_norm_est_ms", tdNormMs);
                    if (tdCiMs != null) o.put("td_grid_heuristic_ci_ms", new JSONArray().put(tdCiMs[0]).put(tdCiMs[1]));
                    o.put("gyro_bias_est_rad_s", new JSONArray().put(bias[0]).put(bias[1]).put(bias[2]));
                    o.put("static_bias_init_rad_s", new JSONArray().put(staticBias[0]).put(staticBias[1]).put(staticBias[2]));
                    o.put("residuals_deg", new JSONObject().put("median", resMedian).put("mean", resMean).put("p90", resP90).put("max", resMax).put("frac_lt_2deg", resFracLt2));
                    o.put("split_half", new JSONObject().put("R_diff_deg", splitRDiff).put("half_medians_deg", new JSONArray().put(halfMedians[0]).put(halfMedians[1])).put("td_grid_span_ms", tdGridSpanMs));
                    o.put("converged", converged); o.put("iterations", iterations); o.put("cost", cost);
                    o.put("td_convention", "t_imu = t_cam_stamp + td (VINS-Fusion convention)");
                    o.put("R_convention", "R_cam_imu = R_CI (cam<-imu; p_cam = R_CI * p_imu); Euler xyz deg = Rz*Ry*Rx");
                }
                o.put("impl", impl);
                o.put("stats", stats);
                o.put("td_grid", grid);
            } catch (Throwable ignored) {}
            return o;
        }
    }

    // ------------------------- public entry -------------------------
    /**
     * @param camT  camera pose timestamps (seconds, absolute elapsedRealtime)
     * @param camR  R_wc for each pose (3x3 row-major)
     * @param camP  t_wc for each pose (3)
     * @param gyroT gyro timestamps (seconds, same clock)
     * @param gyro  gyro xyz rad/s
     * @param accelT accel timestamps (seconds) (may be null/empty)
     * @param accel accel xyz m/s^2 incl gravity (may be null/empty)
     */
    public static Out estimate(double[] camT, double[][][] camR, double[][] camP, double[] gyroT, double[][] gyro, double[] accelT, double[][] accel) {
        Out out = new Out();
        try {
            if (camT == null || camT.length < 2) { out.fail = "camera_trajectory_too_short"; return out; }
            if (gyroT == null || gyroT.length < 20) { out.fail = "gyro_samples_too_few"; return out; }
            out.nPoses = camT.length;
            // --- IMU stats for QC ---
            out.stats.put("n_gyro", gyroT.length); out.stats.put("gyro_span_s", gyroT[gyroT.length - 1] - gyroT[0]);
            out.stats.put("gyro_rate_hz", (gyroT.length - 1) / Math.max(1e-9, gyroT[gyroT.length - 1] - gyroT[0]));
            double[] gnorm = new double[gyroT.length]; double[] gsum = new double[3]; double[] gmean = new double[3];
            for (int i = 0; i < gyroT.length; i++) { double n = Math.sqrt(gyro[i][0] * gyro[i][0] + gyro[i][1] * gyro[i][1] + gyro[i][2] * gyro[i][2]); gnorm[i] = n; for (int a = 0; a < 3; a++) gsum[a] += gyro[i][a]; }
            for (int a = 0; a < 3; a++) gmean[a] = gsum[a] / gyroT.length;
            double[] gstd = new double[3]; for (int i = 0; i < gyroT.length; i++) for (int a = 0; a < 3; a++) { double d = gyro[i][a] - gmean[a]; gstd[a] += d * d; }
            for (int a = 0; a < 3; a++) gstd[a] = Math.sqrt(gstd[a] / gyroT.length);
            double[] gs = gnorm.clone(); Arrays.sort(gs);
            out.stats.put("gyro_norm_mean", mean(gnorm)); out.stats.put("gyro_norm_p95", gs[(int) Math.min(gs.length - 1, Math.ceil(0.95 * gs.length) - 1)]); out.stats.put("gyro_norm_max", gs[gs.length - 1]);
            out.stats.put("gyro_axis_std", new JSONArray().put(gstd[0]).put(gstd[1]).put(gstd[2]));
            if (accelT != null && accelT.length > 0) {
                double[] an = new double[accelT.length]; double[] am = new double[3];
                for (int i = 0; i < accelT.length; i++) { an[i] = Math.sqrt(accel[i][0] * accel[i][0] + accel[i][1] * accel[i][1] + accel[i][2] * accel[i][2]); for (int a = 0; a < 3; a++) am[a] += accel[i][a]; }
                for (int a = 0; a < 3; a++) am[a] /= accelT.length;
                double[] astd = new double[3]; for (int i = 0; i < accelT.length; i++) for (int a = 0; a < 3; a++) { double d = accel[i][a] - am[a]; astd[a] += d * d; }
                for (int a = 0; a < 3; a++) astd[a] = Math.sqrt(astd[a] / accelT.length);
                out.stats.put("n_accel", accelT.length); out.stats.put("accel_rate_hz", (accelT.length - 1) / Math.max(1e-9, accelT[accelT.length - 1] - accelT[0]));
                out.stats.put("accel_norm_mean", mean(an)); out.stats.put("accel_axis_std", new JSONArray().put(astd[0]).put(astd[1]).put(astd[2])); out.stats.put("accel_axis_std_sum", astd[0] + astd[1] + astd[2]);
            }
            // --- static bias (quietest 1s window) ---
            double dtImu = medianDiff(gyroT); int nWin = Math.max(5, (int) Math.round(1.0 / Math.max(1e-4, dtImu))); nWin = Math.min(nWin, Math.max(5, gyroT.length / 2));
            double bestScore = Double.MAX_VALUE; int bestI = 0; double[] bestBias = new double[3];
            for (int i = 0; i + nWin <= gyroT.length; i += Math.max(1, nWin / 4)) {
                double[] mm = new double[3]; double[] mg = new double[nWin]; for (int k = 0; k < nWin; k++) { int idx = i + k; for (int a = 0; a < 3; a++) mm[a] += gyro[idx][a]; mg[k] = Math.sqrt(gyro[idx][0] * gyro[idx][0] + gyro[idx][1] * gyro[idx][1] + gyro[idx][2] * gyro[idx][2]); }
                for (int a = 0; a < 3; a++) mm[a] /= nWin;
                double score = variance(mg); for (int k = 0; k < nWin; k++) for (int a = 0; a < 3; a++) { double d = gyro[i + k][a] - mm[a]; score += d * d / nWin; }
                if (score < bestScore) { bestScore = score; bestI = i; bestBias = mm; }
            }
            out.staticBias = bestBias; out.staticWindowIndex = bestI; out.staticWindowStart = gyroT[bestI] - gyroT[0];
            out.stats.put("static_window_start_s", out.staticWindowStart); out.stats.put("static_window_len_s", Math.min(1.0, gyroT[Math.min(gyroT.length - 1, bestI + nWin - 1)] - gyroT[bestI]));
            out.stats.put("static_bias_rad_s", new JSONArray().put(bestBias[0]).put(bestBias[1]).put(bestBias[2]));
            out.bias = bestBias.clone(); out.staticBias = bestBias.clone();
            // --- camera pairs ---
            double[] dts = diff(camT); double medDt = median(dts); double maxGap = Math.max(0.016, 1.8 * medDt);
            List<int[]> ranges = new ArrayList<>(); int a0 = 0; for (int i = 0; i < dts.length; i++) if (dts[i] > maxGap) { ranges.add(new int[]{a0, i}); a0 = i + 1; } ranges.add(new int[]{a0, camT.length - 1});
            List<Integer> ks = new ArrayList<>(), js = new ArrayList<>(); List<double[][]> As = new ArrayList<>(); List<double[]> logs = new ArrayList<>(); List<Double> angs = new ArrayList<>();
            for (int[] rg : ranges) {
                int a = rg[0], b = rg[1]; if (b - a < 2) continue;
                for (int k = a; k < b; k++) {
                    double target = camT[k] + LAG_S; int pos = lowerBound(camT, target, k + 1, b + 1);
                    int jj = -1; double bd = 1e9;
                    for (int c : new int[]{pos - 1, pos}) { if (c <= k || c < a || c > b) continue; double d = Math.abs(camT[c] - target); if (d < bd) { bd = d; jj = c; } }
                    if (jj < 0) continue; if (Math.abs((camT[jj] - camT[k]) - LAG_S) > Math.max(0.02, 0.35 * LAG_S)) continue;
                    double[][] A = mul(transpose(camR[k]), camR[jj]); double ang = angleDeg(A);
                    if (ang < 1.5 || ang > 45.0) continue;
                    ks.add(k); js.add(jj); As.add(A); logs.add(rotvec(A)); angs.add(ang);
                }
            }
            out.nPairs = ks.size(); out.stats.put("n_pairs", out.nPairs); out.stats.put("pairs_angle_mean_deg", mean(angs));
            if (out.nPairs < 30) { out.fail = "too_few_camera_rotation_pairs(n=" + out.nPairs + ")"; return out; }
            int np = out.nPairs; double[] t1 = new double[np], t2 = new double[np], dt = new double[np]; double[][] logA = new double[np][3]; double[][][] Aarr = new double[np][][];
            for (int i = 0; i < np; i++) { t1[i] = camT[ks.get(i)]; t2[i] = camT[js.get(i)]; dt[i] = t2[i] - t1[i]; logA[i] = logs.get(i); Aarr[i] = As.get(i); }
            GyroIntegrator gi = new GyroIntegrator(gyroT, gyro);
            // --- td grid ---
            int ng = (int) Math.round(2 * TD_MAX_MS / TD_STEP_MS) + 1; double[] gridCost = new double[ng]; double[] gridTd = new double[ng];
            Opt best = null; double bestTd = 0;
            for (int g = 0; g < ng; g++) {
                double td = (-TD_MAX_MS + g * TD_STEP_MS) / 1000.0; gridTd[g] = td;
                Opt o = optimizeR_Bias(td, t1, t2, dt, logA, Aarr, gi, bestBias, null, false);
                gridCost[g] = o.cost; out.grid.put(new JSONObject().put("td_ms", td * 1000).put("cost", o.cost).put("median_resid_deg", o.medianResidDeg));
                if (best == null || o.cost < best.cost) { best = o; bestTd = td; }
            }
            // --- joint refine R, bias, td ---
            Opt fin = optimizeR_BiasTd(bestTd, t1, t2, dt, logA, Aarr, gi, best, out);
            double td = fin.td;
            // td from speed magnitude only (R independent)
            double tdNorm = 0, bestSpeedErr = 1e9;
            for (int g = 0; g < ng; g++) {
                double tg = gridTd[g]; double[] th = gi.integral(t1, t2, tg, tg); double errSum = 0;
                for (int i = 0; i < np; i++) {
                    double[] w = new double[]{th[i * 3] - fin.bias[0] * dt[i], th[i * 3 + 1] - fin.bias[1] * dt[i], th[i * 3 + 2] - fin.bias[2] * dt[i]};
                    double sp = Math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) / dt[i]; double sc = Math.sqrt(logA[i][0] * logA[i][0] + logA[i][1] * logA[i][1] + logA[i][2] * logA[i][2]) / dt[i];
                    errSum += Math.abs(sp - sc);
                }
                double e = errSum / np; if (e < bestSpeedErr) { bestSpeedErr = e; tdNorm = tg * 1000; }
            }
            int imin = 0; for (int g = 1; g < ng; g++) if (gridCost[g] < gridCost[imin]) imin = g;
            double thr = gridCost[imin] * 1.05 + 1e-9; int lo = imin, hi = imin; while (lo > 0 && gridCost[lo - 1] <= thr) lo--; while (hi < ng - 1 && gridCost[hi + 1] <= thr) hi++;
            out.tdCiMs = new double[]{gridTd[lo] * 1000, gridTd[hi] * 1000}; out.tdGridSpanMs = out.tdCiMs[1] - out.tdCiMs[0];
            // split-half refit at full td
            int mid = np / 2; Opt h0 = optimizeR_Bias(td, t1, t2, dt, logA, Aarr, gi, bestBias, new int[]{0, mid}, false); Opt h1 = optimizeR_Bias(td, t1, t2, dt, logA, Aarr, gi, bestBias, new int[]{mid, np}, false);
            double Rdiff = h0.R != null && h1.R != null ? angleDeg(mul(transpose(h0.R), h1.R)) : 0;
            // residuals
            double[] rn = finalResiduals(fin, t1, t2, dt, logA, Aarr, gi); double[] rd = new double[rn.length]; for (int i = 0; i < rn.length; i++) rd[i] = Math.toDegrees(rn[i]);
            double[] rds = rd.clone(); Arrays.sort(rds);
            out.ok = true; out.R = fin.R; out.eulerDeg = eulerXyzDeg(fin.R); out.tdMs = td * 1000; out.tdNormMs = tdNorm; out.bias = fin.bias.clone();
            out.resMedian = medianSorted(rds); out.resMean = mean(rd); out.resP90 = rds[(int) Math.min(rds.length - 1, Math.ceil(0.90 * rds.length) - 1)]; out.resMax = rds[rds.length - 1];
            int lt = 0; for (double v : rd) if (v < 2.0) lt++; out.resFracLt2 = lt / (double) rd.length;
            out.splitRDiff = Rdiff; out.halfMedians = new double[]{h0.medianResidDeg, h1.medianResidDeg}; out.converged = fin.converged; out.iterations = fin.iters; out.cost = fin.cost;
            return out;
        } catch (Throwable t) {
            out.ok = false; out.fail = "handeye_exception:" + t; return out;
        }
    }

    // ------------------------- optimizer -------------------------
    private static final class Opt { double[][] R; double[] bias; double td; double cost, medianResidDeg; int iters; boolean converged; }

    private static double[] residualsR(double[][] R, double[] bias, double td, double[] t1, double[] t2, double[] dt, double[][] logA, double[][][] Aarr, GyroIntegrator gi) {
        double[] th = gi.integral(t1, t2, td, td); int np = t1.length; double[] res = new double[np * 3];
        for (int i = 0; i < np; i++) {
            double[][] w = rotvecToMat(new double[]{th[i * 3] - bias[0] * dt[i], th[i * 3 + 1] - bias[1] * dt[i], th[i * 3 + 2] - bias[2] * dt[i]});
            double[][] B = w; double[][] Pred = mul(mul(R, B), transpose(R)); double[][] Rerr = mul(transpose(Pred), Aarr[i]); double[] r = rotvec(Rerr);
            res[i * 3] = r[0]; res[i * 3 + 1] = r[1]; res[i * 3 + 2] = r[2];
        }
        return res;
    }
    private static double[] finalResiduals(Opt o, double[] t1, double[] t2, double[] dt, double[][] logA, double[][][] Aarr, GyroIntegrator gi) {
        double[] r = residualsR(o.R, o.bias, o.td, t1, t2, dt, logA, Aarr, gi); double[] n = new double[r.length / 3]; for (int i = 0; i < n.length; i++) n[i] = Math.sqrt(r[i * 3] * r[i * 3] + r[i * 3 + 1] * r[i * 3 + 1] + r[i * 3 + 2] * r[i * 3 + 2]); return n;
    }
    private static double[] resForVector(double[][] R, double[] bias, double td, double[] t1, double[] t2, double[] dt, double[][][] Aarr, GyroIntegrator gi) { return residualsR(R, bias, td, t1, t2, dt, null, Aarr, gi); }

    /** Optimize R and bias for fixed td with Gauss-Newton + soft_l1 IRLS; optional pair slice [from,to). */
    private static Opt optimizeR_Bias(double td, double[] t1, double[] t2, double[] dt, double[][] logA, double[][][] Aarr, GyroIntegrator gi, double[] biasInit, int[] slice, boolean quiet) {
        int from = slice == null ? 0 : slice[0], to = slice == null ? t1.length : slice[1]; int np = to - from;
        double[] tt1 = Arrays.copyOfRange(t1, from, to), tt2 = Arrays.copyOfRange(t2, from, to), ddt = Arrays.copyOfRange(dt, from, to); double[][][] AA = Arrays.copyOfRange(Aarr, from, to); double[][] ll = Arrays.copyOfRange(logA, from, to);
        double[] th = gi.integral(tt1, tt2, td, td); double[] u = new double[np * 3], v = new double[np * 3];
        for (int i = 0; i < np; i++) { u[i * 3] = th[i * 3] - biasInit[0] * ddt[i]; u[i * 3 + 1] = th[i * 3 + 1] - biasInit[1] * ddt[i]; u[i * 3 + 2] = th[i * 3 + 2] - biasInit[2] * ddt[i]; v[i * 3] = ll[i][0]; v[i * 3 + 1] = ll[i][1]; v[i * 3 + 2] = ll[i][2]; }
        double[][] R0 = kabsch(u, v, np);
        double[][] R = R0; double[] bias = biasInit.clone();
        double[] x = new double[]{rotvec(R)[0], rotvec(R)[1], rotvec(R)[2], bias[0], bias[1], bias[2]};
        Opt o = gnFixedTd(x, td, tt1, tt2, ddt, AA, gi, np);
        o.td = td;
        return o;
    }

    private static Opt gnFixedTd(double[] x, double td, double[] t1, double[] t2, double[] dt, double[][][] Aarr, GyroIntegrator gi, int np) {
        double[] th = gi.integral(t1, t2, td, td); int m = 6; int nres = np * 3;
        double[][] R = rotvecToMat(new double[]{x[0], x[1], x[2]}); double[] bias = new double[]{x[3], x[4], x[5]};
        Opt o = new Opt(); double lam = 1e-6; int it = 0; boolean conv = false; double costPrev = Double.MAX_VALUE;
        for (it = 0; it < 30; it++) {
            double[] r = residualsFull(R, bias, td, t1, t2, dt, th, Aarr);
            costPrev = softCost(r); o.medianResidDeg = residualMedianDeg(r);
            // finite-diff Jacobian (m x nres)
            double[][] J = new double[m][nres];
            double[] eps = new double[]{1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6};
            for (int p = 0; p < m; p++) {
                double[] xp = x.clone(); xp[p] += eps[p]; double[][] Rp = rotvecToMat(new double[]{xp[0], xp[1], xp[2]}); double[] bp = new double[]{xp[3], xp[4], xp[5]};
                double[] rp = residualsFull(Rp, bp, td, t1, t2, dt, th, Aarr);
                for (int k = 0; k < nres; k++) J[p][k] = (rp[k] - r[k]) / eps[p];
            }
            // soft_l1 weights
            double[] w = new double[np]; for (int i = 0; i < np; i++) { double rn = Math.sqrt(r[i * 3] * r[i * 3] + r[i * 3 + 1] * r[i * 3 + 1] + r[i * 3 + 2] * r[i * 3 + 2]); w[i] = 1.0 / Math.sqrt(1.0 + (rn * rn) / (F_SCALE * F_SCALE)); }
            double[][] H = new double[m][m]; double[] g = new double[m];
            for (int a = 0; a < m; a++) { for (int b = a; b < m; b++) { double s = 0; for (int i = 0; i < np; i++) { double wi = w[i]; s += wi * (J[a][i * 3] * J[b][i * 3] + J[a][i * 3 + 1] * J[b][i * 3 + 1] + J[a][i * 3 + 2] * J[b][i * 3 + 2]); } H[a][b] = s; H[b][a] = s; } double gs = 0; for (int i = 0; i < np; i++) { double wi = w[i]; gs += wi * (J[a][i * 3] * r[i * 3] + J[a][i * 3 + 1] * r[i * 3 + 1] + J[a][i * 3 + 2] * r[i * 3 + 2]); } g[a] = -gs; }
            for (int a = 0; a < m; a++) H[a][a] += lam;
            double[] dx = solve6(H, g); if (dx == null) break;
            // clip step & backtracking
            double sc = 1.0; double nrm = Math.sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]); if (nrm > 0.3) sc = Math.min(sc, 0.3 / nrm);
            double bn = Math.sqrt(dx[3] * dx[3] + dx[4] * dx[4] + dx[5] * dx[5]); if (bn > 0.05) sc = Math.min(sc, 0.05 / bn);
            double[] xnew = x.clone(); boolean accepted = false;
            for (int ls = 0; ls < 8; ls++) {
                for (int p = 0; p < m; p++) xnew[p] = x[p] + sc * dx[p];
                double[][] Rn = rotvecToMat(new double[]{xnew[0], xnew[1], xnew[2]}); double[] bnew = new double[]{xnew[3], xnew[4], xnew[5]};
                double[] rn = residualsFull(Rn, bnew, td, t1, t2, dt, th, Aarr); double cn = softCost(rn);
                if (cn <= costPrev) { x = xnew; R = Rn; bias = bnew; accepted = true; break; }
                sc *= 0.5;
            }
            if (!accepted) { conv = true; break; }
            if (Math.abs(costPrev - softCost(residualsFull(R, bias, td, t1, t2, dt, th, Aarr))) < 1e-13 && nrm < 1e-7) { conv = true; break; }
        }
        double[] rf = residualsFull(R, bias, td, t1, t2, dt, th, Aarr);
        o.R = R; o.bias = bias; o.cost = softCost(rf); o.medianResidDeg = residualMedianDeg(rf); o.iters = it + 1; o.converged = conv; return o;
    }

    private static Opt optimizeR_BiasTd(double tdInit, double[] t1, double[] t2, double[] dt, double[][] logA, double[][][] Aarr, GyroIntegrator gi, Opt init, Out out) {
        int np = t1.length, m = 7; double[] x = new double[]{rotvec(init.R)[0], rotvec(init.R)[1], rotvec(init.R)[2], init.bias[0], init.bias[1], init.bias[2], tdInit};
        double lam = 1e-6; Opt o = new Opt(); boolean conv = false; int it = 0;
        for (it = 0; it < 30; it++) {
            double[] r = residualsJoint(x, t1, t2, dt, Aarr, gi); double c0 = softCost(r);
            double[][] J = new double[m][r.length]; double[] eps = new double[]{1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 2e-5};
            for (int p = 0; p < m; p++) { double[] xp = x.clone(); xp[p] += eps[p]; double[] rp = residualsJoint(xp, t1, t2, dt, Aarr, gi); for (int k = 0; k < r.length; k++) J[p][k] = (rp[k] - r[k]) / eps[p]; }
            double[] w = new double[np]; for (int i = 0; i < np; i++) { double rn = Math.sqrt(r[i * 3] * r[i * 3] + r[i * 3 + 1] * r[i * 3 + 1] + r[i * 3 + 2] * r[i * 3 + 2]); w[i] = 1.0 / Math.sqrt(1.0 + (rn * rn) / (F_SCALE * F_SCALE)); }
            double[][] H = new double[m][m]; double[] g = new double[m];
            for (int a = 0; a < m; a++) { for (int b = a; b < m; b++) { double s = 0; for (int i = 0; i < np; i++) { double wi = w[i]; s += wi * (J[a][i * 3] * J[b][i * 3] + J[a][i * 3 + 1] * J[b][i * 3 + 1] + J[a][i * 3 + 2] * J[b][i * 3 + 2]); } H[a][b] = s; H[b][a] = s; } double gs = 0; for (int i = 0; i < np; i++) { double wi = w[i]; gs += wi * (J[a][i * 3] * r[i * 3] + J[a][i * 3 + 1] * r[i * 3 + 1] + J[a][i * 3 + 2] * r[i * 3 + 2]); } g[a] = -gs; }
            for (int a = 0; a < m; a++) H[a][a] += lam;
            double[] dx = solveN(H, g); if (dx == null) break;
            double sc = 1.0; double nrm = Math.sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]); if (nrm > 0.15) sc = Math.min(sc, 0.15 / nrm);
            double bn = Math.sqrt(dx[3] * dx[3] + dx[4] * dx[4] + dx[5] * dx[5]); if (bn > 0.03) sc = Math.min(sc, 0.03 / bn);
            if (Math.abs(dx[6]) > 0.003) sc = Math.min(sc, 0.003 / Math.abs(dx[6]));
            boolean accepted = false; double[] xn = x.clone();
            for (int ls = 0; ls < 8; ls++) {
                for (int p = 0; p < m; p++) xn[p] = x[p] + sc * dx[p];
                if (Math.abs(xn[6]) > TD_MAX_MS / 1000.0) { sc *= 0.5; continue; }
                for (int p = 3; p < 6; p++) if (Math.abs(xn[p]) > 0.2) xn[p] = Math.signum(xn[p]) * 0.2;
                double cn = softCost(residualsJoint(xn, t1, t2, dt, Aarr, gi));
                if (cn <= c0) { x = xn; accepted = true; break; }
                sc *= 0.5;
            }
            if (!accepted) { conv = true; break; }
            o.medianResidDeg = residualMedianDeg(residualsJoint(x, t1, t2, dt, Aarr, gi));
            if (nrm < 1e-8 && Math.abs(dx[6]) < 1e-8) { conv = true; break; }
        }
        double[] rf = residualsJoint(x, t1, t2, dt, Aarr, gi);
        o.R = rotvecToMat(new double[]{x[0], x[1], x[2]}); o.bias = new double[]{x[3], x[4], x[5]}; o.td = x[6]; o.cost = softCost(rf); o.medianResidDeg = residualMedianDeg(rf); o.iters = it + 1; o.converged = conv;
        return o;
    }

    private static double[] residualsJoint(double[] x, double[] t1, double[] t2, double[] dt, double[][][] Aarr, GyroIntegrator gi) {
        double td = x[6]; double[] th = gi.integral(t1, t2, td, td); double[][] R = rotvecToMat(new double[]{x[0], x[1], x[2]}); double[] b = new double[]{x[3], x[4], x[5]};
        return residualsFull(R, b, td, t1, t2, dt, th, Aarr);
    }
    private static double[] residualsFull(double[][] R, double[] bias, double td, double[] t1, double[] t2, double[] dt, double[] th, double[][][] Aarr) {
        int np = t1.length; double[] res = new double[np * 3]; double[][] Rt = transpose(R);
        for (int i = 0; i < np; i++) {
            double[][] w = rotvecToMat(new double[]{th[i * 3] - bias[0] * dt[i], th[i * 3 + 1] - bias[1] * dt[i], th[i * 3 + 2] - bias[2] * dt[i]});
            double[][] Pred = mul(mul(R, w), Rt); double[][] Rerr = mul(transpose(Pred), Aarr[i]); double[] r = rotvec(Rerr);
            res[i * 3] = r[0]; res[i * 3 + 1] = r[1]; res[i * 3 + 2] = r[2];
        }
        return res;
    }
    private static double softCost(double[] r) {
        double c2 = F_SCALE * F_SCALE, s = 0; int n = r.length / 3;
        for (int i = 0; i < n; i++) { double rn2 = r[i * 3] * r[i * 3] + r[i * 3 + 1] * r[i * 3 + 1] + r[i * 3 + 2] * r[i * 3 + 2]; s += 2 * c2 * (Math.sqrt(1 + rn2 / c2) - 1); }
        return s / Math.max(1, n);
    }
    private static double residualMedianDeg(double[] r) { double[] d = new double[r.length / 3]; for (int i = 0; i < d.length; i++) d[i] = Math.toDegrees(Math.sqrt(r[i * 3] * r[i * 3] + r[i * 3 + 1] * r[i * 3 + 1] + r[i * 3 + 2] * r[i * 3 + 2])); Arrays.sort(d); return medianSorted(d); }

    // ------------------------- linear solve -------------------------
    private static double[] solve6(double[][] H, double[] g) { return solveN(H, g); }
    private static double[] solveN(double[][] H, double[] g) {
        int n = g.length; double[][] a = new double[n][n + 1]; for (int i = 0; i < n; i++) { System.arraycopy(H[i], 0, a[i], 0, n); a[i][n] = g[i]; }
        for (int c = 0; c < n; c++) {
            int piv = c; for (int r = c + 1; r < n; r++) if (Math.abs(a[r][c]) > Math.abs(a[piv][c])) piv = r;
            if (Math.abs(a[piv][c]) < 1e-14) return null; double[] tmp = a[c]; a[c] = a[piv]; a[piv] = tmp;
            double d = a[c][c]; for (int k = c; k <= n; k++) a[c][k] /= d;
            for (int r = 0; r < n; r++) { if (r == c) continue; double f = a[r][c]; if (f == 0) continue; for (int k = c; k <= n; k++) a[r][k] -= f * a[c][k]; }
        }
        double[] x = new double[n]; for (int i = 0; i < n; i++) x[i] = a[i][n]; return x;
    }

    // ------------------------- SO(3) / linear algebra -------------------------
    static double[][] transpose(double[][] A) { double[][] B = new double[3][3]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) B[i][j] = A[j][i]; return B; }
    static double[][] mul(double[][] A, double[][] B) { double[][] C = new double[3][3]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double s = 0; for (int k = 0; k < 3; k++) s += A[i][k] * B[k][j]; C[i][j] = s; } return C; }
    static double[][] rotvecToMat(double[] v) {
        double th = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        double[][] R = new double[3][3];
        if (th < 1e-12) { R[0][0] = R[1][1] = R[2][2] = 1; return R; }
        double x = v[0] / th, y = v[1] / th, z = v[2] / th, c = Math.cos(th), s = Math.sin(th), C = 1 - c;
        R[0][0] = c + x * x * C; R[0][1] = x * y * C - z * s; R[0][2] = x * z * C + y * s;
        R[1][0] = y * x * C + z * s; R[1][1] = c + y * y * C; R[1][2] = y * z * C - x * s;
        R[2][0] = z * x * C - y * s; R[2][1] = z * y * C + x * s; R[2][2] = c + z * z * C;
        return R;
    }
    static double[] rotvec(double[][] R) {
        double tr = R[0][0] + R[1][1] + R[2][2]; double c = Math.max(-1.0, Math.min(1.0, (tr - 1) / 2.0)); double th = Math.acos(c);
        if (th < 1e-8) return new double[]{0.5 * (R[2][1] - R[1][2]), 0.5 * (R[0][2] - R[2][0]), 0.5 * (R[1][0] - R[0][1])};
        if (Math.PI - th < 1e-5) {
            double[] ax = new double[3]; double d = Math.sqrt(Math.max(0, (R[0][0] + 1) / 2));
            if (d > 1e-6) { ax[0] = d; ax[1] = R[0][1] / (2 * d); ax[2] = R[0][2] / (2 * d); } else { ax[0] = 0; d = Math.sqrt(Math.max(0, (R[1][1] + 1) / 2)); ax[1] = d; ax[2] = R[1][2] / (2 * Math.max(d, 1e-9)); }
            double n = Math.sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]); ax[0] /= n; ax[1] /= n; ax[2] /= n; return new double[]{ax[0] * th, ax[1] * th, ax[2] * th};
        }
        double f = th / (2 * Math.sin(th)); return new double[]{(R[2][1] - R[1][2]) * f, (R[0][2] - R[2][0]) * f, (R[1][0] - R[0][1]) * f};
    }
    static double angleDeg(double[][] R) { double c = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)); return Math.toDegrees(Math.acos(c)); }
    static double[] eulerXyzDeg(double[][] R) { return new double[]{Math.toDegrees(Math.atan2(R[2][1], R[2][2])), Math.toDegrees(Math.asin(Math.max(-1, Math.min(1, -R[2][0])))), Math.toDegrees(Math.atan2(R[1][0], R[0][0]))}; }
    static double[][] quatToMat(double qx, double qy, double qz, double qw) {
        double n = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw); if (n < 1e-12) { return new double[][]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; }
        qx /= n; qy /= n; qz /= n; qw /= n;
        return new double[][]{{1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)}, {2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)}, {2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)}};
    }
    static double[] matToQuat(double[][] R) {
        double tr = R[0][0] + R[1][1] + R[2][2], qw, qx, qy, qz;
        if (tr > 0) { double s = Math.sqrt(tr + 1) * 2; qw = 0.25 * s; qx = (R[2][1] - R[1][2]) / s; qy = (R[0][2] - R[2][0]) / s; qz = (R[1][0] - R[0][1]) / s; }
        else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) { double s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2; qw = (R[2][1] - R[1][2]) / s; qx = 0.25 * s; qy = (R[0][1] + R[1][0]) / s; qz = (R[0][2] + R[2][0]) / s; }
        else if (R[1][1] > R[2][2]) { double s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2; qw = (R[0][2] - R[2][0]) / s; qx = (R[0][1] + R[1][0]) / s; qy = 0.25 * s; qz = (R[1][2] + R[2][1]) / s; }
        else { double s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2; qw = (R[1][0] - R[0][1]) / s; qx = (R[0][2] + R[2][0]) / s; qy = (R[1][2] + R[2][1]) / s; qz = 0.25 * s; }
        return new double[]{qx, qy, qz, qw};
    }
    private static double[][] kabsch(double[] u, double[] v, int n) {
        double[][] H = new double[3][3];
        for (int i = 0; i < n; i++) for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) H[a][b] += v[i * 3 + a] * u[i * 3 + b]; // H = sum v u^T
        // SVD H = U S V^T via eigen of H^T H (V) then U = H V / s
        double[][] HtH = mul(transpose(H), H); double[][] V = jacobiEigenSymmetric(HtH);
        double[][] U = new double[3][3]; double[] sv = new double[3];
        for (int c = 0; c < 3; c++) { double vx = V[0][c], vy = V[1][c], vz = V[2][c]; double ux = H[0][0] * vx + H[0][1] * vy + H[0][2] * vz, uy = H[1][0] * vx + H[1][1] * vy + H[1][2] * vz, uz = H[2][0] * vx + H[2][1] * vy + H[2][2] * vz; double s = Math.sqrt(ux * ux + uy * uy + uz * uz); sv[c] = s; if (s > 1e-12) { U[0][c] = ux / s; U[1][c] = uy / s; U[2][c] = uz / s; } }
        if (sv[0] < 1e-12 || sv[1] < 1e-12) { return new double[][]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; }
        // ensure right-handed U: if det(U)<0 flip col 2
        double detU = U[0][0] * (U[1][1] * U[2][2] - U[1][2] * U[2][1]) - U[0][1] * (U[1][0] * U[2][2] - U[1][2] * U[2][0]) + U[0][2] * (U[1][0] * U[2][1] - U[1][1] * U[2][0]);
        if (detU < 0) { U[0][2] *= -1; U[1][2] *= -1; U[2][2] *= -1; }
        double[][] R = mul(U, transpose(V));
        return R;
    }
    /** Jacobi eigen decomposition of symmetric 3x3; returns V columns eigenvectors (sorted desc). */
    private static double[][] jacobiEigenSymmetric(double[][] A) {
        double[][] a = new double[3][3]; for (int i = 0; i < 3; i++) a[i] = A[i].clone(); double[][] V = new double[][]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int sweep = 0; sweep < 30; sweep++) {
            int p = 0, q = 1; double mx = Math.abs(a[0][1]); if (Math.abs(a[0][2]) > mx) { mx = Math.abs(a[0][2]); p = 0; q = 2; } if (Math.abs(a[1][2]) > mx) { mx = Math.abs(a[1][2]); p = 1; q = 2; }
            if (mx < 1e-14) break;
            double app = a[p][p], aqq = a[q][q], apq = a[p][q]; double phi = 0.5 * Math.atan2(2 * apq, aqq - app); double c = Math.cos(phi), s = Math.sin(phi);
            for (int k = 0; k < 3; k++) { double akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
            for (int k = 0; k < 3; k++) { double apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
            for (int k = 0; k < 3; k++) { double vkp = V[k][p], vkq = V[k][q]; V[k][p] = c * vkp - s * vkq; V[k][q] = s * vkp + c * vkq; }
        }
        return V;
    }

    // ------------------------- gyro integrator -------------------------
    public static final class GyroIntegrator {
        final double[] t; final double[][] cum;
        public GyroIntegrator(double[] t, double[][] gyro) {
            this.t = t; int n = t.length; cum = new double[3][n];
            for (int i = 1; i < n; i++) { double dt = t[i] - t[i - 1]; for (int a = 0; a < 3; a++) cum[a][i] = cum[a][i - 1] + 0.5 * (gyro[i][a] + gyro[i - 1][a]) * dt; }
        }
        public double[] integral(double[] a, double[] b, double td, double tdUnused) {
            int n = t.length, m = a.length; double[] out = new double[m * 3];
            for (int i = 0; i < m; i++) { double aa = a[i] + td, bb = b[i] + td; for (int k = 0; k < 3; k++) out[i * 3 + k] = interp(bb, k) - interp(aa, k); }
            return out;
        }
        private double interp(double x, int k) {
            int n = t.length; if (x <= t[0]) return cum[k][0]; if (x >= t[n - 1]) return cum[k][n - 1];
            int lo = 0, hi = n - 1; while (hi - lo > 1) { int mid = (lo + hi) >>> 1; if (t[mid] <= x) lo = mid; else hi = mid; }
            double f = (x - t[lo]) / Math.max(1e-12, t[hi] - t[lo]); return cum[k][lo] + f * (cum[k][hi] - cum[k][lo]);
        }
    }

    // ------------------------- utils -------------------------
    private static int lowerBound(double[] a, double v, int lo, int hi) { int l = lo, r = hi; while (l < r) { int m = (l + r) >>> 1; if (a[m] < v) l = m + 1; else r = m; } return l; }
    private static double[] diff(double[] a) { double[] d = new double[a.length - 1]; for (int i = 0; i < d.length; i++) d[i] = a[i + 1] - a[i]; return d; }
    private static double medianDiff(double[] t) { double[] d = diff(t); Arrays.sort(d); return medianSorted(d); }
    private static double median(double[] a) { double[] b = a.clone(); Arrays.sort(b); return medianSorted(b); }
    private static double medianSorted(double[] s) { if (s.length == 0) return 0; return s.length % 2 == 1 ? s[s.length / 2] : 0.5 * (s[s.length / 2 - 1] + s[s.length / 2]); }
    private static double mean(double[] a) { if (a.length == 0) return 0; double s = 0; for (double v : a) s += v; return s / a.length; }
    private static double mean(List<Double> a) { if (a.isEmpty()) return 0; double s = 0; for (double v : a) s += v; return s / a.size(); }
    private static double variance(double[] a) { double m = mean(a), s = 0; for (double v : a) s += (v - m) * (v - m); return s / Math.max(1, a.length); }
}
