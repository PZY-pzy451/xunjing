package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Host harness: exercises the real OnDeviceHandEye.estimate with host ChArUco PnP poses + synthetic IMU. */
public final class HandEyeHostTest {
    static double[][] mat(JSONArray a) {
        double[][] R = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[i][j] = a.getJSONArray(i).getDouble(j);
        return R;
    }

    static double[][] mul(double[][] a, double[][] b) {
        double[][] c = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double s = 0; for (int k = 0; k < 3; k++) s += a[i][k] * b[k][j]; c[i][j] = s; }
        return c;
    }

    static double[][] tr(double[][] a) { double[][] b = new double[3][3]; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) b[i][j] = a[j][i]; return b; }

    static double angleDeg(double[][] R) {
        double c = Math.max(-1, Math.min(1, (R[0][0] + R[1][1] + R[2][2] - 1) / 2));
        return Math.toDegrees(Math.acos(c));
    }

    public static void main(String[] args) throws Exception {
        File base = new File(args.length > 0 ? args[0] : ".");
        JSONObject calib = new JSONObject(new String(Files.readAllBytes(new File(base, "host_calib.json").toPath()), StandardCharsets.UTF_8));
        JSONObject meta = new JSONObject(new String(Files.readAllBytes(new File(base, "out/charuco_demo/meta.json").toPath()), StandardCharsets.UTF_8));
        JSONObject truth = new JSONObject(new String(Files.readAllBytes(new File(base, "out/truth.json").toPath()), StandardCharsets.UTF_8));
        java.util.HashMap<String, Long> ts = new java.util.HashMap<>();
        JSONArray mf = meta.getJSONArray("frames");
        for (int i = 0; i < mf.length(); i++) {
            JSONObject o = mf.getJSONObject(i);
            ts.put(new File(o.getString("file")).getName(), o.getLong("timestamp_ns"));
        }
        // IMU CSV (ImuCapture format)
        List<double[]> g = new ArrayList<>(), a = new ArrayList<>();
        List<String> lines = Files.readAllLines(new File(base, "out/charuco_demo/imu.csv").toPath(), StandardCharsets.UTF_8);
        for (String line : lines) {
            if (line.startsWith("timestamp") || line.trim().isEmpty()) continue;
            String[] p = line.split(",");
            long tns = Long.parseLong(p[0]);
            double sec = tns / 1e9;
            double x = Double.parseDouble(p[3]), y = Double.parseDouble(p[4]), z = Double.parseDouble(p[5]);
            if (p[2].equals("gyro")) g.add(new double[]{sec, x, y, z}); else a.add(new double[]{sec, x, y, z});
        }
        g.sort(Comparator.comparingDouble(o -> o[0])); a.sort(Comparator.comparingDouble(o -> o[0]));
        double[] gyroT = new double[g.size()]; double[][] gyro = new double[g.size()][];
        for (int i = 0; i < g.size(); i++) { gyroT[i] = g.get(i)[0]; gyro[i] = new double[]{g.get(i)[1], g.get(i)[2], g.get(i)[3]}; }
        double[] accelT = new double[a.size()]; double[][] accel = new double[a.size()][];
        for (int i = 0; i < a.size(); i++) { accelT[i] = a.get(i)[0]; accel[i] = new double[]{a.get(i)[1], a.get(i)[2], a.get(i)[3]}; }

        JSONArray cf = calib.getJSONArray("frames");
        List<Double> cT = new ArrayList<>(); List<double[][]> cR = new ArrayList<>(); List<double[]> cP = new ArrayList<>();
        for (int i = 0; i < cf.length(); i++) {
            JSONObject f = cf.getJSONObject(i);
            String name = new File(f.getString("name")).getName();
            Long t = ts.get(name);
            if (t == null) continue;
            JSONArray rw = f.getJSONArray("R_wc"), tw = f.getJSONArray("t_wc");
            double[][] R = new double[3][3];
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) R[r][c] = rw.getDouble(r * 3 + c);
            cT.add(t / 1e9); cR.add(R); cP.add(new double[]{tw.getDouble(0), tw.getDouble(1), tw.getDouble(2)});
        }
        double[] camT = new double[cT.size()]; double[][][] camR = new double[cT.size()][][]; double[][] camP = new double[cT.size()][];
        for (int i = 0; i < camT.length; i++) { camT[i] = cT.get(i); camR[i] = cR.get(i); camP[i] = cP.get(i); }
        OnDeviceHandEye.F_SCALE = 0.02;
        OnDeviceHandEye.Out he = OnDeviceHandEye.estimate(camT, camR, camP, gyroT, gyro, accelT, accel);
        JSONObject truthH = truth.getJSONObject("handeye");
        double[][] Rtruth = mat(truthH.getJSONArray("R_CI_cam_imu"));
        double tdTruth = truthH.getDouble("td_ms");
        JSONObject out = new JSONObject();
        out.put("ok", he.ok); out.put("fail", he.fail); out.put("pairs", he.nPairs); out.put("n_cam_poses", camT.length);
        out.put("gyro_samples", gyroT.length);
        if (he.ok && he.R != null) {
            double errR = angleDeg(mul(tr(Rtruth), he.R));
            out.put("R_err_deg", errR);
            out.put("td_est_ms", he.tdMs); out.put("td_truth_ms", tdTruth); out.put("td_err_ms", he.tdMs - tdTruth);
            out.put("td_ci_ms", he.tdGridSpanMs);
            out.put("residual_median_deg", he.resMedian); out.put("residual_p90_deg", he.resP90);
            out.put("split_half_R_diff_deg", he.splitRDiff); out.put("converged", he.converged);
            out.put("bias_est", he.bias);
            JSONArray eul = new JSONArray(); for (double v : he.eulerDeg) eul.put(v);
            out.put("euler_xyz_deg", eul);
            out.put("R_CI_est", new JSONArray().put(new JSONArray().put(he.R[0][0]).put(he.R[0][1]).put(he.R[0][2]))
                    .put(new JSONArray().put(he.R[1][0]).put(he.R[1][1]).put(he.R[1][2]))
                    .put(new JSONArray().put(he.R[2][0]).put(he.R[2][1]).put(he.R[2][2])));
        }
        String s = out.toString(2);
        Files.write(new File(base, "host_handeye.json").toPath(), s.getBytes(StandardCharsets.UTF_8));
        System.out.println(s);
    }
}
