// Host-side unit test for CameraRanking (pure Java, no Android runtime needed).
// Uses reference specs for Mi 8 SE (2018, API 26/27 class) and OPPO Reno10 (multi-camera class)
// to verify that rear-main cameras are recommended ahead of front / ultra-wide / tele / depth cameras.
import com.xunjing.slam.CameraRanking;
import com.xunjing.slam.CameraRanking.Candidate;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class CameraRankingHostTest {
    static int passed = 0, failed = 0;

    static void check(String name, boolean ok, String detail) {
        if (ok) { passed++; System.out.println("PASS  " + name + (detail.isEmpty() ? "" : " — " + detail)); }
        else { failed++; System.out.println("FAIL  " + name + (detail.isEmpty() ? "" : " — " + detail)); }
    }
    static void check(String name, boolean ok) { check(name, ok, ""); }

    static Candidate cam(String id, int facing, int level, double sw, double sh, double[] focals,
                         double aperture, int jw, int jh, boolean af, boolean flash, boolean logical, boolean depthOnly) {
        Candidate c = new Candidate();
        c.id = id; c.facing = facing; c.hardwareLevel = level;
        c.sensorWidthMm = sw; c.sensorHeightMm = sh; c.focalLengthsMm = focals;
        c.aperture = aperture; c.maxJpegW = jw; c.maxJpegH = jh;
        c.hasAf = af; c.hasFlash = flash; c.logicalMultiCamera = logical;
        c.capabilitiesText = depthOnly ? "DEPTH_OUTPUT" : "BACKWARD_COMPATIBLE" + (logical ? ", LOGICAL_MULTI_CAMERA" : "");
        return c;
    }

    public static void main(String[] args) {
        System.out.println("== CameraRanking host test (synthetic device specs; NOT a real-device test) ==");

        // ---- Mi 8 SE class: rear main 12MP ~26 mm + rear depth (no JPEG, would be filtered) + front 20MP.
        List<Candidate> mi = new ArrayList<>();
        mi.add(cam("0", CameraRanking.FACING_BACK, CameraRanking.LEVEL_LIMITED, 5.64, 4.23,
                new double[]{3.94}, 1.9, 4000, 3000, true, true, false, false));
        mi.add(cam("1", CameraRanking.FACING_FRONT, CameraRanking.LEVEL_LIMITED, 4.71, 3.53,
                new double[]{3.52}, 2.0, 5184, 3888, true, false, false, false));
        CameraRanking.scoreAll(mi);
        System.out.println("Mi8SE-like ranking:");
        for (Candidate c : mi) System.out.println("  " + CameraRanking.spinnerLabel(c) + " | " + c.capabilitiesText);
        check("Mi8SE-like: rear main ID0 recommended", "0".equals(mi.get(0).id), "score=" + mi.get(0).score);
        check("Mi8SE-like: rear outranks front", mi.get(0).score > mi.get(1).score);
        check("Mi8SE-like: main equiv focal in 18-35 mm", mi.get(0).equivMm >= 18.0 && mi.get(0).equivMm <= 35.0,
                String.format(Locale.US, "%.2f mm", mi.get(0).equivMm));

        // ---- Reno10 class: rear logical multi-camera main 64MP ~24 mm, ultra-wide 8MP ~16 mm,
        //      tele 32MP ~47 mm, front 32MP. Logical camera has multiple focal lengths.
        List<Candidate> reno = new ArrayList<>();
        reno.add(cam("0", CameraRanking.FACING_BACK, CameraRanking.LEVEL_LIMITED, 9.6, 7.2,
                new double[]{5.6, 2.2}, 1.7, 9248, 6936, true, true, true, false));
        reno.add(cam("1", CameraRanking.FACING_BACK, CameraRanking.LEVEL_LIMITED, 4.0, 3.0,
                new double[]{1.8}, 2.2, 3264, 2448, true, true, false, false));
        reno.add(cam("2", CameraRanking.FACING_BACK, CameraRanking.LEVEL_LIMITED, 5.6, 4.2,
                new double[]{5.6}, 2.0, 6528, 4896, true, true, false, false));
        reno.add(cam("3", CameraRanking.FACING_FRONT, CameraRanking.LEVEL_LIMITED, 5.5, 4.1,
                new double[]{3.3}, 2.4, 6528, 4896, true, false, false, false));
        CameraRanking.scoreAll(reno);
        System.out.println("Reno10-like ranking:");
        for (Candidate c : reno) System.out.println("  " + CameraRanking.spinnerLabel(c) + " | " + c.capabilitiesText);
        check("Reno10-like: rear main ID0 recommended", "0".equals(reno.get(0).id), "score=" + reno.get(0).score);
        check("Reno10-like: main outranks ultra-wide", reno.get(0).score > reno.get(1).score);
        check("Reno10-like: main outranks tele", reno.get(0).score > reno.get(2).score);
        check("Reno10-like: rear main outranks front", reno.get(0).score > reno.get(3).score);
        check("Reno10-like: logical multi-camera focal text shows range/main",
                reno.get(0).equivText.contains("~") && reno.get(0).equivText.contains("主摄"), reno.get(0).equivText);

        // ---- ultra-wide-only vs tele-only vs normal: focal preference ordering.
        check("focal preference: 26mm > 16mm ultrawide", CameraRanking.focalPreference(26.0) > CameraRanking.focalPreference(16.0));
        check("focal preference: 26mm > 47mm tele", CameraRanking.focalPreference(26.0) > CameraRanking.focalPreference(47.0));
        check("focal preference: 24mm within main range", CameraRanking.focalPreference(24.0) > 400.0);

        // ---- legacy boundary: Mi8SE API26/27 vendor may expose LEGACY level; rear main still must win.
        List<Candidate> legacy = new ArrayList<>();
        legacy.add(cam("0", CameraRanking.FACING_BACK, CameraRanking.LEVEL_LEGACY, 5.64, 4.23,
                new double[]{3.94}, 1.9, 4000, 3000, false, true, false, false));
        legacy.add(cam("1", CameraRanking.FACING_FRONT, CameraRanking.LEVEL_LEGACY, 4.71, 3.53,
                new double[]{3.52}, 2.0, 5184, 3888, false, false, false, false));
        CameraRanking.scoreAll(legacy);
        check("LEGACY fallback: rear main ID0 still recommended", "0".equals(legacy.get(0).id), "score=" + legacy.get(0).score);

        System.out.println("SUMMARY passed=" + passed + " failed=" + failed);
        if (failed != 0) System.exit(1);
    }
}
