import java.io.File;
import java.lang.reflect.*;

public class HostGs3dTest {
    public static void main(String[] a) throws Exception {
        File src = new File(a[0]); File out = new File(a[1]); if (!out.isDirectory()) out.mkdirs();
        Class<?> b = Class.forName("com.xunjing.slam.GaussianSplatBuilder");
        Method parse = b.getDeclaredMethod("parsePly", File.class); parse.setAccessible(true);
        Object mesh = parse.invoke(null, src);
        Field vc = mesh.getClass().getDeclaredField("vCount"); vc.setAccessible(true); Field tc = mesh.getClass().getDeclaredField("tCount"); tc.setAccessible(true);
        int V = vc.getInt(mesh), T = tc.getInt(mesh);
        int target = Math.min(80000, Math.max(30000, T * 2));
        boolean pts = a.length > 2 && a[2].equals("points");
        if (pts) target = Math.min(80000, Math.max(30000, V * 2));
        Class<?> pr = Class.forName("com.xunjing.slam.GaussianSplatBuilder$Progress");
        Method sm = b.getDeclaredMethod(pts ? "samplePoints" : "sampleMesh", mesh.getClass(), int.class, long.class, pr); sm.setAccessible(true);
        Object set = sm.invoke(null, mesh, target, 0x123456789ABCDEFL, null);
        Class<?> ss = Class.forName("com.xunjing.slam.GaussianSplatStore$SplatSet");
        Method wp = b.getDeclaredMethod("writePly", File.class, ss); wp.setAccessible(true);
        Method wg = b.getDeclaredMethod("writeGsx", File.class, ss); wg.setAccessible(true);
        String tag = a.length > 3 ? a[3] : "host_test"; File ply = new File(out, tag + "_3dgs.ply"), gsx = new File(out, tag + ".gsx");
        wp.invoke(null, ply, set); wg.invoke(null, gsx, set);
        Field cnt = ss.getDeclaredField("count"); cnt.setAccessible(true);
        Field sc = ss.getDeclaredField("scale"); sc.setAccessible(true);
        float[] scales = (float[]) sc.get(set);
        float mn = Float.MAX_VALUE, mx = -Float.MAX_VALUE; double sum = 0;
        for (float v : scales) { mn = Math.min(mn, v); mx = Math.max(mx, v); sum += v; }
        System.out.println("HOST_GS3D V=" + V + " T=" + T + " target=" + target + " count=" + cnt.get(set) + " scale_min=" + mn + " scale_max=" + mx + " scale_mean=" + (sum / scales.length));
        System.out.println("HOST_GS3D ply=" + ply.length() + "B gsx=" + gsx.length() + "B source=" + src.getAbsolutePath());
    }
}
