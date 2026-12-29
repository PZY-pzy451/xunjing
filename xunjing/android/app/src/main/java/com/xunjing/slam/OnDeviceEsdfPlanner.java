package com.xunjing.slam;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.PriorityQueue;

/**
 * v16.0.0: true on-device ESDF + clearance-aware A* planner for the built-in nearfield EuRoC DEMO grid.
 *
 * Pure Java (no Android / JSON dependencies) so it can be unit-tested on the host JVM.
 * Input is ONLY the 94x89 occupancy grid (0 unknown / 1 free / 2 occupied) + metadata and explicit
 * start/goal cells.  It never reads the asset's precomputed current_path as an input.
 *
 * Algorithm (matches host reference task-70 / euroc-eval):
 *  - exact Euclidean distance transform (Felzenszwalb 1D passes, rows then columns) to nearest occupied cell centre,
 *    in cell units: orthogonally adjacent=1, diagonal=sqrt(2); clearance_m = edt_cells * scale_m_per_unit * cell_units
 *    (= 0.15971 * 0.5 = 0.079855 m/cell; JSON cell_m 0.07985 is rounded).
 *  - strict ESDF mode: passable = state==1 free AND edt_cells > robot_radius_m/cellM (strict >; r=0.30 m -> 3.7568 cells).
 *    unknown and occupied are blocked; no corner cutting.
 *  - A*: 8-connected; step=1/sqrt(2); penalty(to)=1+2*clip((pref-edt[to])/pref,0,1)^2 with pref=r_cells+3;
 *    cost=step*penalty; octile heuristic; closed-on-pop; relax only if ng < g-1e-12; goal popped stops.
 *    tie-break (f,g,seq,x,y); neighbour order (-1,0),(+1,0),(0,-1),(0,+1),(-1,-1),(-1,+1),(+1,-1),(+1,+1).
 *  - v3 unsafe comparison mode: allowed = state!=2 (unknown allowed), unknown cost x1.5, no clearance penalty/radius.
 *  - start/goal checked before A*: start_not_passable / goal_not_passable => expanded 0, no path.
 */
public final class OnDeviceEsdfPlanner {
    public static final double ROBOT_RADIUS_M = 0.30;
    public static final double DEFAULT_M_PER_CELL = 0.15971 * 0.5;
    public static final int UNKNOWN = 0, FREE = 1, OCCUPIED = 2;

    private OnDeviceEsdfPlanner() {}

    public static final class Result {
        public boolean reached;
        public String status = "unreachable";
        public int cols, rows;
        public int startX, startY, goalX, goalY;
        public boolean v3AllowUnknown;
        public double cellM, robotRadiusM, rCells, prefCells;
        public int[] pathX = new int[0], pathY = new int[0];
        public int cells, expanded;
        public double lengthM, minClearanceM, minClearanceCells, maxClearanceM;
        public int unknownCells;
        public double unknownFraction;
        public double startClearanceM, startEdtCells, goalClearanceM, goalEdtCells;
        public int nearestPassableX = -1, nearestPassableY = -1;
        public double nearestPassableDistM = -1, nearestPassableClearanceM = -1;
        public int nearestPassableComponent = 0;
        public int passableCells, inflatedCells, freeCells, occupiedCells, unknownGridCells;
        public int[] componentSizes = new int[0];
        public double elapsedMs;
        public String message = "";
        // v18: smoothing / component diagnostics
        public boolean smoothed = false;
        public int rawCells = 0, rawUnknownCells = 0, nLineCells = 0, waypointCount = 0;
        public double rawLengthM = 0, rawMinClearM = 0;
        public int startComponentSize = 0, goalComponentSize = 0;
        public int startState = -1, goalState = -1;
        public String startReason = "", goalReason = "";

        public String toShortString() {
            return "status=" + status + " reached=" + reached + " start=[" + startX + "," + startY + "] goal=[" + goalX + "," + goalY + "]"
                    + " cells=" + cells + " lenM=" + String.format(java.util.Locale.US, "%.4f", lengthM)
                    + " minClearM=" + String.format(java.util.Locale.US, "%.4f", minClearanceM)
                    + " unknown=" + unknownCells + "/" + cells + " expanded=" + expanded
                    + " startClearM=" + String.format(java.util.Locale.US, "%.4f", startClearanceM)
                    + " passable=" + passableCells + " inflated=" + inflatedCells + " ms=" + String.format(java.util.Locale.US, "%.2f", elapsedMs);
        }
    }

    private static final class Node {
        final int x, y; final double f, g; final int seq;
        Node(int x, int y, double f, double g, int seq) { this.x = x; this.y = y; this.f = f; this.g = g; this.seq = seq; }
    }

    /** Exact Euclidean distance transform (Felzenszwalb & Huttenlocher): squared distance to nearest zero of f. */
    private static double[] edt1d(double[] f, int n) {
        final double INF = 1e30;
        double[] d = new double[n];
        int[] v = new int[n];
        double[] z = new double[n + 1];
        int k = 0;
        v[0] = 0; z[0] = -INF; z[1] = INF;
        for (int q = 1; q < n; q++) {
            double s;
            while (true) {
                int p = v[k];
                s = ((f[q] + (double) q * q) - (f[p] + (double) p * p)) / (2.0 * (q - p));
                if (s <= z[k]) { k--; } else break;
            }
            k++; v[k] = q; z[k] = s; z[k + 1] = INF;
        }
        k = 0;
        for (int q = 0; q < n; q++) {
            while (z[k + 1] < q) k++;
            int p = v[k];
            double diff = q - p;
            d[q] = diff * diff + f[p];
        }
        return d;
    }

    /** EDT on a 94x89 occupancy grid (occupied=2 => 0, else INF), returns distance in cells (sqrt of squared). */
    public static double[] computeEdtCells(int cols, int rows, int[] occupancy) {
        final double INF = 1e30;
        double[][] grid = new double[rows][cols];
        for (int y = 0; y < rows; y++) for (int x = 0; x < cols; x++) grid[y][x] = occupancy[y * cols + x] == OCCUPIED ? 0.0 : INF;
        double[] f = new double[Math.max(cols, rows)];
        double[] tmp = new double[cols];
        // rows (x direction)
        for (int y = 0; y < rows; y++) {
            for (int x = 0; x < cols; x++) f[x] = grid[y][x];
            double[] d = edt1d(f, cols);
            for (int x = 0; x < cols; x++) tmp[x] = d[x];
            for (int x = 0; x < cols; x++) grid[y][x] = tmp[x];
        }
        // columns (y direction)
        double[] col = new double[rows];
        for (int x = 0; x < cols; x++) {
            for (int y = 0; y < rows; y++) col[y] = grid[y][x];
            double[] d = edt1d(col, rows);
            for (int y = 0; y < rows; y++) grid[y][x] = d[y];
        }
        double[] out = new double[cols * rows];
        for (int y = 0; y < rows; y++) for (int x = 0; x < cols; x++) out[y * cols + x] = Math.sqrt(Math.max(0.0, grid[y][x]));
        return out;
    }

    private static int[] components(int cols, int rows, boolean[] mask) {
        int n = cols * rows; boolean[] seen = new boolean[n]; int[] sizes = new int[64]; int ns = 0;
        int[] q = new int[n];
        for (int s = 0; s < n; s++) {
            if (!mask[s] || seen[s]) continue;
            int head = 0, tail = 0; q[tail++] = s; seen[s] = true; int size = 0;
            while (head < tail) {
                int cur = q[head++]; size++; int cx = cur % cols, cy = cur / cols;
                for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
                    if (dx == 0 && dy == 0) continue;
                    int nx = cx + dx, ny = cy + dy; if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
                    int ni = ny * cols + nx; if (mask[ni] && !seen[ni]) { seen[ni] = true; q[tail++] = ni; }
                }
            }
            if (ns == sizes.length) sizes = Arrays.copyOf(sizes, sizes.length * 2);
            sizes[ns++] = size;
        }
        int[] out = Arrays.copyOf(sizes, ns); Arrays.sort(out);
        // descending
        for (int i = 0, j = out.length - 1; i < j; i++, j--) { int t = out[i]; out[i] = out[j]; out[j] = t; }
        return out;
    }

    private static int componentOf(int cols, int rows, boolean[] mask, int tx, int ty) {
        if (tx < 0 || ty < 0 || tx >= cols || ty >= rows || !mask[ty * cols + tx]) return 0;
        boolean[] seen = new boolean[cols * rows]; int[] q = new int[cols * rows]; int head = 0, tail = 0;
        q[tail++] = ty * cols + tx; seen[q[0]] = true; int size = 0;
        while (head < tail) {
            int cur = q[head++]; size++; int cx = cur % cols, cy = cur / cols;
            for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
                if (dx == 0 && dy == 0) continue;
                int nx = cx + dx, ny = cy + dy; if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
                int ni = ny * cols + nx; if (mask[ni] && !seen[ni]) { seen[ni] = true; q[tail++] = ni; }
            }
        }
        return size;
    }

    private static double octile(int x, int y, int gx, int gy) {
        int dx = Math.abs(x - gx), dy = Math.abs(y - gy);
        return (dx + dy) + (Math.sqrt(2.0) - 2.0) * Math.min(dx, dy);
    }

    private static double clip01(double v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

    public static Result plan(int cols, int rows, int[] occupancy, double cellM, double robotRadiusM,
                              int startX, int startY, int goalX, int goalY, boolean v3AllowUnknown, boolean smooth) {
        long t0 = System.nanoTime();
        Result r = new Result();
        r.cols = cols; r.rows = rows; r.startX = startX; r.startY = startY; r.goalX = goalX; r.goalY = goalY;
        r.v3AllowUnknown = v3AllowUnknown; r.cellM = cellM; r.robotRadiusM = robotRadiusM;
        r.rCells = robotRadiusM / cellM; r.prefCells = r.rCells + 3.0;
        int n = cols * rows;
        int free = 0, occ = 0, unk = 0;
        for (int i = 0; i < n; i++) { int s = occupancy[i]; if (s == FREE) free++; else if (s == OCCUPIED) occ++; else unk++; }
        r.freeCells = free; r.occupiedCells = occ; r.unknownGridCells = unk;

        boolean startIn = startX >= 0 && startY >= 0 && startX < cols && startY < rows;
        boolean goalIn = goalX >= 0 && goalY >= 0 && goalX < cols && goalY < rows;
        if (!startIn || !goalIn) {
            r.status = "out_of_bounds"; r.reached = false; r.expanded = 0; r.message = "out_of_bounds: start/goal outside 94x89 grid";
            r.elapsedMs = (System.nanoTime() - t0) / 1e6; return r;
        }

        double[] edt = computeEdtCells(cols, rows, occupancy);
        boolean[] passable = new boolean[n];
        int passableCount = 0;
        double maxClear = 0.0;
        for (int i = 0; i < n; i++) {
            passable[i] = occupancy[i] == FREE && edt[i] > r.rCells;
            if (passable[i]) passableCount++;
            // diagnostic only: max clearance over the whole grid (incl. unknown cells), matches host reference 3.5371 m
            if (edt[i] > maxClear) maxClear = edt[i];
        }
        r.passableCells = passableCount; r.inflatedCells = free - passableCount;
        r.maxClearanceM = maxClear * cellM;
        r.componentSizes = components(cols, rows, passable);
        r.startComponentSize = componentOf(cols, rows, passable, startX, startY);
        r.goalComponentSize = componentOf(cols, rows, passable, goalX, goalY);
        int si = startY * cols + startX, gi = goalY * cols + goalX;
        r.startEdtCells = edt[si]; r.startClearanceM = edt[si] * cellM;
        r.goalEdtCells = edt[gi]; r.goalClearanceM = edt[gi] * cellM;
        r.startState = occupancy[si]; r.goalState = occupancy[gi];
        r.startReason = r.startState == OCCUPIED ? "start_occupied" : (r.startState == UNKNOWN ? "start_unknown" : (edt[si] <= r.rCells ? "start_insufficient_clearance" : "passable"));
        r.goalReason = r.goalState == OCCUPIED ? "goal_occupied" : (r.goalState == UNKNOWN ? "goal_unknown" : (edt[gi] <= r.rCells ? "goal_inflated" : "passable"));

        // nearest strict-passable cell to start (diagnostic, always computed)
        int npx = -1, npy = -1; double nbest = Double.MAX_VALUE, nclear = -1;
        for (int y = 0; y < rows; y++) for (int x = 0; x < cols; x++) {
            if (!passable[y * cols + x]) continue;
            double dx = x - startX, dy = y - startY; double d2 = dx * dx + dy * dy;
            if (d2 < nbest - 1e-12 || (Math.abs(d2 - nbest) <= 1e-12 && (npx < 0 || y < npy || (y == npy && x < npx)))) {
                nbest = d2; npx = x; npy = y; nclear = edt[y * cols + x] * cellM;
            }
        }
        if (npx >= 0) {
            r.nearestPassableX = npx; r.nearestPassableY = npy; r.nearestPassableDistM = Math.sqrt(nbest) * cellM;
            r.nearestPassableClearanceM = nclear; r.nearestPassableComponent = componentOf(cols, rows, passable, npx, npy);
        }

        boolean[] allowed = new boolean[n];
        if (v3AllowUnknown) {
            for (int i = 0; i < n; i++) allowed[i] = occupancy[i] != OCCUPIED;
        } else {
            System.arraycopy(passable, 0, allowed, 0, n);
        }
        // start/goal checks before A* (expanded stays 0 when refused)
        if (!allowed[si]) {
            r.status = "start_not_passable"; r.reached = false; r.expanded = 0;
            r.message = v3AllowUnknown ? "start is occupied" : "start_not_passable: clearance " + String.format(java.util.Locale.US, "%.4f", r.startClearanceM) + " m < robot radius " + String.format(java.util.Locale.US, "%.2f", robotRadiusM) + " m";
            r.elapsedMs = (System.nanoTime() - t0) / 1e6; return r;
        }
        if (!allowed[gi]) {
            r.status = "goal_not_passable"; r.reached = false; r.expanded = 0;
            r.message = "goal_not_passable (" + r.goalReason + ")";
            r.elapsedMs = (System.nanoTime() - t0) / 1e6; return r;
        }
        // start == goal: one-cell path, A* expanded 0 (host semantics; host sha16 2f5e5ceb3200d519)
        if (startX == goalX && startY == goalY) {
            r.reached = true; r.status = "ok"; r.expanded = 0; r.cells = 1;
            r.pathX = new int[]{startX}; r.pathY = new int[]{startY};
            r.lengthM = 0.0; r.minClearanceCells = edt[si]; r.minClearanceM = edt[si] * cellM;
            r.unknownCells = occupancy[si] == UNKNOWN ? 1 : 0; r.unknownFraction = r.unknownCells > 0 ? 1.0 : 0.0;
            r.message = "start==goal"; r.elapsedMs = (System.nanoTime() - t0) / 1e6; return r;
        }

        final double INF = 1e300;
        double[][] g = new double[rows][cols]; for (double[] row : g) Arrays.fill(row, INF);
        boolean[][] closed = new boolean[rows][cols];
        int[][] par = new int[rows][cols]; for (int[] row : par) Arrays.fill(row, -1);
        final int[] dx = {-1, 1, 0, 0, -1, -1, 1, 1};
        final int[] dy = {0, 0, -1, 1, -1, 1, -1, 1};
        PriorityQueue<Node> pq = new PriorityQueue<Node>((a, b) -> {
            int c = Double.compare(a.f, b.f); if (c != 0) return c;
            c = Double.compare(a.g, b.g); if (c != 0) return c;
            c = Integer.compare(a.seq, b.seq); if (c != 0) return c;
            c = Integer.compare(a.x, b.x); if (c != 0) return c;
            return Integer.compare(a.y, b.y);
        });
        g[startY][startX] = 0.0;
        int seq = 0;
        pq.add(new Node(startX, startY, octile(startX, startY, goalX, goalY), 0.0, seq++));
        int expanded = 0; boolean found = false;
        while (!pq.isEmpty()) {
            Node cur = pq.poll();
            if (closed[cur.y][cur.x]) continue;
            closed[cur.y][cur.x] = true; expanded++;
            if (cur.x == goalX && cur.y == goalY) { found = true; break; }
            for (int k = 0; k < 8; k++) {
                int nx = cur.x + dx[k], ny = cur.y + dy[k];
                if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
                if (closed[ny][nx] || !allowed[ny * cols + nx]) continue;
                boolean diag = dx[k] != 0 && dy[k] != 0;
                if (diag) {
                    // no corner cutting: both orthogonal neighbours must be allowed
                    if (!allowed[cur.y * cols + nx] || !allowed[ny * cols + cur.x]) continue;
                }
                double step = diag ? Math.sqrt(2.0) : 1.0;
                double pen;
                if (v3AllowUnknown) {
                    pen = occupancy[ny * cols + nx] == UNKNOWN ? 1.5 : 1.0;
                } else {
                    double q = clip01((r.prefCells - edt[ny * cols + nx]) / r.prefCells);
                    pen = 1.0 + 2.0 * q * q;
                }
                double ng = cur.g + step * pen;
                if (ng < g[ny][nx] - 1e-12) {
                    g[ny][nx] = ng; par[ny][nx] = cur.y * cols + cur.x;
                    pq.add(new Node(nx, ny, ng + octile(nx, ny, goalX, goalY), ng, seq++));
                }
            }
        }
        r.expanded = expanded; r.reached = found;
        if (!found) {
            r.status = "unreachable"; r.message = "unreachable: goal in different passable component (goal_comp=" + r.goalComponentSize + ", start_comp=" + r.startComponentSize + ")" + (v3AllowUnknown ? " [v3 allow_unknown]" : "");
            r.elapsedMs = (System.nanoTime() - t0) / 1e6; return r;
        }
        // reconstruct (goal -> start, then reverse)
        List<int[]> rev = new ArrayList<int[]>();
        int cx = goalX, cy = goalY;
        while (true) {
            rev.add(new int[]{cx, cy});
            if (cx == startX && cy == startY) break;
            int p = par[cy][cx]; if (p < 0) break; cx = p % cols; cy = p / cols;
        }
        Collections.reverse(rev);
        r.cells = rev.size(); r.pathX = new int[r.cells]; r.pathY = new int[r.cells];
        r.lengthM = 0.0; double minEdt = Double.MAX_VALUE; int unkPath = 0;
        for (int i = 0; i < r.cells; i++) {
            int x = rev.get(i)[0], y = rev.get(i)[1]; r.pathX[i] = x; r.pathY[i] = y;
            if (i > 0) { double ddx = x - rev.get(i - 1)[0], ddy = y - rev.get(i - 1)[1]; r.lengthM += Math.sqrt(ddx * ddx + ddy * ddy) * cellM; }
            if (edt[y * cols + x] < minEdt) minEdt = edt[y * cols + x];
            if (occupancy[y * cols + x] == UNKNOWN) unkPath++;
        }
        r.minClearanceCells = minEdt; r.minClearanceM = minEdt * cellM; r.unknownCells = unkPath; r.unknownFraction = r.cells > 0 ? (double) unkPath / r.cells : 0.0;
        r.status = "ok"; r.message = "reached";
        if (smooth) applySmoothing(r, cols, rows, occupancy, edt, cellM, robotRadiusM, v3AllowUnknown);
        r.elapsedMs = (System.nanoTime() - t0) / 1e6;
        return r;
    }

    /** 10-arg compatibility overload: raw A* only. */
    public static Result plan(int cols, int rows, int[] occupancy, double cellM, double robotRadiusM,
                              int startX, int startY, int goalX, int goalY, boolean v3AllowUnknown) {
        return plan(cols, rows, occupancy, cellM, robotRadiusM, startX, startY, goalX, goalY, v3AllowUnknown, false);
    }

    // ---------- v18.0.0 optional clearance-preserving smoothing (port of host smooth_cells / smoothed_audit) ----------
    /** Python round() semantics (ties to even) for non-negative coordinates; host line_cells uses Python round. */
    private static int pyRound(double v) {
        double f = Math.floor(v), d = v - f;
        if (d < 0.5) return (int) f;
        if (d > 0.5) return (int) f + 1;
        return (((int) f) % 2 == 0) ? (int) f : (int) f + 1;
    }

    /** Supercover-ish line (same as host line_cells): n=max(|dx|,|dy|)*2+1 samples, Python round, dedup adjacent. */
    private static int[][] lineCells(int x0, int y0, int x1, int y1) {
        int n = (int) (Math.max(Math.abs(x1 - x0), Math.abs(y1 - y0)) * 2) + 1;
        List<int[]> out = new ArrayList<int[]>();
        for (int k = 0; k <= n; k++) {
            double t = (double) k / (double) n;
            int x = pyRound(x0 + (x1 - x0) * t), y = pyRound(y0 + (y1 - y0) * t);
            if (out.isEmpty() || out.get(out.size() - 1)[0] != x || out.get(out.size() - 1)[1] != y) out.add(new int[]{x, y});
        }
        return out.toArray(new int[out.size()][]);
    }

    /** Greedy line-of-sight shortcut (host smooth_cells semantics). */
    private static List<int[]> smoothCells(List<int[]> pts, boolean[] allowed, int cols) {
        if (pts.size() <= 2) return pts;
        List<int[]> out = new ArrayList<int[]>();
        out.add(pts.get(0)); int i = 0;
        while (i < pts.size() - 1) {
            int j = pts.size() - 1;
            while (j > i + 1) {
                int[][] seg = lineCells(pts.get(i)[0], pts.get(i)[1], pts.get(j)[0], pts.get(j)[1]);
                boolean ok = true;
                for (int[] c : seg) { if (!allowed[c[1] * cols + c[0]]) { ok = false; break; } }
                if (ok) break;
                j--;
            }
            out.add(pts.get(j)); i = j;
        }
        return out;
    }

    private static void applySmoothing(Result r, int cols, int rows, int[] occupancy, double[] edt,
                                       double cellM, double robotRadiusM, boolean v3) {
        if (!r.reached || r.cells <= 2) return;
        double rCells = robotRadiusM / cellM;
        r.rawCells = r.cells; r.rawLengthM = r.lengthM; r.rawMinClearM = r.minClearanceM; r.rawUnknownCells = r.unknownCells;
        double minRaw = Double.MAX_VALUE;
        for (int i = 0; i < r.cells; i++) { double e = edt[r.pathY[i] * cols + r.pathX[i]]; if (e < minRaw) minRaw = e; }
        boolean[] allowed = new boolean[cols * rows];
        for (int i = 0; i < cols * rows; i++) {
            if (v3) allowed[i] = occupancy[i] != OCCUPIED;
            else allowed[i] = occupancy[i] == FREE && edt[i] > rCells && edt[i] >= minRaw - 1e-9;
        }
        List<int[]> pts = new ArrayList<int[]>();
        for (int i = 0; i < r.cells; i++) pts.add(new int[]{r.pathX[i], r.pathY[i]});
        List<int[]> sm = smoothCells(pts, allowed, cols);
        double len = 0.0;
        for (int i = 1; i < sm.size(); i++) {
            double dx = sm.get(i)[0] - sm.get(i - 1)[0], dy = sm.get(i)[1] - sm.get(i - 1)[1];
            len += Math.sqrt(dx * dx + dy * dy) * cellM;
        }
        List<int[]> seg = new ArrayList<int[]>();
        for (int i = 0; i + 1 < sm.size(); i++) {
            int[][] lc = lineCells(sm.get(i)[0], sm.get(i)[1], sm.get(i + 1)[0], sm.get(i + 1)[1]);
            for (int k = 0; k + 1 < lc.length; k++) seg.add(lc[k]);
        }
        seg.add(sm.get(sm.size() - 1));
        double minEdt = Double.MAX_VALUE; int unk = 0;
        for (int[] c : seg) { double e = edt[c[1] * cols + c[0]]; if (e < minEdt) minEdt = e; if (occupancy[c[1] * cols + c[0]] == UNKNOWN) unk++; }
        r.smoothed = true; r.waypointCount = sm.size();
        r.pathX = new int[sm.size()]; r.pathY = new int[sm.size()];
        for (int i = 0; i < sm.size(); i++) { r.pathX[i] = sm.get(i)[0]; r.pathY[i] = sm.get(i)[1]; }
        r.cells = sm.size(); r.lengthM = len; r.minClearanceCells = minEdt; r.minClearanceM = minEdt * cellM;
        r.unknownCells = unk; r.unknownFraction = seg.isEmpty() ? 0.0 : (double) unk / seg.size(); r.nLineCells = seg.size();
    }
}
