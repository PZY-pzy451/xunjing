package com.xunjing.slam;

import android.content.Context;
import android.os.Environment;
import android.os.SystemClock;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/**
 * Session storage, manifest, recovery, deletion and calibration-package ZIP builder for Studio v1.0.
 *
 * Layout (app-specific external files, no storage permission):
 *   <external-files>/Pictures/xunjing_capture/session_YYYYMMDD_HHmmss/
 *       IMG_..._cam<id>.jpg, IMG_..._cam<id>.json (sidecar), imu_*.csv/.meta.json,
 *       calibration_profile_snapshot.json, session_manifest.json
 *   <external-files>/Documents/xunjing_share/session_..._calibration_package.zip
 *
 * ZIP contains a top-level folder named after the session id with JPEGs, sidecars, IMU files,
 * profile snapshot and session_manifest.json. The manifest inside the ZIP snapshot may carry a
 * null package.sha256 (the hash is only known after zipping); the manifest on disk is updated with
 * the final zip sha256/bytes after packaging.
 */
public final class StudioSessionStore {
    private static final String TAG = "XunjingStudioStore";
    public static final String SCHEMA_MANIFEST = "xunjing.session_manifest.v1";

    private final File mRootDir;
    private final File mShareDir;

    public StudioSessionStore(Context context) {
        File pics = null, docs = null;
        try { pics = context.getExternalFilesDir(Environment.DIRECTORY_PICTURES); } catch (Throwable t) { Log.w(TAG, "pictures dir: " + t); }
        try { docs = context.getExternalFilesDir(Environment.DIRECTORY_DOCUMENTS); } catch (Throwable t) { Log.w(TAG, "documents dir: " + t); }
        if (pics == null) pics = new File(context.getFilesDir(), "Pictures");
        if (docs == null) docs = new File(context.getFilesDir(), "Documents");
        mRootDir = new File(pics, "xunjing_capture");
        mShareDir = new File(docs, "xunjing_share");
        //noinspection ResultOfMethodCallIgnored
        mRootDir.mkdirs();
        //noinspection ResultOfMethodCallIgnored
        mShareDir.mkdirs();
    }

    public File rootDir() { return mRootDir; }
    public File shareDir() { return mShareDir; }

    public static String newSessionId() {
        return "session_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
    }

    public static String sidecarName(String photoFile) {
        int i = photoFile.lastIndexOf('.');
        return (i > 0 ? photoFile.substring(0, i) : photoFile) + ".json";
    }

    public File zipFileFor(StudioSession s) {
        final JSONObject pkg = s.manifest.optJSONObject("package");
        String name = pkg == null ? "" : pkg.optString("file", "");
        if (name.isEmpty() || name.contains("/") || name.contains("\\")) name = s.id + "_calibration_package.zip";
        return new File(mShareDir, name);
    }

    /** Loads all session dirs (newest first), recovering manifests from files when needed. */
    public List<StudioSession> loadAllSessions() {
        final List<StudioSession> out = new ArrayList<>();
        final File[] dirs = mRootDir.listFiles();
        if (dirs == null) return out;
        final List<File> list = new ArrayList<>();
        for (File d : dirs) {
            if (d.isDirectory() && d.getName().startsWith("session_")) list.add(d);
        }
        Collections.sort(list, new Comparator<File>() {
            @Override public int compare(File a, File b) { return b.getName().compareTo(a.getName()); }
        });
        for (File d : list) {
            try {
                // Ignore empty/legacy directories that contain neither a Studio manifest nor any JPEG
                // (e.g. a v0.4-classic capture session dir created under an older shared root).
                if (!new File(d, "session_manifest.json").isFile() && !hasAnyJpeg(d)) continue;
                out.add(loadSession(d));
            } catch (Throwable t) {
                Log.w(TAG, "loadSession failed " + d + ": " + t);
            }
        }
        return out;
    }

    private static boolean hasAnyJpeg(File dir) {
        final File[] fs = dir.listFiles();
        if (fs == null) return false;
        for (File f : fs) {
            if (f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".jpg")) return true;
        }
        return false;
    }

    public StudioSession loadSession(File dir) {
        JSONObject manifest = readJson(new File(dir, "session_manifest.json"));
        if (manifest == null) manifest = new JSONObject();
        final JSONObject synced = syncManifest(dir, manifest);
        File zip = zipFileFor(new StudioSession(dir, dir.getName(), synced, null));
        return new StudioSession(dir, dir.getName(), synced, zip);
    }

    /**
     * "恢复/刷新": reconciles manifest photos with the JPEGs actually on disk. Keeps existing photo
     * entries when valid, adds entries for new JPEGs (using their sidecar if present), and drops
     * entries whose JPEG no longer exists. Never invents metadata that is not on disk.
     */
    public static JSONObject syncManifest(File dir, JSONObject existing) {
        final JSONObject m = existing == null ? new JSONObject() : existing;
        final String id = dir.getName();
        try {
            if (!m.has("schema")) m.put("schema", SCHEMA_MANIFEST);
            if (!m.has("session_id")) m.put("session_id", id);
            if (!m.has("created_utc_ms")) m.put("created_utc_ms", dir.lastModified());
            if (!m.has("state")) m.put("state", "recovered");
            if (!m.has("timeline")) m.put("timeline", new JSONArray());
            if (!m.has("photos")) m.put("photos", new JSONArray());

            final Map<String, JSONObject> byFile = new LinkedHashMap<>();
            final JSONArray oldPhotos = m.optJSONArray("photos");
            if (oldPhotos != null) {
                for (int i = 0; i < oldPhotos.length(); i++) {
                    final JSONObject o = oldPhotos.optJSONObject(i);
                    if (o != null) byFile.put(o.optString("photo_file", ""), o);
                }
            }
            final File[] files = dir.listFiles();
            final List<File> jpgs = new ArrayList<>();
            if (files != null) {
                for (File f : files) {
                    if (f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".jpg")) jpgs.add(f);
                }
            }
            Collections.sort(jpgs, new Comparator<File>() {
                @Override public int compare(File a, File b) { return a.getName().compareTo(b.getName()); }
            });
            final JSONArray photos = new JSONArray();
            for (File jpg : jpgs) {
                final String name = jpg.getName();
                JSONObject entry = byFile.get(name);
                if (entry == null) {
                    entry = photoEntryFromDisk(dir, jpg);
                } else if (entry.optString("sha256", "").isEmpty() || entry.optLong("bytes", 0) != jpg.length()) {
                    // fill/refresh integrity fields without losing original capture metadata
                    try {
                        entry.put("bytes", jpg.length());
                        entry.put("sha256", sha256(jpg));
                    } catch (Throwable ignored) {}
                }
                if (!entry.has("sidecar_file")) entry.put("sidecar_file", sidecarName(name));
                photos.put(entry);
            }
            m.put("photos", photos);
            m.put("photo_count", photos.length());
            if (!m.has("updated_utc_ms")) m.put("updated_utc_ms", System.currentTimeMillis());
        } catch (Throwable t) {
            Log.w(TAG, "syncManifest: " + t);
        }
        return m;
    }

    private static JSONObject photoEntryFromDisk(File dir, File jpg) {
        final JSONObject e = new JSONObject();
        try {
            e.put("photo_file", jpg.getName());
            e.put("sidecar_file", sidecarName(jpg.getName()));
            e.put("bytes", jpg.length());
            e.put("sha256", sha256(jpg));
            e.put("captured_at_utc_ms", jpg.lastModified());
            final JSONObject sc = readJson(new File(dir, sidecarName(jpg.getName())));
            if (sc != null) {
                final JSONObject photo = sc.optJSONObject("photo");
                if (photo != null) {
                    e.put("width", photo.optInt("width", 0));
                    e.put("height", photo.optInt("height", 0));
                    e.put("exif_orientation", photo.optInt("exif_orientation", 0));
                    e.put("captured_at_utc_ms", photo.optLong("captured_at_utc_ms", jpg.lastModified()));
                    e.put("sha256", photo.optString("sha256", e.optString("sha256")));
                    e.put("bytes", photo.optLong("bytes", jpg.length()));
                }
                final JSONObject cal = sc.optJSONObject("calibration");
                if (cal != null) {
                    e.put("calibration_state", cal.optString("state", "NONE"));
                    e.put("profile_id", cal.optString("profile_id", ""));
                }
                final JSONObject cr = sc.optJSONObject("capture_result");
                if (cr != null && cr.has("sensor_timestamp_ns")) e.put("sensor_timestamp_ns", cr.opt("sensor_timestamp_ns"));
                final JSONObject imu = sc.optJSONObject("imu_nearest");
                if (imu != null) e.put("imu_nearest", imu);
                e.put("recovered_from_sidecar", true);
            } else {
                e.put("recovered_from_sidecar", false);
                e.put("sidecar_missing", true);
            }
        } catch (Throwable t) {
            Log.w(TAG, "photoEntryFromDisk: " + t);
        }
        return e;
    }

    public StudioSession createSession(String id, JSONObject initialManifest) throws IOException, org.json.JSONException {
        File dir = new File(mRootDir, id);
        int n = 2;
        while (dir.exists()) dir = new File(mRootDir, id + "_" + (n++));
        if (!dir.mkdirs() && !dir.isDirectory()) throw new IOException("cannot create session dir " + dir);
        final String actualId = dir.getName();
        final JSONObject m = initialManifest == null ? new JSONObject() : initialManifest;
        m.put("schema", SCHEMA_MANIFEST);
        m.put("session_id", actualId);
        if (!m.has("created_utc_ms")) m.put("created_utc_ms", System.currentTimeMillis());
        m.put("updated_utc_ms", System.currentTimeMillis());
        if (!m.has("photos")) m.put("photos", new JSONArray());
        if (!m.has("timeline")) m.put("timeline", new JSONArray());
        if (!m.has("state")) m.put("state", "recording");
        final File f = new File(dir, "session_manifest.json");
        writeJson(f, m);
        return new StudioSession(dir, actualId, m, new File(mShareDir, actualId + "_calibration_package.zip"));
    }

    public void saveManifest(StudioSession s) {
        try {
            s.manifest.put("updated_utc_ms", System.currentTimeMillis());
            s.manifest.put("photo_count", s.photoCount());
            writeJson(new File(s.dir, "session_manifest.json"), s.manifest);
        } catch (Throwable t) {
            Log.w(TAG, "saveManifest: " + t);
        }
    }

    public void addTimeline(StudioSession s, String type, String detail) {
        try {
            JSONArray t = s.manifest.optJSONArray("timeline");
            if (t == null) { t = new JSONArray(); s.manifest.put("timeline", t); }
            JSONObject e = new JSONObject();
            e.put("type", type);
            e.put("detail", detail == null ? "" : detail);
            e.put("utc_ms", System.currentTimeMillis());
            e.put("elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
            t.put(e);
            saveManifest(s);
        } catch (Throwable t) {
            Log.w(TAG, "addTimeline: " + t);
        }
    }

    public void addPhoto(StudioSession s, JSONObject photoEntry) {
        try {
            JSONArray a = s.photosArray();
            a.put(photoEntry);
            s.manifest.put("photo_count", a.length());
            saveManifest(s);
        } catch (Throwable t) {
            Log.w(TAG, "addPhoto: " + t);
        }
    }

    /** Deletes JPEGs + same-name sidecar JSONs and removes the entries from the manifest. */
    public int deletePhotos(StudioSession s, Collection<String> photoFiles) {
        int deleted = 0;
        try {
            final JSONArray old = s.photosArray();
            final JSONArray kept = new JSONArray();
            final List<String> names = new ArrayList<>();
            for (int i = 0; i < old.length(); i++) {
                final JSONObject o = old.optJSONObject(i);
                if (o != null) {
                    String f = o.optString("photo_file", "");
                    if (photoFiles.contains(f)) {
                        File jpg = new File(s.dir, f);
                        File sidecar = new File(s.dir, o.optString("sidecar_file", sidecarName(f)));
                        boolean a = jpg.exists() && jpg.delete();
                        boolean b = !sidecar.exists() || sidecar.delete();
                        if (a || b) deleted++;
                        names.add(f);
                        Log.i(TAG, "DELETE photo=" + f + " jpgDeleted=" + a + " sidecarDeleted=" + b);
                    } else {
                        kept.put(o);
                    }
                }
            }
            s.manifest.put("photos", kept);
            s.manifest.put("photo_count", kept.length());
            if (!names.isEmpty()) {
                addTimeline(s, "photo_deleted", "deleted " + names.size() + " photo(s): " + names);
            } else {
                saveManifest(s);
            }
        } catch (Throwable t) {
            Log.w(TAG, "deletePhotos: " + t);
        }
        return deleted;
    }

    /**
     * Rebuilds the calibration package ZIP for the session from the files currently in the session
     * dir, then updates manifest.package with size/sha256 (external manifest is authoritative for
     * package hash; the copy inside the ZIP was written before the hash was known).
     */
    public File buildZip(StudioSession s) throws IOException {
        //noinspection ResultOfMethodCallIgnored
        mShareDir.mkdirs();
        final File zip = new File(mShareDir, s.id + "_calibration_package.zip");
        final File tmp = new File(mShareDir, s.id + "_calibration_package.zip.part");
        final long now = System.currentTimeMillis();
        JSONObject pkg = new JSONObject();
        try {
            pkg.put("file", zip.getName());
            pkg.put("built_utc_ms", now);
            pkg.put("sha256", JSONObject.NULL);
            pkg.put("bytes", 0);
            pkg.put("entries", 0);
            s.manifest.put("package", pkg);
            saveManifest(s);
        } catch (Throwable t) { Log.w(TAG, "zip pre-manifest: " + t); }

        int entries = 0;
        try (ZipOutputStream zos = new ZipOutputStream(new BufferedOutputStream(new FileOutputStream(tmp)))) {
            final List<File> files = new ArrayList<>();
            collectFiles(s.dir, files);
            Collections.sort(files, new Comparator<File>() {
                @Override public int compare(File a, File b) {
                    return a.getAbsolutePath().compareTo(b.getAbsolutePath());
                }
            });
            final byte[] buf = new byte[8192];
            for (File f : files) {
                if (!f.isFile()) continue;
                if (f.getName().endsWith(".part") || f.getName().endsWith(".zip") || f.getName().startsWith(".")) continue;
                final String rel = s.dir.toURI().relativize(f.toURI()).getPath();
                if (rel.isEmpty()) continue;
                zos.putNextEntry(new ZipEntry(s.id + "/" + rel));
                try (InputStream in = new FileInputStream(f)) {
                    int n;
                    while ((n = in.read(buf)) > 0) zos.write(buf, 0, n);
                }
                zos.closeEntry();
                entries++;
            }
        }
        if (tmp.exists() && !tmp.renameTo(zip)) {
            // Replace existing zip.
            //noinspection ResultOfMethodCallIgnored
            zip.delete();
            if (!tmp.renameTo(zip)) throw new IOException("cannot move zip into place: " + zip);
        }
        final String digest = sha256(zip);
        final long size = zip.length();
        try {
            pkg.put("sha256", digest);
            pkg.put("bytes", size);
            pkg.put("entries", entries);
            pkg.put("built_utc_ms", System.currentTimeMillis());
            s.manifest.put("package", pkg);
            s.zipFile = zip;
            saveManifest(s);
        } catch (Throwable t) { Log.w(TAG, "zip post-manifest: " + t); }
        Log.i(TAG, "ZIP built file=" + zip.getAbsolutePath() + " bytes=" + size + " sha256=" + digest + " entries=" + entries);
        return zip;
    }

    private static void collectFiles(File dir, List<File> out) {
        final File[] files = dir.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f.isDirectory()) collectFiles(f, out);
            else out.add(f);
        }
    }

    // ------------------------------------------------------------------ static helpers
    public static String readText(File f) throws IOException {
        try (InputStream in = new FileInputStream(f)) {
            final byte[] b = new byte[(int) Math.max(0, Math.min(Integer.MAX_VALUE, f.length()))];
            int off = 0, n;
            while (off < b.length && (n = in.read(b, off, b.length - off)) > 0) off += n;
            if (off != b.length) {
                // fallback for growing files
                final java.io.ByteArrayOutputStream bos = new java.io.ByteArrayOutputStream();
                bos.write(b, 0, off);
                byte[] tmp = new byte[8192];
                while ((n = in.read(tmp)) > 0) bos.write(tmp, 0, n);
                return new String(bos.toByteArray(), StandardCharsets.UTF_8);
            }
            return new String(b, StandardCharsets.UTF_8);
        }
    }

    public static void writeTextAtomic(File f, String text) throws IOException {
        final File parent = f.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs()) throw new IOException("mkdirs failed: " + parent);
        final File tmp = new File(f.getAbsolutePath() + ".tmp");
        try (FileOutputStream fos = new FileOutputStream(tmp)) {
            fos.write(text.getBytes(StandardCharsets.UTF_8));
            fos.flush();
        }
        if (!tmp.renameTo(f)) {
            //noinspection ResultOfMethodCallIgnored
            f.delete();
            if (!tmp.renameTo(f)) {
                try (FileOutputStream fos = new FileOutputStream(f)) {
                    fos.write(text.getBytes(StandardCharsets.UTF_8));
                    fos.flush();
                }
                //noinspection ResultOfMethodCallIgnored
                tmp.delete();
            }
        }
    }

    public static JSONObject readJson(File f) {
        if (f == null || !f.isFile()) return null;
        try {
            return new JSONObject(readText(f));
        } catch (Throwable t) {
            Log.w(TAG, "readJson " + f + ": " + t);
            return null;
        }
    }

    public static void writeJson(File f, JSONObject o) throws IOException, org.json.JSONException {
        writeTextAtomic(f, o.toString(2) + "\n");
    }

    public static String sha256(File f) throws IOException {
        final MessageDigest md;
        try { md = MessageDigest.getInstance("SHA-256"); } catch (Exception e) { throw new IOException(e); }
        try (InputStream in = new FileInputStream(f)) {
            final byte[] buf = new byte[65536];
            int n;
            while ((n = in.read(buf)) > 0) md.update(buf, 0, n);
        }
        return hex(md.digest());
    }

    public static String sha256(byte[] data) {
        try {
            final MessageDigest md = MessageDigest.getInstance("SHA-256");
            return hex(md.digest(data));
        } catch (Exception e) {
            return "";
        }
    }

    private static String hex(byte[] b) {
        final StringBuilder sb = new StringBuilder(b.length * 2);
        for (byte x : b) sb.append(String.format(Locale.US, "%02x", x & 0xff));
        return sb.toString();
    }
}
