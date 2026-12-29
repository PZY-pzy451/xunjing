package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/** In-memory view of one capture session directory + its session_manifest.json (Studio v1.0). */
public final class StudioSession {
    public final File dir;
    public final String id;
    public JSONObject manifest;
    public File zipFile;

    public StudioSession(File dir, String id, JSONObject manifest, File zipFile) {
        this.dir = dir;
        this.id = id;
        this.manifest = manifest;
        this.zipFile = zipFile;
    }

    public JSONArray photosArray() {
        JSONArray a = manifest.optJSONArray("photos");
        if (a == null) {
            a = new JSONArray();
            try { manifest.put("photos", a); } catch (Throwable ignored) {}
        }
        return a;
    }

    public int photoCount() {
        return photosArray().length();
    }

    public String state() {
        return manifest.optString("state", "recording");
    }

    public boolean completed() {
        return "completed".equals(state());
    }

    public long createdUtcMs() {
        return manifest.optLong("created_utc_ms", dir.lastModified());
    }

    public long updatedUtcMs() {
        return manifest.optLong("updated_utc_ms", createdUtcMs());
    }

    public String zipName() {
        JSONObject pkg = manifest.optJSONObject("package");
        if (pkg != null && pkg.optString("file", "").length() > 0) return pkg.optString("file");
        return id + "_calibration_package.zip";
    }

    /** All photo file names currently listed in the manifest (in timeline order). */
    public List<String> photoFiles() {
        final List<String> out = new ArrayList<>();
        final JSONArray a = photosArray();
        for (int i = 0; i < a.length(); i++) {
            final JSONObject o = a.optJSONObject(i);
            if (o != null) {
                final String f = o.optString("photo_file", "");
                if (!f.isEmpty()) out.add(f);
            }
        }
        return out;
    }

    public JSONObject photoEntry(String photoFile) {
        final JSONArray a = photosArray();
        for (int i = 0; i < a.length(); i++) {
            final JSONObject o = a.optJSONObject(i);
            if (o != null && photoFile.equals(o.optString("photo_file", ""))) return o;
        }
        return null;
    }

    public long photoBytesTotal() {
        long total = 0;
        final JSONArray a = photosArray();
        for (int i = 0; i < a.length(); i++) {
            final JSONObject o = a.optJSONObject(i);
            if (o != null) total += o.optLong("bytes", 0L);
        }
        return total;
    }
}
