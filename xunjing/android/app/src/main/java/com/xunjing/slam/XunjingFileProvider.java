package com.xunjing.slam;

import android.content.ContentProvider;
import android.content.ContentValues;
import android.content.Context;
import android.database.Cursor;
import android.database.MatrixCursor;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.provider.OpenableColumns;

import java.io.File;
import java.io.FileNotFoundException;
import java.util.List;
import java.util.Locale;

/**
 * Minimal self-written read-only file provider for sharing calibration packages/photos
 * (v1.0 has no AndroidX dependency). Authority: com.xunjing.slam.fileprovider.
 *
 * URI shape: content://com.xunjing.slam.fileprovider/<root>/<relative path under root>
 * roots: external_files -> getExternalFilesDir(null), internal_files -> getFilesDir(),
 *        cache -> getCacheDir(). Path containment is enforced on canonical paths.
 * Manifest: exported=false, grantUriPermissions=true; recipients get read access only through
 * the per-Intent FLAG_GRANT_READ_URI_PERMISSION (ACTION_SEND/SEND_MULTIPLE + ClipData).
 * The res/xml/file_paths.xml mirrors these roots for documentation/tooling compatibility.
 */
public final class XunjingFileProvider extends ContentProvider {
    public static final String AUTHORITY = "com.xunjing.slam.fileprovider";
    private static final String ROOT_EXTERNAL = "external_files";
    private static final String ROOT_INTERNAL = "internal_files";
    private static final String ROOT_CACHE = "cache";

    private File rootFor(Context ctx, String name) {
        if (ROOT_EXTERNAL.equals(name)) return ctx.getExternalFilesDir(null);
        if (ROOT_INTERNAL.equals(name)) return ctx.getFilesDir();
        if (ROOT_CACHE.equals(name)) return ctx.getCacheDir();
        return null;
    }

    /** Builds a content:// URI for a file under the app-specific external/internal/cache dirs. */
    public static Uri uriForFile(Context ctx, File file) {
        final File canonical;
        try { canonical = file.getCanonicalFile(); } catch (Exception e) { throw new IllegalArgumentException(e); }
        final Context app = ctx.getApplicationContext();
        final File[] roots = new File[]{app.getExternalFilesDir(null), app.getFilesDir(), app.getCacheDir()};
        final String[] names = new String[]{ROOT_EXTERNAL, ROOT_INTERNAL, ROOT_CACHE};
        for (int i = 0; i < roots.length; i++) {
            if (roots[i] == null) continue;
            final String rootPath;
            try { rootPath = roots[i].getCanonicalPath(); } catch (Exception e) { continue; }
            if (canonical.getPath().equals(rootPath)) {
                throw new IllegalArgumentException("cannot share root directory");
            }
            if (canonical.getPath().startsWith(rootPath + File.separator)) {
                final String rel = canonical.getPath().substring(rootPath.length() + 1);
                final Uri.Builder b = new Uri.Builder().scheme("content").authority(AUTHORITY).appendPath(names[i]);
                for (String seg : rel.split(File.separator)) {
                    if (!seg.isEmpty()) b.appendPath(seg);
                }
                return b.build();
            }
        }
        throw new IllegalArgumentException("file is outside the app-specific shareable roots: " + canonical);
    }

    private File resolve(Uri uri) throws FileNotFoundException {
        final List<String> segs = uri.getPathSegments();
        if (segs == null || segs.size() < 2) throw new FileNotFoundException("bad uri: " + uri);
        final File root = rootFor(getContext(), segs.get(0));
        if (root == null) throw new FileNotFoundException("unknown root: " + segs.get(0));
        File target = root;
        for (int i = 1; i < segs.size(); i++) target = new File(target, segs.get(i));
        try {
            final String rootPath = root.getCanonicalPath();
            final String path = target.getCanonicalPath();
            if (!path.startsWith(rootPath + File.separator)) throw new FileNotFoundException("path escapes root");
            final File canonical = new File(path);
            if (!canonical.isFile()) throw new FileNotFoundException("not a file: " + path);
            return canonical;
        } catch (FileNotFoundException e) {
            throw e;
        } catch (Exception e) {
            throw new FileNotFoundException("resolve: " + e);
        }
    }

    @Override public boolean onCreate() { return true; }

    @Override public String getType(Uri uri) {
        String name = uri == null ? "" : uri.getLastPathSegment();
        if (name == null) name = "";
        name = name.toLowerCase(Locale.US);
        if (name.endsWith(".zip")) return "application/zip";
        if (name.endsWith(".jpg") || name.endsWith(".jpeg")) return "image/jpeg";
        if (name.endsWith(".json")) return "application/json";
        if (name.endsWith(".csv")) return "text/csv";
        if (name.endsWith(".txt")) return "text/plain";
        return "application/octet-stream";
    }

    @Override public ParcelFileDescriptor openFile(Uri uri, String mode) throws FileNotFoundException {
        if (mode != null && !mode.equals("r")) throw new FileNotFoundException("read-only provider");
        final File f = resolve(uri);
        return ParcelFileDescriptor.open(f, ParcelFileDescriptor.MODE_READ_ONLY);
    }

    @Override public Cursor query(Uri uri, String[] projection, String selection, String[] selectionArgs, String sortOrder) {
        try {
            final File f = resolve(uri);
            final String[] cols = projection == null ? new String[]{OpenableColumns.DISPLAY_NAME, OpenableColumns.SIZE} : projection;
            final MatrixCursor c = new MatrixCursor(cols, 1);
            final Object[] row = new Object[cols.length];
            for (int i = 0; i < cols.length; i++) {
                if (OpenableColumns.DISPLAY_NAME.equals(cols[i])) row[i] = f.getName();
                else if (OpenableColumns.SIZE.equals(cols[i])) row[i] = f.length();
                else row[i] = null;
            }
            c.addRow(row);
            return c;
        } catch (Throwable t) {
            return null;
        }
    }

    @Override public Uri insert(Uri uri, ContentValues values) { throw new UnsupportedOperationException("read-only"); }
    @Override public int delete(Uri uri, String selection, String[] selectionArgs) { throw new UnsupportedOperationException("read-only"); }
    @Override public int update(Uri uri, ContentValues values, String selection, String[] selectionArgs) { throw new UnsupportedOperationException("read-only"); }
}
