package com.xunjing.slam;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.util.List;
import java.util.Locale;

/**
 * v4.1 "日志与诊断" page: friendly auto-log summary + recent events + one-tap export/share of a
 * log ZIP (events.log / diagnostics.txt / device.json / crash.log / sessions). Raw logs are NOT
 * shown on the main scan screen; this page and the exported ZIP are for troubleshooting/feedback.
 */
public final class LogDiagActivity extends Activity {
    private static final String TAG = "LogDiagActivity";
    private final Handler ui = new Handler(Looper.getMainLooper());
    private TextView summary, status, events, pathText;
    private Button btnExport;
    private boolean busy = false;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        AppLog.event("LOG", "open log & diagnostics page");
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        setContentView(buildUi());
        refresh();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackground(MonoUi.gradientBg());
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setPadding(dp(12), dp(10), dp(12), dp(28));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(back);
        top.addView(MonoUi.title(this, "日志与诊断", 19, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        Button refresh = MonoUi.small(this, "刷新"); refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refresh(); } });
        top.addView(refresh);
        c.addView(top);
        TextView intro = MonoUi.text(this, "App 会自动把运行事件和关键性能摘要保存到手机里的应用专属日志文件；不联网、不需要存储权限。主界面不显示原始日志。需要反馈问题时，可在此导出日志包分享给开发者。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, c, intro, 4);

        LinearLayout scard = MonoUi.card(this);
        scard.addView(MonoUi.bold(this, "自动日志 · 运行中", 12, getColor(R.color.studio_teal)));
        status = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT); status.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, scard, status, 4);
        summary = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT); summary.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, scard, summary, 6);
        pathText = MonoUi.text(this, "", 8.5f, getColor(R.color.studio_dim), Typeface.MONOSPACE); pathText.setTextIsSelectable(true); pathText.setLineSpacing(dp(1), 1.1f); MonoUi.addTop(this, scard, pathText, 6);
        btnExport = MonoUi.pill(this, "导出 / 分享日志包 ZIP（含事件、诊断、设备、崩溃）", true);
        btnExport.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportZip(); } });
        MonoUi.addTop(this, scard, btnExport, 8);
        Button copy = MonoUi.pill(this, "复制技术信息（诊断文本）", false);
        copy.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { LogExporter.copyTechnical(LogDiagActivity.this, LogExporter.buildDiagnostics(LogDiagActivity.this)); toast("已复制诊断文本；可粘贴到反馈消息"); refresh(); } });
        MonoUi.addTop(this, scard, copy, 6);
        TextView expNote = MonoUi.text(this, "日志包保存在 App 的 logs/exports/ 目录（例如 xunjing-logs-YYYYMMDD-HHmmss.zip）；导出后会弹出系统分享面板，可发给 QQ / 微信 / 文件 / 邮件。仅含 App 运行事件、设备型号与文件清单，不含照片、位置、麦克风内容。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        expNote.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, scard, expNote, 4);
        MonoUi.addTop(this, c, scard, 8);

        LinearLayout ecard = MonoUi.card(this);
        ecard.addView(MonoUi.bold(this, "最近事件（自动记录，最多显示 24 条）", 12, getColor(R.color.studio_teal)));
        events = MonoUi.text(this, "加载中…", 8.5f, getColor(R.color.studio_text), Typeface.MONOSPACE);
        events.setTextIsSelectable(true); events.setLineSpacing(dp(1), 1.12f); MonoUi.addTop(this, ecard, events, 4);
        TextView en = MonoUi.text(this, "完整事件与历史会话在导出的 events.log / sessions/ 中；这里只是最近摘要。日志单文件上限 2 MB，超过自动换新会话；最多保留 10 个会话 / 8 个导出包。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        en.setLineSpacing(dp(2), 1.1f); MonoUi.addTop(this, ecard, en, 6);
        MonoUi.addTop(this, c, ecard, 8);

        LinearLayout hcard = MonoUi.card(this);
        hcard.addView(MonoUi.bold(this, "需要更多帮助？", 12, getColor(R.color.studio_teal)));
        Button help = MonoUi.pill(this, "打开「使用帮助与限制」", false);
        help.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(LogDiagActivity.this, HelpActivity.class)); } });
        MonoUi.addTop(this, hcard, help, 6);
        MonoUi.addTop(this, c, hcard, 8);

        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) { sv.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom()); return in; }
        });
        return root;
    }

    private void refresh() {
        summary.setText(LogExporter.friendlySummary(this));
        File f = AppLog.sessionFile(this);
        long bytes = AppLog.sessionBytes(this);
        long last = f != null ? f.lastModified() : 0;
        String lastStr = last > 0 ? new java.text.SimpleDateFormat("HH:mm:ss", Locale.US).format(new java.util.Date(last)) : "-";
        status.setText("● 已开启 · 当前会话 " + AppLog.sessionName(this) + "\n本会话约 " + AppLog.lineCount() + " 条事件 · " + String.format(Locale.US, "%.1f", bytes / 1024.0) + " KB · 最近写入 " + lastStr + " · 保存路径可用下方导出确认");
        pathText.setText("日志目录：" + AppLog.logDir(this).getAbsolutePath() + "\n当前文件：" + (f == null ? "-" : f.getName()));
        List<String> recent = AppLog.recent(24);
        StringBuilder b = new StringBuilder();
        if (recent.isEmpty()) b.append("（暂无事件）");
        for (String l : recent) b.append(l).append("\n");
        events.setText(b.toString());
    }

    private void exportZip() {
        if (busy) return; busy = true; btnExport.setEnabled(false); btnExport.setText("正在生成日志包…");
        AppLog.event("LOG", "export button pressed");
        new Thread(new Runnable() { @Override public void run() {
            final File zip = LogExporter.exportZip(getApplicationContext());
            final int entries = zip == null ? -1 : LogExporter.zipEntryCount(zip);
            runOnUiThread(new Runnable() { @Override public void run() {
                busy = false; btnExport.setEnabled(true); btnExport.setText("导出 / 分享日志包 ZIP（含事件、诊断、设备、崩溃）");
                refresh();
                if (zip == null) { toast("导出失败：请重试或检查存储空间"); AppLog.event("LOG", "export failed"); return; }
                Log.i(TAG, "LOG_PAGE_EXPORTED path=" + zip.getAbsolutePath() + " bytes=" + zip.length() + " entries=" + entries);
                AppLog.event("LOG", "log package exported bytes=" + zip.length() + " entries=" + entries);
                try {
                    LinearLayout box = new LinearLayout(LogDiagActivity.this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(dp(16), dp(8), dp(16), 0);
                    TextView tv = MonoUi.text(LogDiagActivity.this, "日志包已生成：\n" + zip.getAbsolutePath() + "\n\n" + String.format(Locale.US, "%.1f KB", zip.length() / 1024.0) + " · " + entries + " 个条目\n事件 events.log + 诊断 diagnostics.txt + 设备 device.json + 崩溃 crash.log + 历史 sessions/ + README.txt\n\n点「分享 ZIP」可发给 QQ / 微信 / 文件 / 邮件；也可用 adb pull 取出。", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
                    tv.setLineSpacing(dp(2), 1.13f); box.addView(tv);
                    new AlertDialog.Builder(LogDiagActivity.this, android.R.style.Theme_Material_Dialog_Alert)
                            .setTitle("日志包导出成功").setView(box).setNegativeButton("关闭", null)
                            .setPositiveButton("分享 ZIP", new android.content.DialogInterface.OnClickListener() { @Override public void onClick(android.content.DialogInterface d, int w) { LogExporter.shareZip(LogDiagActivity.this, zip); } }).show();
                } catch (Throwable t) { Log.w(TAG, "dialog: " + t); }
            } });
        } }).start();
    }

    private void toast(final String s) { runOnUiThread(new Runnable() { @Override public void run() { Toast.makeText(LogDiagActivity.this, s, Toast.LENGTH_SHORT).show(); } }); }
    @Override protected void onResume() { super.onResume(); refresh(); }
}
