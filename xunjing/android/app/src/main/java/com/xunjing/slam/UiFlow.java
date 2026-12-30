package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Typeface;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.LinearLayout;
import android.widget.TextView;

/**
 * v26 UI/UX — one shared, minimal "3-step" language for every core page:
 *   1 标定  →  2 采集建图  →  3 查看结果
 * The current step is highlighted; done steps show a check; future steps are muted.
 * Also provides a small collapsible "说明 / 技术详情" wrapper so pages can keep their
 * honest boundaries and technical detail without making the primary flow noisy.
 */
public final class UiFlow {
    public static final String[] STEPS = {"标定", "采集建图", "查看结果"};

    private UiFlow() {}

    /** Horizontal 3-step progress strip. current is 0-based (0=标定, 1=采集建图, 2=查看结果). */
    public static LinearLayout steps(Activity a, int current) {
        LinearLayout row = new LinearLayout(a);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setGravity(Gravity.CENTER_VERTICAL);
        row.setContentDescription("ui_flow_steps");
        for (int i = 0; i < STEPS.length; i++) {
            boolean cur = i == current, done = i < current;
            TextView t = MonoUi.text(a, (done ? "✓ " : "") + (i + 1) + " " + STEPS[i], 10.5f,
                    done ? a.getColor(R.color.studio_muted) : (cur ? a.getColor(R.color.studio_teal) : a.getColor(R.color.studio_dim)),
                    Typeface.create("sans-serif-medium", Typeface.NORMAL));
            t.setGravity(Gravity.CENTER);
            t.setSingleLine(true);
            t.setPadding(MonoUi.dp(a, 4), MonoUi.dp(a, 6), MonoUi.dp(a, 4), MonoUi.dp(a, 6));
            t.setBackground(MonoUi.rounded(cur ? a.getColor(R.color.studio_teal_soft) : a.getColor(R.color.studio_surface),
                    MonoUi.dp(a, 14), cur ? MonoUi.dp(a, 1) : 0, cur ? a.getColor(R.color.studio_teal) : 0));
            row.addView(t, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
            if (i < STEPS.length - 1) {
                TextView sep = MonoUi.text(a, "›", 14, a.getColor(R.color.studio_dim), Typeface.DEFAULT);
                row.addView(sep, new LinearLayout.LayoutParams(MonoUi.dp(a, 12), ViewGroup.LayoutParams.WRAP_CONTENT));
            }
        }
        return row;
    }

    /** Small heading for a page: "第 2 步 · 采集建图". */
    public static TextView stepLabel(Activity a, int step) {
        String s = "第 " + (step + 1) + " 步 · " + STEPS[Math.max(0, Math.min(STEPS.length - 1, step))];
        TextView t = MonoUi.bold(a, s, 10.5f, a.getColor(R.color.studio_teal));
        return t;
    }

    /**
     * Collapsible details wrapper: returns [container, toggle, content]; content is hidden by
     * default. Toggle text is "▸ label" / "▾ label". It does NOT remove the content from the
     * view hierarchy — it just stays GONE, keeping honest notes available on tap.
     */
    public static LinearLayout collapsible(Activity a, String label, View content, boolean expanded) {
        LinearLayout box = new LinearLayout(a);
        box.setOrientation(LinearLayout.VERTICAL);
        final TextView toggle = MonoUi.text(a, (expanded ? "▾ " : "▸ ") + label, 9.5f, a.getColor(R.color.studio_muted), Typeface.DEFAULT);
        toggle.setPadding(MonoUi.dp(a, 2), MonoUi.dp(a, 6), MonoUi.dp(a, 2), MonoUi.dp(a, 2));
        toggle.setContentDescription("ui_flow_toggle");
        content.setVisibility(expanded ? View.VISIBLE : View.GONE);
        toggle.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                boolean show = content.getVisibility() != View.VISIBLE;
                content.setVisibility(show ? View.VISIBLE : View.GONE);
                toggle.setText((show ? "▾ " : "▸ ") + label);
            }
        });
        box.addView(toggle);
        box.addView(content);
        return box;
    }
}
