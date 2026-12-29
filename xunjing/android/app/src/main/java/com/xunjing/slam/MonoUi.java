package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

/** Small dark "Mono Studio" UI kit (platform views only, no AndroidX). */
public final class MonoUi {
    private MonoUi() {}

    public static int c(Activity a, int res) { return a.getColor(res); }
    public static int dp(Activity a, int v) { return Math.round(TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v, a.getResources().getDisplayMetrics())); }

    public static GradientDrawable rounded(int fill, int radiusPx, int strokePx, int strokeColor) {
        GradientDrawable g = new GradientDrawable();
        g.setShape(GradientDrawable.RECTANGLE);
        g.setColor(fill);
        g.setCornerRadius(radiusPx);
        if (strokePx > 0) g.setStroke(strokePx, strokeColor);
        return g;
    }

    public static GradientDrawable gradientBg() {
        return new GradientDrawable(GradientDrawable.Orientation.TL_BR,
                new int[]{Color.parseColor("#06101A"), Color.parseColor("#0A1826"), Color.parseColor("#050B12")});
    }

    public static int mix(int c1, int c2, float r) {
        float f = Math.max(0f, Math.min(1f, r));
        int r1 = (c1 >> 16) & 255, g1 = (c1 >> 8) & 255, b1 = c1 & 255;
        int r2 = (c2 >> 16) & 255, g2 = (c2 >> 8) & 255, b2 = c2 & 255;
        return 0xff000000 | ((int) (r1 * f + r2 * (1 - f)) << 16) | ((int) (g1 * f + g2 * (1 - f)) << 8) | (int) (b1 * f + b2 * (1 - f));
    }

    public static TextView text(Activity a, String s, float sp, int color, Typeface tf) {
        TextView v = new TextView(a); v.setText(s); v.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp); v.setTextColor(color); v.setTypeface(tf); return v;
    }

    public static TextView title(Activity a, String s, float sp, int color) {
        return text(a, s, sp, color, Typeface.create("sans-serif-medium", Typeface.NORMAL));
    }

    public static TextView bold(Activity a, String s, float sp, int color) {
        return text(a, s, sp, color, Typeface.DEFAULT_BOLD);
    }

    public static TextView mono(Activity a, String s, float sp, int color) {
        return text(a, s, sp, color, Typeface.MONOSPACE);
    }

    public static TextView chip(Activity a, String s, int color, int bg, int stroke) {
        TextView v = text(a, s, 9, color, Typeface.DEFAULT_BOLD);
        v.setPadding(dp(a, 8), dp(a, 4), dp(a, 8), dp(a, 4));
        v.setBackground(rounded(bg, dp(a, 20), stroke == 0 ? 0 : dp(a, 1), stroke));
        v.setGravity(Gravity.CENTER);
        return v;
    }

    public static Button pill(Activity a, String label, boolean primary) {
        Button b = new Button(a);
        b.setText(label); b.setAllCaps(false); b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        b.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
        if (primary) {
            GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.LEFT_RIGHT,
                    new int[]{Color.parseColor("#2DD4BF"), Color.parseColor("#63E6D2")});
            g.setCornerRadius(dp(a, 16)); b.setBackground(g); b.setTextColor(Color.parseColor("#04221F"));
        } else {
            b.setBackground(rounded(a.getColor(R.color.studio_surface2), dp(a, 16), dp(a, 1), a.getColor(R.color.studio_border)));
            b.setTextColor(a.getColor(R.color.studio_teal));
        }
        b.setPadding(dp(a, 8), dp(a, 8), dp(a, 8), dp(a, 8));
        b.setMinHeight(dp(a, 40)); b.setMinimumHeight(dp(a, 40));
        b.setStateListAnimator(null);
        return b;
    }

    public static Button small(Activity a, String label) {
        Button b = new Button(a);
        b.setText(label); b.setAllCaps(false); b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 10);
        b.setTextColor(a.getColor(R.color.studio_teal)); b.setTypeface(Typeface.DEFAULT_BOLD);
        b.setBackground(rounded(a.getColor(R.color.studio_chip), dp(a, 13), dp(a, 1), a.getColor(R.color.studio_border)));
        b.setPadding(dp(a, 7), dp(a, 4), dp(a, 7), dp(a, 4));
        b.setMinHeight(dp(a, 32)); b.setMinimumHeight(dp(a, 32));
        b.setStateListAnimator(null);
        return b;
    }

    public static Button danger(Activity a, String label) {
        Button b = small(a, label);
        b.setTextColor(a.getColor(R.color.studio_red));
        b.setBackground(rounded(mix(a.getColor(R.color.studio_red), a.getColor(R.color.studio_surface), 0.16f), dp(a, 13), dp(a, 1), mix(a.getColor(R.color.studio_red), a.getColor(R.color.studio_surface), 0.55f)));
        return b;
    }

    public static LinearLayout card(Activity a) {
        LinearLayout c = new LinearLayout(a); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(a, 14), dp(a, 12), dp(a, 14), dp(a, 12));
        c.setBackground(rounded(a.getColor(R.color.studio_surface), dp(a, 22), dp(a, 1), a.getColor(R.color.studio_border)));
        return c;
    }

    public static void addTop(Activity a, LinearLayout parent, View child, int topDp) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(a, topDp); parent.addView(child, lp);
    }

    public static void addRow(Activity a, LinearLayout parent, int topDp, View... views) {
        LinearLayout row = new LinearLayout(a); row.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < views.length; i++) {
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = dp(a, 6);
            row.addView(views[i], lp);
        }
        addTop(a, parent, row, topDp);
    }
}
