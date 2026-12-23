package com.orb.slam2s.ui;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.text.SpannableString;
import android.text.Spanned;
import android.text.method.LinkMovementMethod;
import android.text.style.ClickableSpan;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;
import android.widget.Toolbar;

import androidx.annotation.NonNull;
import androidx.core.graphics.Insets;
import androidx.core.text.BidiFormatter;
import androidx.core.view.ViewCompat;
import androidx.core.view.WindowCompat;
import androidx.core.view.WindowInsetsCompat;

import com.orb.slam2s.BuildConfig;
import com.orb.slam2s.R;

import org.json.JSONException;

import java.io.IOException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

@SuppressWarnings("unused") // 由 Android 框架根据清单实例化。
public class AboutActivity extends Activity {
    private final ExecutorService updateExecutor = Executors.newSingleThreadExecutor();
    private Button checkUpdate;
    private Button releases;
    private TextView updateStatus;
    private String releaseUrl = GitHubReleases.RELEASES_URL;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        WindowCompat.setDecorFitsSystemWindows(getWindow(), false);
        setContentView(R.layout.activity_about);
        ViewCompat.setOnApplyWindowInsetsListener(findViewById(R.id.about_root), (view, insets) -> {
            Insets bars = insets.getInsets(WindowInsetsCompat.Type.systemBars()
                    | WindowInsetsCompat.Type.displayCutout());
            view.setPadding(bars.left, bars.top, bars.right, bars.bottom);
            return insets;
        });
        Toolbar toolbar = findViewById(R.id.about_toolbar);
        toolbar.setNavigationOnClickListener(view -> finish());
        TextView version = findViewById(R.id.about_version);
        version.setText(getString(R.string.about_version,
                BidiFormatter.getInstance().unicodeWrap(BuildConfig.VERSION_NAME)));
        ViewCompat.setAccessibilityHeading(findViewById(R.id.about_credits_heading), true);

        updateStatus = findViewById(R.id.about_update_status);
        checkUpdate = findViewById(R.id.about_check_update);
        checkUpdate.setOnClickListener(view -> checkForUpdate());
        releases = findViewById(R.id.about_releases);
        releases.setOnClickListener(view -> openUrl(releaseUrl));

        LinearLayout credits = findViewById(R.id.about_content);
        addCredit(credits, "MenthaAR", R.string.about_credit_menthaar, GitHubReleases.PROJECT_URL);
        addCredit(credits, "ORB-SLAM2", R.string.about_credit_orbslam, "https://github.com/raulmur/ORB_SLAM2");
        addCredit(credits, "SLAM_AR_Android", R.string.about_credit_android_port, "https://github.com/Martin20150405/SLAM_AR_Android");
        addCredit(credits, "DBoW2", R.string.about_credit_dbow, "https://github.com/dorian3d/DBoW2");
        addCredit(credits, "OpenCV", R.string.about_credit_opencv, "https://github.com/opencv/opencv");
        addCredit(credits, "srrg_hbst", R.string.about_credit_hbst, "https://gitlab.com/srrg-software/srrg_hbst");
        addCredit(credits, "g2o", R.string.about_credit_g2o, "https://github.com/RainerKuemmerle/g2o");
        addCredit(credits, "Eigen", R.string.about_credit_eigen, "https://eigen.tuxfamily.org/");
        addCredit(credits, "cgltf", R.string.about_credit_cgltf, "https://github.com/jkuhlmann/cgltf");
        addCredit(credits, "AndroidX", R.string.about_credit_androidx, "https://github.com/androidx/androidx");
        addCredit(credits, "Kotlin Standard Library", R.string.about_credit_kotlin, "https://github.com/JetBrains/kotlin");

        if (savedInstanceState != null) {
            if (savedInstanceState.getBoolean("checking")) {
                checkForUpdate();
            } else {
                String status = savedInstanceState.getString("status", "");
                if (!status.isEmpty()) {
                    showUpdateStatus(status, savedInstanceState.getString("releaseTag"));
                }
            }
        }
    }

    private void addCredit(LinearLayout container, String name, int description, String url) {
        TextView row = new TextView(this);
        SpannableString text = new SpannableString(name + "\n" + getString(description));
        text.setSpan(new ClickableSpan() {
            @Override
            public void onClick(@NonNull View view) {
                openUrl(url);
            }
        }, 0, name.length(), Spanned.SPAN_EXCLUSIVE_EXCLUSIVE);
        row.setText(text);
        row.setTextSize(15);
        row.setMovementMethod(LinkMovementMethod.getInstance());
        int spacing = Math.round(10 * getResources().getDisplayMetrics().density);
        row.setPadding(0, spacing, 0, spacing);
        container.addView(row, LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT);
    }

    private void checkForUpdate() {
        showUpdateStatus(getString(R.string.about_checking), null);
        checkUpdate.setEnabled(false);
        updateExecutor.execute(() -> {
            try {
                String tag = GitHubReleases.latestTag();
                if (tag == null) {
                    finishCheck(R.string.about_no_release, null);
                } else if (GitHubReleases.isNewerThanInstalled(tag)) {
                    finishCheck(R.string.about_update_available, tag);
                } else {
                    finishCheck(R.string.about_up_to_date, null);
                }
            } catch (IOException | JSONException | IllegalArgumentException e) {
                finishCheck(R.string.about_update_failed, null);
            }
        });
    }

    private void finishCheck(int message, String tag) {
        runOnUiThread(() -> {
            if (isFinishing() || isDestroyed()) {
                return;
            }
            String status = tag == null ? getString(message)
                    : getString(message, BidiFormatter.getInstance().unicodeWrap(tag));
            showUpdateStatus(status, tag);
            checkUpdate.setEnabled(true);
        });
    }

    private void showUpdateStatus(String message, String tag) {
        updateStatus.setText(message);
        updateStatus.setVisibility(View.VISIBLE);
        releaseUrl = tag == null ? GitHubReleases.RELEASES_URL
                : GitHubReleases.RELEASES_URL + "/tag/" + Uri.encode(tag);
        releases.setText(tag == null ? R.string.about_releases : R.string.about_view_update);
        releases.setTag(tag);
    }

    private void openUrl(String url) {
        try {
            startActivity(new Intent(Intent.ACTION_VIEW, Uri.parse(url)));
        } catch (ActivityNotFoundException e) {
            Toast.makeText(this, R.string.about_no_browser, Toast.LENGTH_SHORT).show();
        }
    }

    @Override
    protected void onSaveInstanceState(@NonNull Bundle outState) {
        super.onSaveInstanceState(outState);
        outState.putBoolean("checking", !checkUpdate.isEnabled());
        outState.putString("status", updateStatus.getText().toString());
        outState.putString("releaseTag", (String) releases.getTag());
    }

    @Override
    protected void onDestroy() {
        updateExecutor.shutdownNow();
        super.onDestroy();
    }
}