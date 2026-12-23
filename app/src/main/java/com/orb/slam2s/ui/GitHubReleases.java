package com.orb.slam2s.ui;

import com.orb.slam2s.BuildConfig;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.math.BigInteger;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.regex.Pattern;

import javax.net.ssl.HttpsURLConnection;

final class GitHubReleases {
    static final String PROJECT_URL = "https://github.com/Olsc/Android_ORB-SLAM2s";
    static final String RELEASES_URL = PROJECT_URL + "/releases";
    private static final String LATEST_API =
            "https://api.github.com/repos/Olsc/Android_ORB-SLAM2s/releases/latest";
    private static final Pattern VERSION = Pattern.compile("[vV]?[0-9]+(?:\\.[0-9]+){2}");

    private GitHubReleases() {}

    static String latestTag() throws IOException, JSONException {
        HttpsURLConnection connection = (HttpsURLConnection) new URL(LATEST_API).openConnection();
        connection.setConnectTimeout(7000);
        connection.setReadTimeout(7000);
        connection.setRequestProperty("Accept", "application/vnd.github+json");
        connection.setRequestProperty("User-Agent", "MenthaAR-Android");
        try {
            int status = connection.getResponseCode();
            if (status == HttpsURLConnection.HTTP_NOT_FOUND) {
                return null;
            }
            if (status != HttpsURLConnection.HTTP_OK) {
                throw new IOException("GitHub returned HTTP " + status);
            }
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(
                    connection.getInputStream(), StandardCharsets.UTF_8))) {
                StringBuilder body = new StringBuilder();
                char[] buffer = new char[4096];
                int count;
                while ((count = reader.read(buffer)) != -1) {
                    body.append(buffer, 0, count);
                    if (body.length() > 1024 * 1024) {
                        throw new IOException("Release response is too large");
                    }
                }
                return new JSONObject(body.toString()).getString("tag_name");
            }
        } finally {
            connection.disconnect();
        }
    }

    static boolean isNewerThanInstalled(String releaseTag) {
        String[] releaseParts = versionParts(releaseTag);
        String[] installedParts = versionParts(BuildConfig.VERSION_NAME);
        for (int i = 0; i < releaseParts.length; i++) {
            int comparison = new BigInteger(releaseParts[i]).compareTo(new BigInteger(installedParts[i]));
            if (comparison != 0) {
                return comparison > 0;
            }
        }
        return false;
    }

    private static String[] versionParts(String version) {
        if (!VERSION.matcher(version).matches()) {
            throw new IllegalArgumentException("Expected a numeric release version");
        }
        return version.replaceFirst("^[vV]", "").split("\\.");
    }
}