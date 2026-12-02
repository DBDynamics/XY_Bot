package com.xybot.app;

import android.app.Activity;
import android.os.Bundle;
import android.util.Base64;
import android.os.Handler;
import android.os.Looper;
import android.view.View;
import android.webkit.JavascriptInterface;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.concurrent.LinkedBlockingQueue;

public class MainActivity extends Activity {

    private static final String[] BASES = { "http://127.0.0.1:8738", "http://127.0.0.1:8737" };
    private static final String DEFAULT_TOKEN = "df44ed5aa9e9120d";

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final LinkedBlockingQueue<String> cmds = new LinkedBlockingQueue<>();
    private final StringBuilder pending = new StringBuilder();
    private final Object pendingLock = new Object();

    private WebView web;
    private volatile String base = BASES[0];
    private volatile String token = DEFAULT_TOKEN;
    private volatile String statusJson = "{}";
    private volatile boolean running = true;
    private volatile boolean busy = false;
    private volatile long busyUntil = 0;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);

        web = new WebView(this);
        web.setBackgroundColor(0xFF05070F);
        WebSettings s = web.getSettings();
        s.setJavaScriptEnabled(true);
        s.setDomStorageEnabled(true);
        s.setAllowFileAccess(true);
        s.setMediaPlaybackRequiresUserGesture(false);
        web.setWebViewClient(new WebViewClient());
        web.addJavascriptInterface(new Bridge(), "XY");
        web.loadUrl("file:///android_asset/index.html");

        setContentView(web);

        new Thread(new Runnable() { public void run() { worker(); } }).start();
    }

    // ---------------- JS 桥 ----------------

    public class Bridge {
        @JavascriptInterface
        public void send(String cmd) {
            cmds.offer(cmd);
            if (cmd != null && !cmd.startsWith("__")) {
                busy = true;
                busyUntil = System.currentTimeMillis() + 30000;
            }
        }

        @JavascriptInterface
        public String poll() {
            synchronized (pendingLock) {
                String s = pending.toString();
                pending.setLength(0);
                return s;
            }
        }

        @JavascriptInterface
        public String status() {
            return statusJson;
        }

        @JavascriptInterface
        public boolean idle() {
            if (busy && System.currentTimeMillis() > busyUntil) busy = false;
            return !busy;
        }

        @JavascriptInterface
        public void setToken(String t) {
            if (t != null && !t.trim().isEmpty()) token = t.trim();
        }
    }

    // ---------------- 后台线程 ----------------

    private void worker() {
        long since = 0;
        long lastStatus = 0;
        long lastPos = 0;
        long lastData = System.currentTimeMillis();

        while (running) {
            try {
                String cmd = cmds.poll();
                if (cmd != null) {
                    if ("__open__".equals(cmd)) {
                        if (!openUart()) { restartBridge(); openUart(); }
                        since = alignCursor();
                    } else if ("__restart__".equals(cmd)) {
                        restartBridge();
                    } else {
                        writeUart(cmd + "\n");
                        if (cmd.startsWith("stress") || cmd.startsWith("rndpts")
                                || cmd.startsWith("rndcir") || cmd.startsWith("rndsq")
                                || cmd.startsWith("rand ")) {
                            busy = true;
                            busyUntil = Long.MAX_VALUE;
                        }
                        if (cmd.equals("stop")) { busy = false; }
                    }
                }

                /* 空闲时自己读一次位置，不用等 JS 催 */
                long nowMs = System.currentTimeMillis();
                if (!busy && nowMs - lastPos > 1000) {
                    lastPos = nowMs;
                    writeUart("pos\n");
                }

                JSONObject r = readUart(since, 350);
                if (r != null) {
                    since = r.optLong("next", since);
                    String data = r.optString("data", "");
                    String enc = r.optString("encoding", "base64");
                    if (!"text".equals(enc) && !data.isEmpty()) {
                        try {
                            data = new String(Base64.decode(data, Base64.DEFAULT), "UTF-8");
                        } catch (Exception ignored) { }
                    }
                    if (!data.isEmpty()) {
                        lastData = System.currentTimeMillis();
                        synchronized (pendingLock) { pending.append(data); }
                        if (data.contains("DONE") || data.contains("HOMED")
                                || data.contains("ABORT") || data.contains("ERR")
                                || data.contains("FAIL") || data.contains("PTS")) {
                            busy = false;
                        }
                    }
                }

                /* 长时间没有数据：可能串口没打开/链路断了，重试打开 */
                if (!busy && nowMs - lastData > 15000) {
                    lastData = nowMs;
                    if (!openUart()) { restartBridge(); }
                    if (openUart()) { since = alignCursor(); }
                }

                long now = System.currentTimeMillis();
                if (now - lastStatus > 2500) {
                    lastStatus = now;
                    JSONObject st = getJson(base + "/status");
                    if (st != null) {
                        statusJson = "{\"connected\":" + st.optBoolean("connected")
                                + ",\"phase\":\"" + st.optString("phase", "") + "\"}";
                    } else {
                        String b2 = pickBase();
                        if (b2 == null) {
                            statusJson = "{\"connected\":false,\"phase\":\"no-bridge\"}";
                        }
                    }
                }
            } catch (Exception e) {
                try { Thread.sleep(700); } catch (InterruptedException ignored) { }
            }
        }
    }

    private String pickBase() {
        for (String b : BASES) {
            JSONObject o = getJson(b + "/status");
            if (o != null) { base = b; return b; }
        }
        return null;
    }

    private JSONObject getJson(String url) {
        try {
            HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
            c.setConnectTimeout(2000);
            c.setReadTimeout(6000);
            c.setRequestProperty("X-Token", token);
            if (c.getResponseCode() != 200) return null;
            return new JSONObject(readAll(c.getInputStream()));
        } catch (Exception e) {
            return null;
        }
    }

    private void restartBridge() {
        try {
            HttpURLConnection c = (HttpURLConnection)
                    new URL(base + "/service/restart").openConnection();
            c.setRequestMethod("POST");
            c.setDoOutput(true);
            c.setRequestProperty("X-Token", token);
            c.setConnectTimeout(2000);
            c.setReadTimeout(15000);
            try (OutputStream os = c.getOutputStream()) { os.write(new byte[0]); }
            c.getResponseCode();
        } catch (Exception ignored) { }
    }

    private boolean openUart() {
        try {
            if (pickBase() == null) return false;
            JSONObject body = new JSONObject();
            body.put("baud", 115200);
            body.put("muteLog", true);

            HttpURLConnection c = (HttpURLConnection)
                    new URL(base + "/uart/open").openConnection();
            c.setRequestMethod("POST");
            c.setDoOutput(true);
            c.setConnectTimeout(2000);
            c.setReadTimeout(15000);
            c.setRequestProperty("Content-Type", "application/json");
            c.setRequestProperty("X-Token", token);
            try (OutputStream os = c.getOutputStream()) {
                os.write(body.toString().getBytes("UTF-8"));
            }
            return c.getResponseCode() == 200;
        } catch (Exception e) {
            return false;
        }
    }

    private void writeUart(String s) {
        try {
            HttpURLConnection c = (HttpURLConnection)
                    new URL(base + "/uart/write").openConnection();
            c.setRequestMethod("POST");
            c.setDoOutput(true);
            c.setConnectTimeout(2000);
            c.setReadTimeout(15000);
            c.setRequestProperty("Content-Type", "application/octet-stream");
            c.setRequestProperty("X-Token", token);
            try (OutputStream os = c.getOutputStream()) { os.write(s.getBytes("UTF-8")); }
            c.getResponseCode();
        } catch (Exception ignored) { }
    }

    /* 跳到缓冲区末尾：丢掉历史日志，避免把以前的 ABORT/ERR 回放出来 */
    private long alignCursor() {
        JSONObject r = readUart(0, 0);
        return r != null ? r.optLong("next", 0) : 0;
    }

    private JSONObject readUart(long since, int waitMs) {
        try {
            HttpURLConnection c = (HttpURLConnection)
                    new URL(base + "/uart/read?since=" + since + "&waitMs=" + waitMs)
                            .openConnection();
            c.setConnectTimeout(2000);
            c.setReadTimeout(waitMs + 6000);
            c.setRequestProperty("X-Token", token);
            if (c.getResponseCode() != 200) return null;
            return new JSONObject(readAll(c.getInputStream()));
        } catch (Exception e) {
            return null;
        }
    }

    private static String readAll(InputStream in) throws Exception {
        if (in == null) return "";
        ByteArrayOutputStream bos = new ByteArrayOutputStream();
        byte[] buf = new byte[4096];
        int n;
        while ((n = in.read(buf)) > 0) bos.write(buf, 0, n);
        return new String(bos.toByteArray(), "UTF-8");
    }

    @Override
    protected void onDestroy() {
        running = false;
        super.onDestroy();
    }
}
