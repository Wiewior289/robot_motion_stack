package com.example.stm32usbprobe;

import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.hardware.Sensor;
import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbConfiguration;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.Bundle;
import android.os.SystemClock;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.TextView;

import io.github.wiewior289.robotmotion.imu.AndroidImuReader;
import io.github.wiewior289.robotmotion.imu.ImuSample;
import io.github.wiewior289.robotmotion.imu.SensorRequest;
import io.github.wiewior289.robotmotion.protocol.RobotMotionPayloadV1;
import io.github.wiewior289.robotmotion.protocol.RobotMotionPayloadV1.ImuBatch;
import io.github.wiewior289.robotmotion.protocol.RobotMotionPayloadV1.ImuRecord;
import io.github.wiewior289.robotmotion.protocol.RobotMotionPayloadV1.MotionResult;
import io.github.wiewior289.robotmotion.protocol.RobotMotionConfigV1;
import io.github.wiewior289.robotmotion.protocol.RobotMotionConfigV1.Config;
import io.github.wiewior289.robotmotion.protocol.RobotMotionResultV2;
import io.github.wiewior289.robotmotion.protocol.RobotMotionDiagnosticV1;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.security.SecureRandom;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;

/**
 * End-to-end Android IMU -> CZAR V1 USB -> ROBOT MOTION payload V1 -> STM32 probe.
 * Sensor callbacks only enqueue immutable records. USB IO and CSV work run on workers.
 */
public final class MainActivity extends Activity implements AndroidImuReader.Listener {
    private static final String ACTION_USB_PERMISSION = "io.github.wiewior289.robotmotion.USB_PERMISSION";
    private static final int RING_CAPACITY = 2048;
    private static final int FILTER_WINDOW = 8;
    private static final int IMU_QUEUE_CAPACITY = 512;
    private static final int BATCH_TARGET_RECORDS = 12;
    private static final long BATCH_WINDOW_NS = 25_000_000L;
    private static final int USB_TIMEOUT_MS = 2500;
    private static final int RX_TIMEOUT_MS = 1200;

    private UsbManager usbManager;
    private UsbDevice device;
    private UsbDeviceConnection connection;
    private UsbInterface controlInterface;
    private UsbInterface dataInterface;
    private UsbEndpoint bulkIn;
    private UsbEndpoint bulkOut;
    private boolean receiverRegistered;
    private boolean dataClaimed;
    private boolean controlClaimed;

    private TextView statusView;
    private TextView eventView;
    private TextView countersView;
    private Button connectButton;
    private Button startButton;
    private Button stopButton;
    private Button applyConfigButton;
    private Button defaultsConfigButton;
    private TextView configStatusView;
    private final SeekBar[] axisThresholdBars = new SeekBar[3];
    private final TextView[] axisThresholdLabels = new TextView[3];
    private SeekBar impactThresholdBar;
    private TextView impactThresholdLabel;
    private SeekBar tiltThresholdBar;
    private TextView tiltThresholdLabel;
    private SeekBar baselineWindowBar;
    private TextView baselineWindowLabel;
    private SeekBar triggerSamplesBar;
    private TextView triggerSamplesLabel;
    private SeekBar rearmSamplesBar;
    private TextView rearmSamplesLabel;
    private SeekBar cooldownBar;
    private TextView cooldownLabel;
    private final Object configLock = new Object();
    private volatile Config selectedConfig = Config.defaults();
    private Config pendingConfig;
    private volatile int activeConfigId;
    private volatile boolean adaptiveV2Active;
    private volatile String configState = "DEFAULT / not applied";

    private AndroidImuReader reader;
    private final ArrayBlockingQueue<ImuSample> sampleQueue =
            new ArrayBlockingQueue<>(IMU_QUEUE_CAPACITY);
    private final ExecutorService ioExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService txExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService logExecutor = Executors.newSingleThreadExecutor();
    private final AtomicBoolean rxRunning = new AtomicBoolean(false);
    private final AtomicBoolean captureRunning = new AtomicBoolean(false);
    private final AtomicBoolean transactionRunning = new AtomicBoolean(false);
    private final AtomicInteger ioGeneration = new AtomicInteger(0);
    private final AtomicLong txQueueDrops = new AtomicLong();
    private final AtomicLong sensorSamples = new AtomicLong();
    private final AtomicLong batchAttempted = new AtomicLong();
    private final AtomicLong czarRxMatched = new AtomicLong();
    private final AtomicLong motionResultDecoded = new AtomicLong();
    private final AtomicLong configTransactions = new AtomicLong();
    private final AtomicLong motionResultV2Decoded = new AtomicLong();
    private final AtomicLong imuRecordsSent = new AtomicLong();
    private final AtomicLong motionResultsReceived = new AtomicLong();
    private final AtomicLong czarTxFrames = new AtomicLong();
    private final AtomicLong czarRxFrames = new AtomicLong();
    private final AtomicLong unmatchedResponses = new AtomicLong();
    private final AtomicLong timeouts = new AtomicLong();
    private final AtomicInteger sequence = new AtomicInteger();
    private final SecureRandom random = new SecureRandom();
    private volatile int sessionId = random.nextInt();
    private volatile int streamId = random.nextInt();
    private final CzarProtocol.StreamDecoder decoder = new CzarProtocol.StreamDecoder();
    private final Object pendingLock = new Object();
    private boolean pendingActive;
    private boolean pendingAborted;
    private int pendingSequence;
    private CzarProtocol.Response pendingResponse;
    private long pendingRxNs;
    private volatile SessionLogger logger;
    private long appMessageId;
    private long sensorSequenceAccel;
    private long sensorSequenceGyro;
    private long sensorSequenceGame;
    private volatile String lastResult = "No response yet";
    private volatile String lastTransport = "USB disconnected";
    private volatile String lastError = "None";

    private final BroadcastReceiver permissionReceiver = new BroadcastReceiver() {
        @Override public void onReceive(Context context, Intent intent) {
            if (!ACTION_USB_PERMISSION.equals(intent.getAction())) return;
            boolean granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false);
            appendLog("USB_PERMISSION granted=" + granted);
            if (granted && device != null) ioExecutor.execute(() -> openDevice(device));
        }
    };

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        usbManager = (UsbManager) getSystemService(USB_SERVICE);
        reader = new AndroidImuReader(this, this, RING_CAPACITY, FILTER_WINDOW);
        buildUi();
        registerPermissionReceiver();
        refreshStatus();
        scanDevices();
    }

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(20, 20, 20, 20);

        TextView title = new TextView(this);
        title.setText("ROBOT MOTION LINK / IMU → STM32");
        title.setTextSize(19);
        root.addView(title);

        statusView = new TextView(this);
        statusView.setTextSize(14);
        root.addView(statusView);

        connectButton = new Button(this);
        connectButton.setText("SCAN / CONNECT STM32");
        connectButton.setOnClickListener(v -> scanDevices());
        root.addView(connectButton);

        startButton = new Button(this);
        startButton.setText("START IMU → STM32");
        startButton.setEnabled(false);
        startButton.setOnClickListener(v -> startCapture());
        root.addView(startButton);

        stopButton = new Button(this);
        stopButton.setText("STOP / FLUSH SESSION LOG");
        stopButton.setEnabled(false);
        stopButton.setOnClickListener(v -> stopCapture());
        root.addView(stopButton);

        eventView = new TextView(this);
        eventView.setTextSize(16);
        eventView.setText("Event: NONE");
        root.addView(eventView);

        countersView = new TextView(this);
        countersView.setTextSize(12);
        root.addView(countersView);

        addTuningPanel(root);

        TextView footer = new TextView(this);
        footer.setTextSize(11);
        footer.setText("Detailed CSV is stored in app-specific files/imu/. No live graph; STM32 returns event and timing diagnostics.");
        root.addView(footer);

        ScrollView scroll = new ScrollView(this);
        scroll.addView(root);
        setContentView(scroll);
    }


    private void addTuningPanel(LinearLayout root) {
        TextView heading = new TextView(this);
        heading.setText("\nSTM32 DETECTOR TUNING / TEMPORARY RAM");
        heading.setTextSize(17);
        root.addView(heading);

        configStatusView = new TextView(this);
        configStatusView.setText("Config: DEFAULT selected locally; SET activates adaptive V2.");
        configStatusView.setTextSize(12);
        root.addView(configStatusView);

        String[] axes = {"X", "Y", "Z"};
        float[] defaults = selectedConfig.axisThresholdMps2;
        for (int i = 0; i < 3; i++) {
            final int axis = i;
            axisThresholdLabels[i] = new TextView(this);
            root.addView(axisThresholdLabels[i]);
            axisThresholdBars[i] = addSeekBar(root, 1, 200,
                    Math.round(defaults[i] * 10.0f),
                    value -> {
                        updateAxisLabel(axis, value / 10.0f);
                        selectedConfig = readConfigFromControls();
                    });
            updateAxisLabel(i, defaults[i]);
        }

        impactThresholdLabel = new TextView(this);
        root.addView(impactThresholdLabel);
        impactThresholdBar = addSeekBar(root, 20, 400,
                Math.round(selectedConfig.impactThresholdMps2 * 10.0f),
                value -> {
                    impactThresholdLabel.setText(String.format(Locale.US,
                            "IMPACT threshold: %.1f m/s²", value / 10.0f));
                    selectedConfig = readConfigFromControls();
                });
        impactThresholdLabel.setText(String.format(Locale.US, "IMPACT threshold: %.1f m/s²",
                selectedConfig.impactThresholdMps2));

        tiltThresholdLabel = new TextView(this);
        root.addView(tiltThresholdLabel);
        tiltThresholdBar = addSeekBar(root, 5, 90,
                Math.round(selectedConfig.tiltThresholdDeg),
                value -> {
                    tiltThresholdLabel.setText("TILT angle: " + value + "°");
                    selectedConfig = readConfigFromControls();
                });
        tiltThresholdLabel.setText("TILT angle: " + Math.round(selectedConfig.tiltThresholdDeg) + "°");

        baselineWindowLabel = new TextView(this);
        root.addView(baselineWindowLabel);
        baselineWindowBar = addSeekBar(root, 3, 64,
                selectedConfig.baselineWindowSamples,
                value -> {
                    baselineWindowLabel.setText("Baseline window: " + value + " samples");
                    selectedConfig = readConfigFromControls();
                });
        baselineWindowLabel.setText("Baseline window: " + selectedConfig.baselineWindowSamples + " samples");

        triggerSamplesLabel = new TextView(this);
        root.addView(triggerSamplesLabel);
        triggerSamplesBar = addSeekBar(root, 1, 20,
                selectedConfig.triggerSamples,
                value -> {
                    triggerSamplesLabel.setText("Trigger confirmation: " + value + " samples");
                    selectedConfig = readConfigFromControls();
                });
        triggerSamplesLabel.setText("Trigger confirmation: " + selectedConfig.triggerSamples + " samples");

        rearmSamplesLabel = new TextView(this);
        root.addView(rearmSamplesLabel);
        rearmSamplesBar = addSeekBar(root, 1, 100,
                selectedConfig.rearmSamples,
                value -> {
                    rearmSamplesLabel.setText("Rearm stability: " + value + " samples");
                    selectedConfig = readConfigFromControls();
                });
        rearmSamplesLabel.setText("Rearm stability: " + selectedConfig.rearmSamples + " samples");

        cooldownLabel = new TextView(this);
        root.addView(cooldownLabel);
        cooldownBar = addSeekBar(root, 0, 2000,
                selectedConfig.cooldownMs,
                value -> {
                    cooldownLabel.setText("Cooldown: " + value + " ms");
                    selectedConfig = readConfigFromControls();
                });
        cooldownLabel.setText("Cooldown: " + selectedConfig.cooldownMs + " ms");

        applyConfigButton = new Button(this);
        applyConfigButton.setText("APPLY CONFIG TO STM32");
        applyConfigButton.setEnabled(false);
        applyConfigButton.setOnClickListener(v -> applySelectedConfig());
        root.addView(applyConfigButton);

        defaultsConfigButton = new Button(this);
        defaultsConfigButton.setText("LOAD DEFAULTS");
        defaultsConfigButton.setOnClickListener(v -> setControls(Config.defaults()));
        root.addView(defaultsConfigButton);
    }

    private interface SeekChange {
        void onChanged(int value);
    }

    private SeekBar addSeekBar(LinearLayout root, int min, int max,
                               int initial, SeekChange callback) {
        SeekBar bar = new SeekBar(this);
        bar.setMax(max - min);
        bar.setProgress(Math.max(0, Math.min(max - min, initial - min)));
        bar.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar seekBar, int progress,
                                                    boolean fromUser) {
                callback.onChanged(progress + min);
            }
            @Override public void onStartTrackingTouch(SeekBar seekBar) { }
            @Override public void onStopTrackingTouch(SeekBar seekBar) { }
        });
        root.addView(bar);
        return bar;
    }

    private void setTuningControlsEnabled(boolean enabled) {
        boolean active = enabled && captureRunning.get() && adaptiveV2Active;
        for (SeekBar bar : axisThresholdBars) {
            if (bar != null) bar.setEnabled(active);
        }
        if (impactThresholdBar != null) impactThresholdBar.setEnabled(active);
        if (tiltThresholdBar != null) tiltThresholdBar.setEnabled(active);
        if (baselineWindowBar != null) baselineWindowBar.setEnabled(active);
        if (triggerSamplesBar != null) triggerSamplesBar.setEnabled(active);
        if (rearmSamplesBar != null) rearmSamplesBar.setEnabled(active);
        if (cooldownBar != null) cooldownBar.setEnabled(active);
        if (defaultsConfigButton != null) defaultsConfigButton.setEnabled(active);
        if (applyConfigButton != null) applyConfigButton.setEnabled(active);
    }

    private void updateAxisLabel(int axis, float threshold) {
        axisThresholdLabels[axis].setText(String.format(Locale.US,
                "ACC %s residual threshold: %.1f m/s²",
                new String[] {"X", "Y", "Z"}[axis], threshold));
    }

    private Config readConfigFromControls() {
        float[] thresholds = new float[3];
        float[] rearm = new float[3];
        for (int i = 0; i < 3; i++) {
            thresholds[i] = (axisThresholdBars[i].getProgress() + 1) / 10.0f;
            rearm[i] = thresholds[i] * 0.5f;
        }
        float impact = (impactThresholdBar.getProgress() + 20) / 10.0f;
        return new Config(selectedConfig.configId, thresholds, rearm,
                impact, impact * 0.5f,
                tiltThresholdBar.getProgress() + 5.0f,
                baselineWindowBar.getProgress() + 3,
                triggerSamplesBar.getProgress() + 1,
                rearmSamplesBar.getProgress() + 1,
                cooldownBar.getProgress());
    }

    private void setControls(Config config) {
        for (int i = 0; i < 3; i++) {
            axisThresholdBars[i].setProgress(Math.round(config.axisThresholdMps2[i] * 10.0f) - 1);
            updateAxisLabel(i, config.axisThresholdMps2[i]);
        }
        impactThresholdBar.setProgress(Math.round(config.impactThresholdMps2 * 10.0f) - 20);
        impactThresholdLabel.setText(String.format(Locale.US, "IMPACT threshold: %.1f m/s²",
                config.impactThresholdMps2));
        tiltThresholdBar.setProgress(Math.round(config.tiltThresholdDeg) - 5);
        tiltThresholdLabel.setText("TILT angle: " + Math.round(config.tiltThresholdDeg) + "°");
        baselineWindowBar.setProgress(config.baselineWindowSamples - 3);
        baselineWindowLabel.setText("Baseline window: " + config.baselineWindowSamples + " samples");
        triggerSamplesBar.setProgress(config.triggerSamples - 1);
        triggerSamplesLabel.setText("Trigger confirmation: " + config.triggerSamples + " samples");
        rearmSamplesBar.setProgress(config.rearmSamples - 1);
        rearmSamplesLabel.setText("Rearm stability: " + config.rearmSamples + " samples");
        cooldownBar.setProgress(config.cooldownMs);
        cooldownLabel.setText("Cooldown: " + config.cooldownMs + " ms");
        selectedConfig = config;
    }

    private void applySelectedConfig() {
        if (!captureRunning.get()) {
            configStatusView.setText("Start IMU capture before applying. Config remains local.");
            return;
        }
        Config config = readConfigFromControls();
        synchronized (configLock) {
            pendingConfig = config;
        }
        configStatusView.setText("Config queued. Will apply between IMU batches.");
        refreshStatus();
    }

    private Config takePendingConfig() {
        synchronized (configLock) {
            Config result = pendingConfig;
            pendingConfig = null;
            return result;
        }
    }

    private void updateConfigUi(String text) {
        runOnUiThread(() -> {
            if (configStatusView != null) configStatusView.setText(text);
        });
    }

    private void registerPermissionReceiver() {
        IntentFilter filter = new IntentFilter(ACTION_USB_PERMISSION);
        if (Build.VERSION.SDK_INT >= 33) registerReceiver(permissionReceiver, filter, Context.RECEIVER_NOT_EXPORTED);
        else registerReceiver(permissionReceiver, filter);
        receiverRegistered = true;
    }

    private void scanDevices() {
        ioExecutor.execute(() -> {
            closeConnection();
            List<UsbDevice> devices = new ArrayList<>(usbManager.getDeviceList().values());
            appendLog("USB scan devices=" + devices.size());
            if (devices.isEmpty()) {
                lastTransport = "No USB device";
                refreshStatus();
                return;
            }
            for (UsbDevice candidate : devices) {
                logDescriptors(candidate);
            }
            device = devices.get(0);
            appendLog(String.format(Locale.US, "Selected %04X:%04X %s",
                    device.getVendorId(), device.getProductId(), device.getDeviceName()));
            if (usbManager.hasPermission(device)) {
                openDevice(device);
            } else {
                int flags = PendingIntent.FLAG_UPDATE_CURRENT;
                if (Build.VERSION.SDK_INT >= 31) flags |= PendingIntent.FLAG_MUTABLE;
                PendingIntent permission = PendingIntent.getBroadcast(this, 0,
                        new Intent(ACTION_USB_PERMISSION), flags);
                usbManager.requestPermission(device, permission);
                lastTransport = "USB permission requested";
                refreshStatus();
            }
        });
    }

    private void logDescriptors(UsbDevice d) {
        appendLog(String.format(Locale.US,
                "USB DEVICE %04X:%04X class=%02X/%02X/%02X interfaces=%d",
                d.getVendorId(), d.getProductId(), d.getDeviceClass(),
                d.getDeviceSubclass(), d.getDeviceProtocol(), d.getInterfaceCount()));
        for (int c = 0; c < d.getConfigurationCount(); c++) {
            UsbConfiguration config = d.getConfiguration(c);
            for (int i = 0; i < config.getInterfaceCount(); i++) {
                UsbInterface iface = config.getInterface(i);
                appendLog(String.format(Locale.US, "IF=%d class=%02X sub=%02X ep=%d",
                        iface.getId(), iface.getInterfaceClass(),
                        iface.getInterfaceSubclass(), iface.getEndpointCount()));
            }
        }
    }

    private void openDevice(UsbDevice target) {
        closeConnection();
        if (target == null || !usbManager.hasPermission(target)) {
            lastTransport = "USB permission missing";
            refreshStatus();
            return;
        }
        connection = usbManager.openDevice(target);
        if (connection == null) {
            lastTransport = "USB open failed";
            refreshStatus();
            return;
        }
        device = target;
        findAndClaimEndpoints();
    }

    private void findAndClaimEndpoints() {
        controlInterface = null;
        dataInterface = null;
        bulkIn = null;
        bulkOut = null;
        for (int c = 0; c < device.getConfigurationCount(); c++) {
            UsbConfiguration config = device.getConfiguration(c);
            for (int i = 0; i < config.getInterfaceCount(); i++) {
                UsbInterface iface = config.getInterface(i);
                if (iface.getInterfaceClass() == 0x02 && iface.getInterfaceSubclass() == 0x02)
                    controlInterface = iface;
                if (iface.getInterfaceClass() == 0x0A && hasBulkPair(iface))
                    dataInterface = iface;
            }
        }
        if (dataInterface == null) {
            for (int c = 0; c < device.getConfigurationCount() && dataInterface == null; c++) {
                UsbConfiguration config = device.getConfiguration(c);
                for (int i = 0; i < config.getInterfaceCount(); i++) {
                    UsbInterface iface = config.getInterface(i);
                    if (hasBulkPair(iface)) { dataInterface = iface; break; }
                }
            }
        }
        if (dataInterface == null) {
            lastTransport = "No BULK IN/OUT interface";
            refreshStatus();
            return;
        }

        for (int e = 0; e < dataInterface.getEndpointCount(); e++) {
            UsbEndpoint ep = dataInterface.getEndpoint(e);
            if (ep.getType() != UsbConstants.USB_ENDPOINT_XFER_BULK) continue;
            if (ep.getDirection() == UsbConstants.USB_DIR_IN) bulkIn = ep;
            if (ep.getDirection() == UsbConstants.USB_DIR_OUT) bulkOut = ep;
        }
        if (controlInterface != null && controlInterface != dataInterface) {
            controlClaimed = connection.claimInterface(controlInterface, true);
            appendLog("CDC control claim=" + controlClaimed);
        }
        dataClaimed = connection.claimInterface(dataInterface, true);
        appendLog("CDC data claim=" + dataClaimed);
        if (!dataClaimed || (controlInterface != null && controlInterface != dataInterface && !controlClaimed)) {
            lastTransport = "USB interface claim failed";
            closeConnection();
            refreshStatus();
            return;
        }
        if (controlInterface != null) {
            int dtr = connection.controlTransfer(0x21, 0x22, 0x0003,
                    controlInterface.getId(), null, 0, 1000);
            appendLog("CDC DTR|RTS result=" + dtr);
        }
        lastTransport = String.format(Locale.US, "Connected IN=0x%02X OUT=0x%02X",
                bulkIn.getAddress(), bulkOut.getAddress());
        startReceiver();
        runOnUiThread(() -> startButton.setEnabled(true));
        refreshStatus();
    }

    private boolean hasBulkPair(UsbInterface iface) {
        boolean in = false, out = false;
        for (int e = 0; e < iface.getEndpointCount(); e++) {
            UsbEndpoint ep = iface.getEndpoint(e);
            if (ep.getType() != UsbConstants.USB_ENDPOINT_XFER_BULK) continue;
            if (ep.getDirection() == UsbConstants.USB_DIR_IN) in = true;
            if (ep.getDirection() == UsbConstants.USB_DIR_OUT) out = true;
        }
        return in && out;
    }

    private void startReceiver() {
        if (connection == null || bulkIn == null) return;
        rxRunning.set(true);
        final int generation = ioGeneration.get();
        ioExecutor.execute(() -> {
            byte[] buffer = new byte[512];
            while (rxRunning.get() && generation == ioGeneration.get()) {
                UsbDeviceConnection current = connection;
                UsbEndpoint endpoint = bulkIn;
                if (current == null || endpoint == null) break;
                int n;
                try {
                    n = current.bulkTransfer(endpoint, buffer, buffer.length, RX_TIMEOUT_MS);
                } catch (RuntimeException error) {
                    lastError = "USB RX: " + error;
                    appendLog(lastError);
                    break;
                }
                if (n > 0) {
                    byte[] chunk = Arrays.copyOf(buffer, n);
                    long rxNs = SystemClock.elapsedRealtimeNanos();
                    List<CzarProtocol.Response> responses = decoder.feed(chunk, 0, chunk.length);
                    czarRxFrames.addAndGet(responses.size());
                    for (CzarProtocol.Response response : responses) onCzarResponse(response, rxNs);
                } else if (n < 0 && rxRunning.get()) {
                    // Android USB Host returns -1 for no data/timeout on several devices; not a hard error.
                }
            }
        });
    }

    private void onCzarResponse(CzarProtocol.Response response, long rxNs) {
        synchronized (pendingLock) {
            if (pendingActive && response.sessionId == sessionId
                    && response.sequence == pendingSequence && pendingResponse == null) {
                pendingResponse = response;
                pendingRxNs = rxNs;
                pendingLock.notifyAll();
            } else {
                unmatchedResponses.incrementAndGet();
            }
        }
    }

    private void startCapture() {
        if (captureRunning.get() || connection == null || bulkOut == null || bulkIn == null) return;
        File dir = getExternalFilesDir("imu");
        if (dir == null) dir = new File(getFilesDir(), "imu");
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        try {
            logger = new SessionLogger(new File(dir, "motion_link_" + stamp + ".csv"));
        } catch (Exception e) {
            lastError = "Log open failed: " + e;
            refreshStatus();
            return;
        }

        sampleQueue.clear();
        txQueueDrops.set(0L);
        synchronized (configLock) {
            pendingConfig = null;
        }
        captureRunning.set(true);
        sensorSamples.set(0L);
        batchAttempted.set(0L);
        motionResultsReceived.set(0L);
        czarTxFrames.set(0L);
        czarRxMatched.set(0L);
        motionResultDecoded.set(0L);
        motionResultV2Decoded.set(0L);
        configTransactions.set(0L);
        imuRecordsSent.set(0L);
        czarRxFrames.set(0L);
        unmatchedResponses.set(0L);
        timeouts.set(0L);
        sessionId = nextRandomId(sessionId);
        streamId = nextRandomId(streamId);
        sequence.set(0);
        appMessageId = 0L;
        sensorSequenceAccel = sensorSequenceGyro = sensorSequenceGame = 0L;
        activeConfigId = 0;
        adaptiveV2Active = false;

        int registered;
        try {
            registered = reader.start(Arrays.asList(
                    new SensorRequest(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED, 10_000, 0),
                    new SensorRequest(Sensor.TYPE_GYROSCOPE_UNCALIBRATED, 10_000, 0),
                    new SensorRequest(Sensor.TYPE_GAME_ROTATION_VECTOR, 20_000, 0)));
        } catch (RuntimeException error) {
            registered = 0;
            lastError = "Sensor start failed: " + error;
        }
        if (registered == 0) {
            captureRunning.set(false);
            SessionLogger failed = logger;
            logger = null;
            if (failed != null) failed.close();
            refreshStatus();
            return;
        }
        stopButton.setEnabled(true);
        startButton.setEnabled(false);
        setTuningControlsEnabled(false);
        txExecutor.execute(() -> {
            if (initializeConfigSession()) {
                batchWorker();
            } else {
                captureRunning.set(false);
                reader.stop();
                sampleQueue.clear();
                SessionLogger failed = logger;
                logger = null;
                if (failed != null) failed.close();
                runOnUiThread(() -> {
                    startButton.setEnabled(connection != null && bulkOut != null);
                    stopButton.setEnabled(false);
                    setTuningControlsEnabled(false);
                });
                refreshStatus();
            }
        });
        lastError = "None";
        refreshStatus();
    }

    @Override public void onSample(ImuSample sample,
                                   io.github.wiewior289.robotmotion.imu.MovingAverageFilter.Result filtered) {
        sensorSamples.incrementAndGet();
        if (captureRunning.get() && !sampleQueue.offer(sample)) {
            txQueueDrops.incrementAndGet();
        }
    }

    @Override public void onSensorUnavailable(int type) {
        lastError = "Sensor unavailable type=" + type;
        refreshStatus();
    }

    @Override public void onRegistrationFailed(int type) {
        lastError = "Sensor registration failed type=" + type;
        refreshStatus();
    }

    private boolean initializeConfigSession() {
        TransactionOutcome get = executeConfigCommand(
                RobotMotionConfigV1.encodeGet(nextApplicationMessageId()),
                RobotMotionConfigV1.CMD_GET);
        logConfigResponse("GET", get);
        if (!get.ok || get.configResponse == null || !get.configResponse.isOk()) {
            String reason = get.configResponse != null
                    ? "status=" + get.configResponse.status : get.error;
            configState = "GET failed: " + reason;
            updateConfigUi("STM32 config GET failed: " + reason);
            return false;
        }

        RobotMotionConfigV1.Config defaults = get.configResponse.config;
        activeConfigId = defaults.configId;
        selectedConfig = defaults;
        runOnUiThread(() -> setControls(defaults));
        Config desired = defaults;
        TransactionOutcome set = executeConfigCommand(
                RobotMotionConfigV1.encodeSet(nextApplicationMessageId(), desired),
                RobotMotionConfigV1.CMD_SET);
        logConfigResponse("SET_INITIAL", set);
        if (!set.ok || set.configResponse == null || !set.configResponse.isOk()) {
            String reason = set.configResponse != null
                    ? "status=" + set.configResponse.status : set.error;
            configState = "SET failed: " + reason;
            updateConfigUi("STM32 DEFAULT loaded; SET failed: " + reason);
            return false;
        }

        activeConfigId = set.configResponse.config.configId;
        adaptiveV2Active = true;
        configState = "V2 active / config_id=" + activeConfigId;
        selectedConfig = set.configResponse.config;
        updateConfigUi(configState + " (temporary RAM)");
        runOnUiThread(() -> {
            setControls(set.configResponse.config);
            setTuningControlsEnabled(true);
        });
        SessionLogger current = logger;
        if (current != null) current.logText("CONFIG_SET_ACK;config_id="
                + Integer.toUnsignedString(activeConfigId));
        return true;
    }

    private boolean drainPendingConfig() {
        Config config = takePendingConfig();
        if (config == null) return true;
        byte[] payload = RobotMotionConfigV1.encodeSet(
                nextApplicationMessageId(), config);
        TransactionOutcome outcome = executeConfigCommand(payload, RobotMotionConfigV1.CMD_SET);
        logConfigResponse("SET", outcome);
        if (!outcome.ok || outcome.configResponse == null || !outcome.configResponse.isOk()) {
            String reason = outcome.configResponse != null
                    ? "status=" + outcome.configResponse.status : outcome.error;
            configState = "CONFIG SET rejected: " + reason;
            updateConfigUi(configState);
            SessionLogger current = logger;
            if (current != null) current.logText(configState);
            return false;
        }

        activeConfigId = outcome.configResponse.config.configId;
        selectedConfig = outcome.configResponse.config;
        adaptiveV2Active = true;
        configState = "V2 active / config_id=" + activeConfigId;
        updateConfigUi(configState);
        SessionLogger current = logger;
        if (current != null) current.logText("CONFIG_SET_ACK;config_id="
                + Integer.toUnsignedString(activeConfigId));
        return true;
    }

    private void batchWorker() {
        while (captureRunning.get() || !sampleQueue.isEmpty()) {
            try {
                drainPendingConfig();
                int queueSizeBefore = sampleQueue.size();
                ImuSample first = sampleQueue.poll(100, TimeUnit.MILLISECONDS);
                if (first == null) {
                    drainPendingConfig();
                    continue;
                }

                // Collection uses the local monotonic clock, never the sensor event timestamp.
                // Sensor timestamps may be stale after a blocked USB transaction.
                long batchCollectStartNs = SystemClock.elapsedRealtimeNanos();
                long deadlineNs = batchCollectStartNs + BATCH_WINDOW_NS;
                List<ImuSample> samples = new ArrayList<>();
                samples.add(first);
                while (samples.size() < BATCH_TARGET_RECORDS) {
                    long remainingNs = deadlineNs - SystemClock.elapsedRealtimeNanos();
                    if (remainingNs <= 0L) break;
                    long waitMs = Math.max(1L, Math.min(
                            (remainingNs + 999_999L) / 1_000_000L, 10L));
                    ImuSample next = sampleQueue.poll(waitMs, TimeUnit.MILLISECONDS);
                    if (next != null) samples.add(next);
                }

                long batchCollectEndNs = SystemClock.elapsedRealtimeNanos();
                int queueSizeAfter = sampleQueue.size();
                samples.sort(Comparator.comparingLong(ImuSample::getEventTimestampNs));
                sendImuBatch(samples, queueSizeBefore, queueSizeAfter,
                        batchCollectStartNs, batchCollectEndNs);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            } catch (Exception e) {
                lastError = "Batch worker: " + e;
                appendLog(lastError);
            }
        }
    }

    private void sendImuBatch(List<ImuSample> samples, int queueSizeBefore,
                              int queueSizeAfter, long batchCollectStartNs,
                              long batchCollectEndNs) {
        if (samples.isEmpty() || !captureRunning.get()) return;
        List<ImuRecord> records = new ArrayList<>(samples.size());
        for (ImuSample sample : samples) {
            int sensorId = sensorIdForType(sample.getSensorType());
            if (sensorId == 0) continue;
            float[] values = sample.getValues();
            int flags = 0;
            if (sample.getSensorType() == Sensor.TYPE_ACCELEROMETER_UNCALIBRATED
                    || sample.getSensorType() == Sensor.TYPE_GYROSCOPE_UNCALIBRATED) {
                flags |= RobotMotionPayloadV1.SAMPLE_FLAG_BIAS_COMPONENTS_PRESENT;
            }
            boolean nonFinite = false;
            for (float value : values) {
                if (Float.isNaN(value) || Float.isInfinite(value)) { nonFinite = true; break; }
            }
            if (nonFinite) flags |= RobotMotionPayloadV1.SAMPLE_FLAG_NONFINITE_VALUE_PRESENT;

            int sampleSequence = nextSensorSequence(sample.getSensorType());
            records.add(new ImuRecord(sensorId, sampleSequence, sample.getEventTimestampNs(),
                    sample.getAccuracy(), RobotMotionPayloadV1.VALUE_FORMAT_F32_LE, flags, values));
            SessionLogger current = logger;
            if (current != null) current.logImu(sample, sampleSequence);
        }
        if (records.isEmpty()) return;
        records.sort(Comparator.comparingLong(r -> r.eventTimestampNs));
        int messageId = nextApplicationMessageId();
        long first = records.get(0).eventTimestampNs;
        long last = records.get(records.size() - 1).eventTimestampNs;
        int overwriteTotal = (int) (reader.getOverwrittenCount(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED)
                + reader.getOverwrittenCount(Sensor.TYPE_GYROSCOPE_UNCALIBRATED)
                + reader.getOverwrittenCount(Sensor.TYPE_GAME_ROTATION_VECTOR));
        ImuBatch batch = new ImuBatch(messageId, streamId, first, last,
                overwriteTotal, (int) txQueueDrops.get(), records);
        byte[] appPayload = RobotMotionPayloadV1.encodeImuBatch(batch);
        int czarSeq = sequence.get();
        batchAttempted.incrementAndGet();
        long batchSendStartNs = SystemClock.elapsedRealtimeNanos();
        TransactionOutcome outcome = executeCzar(appPayload);
        if (outcome.txCompleted) imuRecordsSent.addAndGet(records.size());
        long batchSendEndNs = SystemClock.elapsedRealtimeNanos();
        SessionLogger current = logger;
        if (current != null) {
            current.logTransaction(messageId, czarSeq, outcome);
            long oldestEventNs = records.get(0).eventTimestampNs;
            long oldestEventAgeMs = Math.max(0L, batchSendStartNs - oldestEventNs) / 1_000_000L;
            current.logBatchDiagnostics(queueSizeBefore, queueSizeAfter, records.size(),
                    oldestEventAgeMs, batchCollectEndNs - batchCollectStartNs,
                    batchSendStartNs, batchSendEndNs, batchAttempted.get(),
                    czarTxFrames.get(), czarRxMatched.get(),
                    motionResultDecoded.get() + motionResultV2Decoded.get(),
                    imuRecordsSent.get(), txQueueDrops.get());
        }
        if (outcome.result != null || outcome.resultV2 != null) {
            motionResultsReceived.incrementAndGet();
            lastResult = outcome.resultV2 != null
                    ? outcome.resultV2.describe() + " | config_id=" + activeConfigId
                        + (outcome.diagnostic != null
                            ? "\n" + outcome.diagnostic.describe() : "")
                    : describeResult(outcome.result);
            String resultText = lastResult;
            runOnUiThread(() -> eventView.setText(resultText));
        }
        if (!outcome.ok) {
            lastError = outcome.error;
            appendLog("TRANSACTION ERROR: " + outcome.error);
        }
        refreshStatus();
    }

    private RawTransaction executeCzarRaw(byte[] appPayload) {
        if (!transactionRunning.compareAndSet(false, true)) {
            return RawTransaction.failure("Concurrent CZAR transaction rejected");
        }
        final int seq = sequence.getAndIncrement();
        final long androidTxNs = SystemClock.elapsedRealtimeNanos();
        final byte[] frame = CzarProtocol.encodeRequest(sessionId, seq, androidTxNs, appPayload);
        boolean txCompleted = false;
        try {
            synchronized (pendingLock) {
                pendingActive = true;
                pendingAborted = false;
                pendingSequence = seq;
                pendingResponse = null;
                pendingRxNs = 0L;
            }
            UsbDeviceConnection current = connection;
            UsbEndpoint out = bulkOut;
            if (current == null || out == null) {
                return RawTransaction.failure("USB not connected");
            }
            int sent = current.bulkTransfer(out, frame, frame.length, USB_TIMEOUT_MS);
            if (sent != frame.length) {
                return RawTransaction.failure("USB TX incomplete " + sent + "/" + frame.length);
            }
            txCompleted = true;
            czarTxFrames.incrementAndGet();

            CzarProtocol.Response response;
            long rxNs;
            long deadline = SystemClock.elapsedRealtimeNanos() + USB_TIMEOUT_MS * 1_000_000L;
            synchronized (pendingLock) {
                while (pendingResponse == null && !pendingAborted) {
                    long remaining = deadline - SystemClock.elapsedRealtimeNanos();
                    if (remaining <= 0L) break;
                    pendingLock.wait(Math.max(1L, remaining / 1_000_000L));
                }
                if (pendingAborted) return RawTransaction.failure("USB closed while waiting", true);
                if (pendingResponse == null) {
                    timeouts.incrementAndGet();
                    return RawTransaction.failure("No matching CZAR response", true);
                }
                response = pendingResponse;
                rxNs = pendingRxNs;
                czarRxMatched.incrementAndGet();
            }

            long rttNs = rxNs - androidTxNs;
            long stm32Us = CzarProtocol.stm32ProcessingTimeUs(response);
            String transportError = CzarProtocol.validateResponse(response, sessionId, seq);
            if (transportError != null) {
                return RawTransaction.failure(transportError, response, rttNs, stm32Us);
            }
            if (response.status != CzarProtocol.STATUS_OK) {
                return RawTransaction.failure("STM32 STATUS=" + CzarProtocol.statusName(response.status)
                        + " payloadLen=" + response.payloadLength(), response, rttNs, stm32Us);
            }
            return RawTransaction.success(response, rttNs, stm32Us);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return RawTransaction.failure("Interrupted while waiting for CZAR response", txCompleted);
        } catch (Exception e) {
            return RawTransaction.failure("CZAR exception: " + e, txCompleted);
        } finally {
            synchronized (pendingLock) {
                pendingActive = false;
                pendingResponse = null;
                pendingLock.notifyAll();
            }
            transactionRunning.set(false);
        }
    }

    private TransactionOutcome executeCzar(byte[] appPayload) {
        RawTransaction raw = executeCzarRaw(appPayload);
        if (!raw.ok || raw.response == null) {
            return TransactionOutcome.failure(raw.error, raw.txCompleted);
        }

        int type = appPayload.length > 1 ? appPayload[1] & 0xFF : -1;
        try {
            if (type == RobotMotionPayloadV1.MESSAGE_IMU_BATCH) {
                if (raw.response.payloadLength() < RobotMotionPayloadV1.MESSAGE_HEADER_SIZE) {
                    return TransactionOutcome.failure("Short application response",
                            raw.response, raw.rttNs, raw.stm32ProcessingUs);
                }
                int responseType = raw.response.payload[1] & 0xFF;
                if (responseType == RobotMotionPayloadV1.MESSAGE_MOTION_RESULT) {
                    MotionResult result = RobotMotionPayloadV1.decodeMotionResult(raw.response.payload);
                    motionResultDecoded.incrementAndGet();
                    if (result.inReplyToMessageId != appMessageIdForPayload(appPayload)) {
                        return TransactionOutcome.failure("MOTION_RESULT IN_REPLY_TO_MESSAGE_ID mismatch",
                                raw.response, raw.rttNs, raw.stm32ProcessingUs);
                    }
                    return TransactionOutcome.success(raw.response, result, raw.rttNs, raw.stm32ProcessingUs);
                }
                if (responseType == RobotMotionDiagnosticV1.MESSAGE_TYPE) {
                    RobotMotionDiagnosticV1 diagnostic =
                            RobotMotionDiagnosticV1.decode(raw.response.payload);
                    RobotMotionResultV2 result = diagnostic.motionResult;
                    motionResultV2Decoded.incrementAndGet();
                    if (result.inReplyToMessageId != appMessageIdForPayload(appPayload)) {
                        return TransactionOutcome.failure(
                                "MOTION_RESULT_V2_DIAGNOSTIC IN_REPLY_TO_MESSAGE_ID mismatch",
                                raw.response, raw.rttNs, raw.stm32ProcessingUs);
                    }
                    return TransactionOutcome.successV2(raw.response, result, diagnostic,
                            raw.rttNs, raw.stm32ProcessingUs);
                }
                if (responseType == RobotMotionResultV2.MESSAGE_TYPE) {
                    RobotMotionResultV2 result = RobotMotionResultV2.decode(raw.response.payload);
                    motionResultV2Decoded.incrementAndGet();
                    if (result.inReplyToMessageId != appMessageIdForPayload(appPayload)) {
                        return TransactionOutcome.failure("MOTION_RESULT_V2 IN_REPLY_TO_MESSAGE_ID mismatch",
                                raw.response, raw.rttNs, raw.stm32ProcessingUs);
                    }
                    return TransactionOutcome.successV2(raw.response, result, null,
                            raw.rttNs, raw.stm32ProcessingUs);
                }
                return TransactionOutcome.failure("Unexpected application response type=0x"
                        + Integer.toHexString(responseType), raw.response, raw.rttNs, raw.stm32ProcessingUs);
            }
            return TransactionOutcome.failure("Unexpected response for application command",
                    raw.response, raw.rttNs, raw.stm32ProcessingUs);
        } catch (Exception e) {
            return TransactionOutcome.failure("Application decode: " + e,
                    raw.response, raw.rttNs, raw.stm32ProcessingUs);
        }
    }

    private TransactionOutcome executeConfigCommand(byte[] payload, int expectedCommand) {
        RawTransaction raw = executeCzarRaw(payload);
        if (!raw.ok || raw.response == null) {
            return TransactionOutcome.failure(raw.error, raw.txCompleted);
        }
        try {
            RobotMotionConfigV1.Response response =
                    RobotMotionConfigV1.decodeResponse(raw.response.payload);
            if (response.command != expectedCommand) {
                return TransactionOutcome.failure("CONFIG command mismatch",
                        raw.response, raw.rttNs, raw.stm32ProcessingUs);
            }
            configTransactions.incrementAndGet();
            return TransactionOutcome.successConfig(raw.response, response,
                    raw.rttNs, raw.stm32ProcessingUs);
        } catch (Exception error) {
            return TransactionOutcome.failure("CONFIG decode: " + error,
                    raw.response, raw.rttNs, raw.stm32ProcessingUs);
        }
    }

    private int appMessageIdForPayload(byte[] payload) {
        // MESSAGE_ID is the common application header's u32 at offset 8.
        if (payload == null || payload.length < RobotMotionPayloadV1.MESSAGE_HEADER_SIZE) return 0;
        return (payload[8] & 0xFF) | ((payload[9] & 0xFF) << 8)
                | ((payload[10] & 0xFF) << 16) | ((payload[11] & 0xFF) << 24);
    }

    private int sensorIdForType(int type) {
        switch (type) {
            case Sensor.TYPE_ACCELEROMETER_UNCALIBRATED: return RobotMotionPayloadV1.SENSOR_ACCELEROMETER_UNCALIBRATED;
            case Sensor.TYPE_GYROSCOPE_UNCALIBRATED: return RobotMotionPayloadV1.SENSOR_GYROSCOPE_UNCALIBRATED;
            case Sensor.TYPE_GAME_ROTATION_VECTOR: return RobotMotionPayloadV1.SENSOR_GAME_ROTATION_VECTOR;
            default: return 0;
        }
    }

    private int nextSensorSequence(int type) {
        if (type == Sensor.TYPE_ACCELEROMETER_UNCALIBRATED) return (int) sensorSequenceAccel++;
        if (type == Sensor.TYPE_GYROSCOPE_UNCALIBRATED) return (int) sensorSequenceGyro++;
        return (int) sensorSequenceGame++;
    }

    private int nextRandomId(int previous) {
        int next;
        do {
            next = random.nextInt();
        } while (next == previous);
        return next;
    }

    private int nextApplicationMessageId() {
        appMessageId = (appMessageId + 1L) & 0xFFFFFFFFL;
        if (appMessageId == 0L) appMessageId = 1L;
        return (int) appMessageId;
    }

    private String describeResult(MotionResult r) {
        String event = r.eventType == RobotMotionPayloadV1.EVENT_IMPACT ? "IMPACT"
                : r.eventType == RobotMotionPayloadV1.EVENT_LIFT_Z ? "LIFT_Z" : "NONE";
        String led = r.ledAction == RobotMotionPayloadV1.LED_SINGLE_PULSE ? "SINGLE_PULSE"
                : r.ledAction == RobotMotionPayloadV1.LED_DOUBLE_PULSE ? "DOUBLE_PULSE" : "NONE";
        return "STM32 EVENT: " + event + " | LED: " + led
                + " | valid=" + ((r.resultFlags & RobotMotionPayloadV1.RESULT_FLAG_DECISION_VALID) != 0)
                + " | LED scheduled=" + ((r.resultFlags & RobotMotionPayloadV1.RESULT_FLAG_LED_ACTION_SCHEDULED) != 0)
                + " | records used/rejected=" + r.recordsUsed + "/" + r.recordsRejected
                + " | analysis=" + r.analysisDurationUs + " us"
                + " | trigger sensor=0x" + Integer.toHexString(r.triggerSensorId)
                + " sample=" + Integer.toUnsignedString(r.triggerSampleSequence);
    }

    private void stopCapture() {
        if (!captureRunning.getAndSet(false)) return;
        reader.stop();
        txExecutor.execute(() -> {
            try {
                while (!sampleQueue.isEmpty() || transactionRunning.get()) {
                    Thread.sleep(10L);
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            SessionLogger current = logger;
            logger = null;
            if (current != null) {
                current.close();
                appendLog("SESSION LOG: " + current.getFile().getAbsolutePath());
            }
            runOnUiThread(() -> {
                startButton.setEnabled(connection != null && bulkOut != null);
                stopButton.setEnabled(false);
                setTuningControlsEnabled(false);
            });
            refreshStatus();
        });
    }

    private void refreshStatus() {
        String text = "USB: " + lastTransport
                + "\nIMU: " + (captureRunning.get() ? "CAPTURING" : "STOPPED")
                + "\nSession: " + String.format(Locale.US, "%08X", sessionId)
                + "\nBatches attempted: " + batchAttempted.get()
                + " | CZAR TX completed: " + czarTxFrames.get()
                + " | RX matched: " + czarRxMatched.get()
                + "\nMOTION_RESULT V1/V2: " + motionResultDecoded.get() + "/" + motionResultV2Decoded.get()
                + " | Config responses: " + configTransactions.get()
                + " | Adaptive V2: " + adaptiveV2Active + " config_id=" + activeConfigId
                + " | IMU records sent: " + imuRecordsSent.get()
                + " | CZAR RX frames: " + czarRxFrames.get()
                + "\nSamples: " + sensorSamples.get()
                + " | Queue drops: " + txQueueDrops.get()
                + " | Results: " + motionResultsReceived.get()
                + " | Timeouts: " + timeouts.get()
                + " | Unmatched RX: " + unmatchedResponses.get()
                + "\nRTT / STM32: see session CSV"
                + "\nLast error: " + lastError;
        runOnUiThread(() -> {
            statusView.setText(text);
            if (startButton != null) startButton.setEnabled(!captureRunning.get()
                    && connection != null && bulkOut != null);
            if (stopButton != null) stopButton.setEnabled(captureRunning.get());
            if (applyConfigButton != null) applyConfigButton.setEnabled(
                    captureRunning.get() && adaptiveV2Active);
        });
    }

    private void appendLog(String line) {
        SessionLogger current = logger;
        if (current != null) current.logText(line);
    }

    private void logConfigResponse(String action, TransactionOutcome outcome) {
        SessionLogger current = logger;
        if (current == null) return;
        if (outcome.configResponse == null) {
            current.logText("CONFIG_" + action + "_ERROR;" + outcome.error);
            return;
        }
        RobotMotionConfigV1.Response response = outcome.configResponse;
        if (!response.isOk()) {
            current.logText("CONFIG_" + action + "_REJECTED;status=" + response.status);
            return;
        }
        Config config = response.config;
        current.logText("CONFIG_" + action + "_ACK;config_id=" + config.configId
                + ";axis=" + Arrays.toString(config.axisThresholdMps2)
                + ";impact=" + config.impactThresholdMps2
                + ";tilt=" + config.tiltThresholdDeg
                + ";baseline_n=" + config.baselineWindowSamples
                + ";trigger_n=" + config.triggerSamples
                + ";rearm_n=" + config.rearmSamples
                + ";cooldown_ms=" + config.cooldownMs
                + ";rtt_ns=" + outcome.rttNs
                + ";stm32_us=" + outcome.stm32ProcessingUs);
    }

    private void closeConnection() {
        rxRunning.set(false);
        ioGeneration.incrementAndGet();
        synchronized (pendingLock) {
            pendingAborted = true;
            pendingLock.notifyAll();
        }
        if (connection != null) {
            if (dataClaimed && dataInterface != null) {
                try { connection.releaseInterface(dataInterface); } catch (Exception ignored) { }
            }
            if (controlClaimed && controlInterface != null) {
                try { connection.releaseInterface(controlInterface); } catch (Exception ignored) { }
            }
            try { connection.close(); } catch (Exception ignored) { }
        }
        connection = null;
        dataClaimed = false;
        controlClaimed = false;
        controlInterface = null;
        dataInterface = null;
        bulkIn = null;
        bulkOut = null;
        lastTransport = "USB disconnected";
        refreshStatus();
    }

    private static final class RawTransaction {
        final boolean ok;
        final String error;
        final CzarProtocol.Response response;
        final long rttNs;
        final long stm32ProcessingUs;
        final boolean txCompleted;

        private RawTransaction(boolean ok, String error, CzarProtocol.Response response,
                               long rttNs, long stm32Us, boolean txCompleted) {
            this.ok = ok; this.error = error; this.response = response;
            this.rttNs = rttNs; this.stm32ProcessingUs = stm32Us;
            this.txCompleted = txCompleted;
        }
        static RawTransaction success(CzarProtocol.Response r, long rtt, long stm32Us) {
            return new RawTransaction(true, null, r, rtt, stm32Us, true);
        }
        static RawTransaction failure(String error) {
            return new RawTransaction(false, error, null, 0L, 0L, false);
        }
        static RawTransaction failure(String error, boolean txCompleted) {
            return new RawTransaction(false, error, null, 0L, 0L, txCompleted);
        }
        static RawTransaction failure(String error, CzarProtocol.Response r, long rtt, long stm32Us) {
            return new RawTransaction(false, error, r, rtt, stm32Us, true);
        }
    }

    private static final class TransactionOutcome {
        final boolean ok;
        final String error;
        final CzarProtocol.Response response;
        final MotionResult result;
        final RobotMotionResultV2 resultV2;
        final RobotMotionDiagnosticV1 diagnostic;
        final RobotMotionConfigV1.Response configResponse;
        final long rttNs;
        final long stm32ProcessingUs;
        final boolean txCompleted;

        private TransactionOutcome(boolean ok, String error, CzarProtocol.Response response,
                                   MotionResult result, RobotMotionResultV2 resultV2,
                                   RobotMotionDiagnosticV1 diagnostic,
                                   RobotMotionConfigV1.Response configResponse,
                                   long rttNs, long stm32ProcessingUs, boolean txCompleted) {
            this.ok = ok; this.error = error; this.response = response;
            this.result = result; this.resultV2 = resultV2; this.diagnostic = diagnostic;
            this.configResponse = configResponse;
            this.rttNs = rttNs; this.stm32ProcessingUs = stm32ProcessingUs;
            this.txCompleted = txCompleted;
        }
        static TransactionOutcome success(CzarProtocol.Response r, MotionResult result,
                                          long rttNs, long stm32Us) {
            return new TransactionOutcome(true, null, r, result, null, null, null,
                    rttNs, stm32Us, true);
        }
        static TransactionOutcome successV2(CzarProtocol.Response r, RobotMotionResultV2 result,
                                            RobotMotionDiagnosticV1 diagnostic,
                                            long rttNs, long stm32Us) {
            return new TransactionOutcome(true, null, r, null, result, diagnostic, null,
                    rttNs, stm32Us, true);
        }
        static TransactionOutcome successConfig(CzarProtocol.Response r,
                                                RobotMotionConfigV1.Response result,
                                                long rttNs, long stm32Us) {
            return new TransactionOutcome(true, null, r, null, null, null, result,
                    rttNs, stm32Us, true);
        }
        static TransactionOutcome failure(String error) {
            return new TransactionOutcome(false, error, null, null, null, null, null,
                    0L, 0L, false);
        }
        static TransactionOutcome failure(String error, boolean txCompleted) {
            return new TransactionOutcome(false, error, null, null, null, null, null,
                    0L, 0L, txCompleted);
        }
        static TransactionOutcome failure(String error, CzarProtocol.Response r, long rttNs, long stm32Us) {
            return new TransactionOutcome(false, error, r, null, null, null, null,
                    rttNs, stm32Us, true);
        }
    }

    private final class SessionLogger {
        private final File file;
        private final BufferedWriter writer;

        SessionLogger(File file) throws Exception {
            this.file = file;
            File parent = file.getParentFile();
            if (parent != null && !parent.exists() && !parent.mkdirs()) {
                throw new IllegalStateException("mkdir failed");
            }
            this.writer = new BufferedWriter(new OutputStreamWriter(
                    new FileOutputStream(file, false), StandardCharsets.UTF_8));
            writer.write("kind,callback_ns,event_timestamp_ns,sensor_type,sample_sequence,raw_values,"
                    + "app_message_id,czar_sequence,czar_status,payload_len,rtt_ns,stm32_processing_us,"
                    + "event_type,event_id,trigger_sensor_id,trigger_sample_sequence,"
                    + "trigger_event_timestamp_ns,analysis_duration_us,records_received,records_used,"
                    + "records_rejected,led_action,result_flags,detail,"
                    + "queue_size_before,queue_size_after,batch_record_count,oldest_event_age_ms,"
                    + "batch_collect_duration_ns,batch_send_start_ns,batch_send_end_ns,"
                    + "batch_attempted_total,czar_tx_completed_total,czar_rx_matched_total,"
                    + "motion_result_decoded_total,imu_records_sent_total,queue_drops_total");
            writer.newLine();
        }

        synchronized void logImu(ImuSample sample, int sampleSequence) {
            write("IMU," + sample.getCallbackTimestampNs() + ","
                    + sample.getEventTimestampNs() + "," + sample.getSensorType() + ","
                    + Integer.toUnsignedString(sampleSequence) + ",\""
                    + csv(Arrays.toString(sample.getValues())) + "\",,,,,,,,,,,,,,,,,,");
        }

        synchronized void logTransaction(int messageId, int czarSequence, TransactionOutcome outcome) {
            if (outcome.response == null) {
                write("TX_ERROR,,,,,," + Integer.toUnsignedString(messageId) + ","
                        + Integer.toUnsignedString(czarSequence) + ",,,,,,,,,,,,,,,\""
                        + csv(outcome.error) + "\"");
                return;
            }
            if (outcome.result == null && outcome.resultV2 == null) {
                write("STM32_STATUS,,,,,," + Integer.toUnsignedString(messageId) + ","
                        + Integer.toUnsignedString(czarSequence) + "," + outcome.response.status + ","
                        + outcome.response.payloadLength() + "," + outcome.rttNs + ","
                        + outcome.stm32ProcessingUs + ",,,,,,,,,,,,\""
                        + csv(outcome.error) + "\"");
                return;
            }
            if (outcome.resultV2 != null) {
                RobotMotionResultV2 result = outcome.resultV2;
                String detail = "V2;axis_id=" + result.axisId + ";detector_id="
                        + result.detectorId + ";config_id=" + result.configId;
                if (outcome.diagnostic != null) {
                    detail += ";" + outcome.diagnostic.toCsvDetail();
                }
                write("MOTION_RESULT_V2,,,,,," + Integer.toUnsignedString(messageId) + ","
                        + Integer.toUnsignedString(czarSequence) + "," + CzarProtocol.STATUS_OK + ","
                        + outcome.response.payloadLength() + "," + outcome.rttNs + ","
                        + outcome.stm32ProcessingUs + "," + result.eventType + ","
                        + Integer.toUnsignedString(result.eventId) + "," + result.triggerSensorId + ","
                        + Integer.toUnsignedString(result.triggerSampleSequence) + ","
                        + Long.toUnsignedString(result.triggerEventTimestampNs) + ","
                        + Integer.toUnsignedString(result.analysisDurationUs) + ","
                        + result.recordsReceived + "," + result.recordsUsed + ","
                        + result.recordsRejected + "," + result.ledAction + ","
                        + result.resultFlags + ",\"" + csv(detail) + "\"");
            } else {
                MotionResult result = outcome.result;
                write("MOTION_RESULT,,,,,," + Integer.toUnsignedString(messageId) + ","
                        + Integer.toUnsignedString(czarSequence) + "," + CzarProtocol.STATUS_OK + ","
                        + outcome.response.payloadLength() + "," + outcome.rttNs + ","
                        + outcome.stm32ProcessingUs + "," + result.eventType + ","
                        + Integer.toUnsignedString(result.eventId) + "," + result.triggerSensorId + ","
                        + Integer.toUnsignedString(result.triggerSampleSequence) + ","
                        + Long.toUnsignedString(result.triggerEventTimestampNs) + ","
                        + Integer.toUnsignedString(result.analysisDurationUs) + ","
                        + result.recordsReceived + "," + result.recordsUsed + ","
                        + result.recordsRejected + "," + result.ledAction + ","
                        + result.resultFlags + ",\"V1;config_id=" + activeConfigId + "\"");
            }
        }

        synchronized void logText(String detail) {
            write("LOG,,,,,,,,,,,,,,,,,,,,,,,\"" + csv(detail) + "\"");
        }

        synchronized void logBatchDiagnostics(int queueSizeBefore, int queueSizeAfter,
                                               int recordCount, long oldestEventAgeMs,
                                               long collectDurationNs, long sendStartNs,
                                               long sendEndNs, long batchAttemptedTotal,
                                               long txCompletedTotal, long rxMatchedTotal,
                                               long decodedTotal, long recordsSentTotal,
                                               long queueDropsTotal) {
            StringBuilder row = new StringBuilder("BATCH_DIAG");
            for (int i = 0; i < 24; i++) row.append(',');
            row.append(queueSizeBefore).append(',').append(queueSizeAfter).append(',')
                    .append(recordCount).append(',').append(oldestEventAgeMs).append(',')
                    .append(collectDurationNs).append(',').append(sendStartNs).append(',')
                    .append(sendEndNs).append(',').append(batchAttemptedTotal).append(',')
                    .append(txCompletedTotal).append(',').append(rxMatchedTotal).append(',')
                    .append(decodedTotal).append(',').append(recordsSentTotal).append(',')
                    .append(queueDropsTotal);
            write(row.toString());
        }

        private void write(String line) {
            try {
                if (!line.startsWith("BATCH_DIAG,")) {
                    line += ",,,,,,,,,,,,,";
                }
                writer.write(line);
                writer.newLine();
            } catch (Exception error) {
                lastError = "CSV write: " + error;
            }
        }

        synchronized void close() {
            try {
                writer.flush();
                writer.close();
            } catch (Exception error) {
                lastError = "CSV close: " + error;
            }
        }

        File getFile() { return file; }

        private String csv(String value) {
            if (value == null) return "";
            return value.replace("\"", "\"\"");
        }
    }

    @Override protected void onDestroy() {
        stopCapture();
        closeConnection();
        reader.close();
        ioExecutor.shutdownNow();
        txExecutor.shutdownNow();
        logExecutor.shutdownNow();
        if (receiverRegistered) {
            try { unregisterReceiver(permissionReceiver); } catch (Exception ignored) { }
        }
        super.onDestroy();
    }
}
