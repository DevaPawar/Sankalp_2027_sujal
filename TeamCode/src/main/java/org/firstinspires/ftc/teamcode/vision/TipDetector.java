package org.firstinspires.ftc.teamcode.vision;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/*
 * HIVE TIP DETECTOR (sujal, 2026-12-29). Watches the 4 AprilTags of one hive CELL with the webcam and says when the cell
 * has TIPPED UP. Settings: GlobalsAuto TIP_CAM_*. Tune with validation/TipCamTune ("Tip Cam Tune").
 *
 * How it decides (robot + turret do NOT move while it waits, so the camera view is fixed):
 *   INIT  : every camera frame, each tag's height (camera frame, along the world vertical) goes into a short history.
 *           baseline = median of the last BASE_FRAMES frames per tag  (the cell is LOWERED at the start of the match).
 *   arm() : at START the baseline is frozen.
 *   RUN   : rise = median over the tags seen of (height now - baseline). TIPPED when rise >= TIP_CAM_RISE_IN in
 *           TIP_CAM_CONFIRM_FRAMES camera frames in a row AND for TIP_CAM_CONFIRM_S. A frame that sees the tags LOW starts
 *           the count again. A frame without the tags changes nothing. Once TIPPED it stays TIPPED.
 *   Backup: no baseline (no tags seen in INIT) -> absolute height TIP_CAM_HEIGHT_IN + height >= TIP_CAM_TIPPED_HEIGHT_IN
 *           (only if TIP_CAM_USE_HEIGHT_BACKUP). No camera / camera error -> canDetect() false: the auto uses its fixed delay.
 * Only tags with decision margin >= TIP_CAM_MIN_MARGIN, hamming <= TIP_CAM_MAX_HAMMING and a sane range count.
 * Call update() once per loop (cheap: it only reads the newest finished frame). close() when done (frees the CPU).
 */
public class TipDetector {

    private static final int TAGS = 4;            // tags per cell
    private static final int BASE_FRAMES = 30;    // INIT history per tag (~1-2 s of frames)

    private VisionPortal portal;
    private AprilTagProcessor processor;
    private final int firstTag;
    private String error = null;

    // camera controls
    private boolean controlsApplied = false;
    private boolean appliedManual;
    private int appliedExposureMs = -1, appliedGain = -1;
    private long minExposureMs = -1, maxExposureMs = -1;
    private int minGain = -1, maxGain = -1;
    private boolean lockControls = false;   // true after arm(): never touch the camera while the auto waits

    // INIT history -> baseline
    private final double[][] history = new double[TAGS][BASE_FRAMES];
    private final int[] historyCount = new int[TAGS];
    private final int[] historyNext = new int[TAGS];
    private final double[] baseline = new double[TAGS];
    private final boolean[] hasBaseline = new boolean[TAGS];
    private final double[] baseSpread = new double[TAGS];

    // after arm()
    private boolean armed = false;
    private boolean tipped = false;
    private int tipFrames = 0;
    private long firstTipNs = 0;
    private String tippedBy = "-";

    // last frame (telemetry + log)
    private int frames = 0;
    private int lastSeen = 0;
    private double lastRise = Double.NaN, lastHeight = Double.NaN, lastAbsHeight = Double.NaN;
    private double lastRange = Double.NaN, lastMargin = Double.NaN;
    private final double[] tagHeight = new double[TAGS];
    private final boolean[] tagSeen = new boolean[TAGS];
    private String otherTags = "";
    private final double[] scratch = new double[BASE_FRAMES];

    /** Opens the webcam (in the background). Never throws: on any problem canDetect() is false. */
    public TipDetector(HardwareMap hardwareMap, int firstTag, boolean liveView) {
        this.firstTag = firstTag;
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, TIP_CAM_NAME);

            // our own tag list (BIOBUZZ tags 30-45, each as a single 3.25 in tag): every detection gets a pose
            AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder().setAllowOverwrite(true);
            for (int id = 30; id <= 45; id++) lib.addTag(id, "BIOBUZZ " + id, TIP_CAM_TAG_SIZE_IN, DistanceUnit.INCH);

            AprilTagProcessor.Builder b = new AprilTagProcessor.Builder()
                    .setTagLibrary(lib.build())
                    .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setDrawTagID(true)
                    .setDrawTagOutline(true)
                    .setDrawAxes(false)
                    .setDrawCubeProjection(false)
                    .setSuppressCalibrationWarnings(true);
            if (TIP_CAM_FX > 0 && TIP_CAM_FY > 0) b.setLensIntrinsics(TIP_CAM_FX, TIP_CAM_FY, TIP_CAM_CX, TIP_CAM_CY);
            processor = b.build();
            processor.setDecimation((float) Math.max(1, TIP_CAM_DECIMATION));

            portal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(640, 480))
                    .addProcessor(processor)
                    .enableLiveView(liveView)
                    .setAutoStopLiveView(true)
                    .build();
        } catch (RuntimeException e) {
            error = "camera '" + TIP_CAM_NAME + "' not opened: " + e.getMessage();
            portal = null;
        }
    }

    // ==================== every loop ====================

    /** Reads the newest camera frame (if there is a new one) and updates baseline / tipped. */
    public void update() {
        if (portal == null) return;
        try {
            if (!lockControls && portal.getCameraState() == VisionPortal.CameraState.STREAMING) applyControls();
            ArrayList<AprilTagDetection> fresh = processor.getFreshDetections();
            if (fresh == null) return;                 // no new frame since the last call
            readFrame(fresh);
        } catch (RuntimeException e) {
            error = "camera: " + e;
        }
    }

    private void readFrame(ArrayList<AprilTagDetection> fresh) {
        frames++;
        Arrays.fill(tagSeen, false);
        lastSeen = 0;
        lastMargin = Double.NaN;
        lastRange = Double.NaN;
        StringBuilder others = new StringBuilder();

        for (AprilTagDetection d : fresh) {
            if (!(d instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection t = (AprilTagSingleDetection) d;
            AprilTagPoseFtc pose = t.ftcPose;
            int k = t.id - firstTag;
            if (k < 0 || k >= TAGS) {                  // another cell's tag: only shown (helps aiming / checking IDs)
                others.append(t.id).append(' ');
                continue;
            }
            if (pose == null || t.hamming > TIP_CAM_MAX_HAMMING || t.decisionMargin < TIP_CAM_MIN_MARGIN) continue;
            if (pose.range < TIP_CAM_MIN_RANGE_IN || pose.range > TIP_CAM_MAX_RANGE_IN) continue;
            tagSeen[k] = true;
            tagHeight[k] = heightAboveCamera(pose);
            lastSeen++;
            lastMargin = Double.isNaN(lastMargin) ? t.decisionMargin : Math.min(lastMargin, t.decisionMargin);
            lastRange = pose.range;
        }
        otherTags = others.toString().trim();

        // this frame: median height + absolute height of the tags seen
        lastHeight = medianOfSeen(tagHeight);
        lastAbsHeight = Double.isNaN(lastHeight) ? Double.NaN : TIP_CAM_HEIGHT_IN + lastHeight;

        if (!armed) {
            for (int k = 0; k < TAGS; k++) {
                if (!tagSeen[k]) continue;
                history[k][historyNext[k]] = tagHeight[k];
                historyNext[k] = (historyNext[k] + 1) % BASE_FRAMES;
                if (historyCount[k] < BASE_FRAMES) historyCount[k]++;
                if (historyCount[k] >= Math.min(TIP_CAM_BASE_MIN_FRAMES, BASE_FRAMES)) {
                    baseline[k] = median(history[k], historyCount[k]);
                    baseSpread[k] = spread(history[k], historyCount[k]);
                    hasBaseline[k] = true;
                }
            }
            lastRise = computeRise();     // ~0 during INIT (baseline follows the picture), shown for checking
            return;
        }

        if (tipped || lastSeen == 0) {               // latched, or no tags this frame -> nothing changes
            lastRise = lastSeen == 0 ? Double.NaN : computeRise();
            return;
        }

        boolean high;
        String by;
        lastRise = computeRise();
        if (!Double.isNaN(lastRise)) {
            high = lastRise >= TIP_CAM_RISE_IN;
            by = String.format(Locale.US, "rise %.1f in (>= %.1f) over the INIT baseline, %d tag(s)", lastRise, TIP_CAM_RISE_IN, lastSeen);
        } else if (TIP_CAM_USE_HEIGHT_BACKUP) {
            high = lastAbsHeight >= TIP_CAM_TIPPED_HEIGHT_IN;
            by = String.format(Locale.US, "BACKUP height %.1f in (>= %.1f), no INIT baseline, %d tag(s)",
                    lastAbsHeight, TIP_CAM_TIPPED_HEIGHT_IN, lastSeen);
        } else {
            return;
        }

        if (!high) {
            tipFrames = 0;
            return;
        }
        long now = System.nanoTime();
        if (tipFrames == 0) firstTipNs = now;
        tipFrames++;
        if (tipFrames >= TIP_CAM_CONFIRM_FRAMES && (now - firstTipNs) / 1e9 >= TIP_CAM_CONFIRM_S) {
            tipped = true;
            tippedBy = by + String.format(Locale.US, ", %d frames / %.2f s", tipFrames, (now - firstTipNs) / 1e9);
        }
    }

    /** Tag height relative to the lens, along the world vertical (in). ftcPose: x right, y forward, z up. */
    private static double heightAboveCamera(AprilTagPoseFtc p) {
        double up = TIP_CAM_UPSIDE_DOWN ? -p.z : p.z;
        double pitch = Math.toRadians(TIP_CAM_PITCH_DEG);
        return p.y * Math.sin(pitch) + up * Math.cos(pitch);
    }

    /** Median over the tags seen this frame of (height - baseline); a tag without its own baseline uses the average one. */
    private double computeRise() {
        double avgBase = 0;
        int nb = 0;
        for (int k = 0; k < TAGS; k++) if (hasBaseline[k]) { avgBase += baseline[k]; nb++; }
        if (nb == 0) return Double.NaN;
        avgBase /= nb;
        int n = 0;
        for (int k = 0; k < TAGS; k++) {
            if (!tagSeen[k]) continue;
            scratch[n++] = tagHeight[k] - (hasBaseline[k] ? baseline[k] : avgBase);
        }
        return n == 0 ? Double.NaN : median(scratch, n);
    }

    private double medianOfSeen(double[] v) {
        int n = 0;
        for (int k = 0; k < TAGS; k++) if (tagSeen[k]) scratch[n++] = v[k];
        return n == 0 ? Double.NaN : median(scratch, n);
    }

    private static double median(double[] v, int n) {
        double[] c = Arrays.copyOf(v, n);
        Arrays.sort(c);
        return n % 2 == 1 ? c[n / 2] : (c[n / 2 - 1] + c[n / 2]) / 2;
    }

    private static double spread(double[] v, int n) {
        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        for (int i = 0; i < n; i++) { lo = Math.min(lo, v[i]); hi = Math.max(hi, v[i]); }
        return hi - lo;
    }

    // ==================== camera exposure / gain ====================

    /** Sets exposure + gain once the camera streams, and again if the TIP_CAM_* values change (Dashboard / Tip Cam Tune). */
    private void applyControls() {
        if (controlsApplied && appliedManual == TIP_CAM_MANUAL_EXPOSURE
                && appliedExposureMs == TIP_CAM_EXPOSURE_MS && appliedGain == TIP_CAM_GAIN) return;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exposure != null) {
            minExposureMs = exposure.getMinExposure(TimeUnit.MILLISECONDS);
            maxExposureMs = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
            if (TIP_CAM_MANUAL_EXPOSURE) {
                if (exposure.getMode() != ExposureControl.Mode.Manual) exposure.setMode(ExposureControl.Mode.Manual);
                long ms = Math.max(minExposureMs, Math.min(maxExposureMs, TIP_CAM_EXPOSURE_MS));
                exposure.setExposure(ms, TimeUnit.MILLISECONDS);
            } else if (exposure.isModeSupported(ExposureControl.Mode.AperturePriority)) {
                exposure.setMode(ExposureControl.Mode.AperturePriority);   // = "auto exposure" on UVC webcams
            } else {
                exposure.setMode(ExposureControl.Mode.Auto);
            }
        }
        if (gain != null) {
            minGain = gain.getMinGain();
            maxGain = gain.getMaxGain();
            if (TIP_CAM_MANUAL_EXPOSURE) gain.setGain(Math.max(minGain, Math.min(maxGain, TIP_CAM_GAIN)));
        }
        controlsApplied = true;
        appliedManual = TIP_CAM_MANUAL_EXPOSURE;
        appliedExposureMs = TIP_CAM_EXPOSURE_MS;
        appliedGain = TIP_CAM_GAIN;
    }

    // ==================== control ====================

    /** START: freeze the baseline, start watching for the tip. Camera settings are not touched any more. */
    public void arm() {
        armed = true;
        lockControls = true;
        tipped = false;
        tipFrames = 0;
    }

    /** Tip Cam Tune: forget the baseline and learn it again (as in INIT). */
    public void relearn() {
        armed = false;
        lockControls = false;
        tipped = false;
        tipFrames = 0;
        tippedBy = "-";
        Arrays.fill(historyCount, 0);
        Arrays.fill(historyNext, 0);
        Arrays.fill(hasBaseline, false);
    }

    /** Stops the camera on its own thread (closing can take ~0.1-0.5 s, the loop must not wait for it). */
    public void close() {
        final VisionPortal p = portal;
        portal = null;
        if (p == null) return;
        new Thread(() -> {
            try {
                p.close();
            } catch (RuntimeException ignored) {
            }
        }, "tip-cam-close").start();
    }

    // ==================== state ====================

    public boolean isTipped() { return tipped; }

    public String tippedBy() { return tippedBy; }

    public boolean isStreaming() {
        try {
            return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** True = the camera works and it has a way to decide (a baseline, or the height backup). */
    public boolean canDetect() {
        return error == null && isStreaming() && (baselineTags() > 0 || TIP_CAM_USE_HEIGHT_BACKUP);
    }

    public int baselineTags() {
        int n = 0;
        for (boolean b : hasBaseline) if (b) n++;
        return n;
    }

    /** Short state word for telemetry / the log. */
    public String state() {
        if (error != null) return "ERROR";
        if (portal == null) return "CLOSED";
        if (!isStreaming()) return "OPENING";
        if (tipped) return "TIPPED";
        if (armed) return "WATCHING";
        return baselineTags() > 0 ? "BASELINE_OK" : "NO_BASELINE";
    }

    public String error() { return error; }

    public int seen() { return lastSeen; }

    public double rise() { return lastRise; }

    public double height() { return lastHeight; }

    public double absHeight() { return lastAbsHeight; }

    public double margin() { return lastMargin; }

    public double range() { return lastRange; }

    public int frames() { return frames; }

    public int tipFrames() { return tipFrames; }

    public String otherTags() { return otherTags; }

    public float fps() {
        try {
            return portal == null ? 0 : portal.getFps();
        } catch (RuntimeException e) {
            return 0;
        }
    }

    /** "30: base 4.2 (+-0.3)  31: ..." for telemetry / the log. */
    public String baselineText() {
        StringBuilder s = new StringBuilder();
        for (int k = 0; k < TAGS; k++) {
            s.append(firstTag + k).append(": ");
            if (hasBaseline[k]) s.append(String.format(Locale.US, "%.1f (spread %.1f)", baseline[k], baseSpread[k]));
            else s.append("-");
            if (k < TAGS - 1) s.append("   ");
        }
        return s.toString();
    }

    /** "30 31 33" = target tags in the last frame. */
    public String seenText() {
        StringBuilder s = new StringBuilder();
        for (int k = 0; k < TAGS; k++) if (tagSeen[k]) s.append(firstTag + k).append(' ');
        return s.length() == 0 ? "none" : s.toString().trim();
    }

    public String controlsText() {
        if (!controlsApplied) return "not set yet (camera not streaming)";
        return String.format(Locale.US, "%s, exposure %d ms (range %d-%d), gain %d (range %d-%d)",
                appliedManual ? "MANUAL" : "AUTO", appliedExposureMs, minExposureMs, maxExposureMs, appliedGain, minGain, maxGain);
    }
}
