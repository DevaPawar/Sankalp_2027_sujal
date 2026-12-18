package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.hardware.GlobalsAuto.*;

import android.util.Size;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/*
 * HIVE CAM - is our target CELL tipped UP?  (USB webcam "Webcam 1" on the turret, NOT used for aiming)
 *
 * BIOBUZZ manual 9.6 / 9.9: each HIVE is a seesaw with 2 CELLS. One CELL is raised (opening up, scoring),
 * the other lowered (bottom ~25.5 in above the tiles). Enough scoring in the raised CELL tips the HIVE.
 * On the BOTTOM face of every CELL: 4 AprilTags (36h11, 3.25 in):
 *     red  30-33 "RED SCORING"   (our RED DOWN CELL)    red  34-37 "RED AUDIENCE"  (RED UP CELL)
 *     blue 38-41 "BLUE AUDIENCE" (our BLUE DOWN CELL)   blue 42-45 "BLUE SCORING"  (BLUE UP CELL)
 *
 * Camera setup as Matrix_2026 (IvyAprilTagSideTest, 2026-12-04):
 *   - the SDK's own BIOBUZZ tag database (default AprilTagProcessor.Builder, NO custom library):
 *     the 4 tags of a CELL come back as ONE AprilTagClusterDetection (metadata.name e.g. "RED SCORING")
 *   - decimation CAM_DECIMATION (1 = far / small tags), manual exposure CAM_EXPOSURE_MS + gain CAM_GAIN
 *     (set once the camera is streaming; auto exposure gives blurry, washed-out tags)
 *
 * Every loop (periodic): for the target CELL (cluster, or a single target tag), its height above the tiles:
 *     height = CAM_HEIGHT_IN + y * sin(CAM_PITCH_DEG) + z * cos(CAM_PITCH_DEG)
 *     (y = forward, z = up from the camera, inches - the turret's rotation does not matter)
 *     CAM_UPSIDE_DOWN: the camera's own "up" points at the floor -> up (z) and right (x) change sign.
 *   target seen AND height >= CAM_TIP_HEIGHT_IN for CAM_TIP_CONFIRM_S  ->  tipped() = true
 * Numbers: GlobalsAuto CAM_*.  Test + measure: validation/HiveCamTest.
 */
public class HiveCamSubsystem extends SubsystemBase {

    public static final String WEBCAM_NAME = "Webcam 1";
    public static final int[] RED_DOWN_TAGS = {30, 31, 32, 33};
    public static final int[] RED_UP_TAGS = {34, 35, 36, 37};
    public static final int[] BLUE_DOWN_TAGS = {38, 39, 40, 41};
    public static final int[] BLUE_UP_TAGS = {42, 43, 44, 45};

    private final VisionPortal portal;
    private final AprilTagProcessor tags;
    private int[] targetIds;

    // camera controls (applied in periodic once streaming)
    private int appliedDecimation = -1, appliedExposure = -1, appliedGain = -1;
    private Boolean appliedManual = null;
    public int minExposure = 1, maxExposure = 100, minGain = 0, maxGain = 255;
    private boolean rangesRead = false;

    // results, updated every loop (telemetry)
    public boolean targetSeen = false;           // the target CELL is in the picture now
    public double targetHeight = Double.NaN;     // its centre above the tiles (in), NaN = not seen
    public double targetRange = Double.NaN;      // camera -> it (in)
    public String targetLabel = "";
    public boolean tippedNow = false;            // this frame says tipped (before CAM_TIP_CONFIRM_S)
    private boolean tipped = false;              // confirmed
    private final ElapsedTime tipTimer = new ElapsedTime();
    private boolean tipTiming = false;
    public List<AprilTagDetection> lastDetections = new ArrayList<>();

    /** targetIds = the CELL to watch, e.g. HiveCamSubsystem.RED_DOWN_TAGS. */
    public HiveCamSubsystem(HardwareMap hardwareMap, int[] targetIds) {
        this.targetIds = targetIds;

        // default builder = SDK BIOBUZZ database (hive clusters), poses in inches / degrees
        AprilTagProcessor.Builder b = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true);
        if (CAM_FX > 0 && CAM_FY > 0) b.setLensIntrinsics(CAM_FX, CAM_FY, CAM_CX, CAM_CY);
        tags = b.build();
        tags.setDecimation(Math.max(1, CAM_DECIMATION));
        appliedDecimation = Math.max(1, CAM_DECIMATION);

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(tags)
                .enableLiveView(true)   // Driver Hub: INIT -> 3-dot menu -> Camera Stream
                .build();
    }

    /** Watch another CELL (Hive Cam Test: red / blue). */
    public void setTarget(int[] ids) {
        targetIds = ids;
    }

    @Override
    public void periodic() {
        applyCameraSettings();
        lastDetections = tags.getDetections();

        targetSeen = false;
        targetHeight = Double.NaN;
        targetRange = Double.NaN;
        targetLabel = "";
        for (AprilTagDetection d : lastDetections) {
            if (!isTarget(d) || d.ftcPose == null) continue;
            double h = heightOf(d);
            if (!targetSeen || h > targetHeight) {
                targetHeight = h;
                targetRange = d.ftcPose.range;
                targetLabel = labelOf(d);
            }
            targetSeen = true;
        }

        tippedNow = targetSeen && targetHeight >= CAM_TIP_HEIGHT_IN;
        if (tippedNow) {
            if (!tipTiming) {
                tipTiming = true;
                tipTimer.reset();
            }
            if (tipTimer.seconds() >= CAM_TIP_CONFIRM_S) tipped = true;
        } else {
            tipTiming = false;
            tipped = false;   // live result: drops again if the tags go low / out of view
        }
    }

    /** Decimation any time; exposure / gain only while the camera streams (SDK rule). Dashboard changes work live. */
    private void applyCameraSettings() {
        int dec = Math.max(1, CAM_DECIMATION);
        if (dec != appliedDecimation) {
            tags.setDecimation(dec);
            appliedDecimation = dec;
        }
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        ExposureControl exp = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exp == null) return;
        if (!rangesRead) {
            try {
                minExposure = (int) exp.getMinExposure(TimeUnit.MILLISECONDS) + 1;
                maxExposure = (int) exp.getMaxExposure(TimeUnit.MILLISECONDS);
                if (gain != null) {
                    minGain = gain.getMinGain();
                    maxGain = gain.getMaxGain();
                }
            } catch (Exception ignored) {
            }
            rangesRead = true;
        }
        boolean manual = CAM_EXPOSURE_MANUAL;
        if (appliedManual == null || manual != appliedManual) {
            exp.setMode(manual ? ExposureControl.Mode.Manual : ExposureControl.Mode.Auto);
            appliedManual = manual;
            appliedExposure = -1;
            appliedGain = -1;
        }
        if (!manual) return;
        int e = Range.clip(CAM_EXPOSURE_MS, minExposure, maxExposure);
        if (e != appliedExposure) {
            exp.setExposure(e, TimeUnit.MILLISECONDS);
            appliedExposure = e;
        }
        int g = Range.clip(CAM_GAIN, minGain, maxGain);
        if (gain != null && g != appliedGain) {
            gain.setGain(g);
            appliedGain = g;
        }
    }

    /** Confirmed: our target CELL is raised (tipped up). */
    public boolean tipped() {
        return tipped;
    }

    public boolean isStreaming() {
        return portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    /** Is this detection our target CELL? Cluster: by its SDK name. Single tag: by its ID. */
    public boolean isTarget(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            String name = ((AprilTagClusterDetection) d).metadata.name;
            return name != null && name.toUpperCase(Locale.US).equals(clusterNameOf(targetIds));
        }
        int id = idOf(d);
        for (int t : targetIds) if (t == id) return true;
        return false;
    }

    /** SDK BIOBUZZ cluster name of a CELL's tag set. */
    public static String clusterNameOf(int[] ids) {
        switch (ids[0]) {
            case 30: return "RED SCORING";
            case 34: return "RED AUDIENCE";
            case 38: return "BLUE AUDIENCE";
            case 42: return "BLUE SCORING";
            default: return "?";
        }
    }

    /** Telemetry name: "RED SCORING (75%)" for a cluster, "tag 31" for a single tag. */
    public static String labelOf(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            return String.format(Locale.US, "%s (%d%%)", c.metadata.name, c.percentClusterFound);
        }
        return "tag " + idOf(d);
    }

    /** Tag ID of a single-tag detection, -1 for anything else (clusters). */
    public static int idOf(AprilTagDetection d) {
        return d instanceof AprilTagSingleDetection ? ((AprilTagSingleDetection) d).id : -1;
    }

    /** Centre height above the tiles (in), from the camera height + tilt. */
    public static double heightOf(AprilTagDetection d) {
        double p = Math.toRadians(CAM_PITCH_DEG);
        return CAM_HEIGHT_IN + fwdOf(d) * Math.sin(p) + upOf(d) * Math.cos(p);
    }

    // ---- camera-relative position, corrected for an upside-down camera (inches / degrees) ----
    private static double flip() {
        return CAM_UPSIDE_DOWN ? -1 : 1;
    }

    public static double fwdOf(AprilTagDetection d) {
        return d.ftcPose.y;
    }

    public static double upOf(AprilTagDetection d) {
        return d.ftcPose.z * flip();
    }

    public static double rightOf(AprilTagDetection d) {
        return d.ftcPose.x * flip();
    }

    public static double elevationOf(AprilTagDetection d) {
        return d.ftcPose.elevation * flip();
    }

    public String statusText() {
        if (!targetSeen) return clusterNameOf(targetIds) + " NOT seen" + (tipped ? "" : "  -> waiting");
        return String.format(Locale.US, "%s  height %.1f in (tip >= %.1f)  range %.1f in  -> %s",
                targetLabel, targetHeight, CAM_TIP_HEIGHT_IN, targetRange,
                tipped ? "TIPPED UP" : tippedNow ? "tipped? (confirming)" : "lowered / not tipped");
    }

    /** Stop the camera (end of the OpMode). */
    public void close() {
        portal.close();
    }
}
