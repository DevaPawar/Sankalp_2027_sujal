package org.firstinspires.ftc.teamcode.pedro.manual;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * RUN LOGGER - Foresight Manual Tuner.
 *   - CSV files in /sdcard/FIRST/foresight/  (pull with: adb pull /sdcard/FIRST/foresight)
 *       <name>_<date-time>_loop.csv     one row per loop (only while a leg / phase is recorded)
 *       <name>_<date-time>_results.csv  one row per finished leg / check
 *   - Dashboard: graph values + robot / target drawn on the field.
 *   - Battery voltage (lowest hub sensor), averaged so one loop's dip doesn't show.
 * Never stops the OpMode: a file error only turns logging off (shown in fileStatus()).
 */
public class RunLogger {

    public static final String FOLDER = "/sdcard/FIRST/foresight";

    private final HardwareMap hardwareMap;
    private BufferedWriter loop, results;
    private String error = null;
    private final String baseName;
    private double voltage = Double.NaN;
    private int unflushed = 0;

    public RunLogger(HardwareMap hardwareMap, String name, String loopHeader, String resultsHeader) {
        this.hardwareMap = hardwareMap;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        baseName = name + "_" + stamp;
        try {
            File dir = new File(FOLDER);
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("cannot create " + FOLDER);
            loop = new BufferedWriter(new FileWriter(new File(dir, baseName + "_loop.csv")));
            results = new BufferedWriter(new FileWriter(new File(dir, baseName + "_results.csv")));
            loop.write(loopHeader);
            loop.newLine();
            results.write(resultsHeader);
            results.newLine();
            results.flush();
        } catch (IOException e) {
            error = e.getMessage();
            loop = null;
            results = null;
        }
    }

    // ==================== battery ====================

    /** Lowest battery voltage seen by the hubs now (V), NaN if no sensor. */
    public double readVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 0) min = Math.min(min, v);
        }
        double now = Double.isInfinite(min) ? Double.NaN : min;
        if (Double.isNaN(voltage)) voltage = now;
        else if (!Double.isNaN(now)) voltage = 0.9 * voltage + 0.1 * now;   // smooth out short dips
        return voltage;
    }

    public double voltage() {
        return voltage;
    }

    // ==================== files ====================

    public void loopRow(Object... values) {
        write(loop, values);
        if (++unflushed >= 50) {
            flush();
            unflushed = 0;
        }
    }

    public void resultRow(Object... values) {
        write(results, values);
        flush();
    }

    private void write(BufferedWriter w, Object... values) {
        if (w == null) return;
        try {
            StringBuilder s = new StringBuilder();
            for (int i = 0; i < values.length; i++) {
                if (i > 0) s.append(',');
                Object v = values[i];
                s.append(v instanceof Double ? String.format(Locale.US, "%.4f", (Double) v) : String.valueOf(v));
            }
            w.write(s.toString());
            w.newLine();
        } catch (IOException e) {
            error = e.getMessage();
        }
    }

    public void flush() {
        try {
            if (loop != null) loop.flush();
            if (results != null) results.flush();
        } catch (IOException e) {
            error = e.getMessage();
        }
    }

    public void close() {
        flush();
        try {
            if (loop != null) loop.close();
            if (results != null) results.close();
        } catch (IOException ignored) {
        }
        loop = null;
        results = null;
    }

    /** Write a text file next to the CSVs (e.g. the config that was used): <name>_<date-time>_<suffix>.txt */
    public void writeText(String suffix, String text) {
        if (error != null) return;
        try (BufferedWriter w = new BufferedWriter(new FileWriter(new File(FOLDER, baseName + "_" + suffix + ".txt")))) {
            w.write(text);
        } catch (IOException e) {
            error = e.getMessage();
        }
    }

    public String fileStatus() {
        if (error != null) return "LOG OFF: " + error;
        return FOLDER + "/" + baseName + "_*.csv";
    }

    // ==================== dashboard ====================

    /** A packet to fill with put(...) graph values; send with send(packet, ...). */
    public TelemetryPacket packet() {
        return new TelemetryPacket();
    }

    /**
     * Draw the robot (blue), target (green) and start (grey) and send. fieldOffset = what to subtract so the
     * pose lands on the Dashboard field (centre 0,0): 0 for tests started at pose 0, 70.75 for real field poses.
     */
    public void send(TelemetryPacket p, Pose robot, Pose target, Pose start, double fieldOffset) {
        Canvas c = p.fieldOverlay();
        if (start != null) drawRobot(c, start, fieldOffset, "#9E9E9E");
        if (target != null) drawRobot(c, target, fieldOffset, "#4CAF50");
        if (robot != null) drawRobot(c, robot, fieldOffset, "#3F51B5");
        FtcDashboard.getInstance().sendTelemetryPacket(p);
    }

    private static void drawRobot(Canvas c, Pose pose, double off, String color) {
        double x = pose.x() - off, y = pose.y() - off, h = pose.heading();
        c.setStroke(color);
        c.setStrokeWidth(1);
        c.strokeCircle(x, y, 8);
        c.strokeLine(x, y, x + 8 * Math.cos(h), y + 8 * Math.sin(h));
    }
}
