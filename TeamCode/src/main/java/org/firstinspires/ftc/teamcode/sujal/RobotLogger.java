package org.firstinspires.ftc.teamcode.sujal;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * ROBOT LOGGER - one CSV file per OpMode run, on the Control Hub in /sdcard/FIRST/robotlogs.
 *
 * NO LOOP TIME: the OpMode only copies numbers / text references into a ring buffer (no file access,
 * no String.format, no new objects per loop). A writer thread of its own turns them into CSV lines,
 * writes and flushes the file. If the writer ever falls CAPACITY rows behind, a row is DROPPED and
 * counted - the loop never waits. Hardware is never read here: log only values the OpMode already has.
 *
 * FILE  /sdcard/FIRST/robotlogs/<name>_<yyyyMMdd_HHmmss>.csv
 *   # ...                comment: settings at INIT, summary at the end
 *   H,ms,<columns>       column names of the S lines
 *   S,<ms>,<values>      one sample (one loop)
 *   E,<ms>,<text>        an event: event() calls + every change of a column made with event = true
 *   ms = milliseconds since the logger was made (INIT). Empty cell = no value (NaN / null).
 * GET IT  Android Studio -> Device Explorer -> sdcard/FIRST/robotlogs (right click -> Save As),
 *         or: adb pull /sdcard/FIRST/robotlogs
 *
 * USE
 *   log = new RobotLogger("name", RobotLogger.num("loop_ms", 1), RobotLogger.flag("b1", true), ...);
 *   every loop:  log.row(); log.add(loopMs); log.add(b1); ... log.commit();   (same order as the columns)
 *   log.event("text"), log.comment("text"), log.settings(GlobalsAuto.class), log.start() at START, log.close()
 */
public class RobotLogger {

    public static final File FOLDER = new File(AppUtil.ROOT_FOLDER, "robotlogs");

    /** At most this many logs stay on the Control Hub: when a new log starts (INIT, never in the loop), the oldest
     *  ones are deleted. Safety net only - tools/get_logs.ps1 copies every log to the laptop and then leaves just
     *  the newest one on the hub. Keep >= 2 so a run you did not copy yet survives the next INIT. 0 = never delete. */
    public static int MAX_FILES_ON_HUB = 10;

    private static final int CAPACITY = 4096;      // rows the writer may be behind (~40 s at 100 Hz)
    private static final long FLUSH_MS = 500;      // file flushed this often: a crash loses at most ~0.5 s
    private static final long IDLE_SLEEP_MS = 10;  // writer sleep when there is nothing to write

    private static final byte SAMPLE = 0, EVENT = 1, COMMENT = 2, START = 3;

    // ==================== columns ====================

    /** One S column. decimals < 0 = text. event = write an E line whenever the value changes. */
    public static class Column {
        final String name;
        final int decimals;
        final boolean event;

        Column(String name, int decimals, boolean event) {
            this.name = name;
            this.decimals = decimals;
            this.event = event;
        }
    }

    public static Column num(String name, int decimals) {
        return new Column(name, decimals, false);
    }

    public static Column num(String name, int decimals, boolean event) {
        return new Column(name, decimals, event);
    }

    /** true / false, logged as 1 / 0. */
    public static Column flag(String name, boolean event) {
        return new Column(name, 0, event);
    }

    public static Column text(String name, boolean event) {
        return new Column(name, -1, event);
    }

    // ==================== ring buffer (OpMode thread writes, writer thread reads) ====================

    private final Column[] cols;
    private final byte[] type = new byte[CAPACITY + 1];        // + 1 = scratch slot for a dropped row
    private final double[] time = new double[CAPACITY + 1];
    private final double[][] nums;
    private final String[][] texts;
    private final String[] message = new String[CAPACITY + 1];

    private volatile long head = 0;   // next slot to fill   (only the OpMode thread changes it)
    private volatile long tail = 0;   // next slot to write  (only the writer thread changes it)
    private volatile boolean closing = false;

    private int slot = -1;            // the row being filled, CAPACITY = scratch (buffer full)
    private int index = 0;            // next column of that row
    private boolean closed = false;
    private final long startNanos = System.nanoTime();

    // ==================== status (telemetry) ====================

    public final String fileName;
    public volatile String error = null;
    public volatile long rows = 0;     // S lines written
    public volatile long dropped = 0;  // rows / events lost (buffer full, or an event inside row() ... commit())

    private BufferedWriter out;
    private final Thread writer;

    public RobotLogger(String name, Column... columns) {
        cols = columns;
        nums = new double[CAPACITY + 1][columns.length];
        texts = new String[CAPACITY + 1][columns.length];
        fileName = name + "_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        prev = new double[columns.length];
        prevText = new String[columns.length];
        min = new double[columns.length];
        max = new double[columns.length];
        sum = new double[columns.length];
        count = new long[columns.length];
        resetStats();

        try {
            //noinspection ResultOfMethodCallIgnored
            FOLDER.mkdirs();
            pruneOldLogs();
            out = new BufferedWriter(new FileWriter(new File(FOLDER, fileName)));
            StringBuilder h = new StringBuilder("H,ms");
            for (Column c : cols) h.append(',').append(c.name);
            out.write("# " + fileName + "  (S = sample, E = event, ms since INIT)");
            out.newLine();
            out.write(h.toString());
            out.newLine();
        } catch (IOException e) {
            error = e.getMessage();
            out = null;
        }

        writer = new Thread(this::writerLoop, "RobotLogger");
        writer.setPriority(Thread.NORM_PRIORITY - 1);   // below the OpMode thread
        writer.start();
    }

    // ==================== OpMode thread ====================

    /** Start a sample row, then add() every column in order, then commit(). */
    public void row() {
        index = 0;
        slot = claim();
    }

    public void add(double value) {
        if (slot < 0 || index >= cols.length) return;
        nums[slot][index++] = value;
    }

    public void add(boolean value) {
        add(value ? 1.0 : 0.0);
    }

    public void add(String value) {
        if (slot < 0 || index >= cols.length) return;
        texts[slot][index++] = value;
    }

    public void add(Enum<?> value) {
        add(value == null ? null : value.name());
    }

    public void commit() {
        if (slot < 0) return;
        for (; index < cols.length; index++) {   // columns not added: empty cells
            nums[slot][index] = Double.NaN;
            texts[slot][index] = null;
        }
        if (slot < CAPACITY) {
            type[slot] = SAMPLE;
            time[slot] = ms();
            head = head + 1;   // publish (volatile write after the slot is filled)
        }
        slot = -1;
    }

    /** An E line now (keep the text short; it should be a constant or made once, not every loop). */
    public void event(String text) {
        put(EVENT, text);
    }

    /** A # line. */
    public void comment(String text) {
        put(COMMENT, text);
    }

    /** START of the match: an E line, and the summary at the end counts from here. */
    public void start() {
        put(START, "START");
    }

    /** Every public static field of a settings class (GlobalsAuto, GlobalsTeleOp) as # lines. INIT only (slow). */
    public void settings(Class<?> c) {
        for (Field f : c.getFields()) {
            if (!Modifier.isStatic(f.getModifiers())) continue;
            try {
                comment(c.getSimpleName() + "." + f.getName() + " = " + f.get(null));
            } catch (IllegalAccessException ignored) {
            }
        }
    }

    /** Write what is left, the summary, and close the file (on the writer thread - this returns at once). */
    public void close() {
        if (closed) return;
        closed = true;
        closing = true;
    }

    public String status() {
        if (error != null) return "LOG OFF: " + error;
        return String.format(Locale.US, "robotlogs/%s  %d rows%s", fileName, rows, dropped > 0 ? "  DROPPED " + dropped : "");
    }

    private void put(byte kind, String text) {
        if (slot >= 0) {   // not inside row() ... commit()
            dropped++;
            return;
        }
        int s = claim();
        if (s < 0 || s == CAPACITY) return;
        type[s] = kind;
        time[s] = ms();
        message[s] = text;
        head = head + 1;
    }

    /** Next free slot, CAPACITY (scratch) when the buffer is full, -1 when closed. */
    private int claim() {
        if (closed) return -1;
        if (head - tail >= CAPACITY) {
            dropped++;
            return CAPACITY;
        }
        return (int) (head % CAPACITY);
    }

    private double ms() {
        return (System.nanoTime() - startNanos) / 1e6;
    }

    // ==================== writer thread ====================

    private final double[] prev;          // last sample (event columns)
    private final String[] prevText;
    private boolean havePrev = false;
    private final double[] min, max, sum; // summary per number column (from START)
    private final long[] count;
    private long statRows = 0, events = 0;
    private double startMs = Double.NaN, lastMs = 0;
    private final StringBuilder line = new StringBuilder(512);

    private void writerLoop() {
        long lastFlush = System.nanoTime();
        while (true) {
            if (tail == head) {
                if (closing && tail == head) break;
                if (System.nanoTime() - lastFlush >= FLUSH_MS * 1_000_000L) {
                    flush();
                    lastFlush = System.nanoTime();
                }
                try {
                    Thread.sleep(IDLE_SLEEP_MS);
                } catch (InterruptedException e) {
                    break;
                }
                continue;
            }
            int s = (int) (tail % CAPACITY);
            writeSlot(s);
            message[s] = null;
            tail = tail + 1;   // slot free again
        }
        writeSummary();
        try {
            if (out != null) out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }

    private void writeSlot(int s) {
        lastMs = time[s];
        switch (type[s]) {
            case COMMENT:
                writeLine("# " + message[s]);
                return;
            case START:
                startMs = time[s];
                resetStats();
                // fall through: also an E line
            case EVENT:
                events++;
                eventLine(time[s], clean(message[s]));
                return;
            default:
                writeSample(s);
        }
    }

    private void writeSample(int s) {
        line.setLength(0);
        line.append("S,");
        appendNum(line, time[s], 1);
        for (int i = 0; i < cols.length; i++) {
            line.append(',');
            if (cols[i].decimals < 0) {
                String t = texts[s][i];
                if (t != null) line.append(clean(t));
            } else {
                appendNum(line, nums[s][i], cols[i].decimals);
            }
        }
        writeLine(line.toString());
        rows++;

        // E lines for changed event columns
        for (int i = 0; i < cols.length; i++) {
            if (!cols[i].event) continue;
            if (cols[i].decimals < 0) {
                String now = texts[s][i];
                if (havePrev && !same(now, prevText[i])) {
                    events++;
                    eventLine(time[s], cols[i].name + " " + prevText[i] + " -> " + now);
                }
                prevText[i] = now;
            } else {
                double now = nums[s][i];
                if (havePrev && Double.compare(now, prev[i]) != 0) {
                    StringBuilder e = new StringBuilder(cols[i].name).append(' ');
                    appendNum(e, prev[i], cols[i].decimals);
                    e.append(" -> ");
                    appendNum(e, now, cols[i].decimals);
                    events++;
                    eventLine(time[s], e.toString());
                }
                prev[i] = now;
            }
        }
        havePrev = true;

        // summary numbers
        statRows++;
        for (int i = 0; i < cols.length; i++) {
            double v = nums[s][i];
            if (cols[i].decimals < 0 || Double.isNaN(v)) continue;
            min[i] = Math.min(min[i], v);
            max[i] = Math.max(max[i], v);
            sum[i] += v;
            count[i]++;
        }
    }

    private void writeSummary() {
        boolean fromStart = !Double.isNaN(startMs);
        double seconds = (lastMs - (fromStart ? startMs : 0)) / 1000.0;
        writeLine(String.format(Locale.US, "# SUMMARY (%s): %.1f s, %d samples, %d events, %d dropped",
                fromStart ? "START -> end" : "no START, whole file", seconds, statRows, events, dropped));
        writeLine("# column, min, mean, max");
        for (int i = 0; i < cols.length; i++) {
            if (cols[i].decimals < 0 || count[i] == 0) continue;
            StringBuilder b = new StringBuilder("# ").append(cols[i].name).append(", ");
            int d = Math.max(cols[i].decimals, 2);
            appendNum(b, min[i], d);
            b.append(", ");
            appendNum(b, sum[i] / count[i], d);
            b.append(", ");
            appendNum(b, max[i], d);
            writeLine(b.toString());
        }
        writeLine("# END");
    }

    private void resetStats() {
        for (int i = 0; i < min.length; i++) {
            min[i] = Double.POSITIVE_INFINITY;
            max[i] = Double.NEGATIVE_INFINITY;
            sum[i] = 0;
            count[i] = 0;
        }
        statRows = 0;
        events = 0;
    }

    private void eventLine(double ms, String text) {
        StringBuilder b = new StringBuilder("E,");
        appendNum(b, ms, 1);
        writeLine(b.append(',').append(text).toString());
    }

    private void writeLine(String text) {
        if (out == null) return;
        try {
            out.write(text);
            out.newLine();
        } catch (IOException e) {
            error = e.getMessage();
            out = null;   // stop writing, keep emptying the buffer
        }
    }

    private void flush() {
        try {
            if (out != null) out.flush();
        } catch (IOException e) {
            error = e.getMessage();
            out = null;
        }
    }

    // ==================== formatting (no String.format per value) ====================

    private static void appendNum(StringBuilder b, double v, int decimals) {
        if (Double.isNaN(v)) return;                        // empty cell
        if (Double.isInfinite(v)) {
            b.append(v > 0 ? "inf" : "-inf");
            return;
        }
        long scale = 1;
        for (int i = 0; i < decimals; i++) scale *= 10;
        long r = Math.round(Math.abs(v) * scale);
        if (v < 0 && r != 0) b.append('-');
        b.append(r / scale);
        if (decimals > 0) {
            b.append('.');
            String f = Long.toString(r % scale);
            for (int i = f.length(); i < decimals; i++) b.append('0');
            b.append(f);
        }
    }

    /** No commas inside a cell / event text. */
    private static String clean(String s) {
        return s == null ? "" : s.indexOf(',') < 0 ? s : s.replace(',', ';');
    }

    private static boolean same(String a, String b) {
        return a == null ? b == null : a.equals(b);
    }

    /** Delete the oldest .csv logs so that, with the new one, at most MAX_FILES_ON_HUB stay. Never throws. */
    private static void pruneOldLogs() {
        if (MAX_FILES_ON_HUB <= 0) return;
        try {
            File[] files = FOLDER.listFiles((dir, n) -> n.endsWith(".csv"));
            if (files == null || files.length < MAX_FILES_ON_HUB) return;
            java.util.Arrays.sort(files, (a, b) -> Long.compare(a.lastModified(), b.lastModified()));   // oldest first
            for (int k = 0; k <= files.length - MAX_FILES_ON_HUB; k++) {
                //noinspection ResultOfMethodCallIgnored
                files[k].delete();
            }
        } catch (Exception ignored) {
            // logging must never stop an OpMode
        }
    }
}
