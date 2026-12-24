package org.firstinspires.ftc.teamcode.biobuzz;

import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;
import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Hive;

/**
 * Tracks which CELL of each HIVE is currently UP.
 * Taken from the known match setup, then updated by vision (VisionRelocalizer reports which
 * pose hypothesis fit best). Requires several consistent frames before flipping, so a single bad
 * detection can't flip the state.
 */
public class HiveTracker {
    private final Cell[] upCell = new Cell[2];          // indexed by Hive.ordinal()
    private final int[] disagreeCount = new int[2];
    private final long[] lastFlipMs = new long[2];
    private final long[] lastAgreeMs = new long[2];     // when the camera last saw the state we think it's in

    private final boolean[] seen = new boolean[2];      // has the camera recognized this HIVE at all?
    private final boolean[] driverSaid = new boolean[2]; // the driver pressed X or B, and the camera hasn't seen it since

    public static final int FRAMES_TO_FLIP = 3;          // TODO tune [DONE 11-18-2026]
    public static final long SETTLE_MS = 600;            // ignore tags this long after a flip (HIVE swinging) TODO tune [DONE 11-18-2026]

    public HiveTracker(Cell redUpAtStart, Cell blueUpAtStart) {
        // Setup rule (CM 10.3.1): the CELL pointing at a FLOWER starts DOWN. Pass the other one here.
        upCell[Hive.RED.ordinal()] = redUpAtStart;
        upCell[Hive.BLUE.ordinal()] = blueUpAtStart;
    }

    public Cell upCell(Hive h) { return upCell[h.ordinal()]; }

    /** Manual override (driver button): declare which CELL of its HIVE is up. */
    public void setUp(Cell c, long nowMs) {
        int h = FieldConstants.hiveOf(c).ordinal();
        if (upCell[h] != c) lastFlipMs[h] = nowMs;   // treat as a flip: ignore that HIVE's tags while it settles
        upCell[h] = c;
        disagreeCount[h] = 0;
        driverSaid[h] = true;
    }

    public boolean isUp(Cell c) { return upCell[FieldConstants.hiveOf(c).ordinal()] == c; }

    /** True while a HIVE is probably still swinging after a flip: don't trust its tags. */
    public boolean settling(Hive h, long nowMs) { return nowMs - lastFlipMs[h.ordinal()] < SETTLE_MS; }

    /** Vision says CELL c appears to be UP (or DOWN). Flip state only after repeated agreement. */
    public void observe(Cell c, boolean looksUp, long nowMs) {
        int h = FieldConstants.hiveOf(c).ordinal();
        seen[h] = true;
        driverSaid[h] = false;
        boolean consistent = (upCell[h] == c) == looksUp;
        if (consistent) { disagreeCount[h] = 0; lastAgreeMs[h] = nowMs; return; }
        lastAgreeMs[h] = 0;   // the hive may have just tipped: older readings don't count any more
        if (++disagreeCount[h] >= FRAMES_TO_FLIP) {
            upCell[h] = looksUp ? c : partner(c);
            disagreeCount[h] = 0;
            lastFlipMs[h] = nowMs;
        }
    }

    /** How long ago (ms) the camera last confirmed which CELL is up. Huge if it hasn't, or if it just disagreed. */
    public long confirmedAgoMs(Hive h, long nowMs) { return nowMs - lastAgreeMs[h.ordinal()]; }

    /**
     * For the light: how old (seconds) is what you know about this HIVE? 0 if the driver told you with X or B, until
     * the camera sees the HIVE again. (Auto uses confirmedAgoMs() instead: it only trusts the camera.)
     */
    public double knownAgoSec(Hive h, long nowMs) {
        return driverSaid[h.ordinal()] ? 0 : confirmedAgoMs(h, nowMs) / 1000.0;
    }

    /** False if the camera hasn't recognized this HIVE even once: it may be unplugged, or not measured yet. */
    public boolean everSeen(Hive h) { return seen[h.ordinal()]; }

    public static Cell partner(Cell c) {
        switch (c) {
            case RED_FAR:  return Cell.RED_AUD;
            case RED_AUD:  return Cell.RED_FAR;
            case BLUE_FAR: return Cell.BLUE_AUD;
            default:       return Cell.BLUE_FAR;
        }
    }
}
