package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.biobuzz.FieldConstants.Cell;

/**
 * Decides when it's OK to feed the next pollen, so a shot never disturbs a hive that's tipping.
 *
 * Pollen adds weight to the UP cell until the hive tips (20 points). The manual (10.5.1) warns that launching at
 * the cell going DOWN while the hive tips can stop the tip. So this class estimates the weight in the UP cell:
 *   - far from tipping: shoot normally
 *   - one pollen away from tipping, or your partner may be shooting too: one pollen at a time, and wait for the
 *     camera to see the SAME cell still up before the next one
 *   - the camera sees a tip: stop. The robot has to move to the other side first (see AutoPath).
 *
 * The weight is only a guess (shots can miss). The camera always has the last word.
 */
public class TipGuard {
    // >>> COACH'S ESTIMATE, NOT IN THE MANUAL: CHECK ON A REAL HIVE. The manual only says the hive tips when enough
    // is launched into the UP cell. By this estimate, an empty cell tips with 8 pollen or 5 nectar, and the
    // starting cell (3 nectar in it already) tips with 3 pollen.
    public static double TIP_THRESHOLD_G = 195;
    public static double POLLEN_G = 25;
    public static double NECTAR_G = 40;
    /** The starting UP cell has 3 nectar in it (that count IS in the manual, 10.3.1). Their weight is an estimate. */
    public static double START_CELL_G = 3 * NECTAR_G;   // 120

    /**
     * From a pollen leaving the robot until a tip it causes would be visible: the flight, plus the start of the
     * swing. A camera reading taken sooner proves nothing. >>> Placeholder: measure on a real hive, use the slowest.
     */
    public static double TIP_CHECK_SEC = 1.5;
    /** A camera reading older than this doesn't count. */
    public static double FRESH_SEC = 0.3;
    /** How long your partner may be shooting preloads after START. >>> Ask your partner. */
    public static double PARTNER_SHOOTING_SEC = 10.0;

    private Cell upCell;
    private double grams;
    private double lastShotSec = Double.NEGATIVE_INFINITY;
    private boolean partnerFirst;
    private boolean mustMove = false;
    private int tips = 0;

    /** Call once at START. */
    public void start(Cell upCell, boolean partnerFirst) {
        this.upCell = upCell;
        this.partnerFirst = partnerFirst;
        grams = START_CELL_G;
    }

    /** A pollen left the robot. */
    public void pollenFired(double nowSec) {
        grams += POLLEN_G;
        lastShotSec = nowSec;
    }

    /** Call every loop with the cell the camera says is UP. If it changed, the hive tipped. */
    public void update(Cell upNow) {
        if (upNow == upCell) return;
        upCell = upNow;
        grams = 0;         // the tipped cell spilled out, and the other one was empty
        mustMove = true;   // the new UP cell is on the other side
        tips++;
    }

    /** The robot is at the shooting spot for the cell that's UP now. */
    public void movedSides() { mustMove = false; }

    /** True after a tip, until the robot is on the new side. */
    public boolean mustMove() { return mustMove; }

    /** Feed one pollen at a time? */
    public boolean oneAtATime(double nowSec) {
        boolean closeToTipping = grams >= TIP_THRESHOLD_G - POLLEN_G;
        // Until a tip is seen, nobody knows how much of your partner's pollen is in the cell.
        boolean partnerMayMatter = partnerFirst && (tips == 0 || nowSec < PARTNER_SHOOTING_SEC);
        return closeToTipping || partnerMayMatter;
    }

    /** May the next pollen be fed now? readingAgeSec = how old the last reading of "same cell still up" is. */
    public boolean mayFeed(double nowSec, double readingAgeSec) {
        if (mustMove) return false;
        if (!oneAtATime(nowSec)) return true;
        boolean fresh = readingAgeSec <= FRESH_SEC;
        boolean afterLastShot = nowSec - readingAgeSec >= lastShotSec + TIP_CHECK_SEC;
        return fresh && afterLastShot;
    }

    public String status(double nowSec) {
        return String.format("%s up, about %.0f of %.0f g%s%s", upCell, grams, TIP_THRESHOLD_G,
                oneAtATime(nowSec) ? ", one at a time" : "", mustMove ? ", TIPPED: move sides" : "");
    }
}
