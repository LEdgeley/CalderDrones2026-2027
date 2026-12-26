package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/**
 * The questions to ask our partner before a match, answered on gamepad 1 during INIT: D-pad up and down pick a
 * question, left and right change the answer, and triangle clears them all. The answers go into PartnerPlan.
 */
class PartnerMenu {
    private static final double MIN_TIP_BY = 5, MAX_TIP_BY = 18, TIP_BY_STEP = 1;
    private static final double MIN_PARKS_AT = 0, MAX_PARKS_AT = 30, PARKS_AT_STEP = 5;

    enum Question { START, MOVES, SHOOTS_FIRST, TIP_BY, FLOWERS, SPILL, PARK, PARKS_AT, OUR_START }

    private Question selected = Question.START;

    /** Call every loop of INIT. */
    void update(Gamepad gamepad) {
        if (gamepad.dpadUpWasPressed()) select(-1);
        if (gamepad.dpadDownWasPressed()) select(1);
        if (gamepad.dpadLeftWasPressed()) change(-1);
        if (gamepad.dpadRightWasPressed()) change(1);
        if (gamepad.triangleWasPressed()) PartnerPlan.clear();
        if (!questions().contains(selected)) selected = Question.START;
    }

    /** The questions to ask: some only matter after certain answers. */
    static List<Question> questions() {
        List<Question> all = new ArrayList<>();
        for (Question q : Question.values()) {
            boolean aboutTheirAuto = q != Question.START && q != Question.MOVES && q != Question.OUR_START;
            if (aboutTheirAuto && !PartnerPlan.partnerMoves) continue;
            if (q == Question.TIP_BY && !PartnerPlan.partnerShootsFirst) continue;
            if (q == Question.PARKS_AT && PartnerPlan.partnerPark == PartnerPlan.Park.NO) continue;
            all.add(q);
        }
        return all;
    }

    void select(int by) {
        List<Question> all = questions();
        selected = all.get(Math.floorMod(all.indexOf(selected) + by, all.size()));
    }

    Question selected() {
        return selected;
    }

    void change(int by) {
        switch (selected) {
            case START:
                PartnerPlan.partnerStart = next(PartnerPlan.Start.values(), PartnerPlan.partnerStart, by);
                break;
            case MOVES:
                PartnerPlan.partnerMoves = !PartnerPlan.partnerMoves;
                break;
            case SHOOTS_FIRST:
                PartnerPlan.partnerShootsFirst = !PartnerPlan.partnerShootsFirst;
                break;
            case TIP_BY:
                PartnerPlan.tipBySeconds = clamp(PartnerPlan.tipBySeconds + by * TIP_BY_STEP, MIN_TIP_BY, MAX_TIP_BY);
                break;
            case FLOWERS:
                PartnerPlan.partnerFlowers = next(PartnerPlan.Flowers.values(), PartnerPlan.partnerFlowers, by);
                break;
            case SPILL:
                PartnerPlan.partnerTakesSpill = !PartnerPlan.partnerTakesSpill;
                break;
            case PARK:
                PartnerPlan.partnerPark = next(PartnerPlan.Park.values(), PartnerPlan.partnerPark, by);
                break;
            case PARKS_AT:
                PartnerPlan.partnerParksAt = clamp(PartnerPlan.partnerParksAt + by * PARKS_AT_STEP, MIN_PARKS_AT, MAX_PARKS_AT);
                break;
            case OUR_START:
                PartnerPlan.ourStart = next(PartnerPlan.Start.values(), PartnerPlan.ourStart, by);
                break;
        }
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("ASK OUR PARTNER (D-pad to answer, triangle to clear)");
        for (Question q : questions()) {
            telemetry.addData((q == selected ? "> " : "   ") + text(q), answer(q));
        }
        PartnerPlan.Start start = PartnerPlan.start();
        telemetry.addLine();
        telemetry.addData("PLACE OUR ROBOT", "%s, %s", start.label, start.facing);
        if (PartnerPlan.startsClash()) telemetry.addLine("WARNING: that's where our partner starts");
        telemetry.addData("Our plan", describe());
    }

    static String text(Question q) {
        switch (q) {
            case START: return "Where do they start?";
            case MOVES: return "Do they have an auto that moves?";
            case SHOOTS_FIRST: return "Do they shoot into the raised CELL straight away?";
            case TIP_BY: return "How long to give them to tip it?";
            case FLOWERS: return "Which FLOWERS do they collect from?";
            case SPILL: return "Do they collect what spills from the tip?";
            case PARK: return "Which end of the LOADING ZONE do they park in?";
            case PARKS_AT: return "When do they get there?";
            default: return "Where do we start?";
        }
    }

    static String answer(Question q) {
        switch (q) {
            case START: return PartnerPlan.partnerStart == PartnerPlan.Start.NONE ? "None of our places" : PartnerPlan.partnerStart.label;
            case MOVES: return yesNo(PartnerPlan.partnerMoves);
            case SHOOTS_FIRST: return yesNo(PartnerPlan.partnerShootsFirst);
            case TIP_BY: return String.format("until %.0f s", PartnerPlan.tipBySeconds);
            case FLOWERS: return PartnerPlan.partnerFlowers.label;
            case SPILL: return yesNo(PartnerPlan.partnerTakesSpill);
            case PARK: return PartnerPlan.partnerPark == PartnerPlan.Park.NO ? "They don't" : PartnerPlan.partnerPark.label;
            case PARKS_AT: return String.format("%.0f s", PartnerPlan.partnerParksAt);
            default: return PartnerPlan.ourStart == PartnerPlan.Start.NONE ? "Clear of them" : PartnerPlan.ourStart.label;
        }
    }

    /** The plan in a sentence, for the drivers to check. */
    static String describe() {
        String first = PartnerPlan.shootsFirst()
                ? String.format("wait at the scoring CELL for their tip, or tip it ourselves after %.0f s", PartnerPlan.tipBySeconds)
                : "tip the HIVE ourselves";
        String flowers = !PartnerPlan.redFlowerIsOurs() && !PartnerPlan.scoringFlowerIsOurs() ? "leave both FLOWERS"
                : PartnerPlan.redFlowerIsOurs() && PartnerPlan.scoringFlowerIsOurs() ? "use both FLOWERS"
                : PartnerPlan.redFlowerIsOurs() ? "use the red wall's FLOWER" : "use the scoring wall's FLOWER";
        return first + ", " + flowers + ", park at the " + (PartnerPlan.parkAtAudienceEnd() ? "audience" : "scoring") + " end";
    }

    private static String yesNo(boolean yes) {
        return yes ? "Yes" : "No";
    }

    private static <T> T next(T[] values, T now, int by) {
        for (int i = 0; i < values.length; i++) {
            if (values[i] == now) return values[Math.floorMod(i + by, values.length)];
        }
        return values[0];
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
