package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/**
 * What our alliance partner says their auto does, and what Improved Auto does about it. Partners change every
 * match, so the drivers ask them before it and put the answers in during INIT (PartnerMenu).
 *
 * The answers only choose the plan. During the match the camera decides: a partner who said they'd tip the HIVE and
 * hasn't by tipBySeconds has it done for them.
 *
 * With nothing answered, it's as if we were alone. The answers are kept if the auto is INITed again, and cleared once
 * it has run, so the last partner's aren't used for the next one.
 */
@Configurable
public final class PartnerPlan {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    /** Places to start: touching the wall, on red's side, clear of the LOADING ZONE and the FLOWERS (G304). */
    public enum Start {
        /** For the partner: none of these places, or no partner. For us: choose one the partner isn't in. */
        NONE("", "", null),
        /** Improved Auto's usual start, facing the wall. */
        RED_WALL_AUDIENCE_END("Red wall, audience end", "front to the wall", poseFactory.of(8.3, 23, 180)),
        /** Between the red wall's FLOWER and the LOADING ZONE. */
        RED_WALL_MIDDLE("Red wall, middle", "back to the wall", poseFactory.of(10.4, 72, 0)),
        AUDIENCE_WALL("Audience wall", "back to the wall", poseFactory.of(50, 10.4, 90)),
        /** Between the LOADING ZONE's corner and the scoring wall's FLOWER. */
        SCORING_WALL("Scoring wall", "back to the wall", poseFactory.of(24, 133.6, 270));

        public final String label;
        public final String facing;
        final Pose pose;

        Start(String label, String facing, Pose pose) {
            this.label = label;
            this.facing = facing;
            this.pose = pose;
        }
    }

    public enum Flowers {
        NONE("None"), RED_WALL("Red wall's"), SCORING_WALL("Scoring wall's"), BOTH("Both");

        public final String label;

        Flowers(String label) {
            this.label = label;
        }
    }

    /** Which end of the LOADING ZONE. */
    public enum Park {
        NO("No"), AUDIENCE_END("Audience end"), SCORING_END("Scoring end");

        public final String label;

        Park(String label) {
            this.label = label;
        }
    }

    // ---------------- The answers ----------------

    public static Start partnerStart = Start.NONE;
    /** Whether they do anything. If not, their robot stays where it starts, and it's in the way there. */
    public static boolean partnerMoves = true;
    /** Whether they shoot their preloads into the raised CELL straight away. */
    public static boolean partnerShootsFirst = false;
    /**
     * If so, how long into the match to give them. A tip the camera can see under way by then is waited for, so this
     * only has to be when it starts to go: about 4 s for a quick partner. Each second more is one less to do it for them.
     */
    public static double tipBySeconds = 7;
    /** Which FLOWERS they collect from. */
    public static Flowers partnerFlowers = Flowers.NONE;
    /** Whether they collect the balls that spill when the raised CELL tips. */
    public static boolean partnerTakesSpill = false;
    public static Park partnerPark = Park.NO;
    /** When they get to the LOADING ZONE (seconds into the match). */
    public static double partnerParksAt = 25;
    public static Start ourStart = Start.NONE;

    /** How long before they arrive to be out of their end of the LOADING ZONE. */
    public static double parkMarginSeconds = 3.0;

    private PartnerPlan() {
    }

    /** Back to playing as if alone. */
    public static void clear() {
        partnerStart = Start.NONE;
        partnerMoves = true;
        partnerShootsFirst = false;
        tipBySeconds = 7;
        partnerFlowers = Flowers.NONE;
        partnerTakesSpill = false;
        partnerPark = Park.NO;
        partnerParksAt = 25;
        ourStart = Start.NONE;
    }

    // ---------------- What we do about them ----------------

    static boolean shootsFirst() {
        return partnerMoves && partnerShootsFirst;
    }

    static boolean takesSpill() {
        return partnerMoves && partnerTakesSpill;
    }

    /** Whether their robot will be standing in this place all match. */
    static boolean isBlocked(Start place) {
        return !partnerMoves && partnerStart == place;
    }

    private static Park park() {
        return partnerMoves ? partnerPark : Park.NO;
    }

    private static Flowers flowers() {
        return partnerMoves ? partnerFlowers : Flowers.NONE;
    }

    /**
     * Where we start: near the CELL we'll shoot at first, unless the partner's there. That's the raised, audience
     * CELL, or the scoring one when the partner's tipping the HIVE.
     */
    static Start start() {
        if (ourStart != Start.NONE) return ourStart;
        Start[] choices = shootsFirst()
                ? new Start[] {Start.SCORING_WALL, Start.RED_WALL_MIDDLE}
                : new Start[] {Start.RED_WALL_AUDIENCE_END, Start.AUDIENCE_WALL};
        return choices[0] != partnerStart ? choices[0] : choices[1];
    }

    static boolean startsClash() {
        return start() == partnerStart;
    }

    static boolean redFlowerIsOurs() {
        return flowers() == Flowers.NONE || flowers() == Flowers.SCORING_WALL;
    }

    static boolean scoringFlowerIsOurs() {
        return flowers() == Flowers.NONE || flowers() == Flowers.RED_WALL;
    }

    /** Whether the scoring end of the LOADING ZONE, where our best shooting spot is, is free this long into the match. */
    static boolean isScoringEndFree(double matchSeconds) {
        if (isBlocked(Start.SCORING_WALL)) return false;
        return park() != Park.SCORING_END || matchSeconds < partnerParksAt - parkMarginSeconds;
    }

    /** Whether we park at the audience end of the LOADING ZONE, as the partner's at the other or beside it. */
    static boolean parkAtAudienceEnd() {
        return park() == Park.SCORING_END || isBlocked(Start.SCORING_WALL);
    }
}
