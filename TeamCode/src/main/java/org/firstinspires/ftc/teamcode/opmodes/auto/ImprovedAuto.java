package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.drive.CollectAssist;
import org.firstinspires.ftc.teamcode.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.BulkCache;
import org.firstinspires.ftc.teamcode.helpers.FieldDrawing;
import org.firstinspires.ftc.teamcode.helpers.MatchState;
import org.firstinspires.ftc.teamcode.helpers.SystemStatus;
import org.firstinspires.ftc.teamcode.intake.Intake;
import org.firstinspires.ftc.teamcode.launch.BallLauncher;
import org.firstinspires.ftc.teamcode.launch.ScoringPosition;
import org.firstinspires.ftc.teamcode.launch.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.Alliance;
import org.firstinspires.ftc.teamcode.vision.HiveAim;
import org.firstinspires.ftc.teamcode.vision.HiveCells;
import org.firstinspires.ftc.teamcode.vision.HiveTarget;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.IntFunction;
import java.util.function.Supplier;

/**
 * Red's 30 second auto, usually from Test Auto's starting place:
 *
 *  1. Shoot the four preloaded Pollen into the audience CELL. With its three Nectar that tips the HIVE.
 *  2. Leave as soon as it starts to tip. When our partner has a FLOWER (or with waitForSpill), wait there first,
 *     facing the HIVE with the intake out, for what spills. The spot is short of where the
 *     balls land, so they reach the robot along the floor (G409: no catching them).
 *  3. If that isn't four, collect more from the red wall's FLOWER.
 *  4. Drive round to the scoring side, whose CELL is now up, and shoot everything, from as close to the
 *     corner as permits a clean shot (CORNER_SPOT).
 *  5. As soon as all stored Pollen and Nectar are fired, seek out four more: from the scoring wall's FLOWER,
 *     then off the floor. If there's time, shoot those too; otherwise they're kept for TeleOp.
 *  6. Park, abandoning previous tasks when time is short. Aim to be parked by 27 seconds (parkBySeconds)
 *     to allow for unforeseen delays. With balls on board it parks in the corner, and shoots them from there.
 *
 * It must never go into blue's half. Every pose and path keeps the whole robot short of
 * RedHalf.planLimitX, balls that would take it further are left alone, and if it's pushed past
 * RedHalf.backAwayX it backs away.
 *
 * Whatever step it's on, it goes to park when there's only just time to. It shoots at whichever CELL is
 * up (UpCell), so if the HIVE doesn't tip, step 4 shoots at the audience CELL again. If a team mate has tipped
 * it back since, it goes round to the audience side when there's time to shoot there and still park.
 *
 * Nothing senses how many balls are on board: it counts the intake's pickups, which rely on Intake's
 * pickup settings and can miss some. So it shoots after any collecting, even with none counted. To empty
 * the robot it feeds each launcher four times, as an empty feed does nothing.
 *
 * That's the plan when we're alone, or our partner leaves the HIVE to us. The drivers say what the partner does during
 * INIT (PartnerMenu), and PartnerPlan has what changes:
 *  - we start somewhere the partner doesn't;
 *  - if they shoot at the raised CELL straight away, we wait at the scoring CELL, ready to shoot when their tip
 *    brings it up. If it hasn't tipped by tipBySeconds, we go and tip it for them, then carry on from step 2;
 *  - we leave the FLOWERS and the spill they collect, and park at the other end of the LOADING ZONE.
 *
 * In case they said nothing, or it was wrong, step 1 also looks out for a partner shooting at the same CELL. If the HIVE
 * starts to tip with two or more preloads still on board, or another robot keeps us off the shooting spot, we take the
 * preloads round to the scoring CELL and carry on as if they'd said so.
 *
 * Another robot may be in the way. A drive that's blocked is given up (stuckSeconds, driveLateSeconds). Then it
 * skips a FLOWER, but keeps trying other ways to a shooting spot and to park.
 */
@Autonomous(name = "Improved Auto", group = "Autonomous")
@Configurable
public class ImprovedAuto extends LinearOpMode {

    // Shooting
    /** A robot holds four at most (G407), so this many feeds of each launcher empties it. */
    public static int volleyFeeds = 4;
    /** After each feed, wait this long before that launcher's next, so the ball clears and the gate closes. */
    public static double shotIntervalSeconds = 0.4;
    public static double volleyTimeoutSeconds = 5.0;
    /**
     * Normally a shot waits for the robot to stop and HiveAim's lock (2 degrees). If friction stops the
     * robot just short of that, it shoots anyway once it has been still, within this, for closeEnoughSeconds:
     * the CELL is about 10 degrees either side of its middle from the shooting spots.
     */
    public static double closeEnoughDegrees = 5.0;
    public static double closeEnoughSeconds = 0.5;
    /** Aimed, but the camera hasn't worked all match, so can't say whether the CELL is up: shoot anyway after this long. */
    public static double cellUnsureSeconds = 0.75;
    /**
     * Give up a volley once the camera has seen the CELL down for this long, or has been aimed at it for this
     * long without seeing its tags: they face away from the robot when it's down.
     */
    public static double cellDownSeconds = 1.0;
    /**
     * After this many preloads, stop and watch the HIVE for lookSeconds: if it starts to tip, our partner is shooting
     * at it too, and the rest are saved for the other CELL. 0 to shoot them all without looking.
     */
    public static int lookAfterShots = 0;
    public static double lookSeconds = 1.0;
    /** If it can't get still and aimed for the preloads in this long, another robot is pushing it off the spot. */
    public static double shovedSeconds = 1.5;
    /** With at least this many preloads left when the HIVE tips, take them straight round to the other CELL. */
    public static int worthTakingRound = 2;

    // The tip
    /** From the HIVE starting to tip until its balls have spilled and rolled to the robot. */
    public static double tipSeconds = 4.0;
    /** If the camera still has the CELL up this long after the last shot, it isn't going to tip. */
    public static double noTipSeconds = 2.5;
    /** The longest wait after the last shot, when the camera can't tell. */
    public static double tipWaitSeconds = 6.5;

    /**
     * Whether to wait for the spill when both FLOWERS are ours. If not, it leaves as soon as the HIVE starts to tip, and
     * fills up at a FLOWER, which saves about 4 s. That takes all eight of the FLOWERS' Pollen for the second tip, so it
     * waits anyway when our partner has a FLOWER. It never does when they collect the spill.
     */
    public static boolean waitForSpill = false;
    /** With our partner's tip under way at tipBySeconds, give it this much longer to finish. */
    public static double partnerTipExtraSeconds = 4.5;

    // Collecting
    public static double flowerSeconds = 3.0;
    /** How far from the FLOWER to line up, and how far past touching it to aim for, to keep pushing (inches). */
    public static double flowerApproachInches = 13.0, flowerPushInches = 1.5;
    /** Back off this far before turning, so the FLOWER's pipes don't catch the intake. */
    public static double flowerBackOffInches = 6.0;
    /** The longest backing off may take. */
    public static double backOffSeconds = 0.7;
    /** With four on board, keep the intake running this long to pull the last one right in. */
    public static double fullSettleSeconds = 0.2;

    // The clock
    public static double autoSeconds = 30.0;
    /** Be parked by this time in the match, which leaves the rest for anything that delays it. */
    public static double parkBySeconds = 27.0;
    /** Feed nothing with less than this left, so that no ball leaves after the end. */
    public static double lastFeedSeconds = 0.3;
    /** How long to allow for shooting everything on board. */
    public static double lastVolleySeconds = 2.5;
    /** Only go to a FLOWER if there will be at least this long there. */
    public static double minFlowerSeconds = 1.0;
    /** For estimating how long a drive takes: its average speed, the time to get going and stop, and to turn. */
    public static double averageInchesPerSecond = 45, driveOverheadSeconds = 0.8, turnSecondsPerRadian = 0.15;
    /** A drive that takes this much longer than its estimate is blocked: carry on from there. */
    public static double driveLateSeconds = 1.5;
    /** So is one that has moved less than an inch in this long. */
    public static double stuckSeconds = 0.5;
    /** As driveLateSeconds when parking, but sooner, to try somewhere else. */
    public static double parkLateSeconds = 0.7;
    /** If it's stopped short of its spot, only shoot from there if the chance of scoring is at least this (0 to 1). */
    public static double minShotChance = 0.8;

    /** Draw the robot on the Panels Field view. It is skipped anyway when no laptop is connected to Panels. */
    public static boolean drawOnField = true;

    private static final Alliance ALLIANCE = Alliance.RED;
    private static final int CAPACITY = 4;

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    /** 97% for both kinds of ball, and clear of the wall. The front of the intake is short of y = 28, where the furthest balls land. */
    static final Pose FIRST_SPOT = facing(HiveTarget.Cell.AUDIENCE, 54, 12);
    /** For shooting at the audience CELL a second time, if it didn't tip: 100%. */
    static final Pose AUDIENCE_SPOT = facing(HiveTarget.Cell.AUDIENCE, 33, 27);
    /**
     * As close to the corner as permits a clean shot: 92% for Nectar and Pollen together, where 90% counts as
     * likely (ScoringPosition). Nearer the corner it soon drops. It's partly in the LOADING ZONE, so already parked.
     */
    static final Pose CORNER_SPOT = facing(HiveTarget.Cell.SCORING, 20, 118);
    /**
     * For when our partner parks at the scoring end: as far to the audience end of the LOADING ZONE as permits a
     * fair shot (about 88% for both), and parked as well.
     */
    static final Pose LOW_CORNER_SPOT = facing(HiveTarget.Cell.SCORING, 13, 100);
    /**
     * Where to park with nothing to shoot, whichever way the robot faces: the second is for when another
     * robot is in the first.
     */
    static final Pose[] PARK_SPOTS = {poseFactory.of(17, 117, 0), poseFactory.of(17, 97, 0)};
    /** It backs out to here to go from one parking spot to the other: further out, the HIVE's legs are in the way. */
    static final double PARK_BACK_OUT_X = 35;
    /** 99%: for when another robot is in the way of the corner. */
    static final Pose SCORING_SPOT = facing(HiveTarget.Cell.SCORING, 36, 118);
    /** 100%: for when our partner stays on the scoring wall, beside that one. */
    static final Pose FAR_SCORING_SPOT = facing(HiveTarget.Cell.SCORING, 45, 120);
    /** Looking across the scoring side, for balls that have spilled there. */
    static final Pose SCORING_LOOK = poseFactory.of(30, 122, 0);
    /** Looking at where the audience CELL's balls spill. */
    static final Pose AUDIENCE_LOOK = poseFactory.of(30, 20, 35);
    /** Touching each FLOWER with the intake, square on to it (as in the Looping Autos). */
    static final Pose SCORING_WALL_FLOWER = poseFactory.of(48.6, 131.2, 90);
    static final Pose RED_WALL_FLOWER = poseFactory.of(12.8, 48.6, 180);

    private Follower follower;
    private BulkCache bulkCache;
    private Shooter shooter;
    private Intake intake;
    private CollectAssist collect;
    private final UpCell upCell = new UpCell(HiveTarget.Cell.AUDIENCE);

    private String step = "";
    private double startSeconds;
    /** Whether the robot is holding shootFrom and aiming at the HIVE. */
    private boolean aiming = false;
    private Pose shootFrom = FIRST_SPOT;

    /** The balls thought to be on board at some point, and the intake's pickup count then. */
    private int heldThen = CAPACITY, pickupsThen = 0;
    private double fullSince = Double.NaN;
    /** False once a volley has emptied the robot, until the intake next goes out. The count can miss balls; this can't. */
    private boolean mayHaveBalls = true;
    /** The FLOWER the robot is pushed into, or null. */
    private Pose inFlower = null;
    /** The FLOWERS it has pushed into: they only have four Pollen. */
    private final Set<Pose> visited = new HashSet<>();
    /** Whether the camera has seen a CELL up, so it's working. */
    private boolean cameraWorks = false;
    /** When the last volley ended. */
    private double volleyEnded;

    // ---------------- The routine ----------------

    public Command autoRoutine() {
        return sequential(
                race(plan(), waitUntil(this::mustPark)),
                instant(() -> begin("Park")),
                backOffIfNeeded(),
                new Drive(this::parkTarget, () -> parkLateSeconds, () -> RedHalf.isParked(follower.pose())),
                conditional(() -> hasShotForCorner() && isGoodSpot(), sequential(
                        instant(() -> begin("Shooting from the park")),
                        new Volley()
                ), nothing()),
                new StayParked()
        );
    }

    private Command plan() {
        return conditional(PartnerPlan::shootsFirst, letPartnerTip(), sequential(
                // 1. The preloads
                instant(() -> begin("Preloads")),
                race(new Drive(attempt -> firstSpot(), () -> driveLateSeconds, () -> true), waitUntil(this::scoringIsUp)),
                conditional(() -> !scoringIsUp() && isGoodSpot(), new Volley(true), nothing()),
                conditional(this::shouldTakePreloadsRound, letPartnerTip(), afterOurVolley())
        ));
    }

    /** Someone else tipped the HIVE before we'd shot them, or we never got to shoot. */
    private boolean shouldTakePreloadsRound() {
        return mayHaveBalls && (held() == CAPACITY || (scoringIsUp() && held() >= worthTakingRound));
    }

    /** Steps 2 to 5, after shooting the preloads at the audience CELL. */
    private Command afterOurVolley() {
        return sequential(
                // 2. The spill
                new WaitForSpill(),
                // 3. The red wall's FLOWER, unless there are four already
                conditional(PartnerPlan::redFlowerIsOurs,
                        flowerIfTime(RED_WALL_FLOWER, lastVolleySeconds),
                        conditional(PartnerPlan::scoringFlowerIsOurs, flowerIfTime(SCORING_WALL_FLOWER, lastVolleySeconds), nothing())),
                // 4. The corner. (With no tip there's been no spill, so there may be nothing to shoot.)
                conditional(() -> mayHaveBalls && (scoringIsUp() || held() > 0), sequential(
                        instant(() -> begin("Second volley")),
                        backOffIfNeeded(),
                        new Drive(this::volleySpot, () -> driveLateSeconds, this::canScoreFromHere),
                        new Volley()
                ), nothing()),
                shootTheRest(),  // if a team mate had tipped the HIVE by then
                // 5. Four more
                conditional(this::scoringFlowerIsNext, flowerIfTime(SCORING_WALL_FLOWER, 0), nothing()),
                // If something was in the way of the red wall's FLOWER, shoot these and try it again from this side
                conditional(() -> isUnused(RED_WALL_FLOWER), sequential(
                        shootTheRest(),
                        flowerIfTime(RED_WALL_FLOWER, 0)
                ), nothing()),
                huntIfTime(SCORING_LOOK),
                // Whoever was in the way of the FLOWER may have gone
                conditional(this::scoringFlowerIsNext, flowerIfTime(SCORING_WALL_FLOWER, 0), nothing()),
                // Shoot them if there's time. The second is for when the first finds the other CELL up.
                shootTheRest(),
                shootTheRest()
        );
    }

    /** Ours, and not already used for step 3. */
    private boolean scoringFlowerIsNext() {
        return PartnerPlan.scoringFlowerIsOurs() && (PartnerPlan.redFlowerIsOurs() || !visited.contains(SCORING_WALL_FLOWER));
    }

    // ---------------- With a partner who shoots first ----------------

    /** Our partner tips the HIVE, and we shoot at the scoring CELL. If they don't manage it, we tip it. */
    private Command letPartnerTip() {
        return sequential(
                waitForPartner(),
                conditional(this::scoringIsUp, afterPartnersTip(), sequential(tipForPartner(), afterOurVolley()))
        );
    }

    /** Lines up on the scoring CELL while our partner shoots at the audience one, until it tips or their time's up. */
    private Command waitForPartner() {
        return sequential(
                instant(() -> begin("Going to wait")),
                new Drive(this::waitSpot, () -> driveLateSeconds, this::isGoodSpot),
                new WaitForPartner()
        );
    }

    /** The surest shot, or the corner if our partner needs to get past to the scoring wall's FLOWER. */
    private Pose waitSpot(int attempt) {
        boolean cornerFirst = !PartnerPlan.scoringFlowerIsOurs();
        boolean cornerFree = PartnerPlan.isScoringEndFree(PartnerPlan.tipBySeconds + lastVolleySeconds);
        return cornerFree && cornerFirst == (attempt % 2 == 0) ? CORNER_SPOT : scoringSpot();
    }

    /** The scoring CELL's up: empty the robot into it, then fetch more and shoot again for as long as there's time. */
    private Command afterPartnersTip() {
        return sequential(
                instant(() -> begin("After partner's tip")),
                new Volley(),
                shootTheRest(),
                fetchMore(),
                shootTheRest(),
                shootTheRest(),
                fetchMore(),
                shootTheRest(),
                shootTheRest()
        );
    }

    /** From a FLOWER that's ours and hasn't been used, or off the floor. */
    private Command fetchMore() {
        return conditional(() -> isUnused(SCORING_WALL_FLOWER), flowerIfTime(SCORING_WALL_FLOWER, 0),
                conditional(() -> isUnused(RED_WALL_FLOWER), flowerIfTime(RED_WALL_FLOWER, 0),
                        conditional(PartnerPlan::takesSpill, huntIfTime(SCORING_LOOK), huntIfTime(AUDIENCE_LOOK))));
    }

    private boolean isUnused(Pose flower) {
        boolean ours = flower == RED_WALL_FLOWER ? PartnerPlan.redFlowerIsOurs() : PartnerPlan.scoringFlowerIsOurs();
        return ours && !visited.contains(flower);
    }

    /** Our partner hasn't tipped the HIVE, so shoot at the audience CELL ourselves. If it tips on the way, there's no need. */
    private Command tipForPartner() {
        return sequential(
                instant(() -> begin("Tipping for partner")),
                race(new Drive(this::audienceSpot, () -> driveLateSeconds, this::canScoreFromHere), waitUntil(this::scoringIsUp)),
                conditional(this::scoringIsUp, nothing(), new Volley())
        );
    }

    // ---------------- Parts of the routine ----------------

    private Command flowerIfTime(Pose flower, double spare) {
        return conditional(() -> timeForFlower(flower, spare), collectFlower(flower, spare), nothing());
    }

    /** Balls from the last volley's tip land on the scoring side, so it only looks there once they're down (G409). */
    private Command huntIfTime(Pose look) {
        // (a partner who stays on the scoring wall is where it would look from)
        return conditional(() -> timeToHunt(look) && !(look == SCORING_LOOK && PartnerPlan.isBlocked(PartnerPlan.Start.SCORING_WALL)), sequential(
                instant(() -> begin("Looking for more")),
                driveTo(look),
                waitUntil(() -> look != SCORING_LOOK || spillIsOver()),
                new Hunt()
        ), nothing());
    }

    private Command shootTheRest() {
        return conditional(this::timeToShoot, sequential(
                instant(() -> begin("Shooting the rest")),
                backOffIfNeeded(),
                new Drive(this::volleySpot, () -> driveLateSeconds, this::canScoreFromHere),
                new Volley()
        ), nothing());
    }

    private boolean scoringIsUp() {
        return upCell.get() == HiveTarget.Cell.SCORING;
    }

    /** The corner, or the second choice every other try if something's in the way of it. */
    private Pose volleySpot(int attempt) {
        if (!scoringIsUp()) return audienceSpot(attempt);
        return attempt % 2 == 0 ? parkedSpot() : scoringSpot();
    }

    private Pose audienceSpot(int attempt) {
        return attempt % 2 == 0 ? AUDIENCE_SPOT : FIRST_SPOT;
    }

    /** For the preloads. A partner who stays on the audience wall is where we'd usually go. */
    private static Pose firstSpot() {
        return PartnerPlan.isBlocked(PartnerPlan.Start.AUDIENCE_WALL) ? AUDIENCE_SPOT : FIRST_SPOT;
    }

    private static Pose scoringSpot() {
        return PartnerPlan.isBlocked(PartnerPlan.Start.SCORING_WALL) ? FAR_SCORING_SPOT : SCORING_SPOT;
    }

    /** The shooting spot that's parked as well: the corner, or the other end of the LOADING ZONE once our partner needs that one. */
    private Pose parkedSpot() {
        double there = autoSeconds - secondsLeft() + driveSeconds(follower.pose(), CORNER_SPOT);
        return PartnerPlan.isScoringEndFree(there) ? CORNER_SPOT : LOW_CORNER_SPOT;
    }

    /** The first choice of parking spot, or the second. */
    private static Pose parkSpot(int choice) {
        return PARK_SPOTS[PartnerPlan.parkAtAudienceEnd() ? 1 - choice : choice];
    }

    /**
     * Whether there may be something to shoot from the corner, where the robot is parked as well. With a working
     * camera it's worth going to look even if the scoring CELL is thought to be down: a Volley only shoots
     * once the camera sees it up.
     */
    private boolean hasShotForCorner() {
        return mayHaveBalls && (cameraWorks || scoringIsUp());
    }

    /**
     * To the corner if there may be something to shoot from there. Otherwise straight to the first
     * parking spot. If that's blocked: straight back out, along to level with the other one, and in; and so on.
     * It doesn't turn on the way to a parking spot.
     */
    private Pose parkTarget(int attempt) {
        if (attempt == 0 && hasShotForCorner()) return parkedSpot();
        Pose from = follower.pose();
        Pose spot = parkSpot((attempt + 2) / 3 % 2);
        double x = attempt % 3 == 0 ? spot.x() : PARK_BACK_OUT_X;
        double y = attempt % 3 == 1 ? from.y() : spot.y();
        return new Pose(x, y, from.heading());
    }

    /** On the side of the CELL that's up, and somewhere a shot is likely enough to go in. */
    private boolean canScoreFromHere() {
        Pose pose = follower.pose();
        return upCell.get() == HiveCells.nearest(ALLIANCE, pose.x(), pose.y()) && isGoodSpot();
    }

    /** Somewhere a shot is likely enough to go in, if the nearest CELL is up. */
    private boolean isGoodSpot() {
        Pose pose = follower.pose();
        return ScoringPosition.chanceBoth(ALLIANCE, pose.x(), pose.y()) >= minShotChance;
    }

    /** Whether anything the last volley tipped out has landed, so the robot can't catch it (G409). */
    private boolean spillIsOver() {
        return now() - volleyEnded > tipWaitSeconds;
    }

    private static Command nothing() {
        return instant(() -> {
        });
    }

    /** Each part of the routine starts from the same state: not aiming, the intake in and the camera up. */
    private void begin(String name) {
        step = name;
        aiming = false;
        collect.cancel();
        intake.stow();
        shooter.camera.setMode(LimelightCamera.Mode.TAGS);
    }

    // ---------------- Driving ----------------

    /** Drives round the HIVE to a pose, or as near as it can get if it's blocked. */
    private Command driveTo(Pose end) {
        return sequential(backOffIfNeeded(), new Drive(attempt -> end, () -> driveLateSeconds, () -> true));
    }

    private Command backOffIfNeeded() {
        return conditional(() -> inFlower != null, backOff(), nothing());
    }

    /** Straight back from the FLOWER. */
    private Command backOff() {
        return sequential(
                lazy(() -> {
                    intake.stow();
                    Pose from = follower.pose(), to = along(inFlower, -flowerBackOffInches);
                    return race(follow(follower, Paths.line(from, to).constant(inFlower.heading())), waitMs(backOffSeconds * 1000));
                }),
                instant(() -> inFlower = null)
        );
    }

    /**
     * Lines up square on to the FLOWER, then pushes in. If something stopped it getting there, it leaves it.
     * spare: how long to leave after getting to the LOADING ZONE.
     */
    private Command collectFlower(Pose flower, double spare) {
        Pose lineUp = along(flower, -flowerApproachInches);
        return sequential(
                instant(() -> begin("Flower")),
                driveTo(lineUp),
                conditional(() -> follower.pose().distance(lineUp) < 6, new PushIntoFlower(flower, spare), nothing())
        );
    }

    private static Pose along(Pose pose, double inches) {
        return new Pose(pose.x() + inches * Math.cos(pose.heading()),
                pose.y() + inches * Math.sin(pose.heading()), pose.heading());
    }

    private static Pose facing(HiveTarget.Cell cell, double x, double y) {
        double cellY = cell == HiveTarget.Cell.AUDIENCE ? HiveCells.AUDIENCE_CELL_Y : HiveCells.SCORING_CELL_Y;
        return new Pose(x, y, Math.atan2(cellY - y, HiveCells.RED_HIVE_X - x));
    }

    // ---------------- The clock ----------------

    private static double now() {
        return System.nanoTime() * 1e-9;
    }

    private double secondsLeft() {
        return autoSeconds - (now() - startSeconds);
    }

    private double secondsToParkBy() {
        return parkBySeconds - (now() - startSeconds);
    }

    private static double driveSeconds(Pose from, Pose to) {
        double turn = Math.abs(Angle.normalizeSigned(to.heading() - from.heading()));
        return driveOverheadSeconds + RedHalf.routeInches(from, to) / averageInchesPerSecond + turn * turnSecondsPerRadian;
    }

    /** How long it takes to get parked from here. */
    private double parkSeconds() {
        Pose pose = follower.pose();
        if (RedHalf.isParked(pose)) return 0;
        return driveSeconds(pose, parkTarget(0)) + (inFlower != null ? backOffSeconds : 0);
    }

    private boolean mustPark() {
        return !RedHalf.isParked(follower.pose()) && secondsToParkBy() < parkSeconds();
    }

    /** Whether there's room for more, and time to get some from this FLOWER, park, and have this long to spare. */
    private boolean timeForFlower(Pose flower, double spare) {
        if (held() >= CAPACITY) return false;
        double there = driveSeconds(follower.pose(), along(flower, -flowerApproachInches))
                + flowerApproachInches / averageInchesPerSecond;
        Pose park = new Pose(parkSpot(0).x(), parkSpot(0).y(), flower.heading());  // as parkTarget() will be
        double back = backOffSeconds + driveSeconds(flower, park);
        return secondsToParkBy() > there + minFlowerSeconds + back + spare;
    }

    /** Whether there's anything to shoot, and time to shoot it at the CELL that's up and be parked. */
    private boolean timeToShoot() {
        if (!mayHaveBalls) return false;
        Pose spot = volleySpot(0);
        double there = driveSeconds(follower.pose(), spot) + (inFlower != null ? backOffSeconds : 0);
        // The corner is parked already, so there it can go on shooting until the end
        if (RedHalf.isParked(spot)) return secondsToParkBy() > there && secondsLeft() > there + lastVolleySeconds;
        Pose park = new Pose(parkSpot(0).x(), parkSpot(0).y(), spot.heading());
        return secondsToParkBy() > there + lastVolleySeconds + driveSeconds(spot, park);
    }

    private boolean timeToHunt(Pose look) {
        Pose park = new Pose(parkSpot(0).x(), parkSpot(0).y(), look.heading());
        double there = driveSeconds(follower.pose(), look);
        if (look == SCORING_LOOK) there = Math.max(there, tipWaitSeconds - (now() - volleyEnded));
        return held() < CAPACITY && secondsToParkBy() > there
                + CollectAssist.searchTimeoutSeconds + driveSeconds(look, park);
    }

    // ---------------- Counting balls ----------------

    private int held() {
        return Math.min(CAPACITY, heldThen + intake.pickupCount() - pickupsThen);
    }

    private void setHeld(int balls) {
        heldThen = Math.max(0, Math.min(CAPACITY, balls));
        pickupsThen = intake.pickupCount();
        fullSince = Double.NaN;
    }

    /** Four on board, and the last has had time to get right in. */
    private boolean isFull() {
        return !Double.isNaN(fullSince) && now() - fullSince >= fullSettleSeconds;
    }

    /** Intake out and running, unless there's no room for another ball. */
    private void startIntake() {
        if (held() >= CAPACITY) return;
        intake.deploy();
        mayHaveBalls = true;
    }

    /** A fifth ball would be a foul, so the intake goes in as soon as there are four. */
    private void watchLoad() {
        if (held() < CAPACITY) {
            fullSince = Double.NaN;
        } else if (Double.isNaN(fullSince)) {
            fullSince = now();
        }
        if (isFull()) {
            collect.setDeployedAfter(false);
            intake.stow();
        }
    }

    // ---------------- The steps ----------------

    /**
     * A step of the routine, which only ever runs as part of it, so it needs no requirements of its own.
     * When a sequence is cancelled Ivy also calls end() on its steps that never started, so end() must be
     * harmless then.
     */
    private abstract static class Step implements Command {
        @Override
        public Set<Object> requirements() {
            return Collections.emptySet();
        }

        @Override
        public int priority() {
            return 0;
        }

        @Override
        public InterruptedBehavior interruptedBehavior() {
            return InterruptedBehavior.END;
        }

        @Override
        public ConflictBehavior conflictBehavior() {
            return ConflictBehavior.OVERRIDE;
        }

        @Override
        public BlockedBehavior blockedBehavior() {
            return BlockedBehavior.CANCEL;
        }

        @Override
        public void end(EndCondition endCondition) {
        }
    }

    /**
     * Drives round the HIVE to target(0), from wherever the robot is when the step starts. If it gets there,
     * or takes lateSeconds longer than it should, and isn't good enough where it is, it goes to target(1) and so on.
     */
    private class Drive extends Step {
        private final IntFunction<Pose> target;
        private final Supplier<Double> lateSeconds;
        private final BooleanSupplier goodEnough;
        private int attempt;
        private Pose to;
        private double giveUpAt;
        /** Where the robot last got to, and when, for telling whether it's stuck. */
        private Pose movedTo;
        private double movedAt;

        Drive(IntFunction<Pose> target, Supplier<Double> lateSeconds, BooleanSupplier goodEnough) {
            this.target = target;
            this.lateSeconds = lateSeconds;
            this.goodEnough = goodEnough;
        }

        @Override
        public void start() {
            aiming = false;
            intake.stow();
            attempt = 0;
            setOff();
        }

        private void setOff() {
            Pose from = follower.pose();
            to = target.apply(attempt);
            giveUpAt = now() + driveSeconds(from, to) + lateSeconds.get();
            movedTo = from;
            movedAt = now();
            follower.follow(RedHalf.path(from, to));
        }

        @Override
        public void execute() {
            Pose pose = follower.pose();
            if (pose.distance(movedTo) > 1 || Math.abs(Angle.normalizeSigned(pose.heading() - movedTo.heading())) > 0.1) {
                movedTo = pose;
                movedAt = now();
            }
            if (hasStopped()) {
                attempt++;
                setOff();
            } else if (!follower.following()) {
                setOff();  // keepToRedHalf() interrupted it
            }
        }

        private boolean hasStopped() {
            double now = now();
            return now > giveUpAt || now - movedAt > stuckSeconds
                    || (!follower.following() && follower.pose().distance(to) < 4);
        }

        @Override
        public boolean done() {
            return hasStopped() && goodEnough.getAsBoolean();
        }
    }

    /** Holds still to the end. If another robot shoves it out of the LOADING ZONE, it goes straight back in. */
    private class StayParked extends Step {
        private Pose holdAt;

        @Override
        public void start() {
            step = "Parked";
            aiming = false;
            holdAt = follower.pose();
        }

        @Override
        public void execute() {
            Pose pose = follower.pose();
            if (!RedHalf.isParked(pose)) {
                double y = Math.max(PARK_SPOTS[1].y(), Math.min(PARK_SPOTS[0].y(), pose.y()));
                holdAt = new Pose(PARK_SPOTS[0].x(), y, pose.heading());
            }
            follower.hold(holdAt);
        }

        @Override
        public boolean done() {
            return false;
        }
    }

    /** Aims at the HIVE from where it was driven to, and feeds both launchers until they must be empty. */
    private class Volley extends Step {
        private final BallLauncher[] launchers = new BallLauncher[2];
        private final int[] feeds = new int[2];
        private final double[] lastFeed = new double[2];
        private double started, unsureSince, downSince, closeSince;
        private boolean running = false;
        /** Whether these are the preloads, which our partner may be shooting at the same CELL. */
        private final boolean preloads;
        private boolean aimed;

        Volley() {
            this(false);
        }

        Volley(boolean preloads) {
            this.preloads = preloads;
        }

        @Override
        public void start() {
            aimed = false;
            launchers[0] = shooter.pollen;
            launchers[1] = shooter.nectar;
            for (int i = 0; i < 2; i++) {
                feeds[i] = 0;
                lastFeed[i] = Double.NEGATIVE_INFINITY;
            }
            started = now();
            unsureSince = started;
            downSince = Double.NaN;
            closeSince = started;
            running = true;
            // Not back to the planned spot if something stopped the robot short of it
            Pose here = follower.pose();
            Pose planned = nearestSpot(here);
            shootFrom = here.distance(planned) < 6 ? planned : here;
            shooter.startAiming();
            aiming = true;
            holdAim();
        }

        @Override
        public void execute() {
            double now = now();
            HiveTracker.Status cell = shooter.cellStatus();
            if (cell != HiveTracker.Status.DOWN) {
                downSince = Double.NaN;
            } else if (Double.isNaN(downSince)) {
                downSince = now;
            }
            if (cell != HiveTracker.Status.UNSURE) unsureSince = now;
            boolean cellOk = cell == HiveTracker.Status.UP
                    || (cell == HiveTracker.Status.UNSURE && !cameraWorks && now - unsureSince > cellUnsureSeconds);
            if (isAimed(now)) aimed = true;
            if (!cellOk || !isAimed(now) || isLooking(now)) return;
            for (int i = 0; i < 2; i++) {
                if (feeds[i] < volleyFeeds && now - lastFeed[i] >= shotIntervalSeconds && launchers[i].isReady()) {
                    launchers[i].fire();
                    feeds[i]++;
                    lastFeed[i] = now;
                }
            }
        }

        /** Part way through the preloads, waiting to see whether the HIVE tips without the rest. */
        private boolean isLooking(double now) {
            return preloads && lookAfterShots > 0 && Math.max(feeds[0], feeds[1]) == lookAfterShots
                    && now - Math.max(lastFeed[0], lastFeed[1]) < lookSeconds;
        }

        /** Our partner has tipped the HIVE, or another robot won't let us settle on the spot. */
        private boolean isSpoiled(double now) {
            return preloads && (scoringIsUp() || (!aimed && now - started > shovedSeconds));
        }

        /** Pointing at the CELL with a camera that works, but it can't see the tags. */
        private boolean isOutOfSight(double now) {
            return cameraWorks && now - Math.max(unsureSince, closeSince) > cellDownSeconds;
        }

        /** Pointing at the CELL and stopped. It can be pointing the right way before it has finished driving there. */
        private boolean isAimed(double now) {
            double turnRate = follower.twist().omega;
            boolean still = Shooter.isStill(follower.velocity());
            if (Math.abs(shooter.headingError()) > Math.toRadians(closeEnoughDegrees)
                    || Math.abs(turnRate) > HiveAim.lockSettleRate || !still) closeSince = now;
            return (still && shooter.isLocked(turnRate)) || now - closeSince > closeEnoughSeconds;
        }

        @Override
        public boolean done() {
            double now = now();
            if (now - started > volleyTimeoutSeconds || secondsLeft() < lastFeedSeconds) return true;
            if (!Double.isNaN(downSince) && now - downSince > cellDownSeconds) return true;
            if (isOutOfSight(now) || isSpoiled(now)) return true;
            return isEmptied(now);
        }

        /** Every launcher that works has had all its feeds, and the last has left. */
        private boolean isEmptied(double now) {
            for (int i = 0; i < 2; i++) {
                if (works(launchers[i]) && (feeds[i] < volleyFeeds || now - lastFeed[i] < shotIntervalSeconds)) return false;
            }
            return true;
        }

        private boolean works(BallLauncher launcher) {
            return launcher.flywheel.missingDevices().isEmpty() && launcher.flywheel.getHealth() != Flywheel.Health.JAMMED;
        }

        @Override
        public void end(EndCondition endCondition) {
            if (!running) return;
            running = false;
            aiming = false;
            volleyEnded = now();
            Pose pose = follower.pose();
            if (isOutOfSight(volleyEnded) && upCell.get() == HiveCells.nearest(ALLIANCE, pose.x(), pose.y())) {
                upCell.assumeTipped(volleyEnded);
            }
            mayHaveBalls = !isEmptied(now());
            setHeld(mayHaveBalls ? held() - Math.max(feeds[0], feeds[1]) : 0);
        }
    }

    private static Pose nearestSpot(Pose pose) {
        Pose best = FIRST_SPOT;
        for (Pose spot : new Pose[] {AUDIENCE_SPOT, CORNER_SPOT, SCORING_SPOT, FAR_SCORING_SPOT, LOW_CORNER_SPOT}) {
            if (pose.distance(spot) < pose.distance(best)) best = spot;
        }
        return best;
    }

    /**
     * Aims at the scoring CELL from where it was driven to, with the flywheels at speed, until the camera sees it
     * up or our partner has had their time.
     */
    private class WaitForPartner extends Step {
        @Override
        public void start() {
            step = "Waiting for partner";
            shootFrom = follower.pose();
            shooter.startAiming();
            aiming = true;
            holdAim();
        }

        @Override
        public void execute() {  // loopOnce() holds the aim
        }

        @Override
        public boolean done() {
            if (shooter.hive.status(HiveTarget.Cell.SCORING) == HiveTracker.Status.UP) return true;
            double late = autoSeconds - secondsLeft() - PartnerPlan.tipBySeconds;
            return late > (isTipping() ? partnerTipExtraSeconds : 0);
        }

        /** The camera can see the HIVE, and neither CELL is up and still. */
        private boolean isTipping() {
            return shooter.hive.isInView() && shooter.hive.status(HiveTarget.Cell.AUDIENCE) != HiveTracker.Status.UP;
        }

        @Override
        public void end(EndCondition endCondition) {
            aiming = false;
        }
    }

    /**
     * Holds still, facing the HIVE with the intake out, until the spill has come or isn't going to. If we're not
     * collecting the spill, only until the HIVE starts to tip, with the intake in.
     */
    private class WaitForSpill extends Step {
        private double started;
        private Pose holdAt;
        private boolean running = false;
        private boolean collecting;

        @Override
        public void start() {
            collecting = collectsSpill();
            begin(collecting ? "Waiting for the spill" : "Waiting for the tip");
            running = true;
            started = now();
            holdAt = new Pose(shootFrom.x(), shootFrom.y(), HiveCells.headingToNearestCell(ALLIANCE, shootFrom.x(), shootFrom.y()));
            if (collecting) startIntake();
        }

        @Override
        public void execute() {
            follower.hold(holdAt);
        }

        @Override
        public boolean done() {
            if (isFull()) return true;
            double tippedAt = upCell.lastTipSeconds();
            if (!Double.isNaN(tippedAt)) return !collecting || now() - tippedAt > tipSeconds;
            return now() - started > (isStillUp() || !collecting ? noTipSeconds : tipWaitSeconds);
        }

        /** If the camera never saw it go, and can't see it still up, it must have tipped. */
        @Override
        public void end(EndCondition endCondition) {
            if (running && Double.isNaN(upCell.lastTipSeconds()) && !isStillUp()) upCell.assumeTipped(started);
            running = false;
        }

        private boolean collectsSpill() {
            boolean bothFlowers = PartnerPlan.redFlowerIsOurs() && PartnerPlan.scoringFlowerIsOurs();
            return !PartnerPlan.takesSpill() && (waitForSpill || !bothFlowers);
        }

        private boolean isStillUp() {
            return shooter.hive.status(HiveTarget.Cell.AUDIENCE) == HiveTracker.Status.UP;
        }
    }

    /** Collects balls off the floor, one after another, until there are four or none are in sight. */
    private class Hunt extends Step {
        private boolean noneSeen;

        @Override
        public void start() {
            step = "Hunting";
            noneSeen = false;
            if (held() < CAPACITY) {
                follower.hold(follower.pose());
                startIntake();
                collect.start();
            }
        }

        @Override
        public void execute() {
            if (collect.isActive()) return;
            // A collect that got to a ball finishes by pulling it in. One that saw none goes straight to IDLE.
            if (collect.getState() == CollectAssist.State.IDLE) {
                noneSeen = true;
            } else if (held() < CAPACITY) {
                follower.hold(follower.pose());
                collect.start();
            }
        }

        @Override
        public boolean done() {
            return noneSeen || isFull();
        }

        @Override
        public void end(EndCondition endCondition) {
            collect.cancel();
        }
    }

    /** Drives the intake into the FLOWER, and keeps pushing while its Pollen drop out one at a time. */
    private class PushIntoFlower extends Step {
        private final Pose flower;
        private final double spare;
        private double started, arrived;

        PushIntoFlower(Pose flower, double spare) {
            this.flower = flower;
            this.spare = spare;
        }

        @Override
        public void start() {
            started = now();
            arrived = Double.NaN;
            inFlower = flower;
            visited.add(flower);
            startIntake();
        }

        @Override
        public void execute() {
            follower.hold(along(flower, flowerPushInches));
            // Touching it, or as near as it's going to get
            if (Double.isNaN(arrived) && (follower.pose().distance(flower) < 1.5 || now() - started > 1.0)) arrived = now();
        }

        @Override
        public boolean done() {
            return isFull() || now() - arrived > flowerSeconds
                    || secondsToParkBy() < parkSeconds() + spare;
        }
    }

    // ---------------- The OpMode ----------------

    @Override
    public void runOpMode() {
        Scheduler.reset();
        bulkCache = new BulkCache(hardwareMap);
        follower = Constants.create(hardwareMap);
        PartnerPlan.Start start = PartnerPlan.start();
        follower.setPose(start.pose);
        follower.update();

        shooter = new Shooter(hardwareMap, ALLIANCE);
        intake = new Intake(hardwareMap);
        collect = new CollectAssist(follower, shooter.camera, intake, shooter.poses);
        collect.setBallCost(RedHalf.costGoingOnTo(PARK_SPOTS[0].x(), PARK_SPOTS[0].y()));

        SystemStatus status = new SystemStatus();
        shooter.check(status);
        status.check("Intake", intake.missingDevices());

        PartnerMenu menu = new PartnerMenu();
        while (opModeInInit()) {
            menu.update(gamepad1);
            if (PartnerPlan.start() != start) {
                start = PartnerPlan.start();
                follower.setPose(start.pose);
                follower.update();
            }
            menu.addTelemetry(telemetry);
            status.addTelemetry(telemetry);
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {  // cancelled in INIT: nothing ran, so there's nothing to hand to TeleOp
            shooter.camera.stop();
            return;
        }
        begin();

        while (opModeIsActive()) {
            bulkCache.clear();
            loopOnce();
            if (drawOnField) FieldDrawing.draw(follower);
            addTelemetry();
        }

        intake.stow();
        MatchState.save(ALLIANCE, follower.pose());
        PartnerPlan.clear();  // the next match's partner will be another one
        shooter.camera.stop();
    }

    /** At START. */
    private void begin() {
        bulkCache.clear();
        startSeconds = now();
        intake.allowDeploy();  // the intake stays stowed through INIT
        shooter.start();
        schedule(autoRoutine());
    }

    private void loopOnce() {
        follower.update();
        shooter.update(ALLIANCE, follower.pose());
        upCell.update(shooter.hive.status(HiveTarget.Cell.AUDIENCE), shooter.hive.status(HiveTarget.Cell.SCORING), now());
        if (shooter.hive.lastSeenUp() != null) cameraWorks = true;
        intake.update();
        watchLoad();
        collect.update(shooter.camera.findBalls(), ALLIANCE);
        holdAim();
        shooter.setSpeeds(aiming);
        if (!keepToRedHalf()) Scheduler.execute();
    }

    /** While aiming, hold the shooting spot turned to the HIVE. */
    private void holdAim() {
        if (aiming) follower.hold(new Pose(shootFrom.x(), shootFrom.y(), shooter.heading()));
    }

    /** If the robot has been pushed too near blue's half, backs away instead of running the routine. */
    private boolean keepToRedHalf() {
        Pose pose = follower.pose();
        double over = RedHalf.reachX(pose, intake.isDeployed()) - RedHalf.backAwayX;
        if (over <= 0) return false;
        follower.hold(new Pose(pose.x() - over - 4, pose.y(), pose.heading()));
        return true;
    }

    private void addTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Step", step);
        telemetry.addData("Time left", "%.1f", secondsLeft());
        telemetry.addData("Balls (counted)", held());
        telemetry.addData("CELL up", "%s (%s)", upCell.get(), shooter.hive.describe());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Short of the centre line by", "%.1f in",
                RedHalf.CENTRE_LINE - RedHalf.reachX(pose, intake.isDeployed()));
        if (aiming) {
            telemetry.addData("Aim", shooter.aim.isFromVision() ? "Vision" : "Odometry");
            telemetry.addData("Aim error (deg)", Math.toDegrees(shooter.headingError()));
        }
        telemetry.addData("Pollen RPM", "%.0f / %.0f", shooter.pollen.flywheel.filteredRPM(), shooter.pollen.flywheel.targetRPM());
        telemetry.addData("Nectar RPM", "%.0f / %.0f", shooter.nectar.flywheel.filteredRPM(), shooter.nectar.flywheel.targetRPM());
        telemetry.update();
    }
}
