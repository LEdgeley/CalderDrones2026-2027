package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** What Improved Auto does about our partner's plan, and the menu the drivers put it in with. */
public class PartnerPlanTest {
    private final PartnerMenu menu = new PartnerMenu();

    @Before
    @After
    public void clear() {
        PartnerPlan.clear();
    }

    private void pick(PartnerMenu.Question question) {
        for (int i = 0; i < PartnerMenu.Question.values().length && menu.selected() != question; i++) menu.select(1);
        assertEquals(question, menu.selected());
    }

    @Test
    public void withNothingAnsweredItPlaysAsIfAlone() {
        assertEquals(PartnerPlan.Start.RED_WALL_AUDIENCE_END, PartnerPlan.start());
        assertTrue(PartnerPlan.redFlowerIsOurs() && PartnerPlan.scoringFlowerIsOurs());
        assertTrue(PartnerPlan.isScoringEndFree(30));
        assertFalse(PartnerPlan.parkAtAudienceEnd());
    }

    @Test
    public void weNeverChooseThePartnersStart() {
        for (boolean first : new boolean[] {false, true}) {
            PartnerPlan.partnerShootsFirst = first;
            for (PartnerPlan.Start theirs : PartnerPlan.Start.values()) {
                PartnerPlan.partnerStart = theirs;
                assertNotEquals(theirs, PartnerPlan.start());
                assertNotEquals(PartnerPlan.Start.NONE, PartnerPlan.start());
                assertFalse(PartnerPlan.startsClash());
            }
        }
    }

    @Test
    public void aStartWePickOurselvesIsKeptAndWarnedAbout() {
        PartnerPlan.partnerStart = PartnerPlan.ourStart = PartnerPlan.Start.AUDIENCE_WALL;
        assertEquals(PartnerPlan.Start.AUDIENCE_WALL, PartnerPlan.start());
        assertTrue(PartnerPlan.startsClash());
    }

    @Test
    public void weLeaveTheirFlowers() {
        PartnerPlan.partnerFlowers = PartnerPlan.Flowers.RED_WALL;
        assertFalse(PartnerPlan.redFlowerIsOurs());
        assertTrue(PartnerPlan.scoringFlowerIsOurs());
        PartnerPlan.partnerFlowers = PartnerPlan.Flowers.BOTH;
        assertFalse(PartnerPlan.redFlowerIsOurs() || PartnerPlan.scoringFlowerIsOurs());
    }

    @Test
    public void weUseTheScoringEndUntilTheyNeedIt() {
        PartnerPlan.partnerPark = PartnerPlan.Park.SCORING_END;
        PartnerPlan.partnerParksAt = 20;
        assertTrue(PartnerPlan.isScoringEndFree(10));
        assertFalse(PartnerPlan.isScoringEndFree(20 - PartnerPlan.parkMarginSeconds));
        assertTrue(PartnerPlan.parkAtAudienceEnd());
        PartnerPlan.partnerPark = PartnerPlan.Park.AUDIENCE_END;
        assertTrue(PartnerPlan.isScoringEndFree(30));
        assertFalse(PartnerPlan.parkAtAudienceEnd());
    }

    @Test
    public void aPartnerWithNoAutoIsAnObstacleAndNothingElse() {
        PartnerPlan.partnerMoves = false;
        PartnerPlan.partnerShootsFirst = PartnerPlan.partnerTakesSpill = true;
        PartnerPlan.partnerFlowers = PartnerPlan.Flowers.BOTH;
        PartnerPlan.partnerPark = PartnerPlan.Park.SCORING_END;
        assertFalse(PartnerPlan.shootsFirst() || PartnerPlan.takesSpill() || PartnerPlan.parkAtAudienceEnd());
        assertTrue(PartnerPlan.redFlowerIsOurs() && PartnerPlan.scoringFlowerIsOurs());
        PartnerPlan.partnerStart = PartnerPlan.Start.SCORING_WALL;
        assertFalse(PartnerPlan.isScoringEndFree(0));  // it's beside our corner
        assertTrue(PartnerPlan.parkAtAudienceEnd());
        assertFalse(PartnerMenu.questions().contains(PartnerMenu.Question.FLOWERS));
    }

    @Test
    public void theMenuGoesRoundEveryAnswer() {
        pick(PartnerMenu.Question.START);
        for (PartnerPlan.Start ignored : PartnerPlan.Start.values()) menu.change(1);
        assertEquals(PartnerPlan.Start.NONE, PartnerPlan.partnerStart);
        menu.change(-1);
        assertEquals(PartnerPlan.Start.SCORING_WALL, PartnerPlan.partnerStart);
        pick(PartnerMenu.Question.FLOWERS);
        menu.change(1);
        assertEquals(PartnerPlan.Flowers.RED_WALL, PartnerPlan.partnerFlowers);
    }

    @Test
    public void theTimesAreOnlyAskedWhenTheyMatter() {
        assertFalse(PartnerMenu.questions().contains(PartnerMenu.Question.TIP_BY));
        assertFalse(PartnerMenu.questions().contains(PartnerMenu.Question.PARKS_AT));
        pick(PartnerMenu.Question.SHOOTS_FIRST);
        menu.change(1);
        pick(PartnerMenu.Question.TIP_BY);
        menu.change(-1);
        assertEquals(9, PartnerPlan.tipBySeconds, 1e-9);
        for (int i = 0; i < 30; i++) menu.change(1);
        assertEquals(18, PartnerPlan.tipBySeconds, 1e-9);
        pick(PartnerMenu.Question.PARK);
        menu.change(1);
        assertTrue(PartnerMenu.questions().contains(PartnerMenu.Question.PARKS_AT));
    }
}
