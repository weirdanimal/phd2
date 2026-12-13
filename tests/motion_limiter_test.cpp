#include "motion_limiter.h"

#include <gtest/gtest.h>

#include <type_traits>

using namespace MotionLimit;

static_assert(std::is_trivially_copyable<Decision>::value, "Decision is copied through memset-zeroed messages");

namespace
{
const int64_t kT0 = 1000000;

MotionVec Vec(double west, double south)
{
    MotionVec m;
    m.west = west;
    m.south = south;
    return m;
}

Pointing Ptg(double raHours, double decDeg)
{
    Pointing p;
    p.valid = true;
    p.raHours = raHours;
    p.decDeg = decDeg;
    return p;
}

Config Cfg(bool enabled, double limitArcsec, int windowSec)
{
    Config c;
    c.enabled = enabled;
    c.limitArcsec = limitArcsec;
    c.windowSec = windowSec;
    return c;
}

Decision Proto(uint64_t moveSeq)
{
    Decision d;
    d.moveSeq = moveSeq;
    return d;
}

HoldSummary Hold(bool wasHeld, int heldFrames)
{
    HoldSummary h;
    h.wasHeld = wasHeld;
    h.heldFrames = heldFrames;
    return h;
}

// Enabled with the default 30 arc-second / 60 s limit and an eligible active session.
uint64_t StartEnabled(MotionLimiter& lim, bool enabled = true)
{
    lim.Configure(Cfg(enabled, 30, 60));
    return lim.StartSession(kT0, Ptg(10, 70), nullptr);
}

// Records 24 arc-seconds west, so a 7.2 arc-second RA half projects to 31.2.
void RecordNet24(MotionLimiter& lim, uint64_t s)
{
    lim.Record(kT0, s, Vec(24, 0));
}

Decision TripCheck(MotionLimiter& lim, uint64_t s, uint64_t moveSeq = 1)
{
    return lim.Check(kT0 + 1000, s, Vec(7.2, 0), Vec(0, 0), Proto(moveSeq));
}
} // namespace

TEST(MotionLimiter, NoSessionEverStartedPassesEverythingThrough)
{
    MotionLimiter lim;
    lim.Configure(Cfg(true, 30, 60));
    EXPECT_EQ(lim.CurrentSession(), 0u);
    EXPECT_EQ(lim.Admit(0, Proto(1)).verdict, Verdict::Unchecked);
    EXPECT_EQ(lim.Check(kT0, 0, Vec(1000, 0), Vec(0, 0), Proto(1)).verdict, Verdict::Unchecked);
    lim.Record(kT0, 0, Vec(500, 0));
    EXPECT_TRUE(lim.Net(kT0, 60000) == Vec(0, 0));
    EXPECT_FALSE(lim.IsHeld());
}

TEST(MotionLimiter, DisabledNeverWithholds)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim, false);
    RecordNet24(lim, s);
    const Decision d = TripCheck(lim, s);
    EXPECT_EQ(d.verdict, Verdict::WouldTrip);
    EXPECT_FALSE(d.ceilingsApply);
    EXPECT_FALSE(lim.IsHeld());
    EXPECT_FALSE(lim.TakePendingTrip(s, 1));
}

TEST(MotionLimiter, EnabledWithholdsAndLatchesHold)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    const Decision d = TripCheck(lim, s);
    EXPECT_EQ(d.verdict, Verdict::Withhold);
    EXPECT_EQ(d.worst, Endpoint::Ra);
    EXPECT_NEAR(d.worstArcsec, 31.2, 1e-9);
    EXPECT_NEAR(d.committed.west, 24.0, 1e-9);
    EXPECT_TRUE(lim.IsHeld());
    // While held, later moves of the session are cancelled before and at the final check.
    EXPECT_EQ(lim.Admit(s, Proto(2)).verdict, Verdict::Cancel);
    EXPECT_EQ(lim.Check(kT0 + 2000, s, Vec(0, 0), Vec(0, 0), Proto(2)).verdict, Verdict::Cancel);
}

TEST(MotionLimiter, WithinLimitSendsWithCeilingsWhileEnforcing)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    const Decision d = lim.Check(kT0 + 1000, s, Vec(5, 0), Vec(0, 0), Proto(1));
    EXPECT_EQ(d.verdict, Verdict::Send);
    EXPECT_TRUE(d.ceilingsApply);
    EXPECT_FALSE(lim.IsHeld());
}

TEST(MotionLimiter, PendingTripSurvivesLimitAndWindowChanges)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 7).verdict, Verdict::Withhold);

    EXPECT_TRUE(lim.Configure(Cfg(true, 35, 60)).changed);
    EXPECT_TRUE(lim.Configure(Cfg(true, 35, 90)).changed);
    EXPECT_TRUE(lim.IsHeld());
    EXPECT_FALSE(lim.TakePendingTrip(s, 8));
    EXPECT_TRUE(lim.TakePendingTrip(s, 7));
    EXPECT_FALSE(lim.TakePendingTrip(s, 7));
}

TEST(MotionLimiter, UnchangedConfigureIsANoOp)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 3).verdict, Verdict::Withhold);

    const ConfigChange c = lim.Configure(Cfg(true, 30, 60));
    EXPECT_FALSE(c.changed);
    EXPECT_FALSE(c.releasedHold.wasHeld);
    EXPECT_TRUE(lim.IsHeld());
    EXPECT_TRUE(lim.TakePendingTrip(s, 3));
}

TEST(MotionLimiter, DisablingReleasesHoldAndDropsPendingTrip)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 3).verdict, Verdict::Withhold);
    lim.CountHeldFrame();
    lim.CountHeldFrame();

    const ConfigChange c = lim.Configure(Cfg(false, 30, 60));
    EXPECT_TRUE(c.changed);
    EXPECT_TRUE(c.releasedHold.wasHeld);
    EXPECT_EQ(c.releasedHold.heldFrames, 2);
    EXPECT_FALSE(lim.IsHeld());

    lim.Configure(Cfg(true, 30, 60));
    EXPECT_FALSE(lim.IsHeld());
    EXPECT_FALSE(lim.TakePendingTrip(s, 3));
    // The record is kept across the disable.
    EXPECT_NEAR(lim.Net(kT0 + 1000, 60000).west, 24.0, 1e-9);
}

TEST(MotionLimiter, DeactivateEndsHoldAndReportsHeldFramesOnce)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s).verdict, Verdict::Withhold);
    for (int i = 0; i < 3; i++)
        lim.CountHeldFrame();

    const HoldSummary first = lim.Deactivate();
    EXPECT_TRUE(first.wasHeld);
    EXPECT_EQ(first.heldFrames, 3);
    EXPECT_FALSE(lim.IsHeld());

    const HoldSummary second = lim.Deactivate();
    EXPECT_FALSE(second.wasHeld);
    EXPECT_EQ(second.heldFrames, 0);
    EXPECT_FALSE(lim.IsHeld());
}

TEST(MotionLimiter, PendingTripSurvivesDeactivation)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 5).verdict, Verdict::Withhold);
    lim.Deactivate();
    lim.Deactivate();
    EXPECT_TRUE(lim.TakePendingTrip(s, 5));
    EXPECT_FALSE(lim.TakePendingTrip(s, 5));
}

TEST(MotionLimiter, StaleCancelMatrix)
{
    for (int enabled = 0; enabled < 2; enabled++)
    {
        for (int eligible = 0; eligible < 2; eligible++)
        {
            for (int afterNewSession = 0; afterNewSession < 2; afterNewSession++)
            {
                MotionLimiter lim;
                lim.Configure(Cfg(enabled != 0, 30, 60));
                const uint64_t s = lim.StartSession(kT0, Ptg(10, 70), eligible ? nullptr : "RA not calibrated");
                lim.Deactivate();
                if (afterNewSession)
                    lim.StartSession(kT0 + 5000, Ptg(10, 70), nullptr);

                const Decision a = lim.Admit(s, Proto(1));
                const Decision c = lim.Check(kT0 + 6000, s, Vec(1, 0), Vec(0, 0), Proto(1));
                if (enabled && eligible)
                {
                    EXPECT_EQ(a.verdict, Verdict::Cancel) << enabled << eligible << afterNewSession;
                    EXPECT_EQ(c.verdict, Verdict::Cancel) << enabled << eligible << afterNewSession;
                }
                else
                {
                    EXPECT_EQ(a.verdict, Verdict::Unchecked) << enabled << eligible << afterNewSession;
                    EXPECT_NE(c.verdict, Verdict::Cancel) << enabled << eligible << afterNewSession;
                }
            }
        }
    }
}

TEST(MotionLimiter, IdsOlderThanThePreviousSessionAreNotCancelled)
{
    MotionLimiter lim;
    lim.Configure(Cfg(true, 30, 60));
    const uint64_t s1 = lim.StartSession(kT0, Ptg(10, 70), nullptr);
    lim.Deactivate();
    lim.StartSession(kT0, Ptg(10, 70), nullptr);
    lim.Deactivate();
    lim.StartSession(kT0, Ptg(10, 70), nullptr);
    EXPECT_EQ(lim.Admit(s1, Proto(1)).verdict, Verdict::Unchecked);
}

TEST(MotionLimiter, DeactivationBetweenAdmitAndCheckCancels)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    EXPECT_EQ(lim.Admit(s, Proto(1)).verdict, Verdict::Unchecked);
    lim.Deactivate();
    // Even a move that would break the limit is cancelled, not withheld, and holds nothing.
    EXPECT_EQ(lim.Check(kT0 + 1000, s, Vec(500, 0), Vec(0, 0), Proto(1)).verdict, Verdict::Cancel);
    lim.Record(kT0 + 1000, s, Vec(500, 0));
    EXPECT_TRUE(lim.Net(kT0 + 1000, 60000) == Vec(0, 0));
    EXPECT_FALSE(lim.IsHeld());
    EXPECT_FALSE(lim.TakePendingTrip(s, 1));
}

TEST(MotionLimiter, DisableBetweenAdmitAndCheckSendsWithoutCeiling)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    EXPECT_EQ(lim.Admit(s, Proto(1)).verdict, Verdict::Unchecked);
    lim.Configure(Cfg(false, 30, 60));

    const Decision within = lim.Check(kT0 + 1000, s, Vec(1, 0), Vec(0, 0), Proto(1));
    EXPECT_EQ(within.verdict, Verdict::Send);
    EXPECT_FALSE(within.ceilingsApply);

    const Decision beyond = TripCheck(lim, s, 2);
    EXPECT_EQ(beyond.verdict, Verdict::WouldTrip);
    EXPECT_FALSE(beyond.ceilingsApply);
    EXPECT_FALSE(lim.IsHeld());
}

TEST(MotionLimiter, NewSessionReleasesHoldButKeepsRecord)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 4).verdict, Verdict::Withhold);
    lim.CountHeldFrame();
    lim.Deactivate();

    const uint64_t s2 = lim.StartSession(kT0 + 2000, Ptg(10, 70), nullptr);
    EXPECT_GT(s2, s);
    EXPECT_FALSE(lim.IsHeld());
    EXPECT_FALSE(lim.TakePendingTrip(s, 4));
    EXPECT_NEAR(lim.Net(kT0 + 2000, 60000).west, 24.0, 1e-9);
    // The released hold does not leak into the new session's summary.
    EXPECT_FALSE(lim.Deactivate().wasHeld);
}

TEST(MotionLimiter, DisconnectClearsRecordAndHold)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    ASSERT_EQ(TripCheck(lim, s, 4).verdict, Verdict::Withhold);
    lim.CountHeldFrame();

    const HoldSummary h = lim.Disconnect();
    EXPECT_TRUE(h.wasHeld);
    EXPECT_EQ(h.heldFrames, 1);
    EXPECT_FALSE(lim.IsHeld());
    EXPECT_TRUE(lim.Net(kT0 + 1000, 60000) == Vec(0, 0));
    EXPECT_FALSE(lim.TakePendingTrip(s, 4));
    EXPECT_FALSE(lim.Disconnect().wasHeld);
}

TEST(MotionLimiter, ClearRecordForgetsMotion)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    lim.ClearRecord();
    EXPECT_TRUE(lim.Net(kT0 + 1000, 60000) == Vec(0, 0));
}

TEST(MotionLimiter, SlewBeyondFiveArcminClearsRecord)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    RecordNet24(lim, s);
    lim.Deactivate();
    lim.SetStopPointing(Ptg(10, 70));
    lim.StartSession(kT0 + 2000, Ptg(10, 70.2), nullptr);
    EXPECT_TRUE(lim.Net(kT0 + 2000, 60000) == Vec(0, 0));
}

TEST(MotionLimiter, SmallOrUnknownPointingChangeKeepsRecord)
{
    {
        MotionLimiter lim;
        const uint64_t s = StartEnabled(lim);
        RecordNet24(lim, s);
        lim.Deactivate();
        lim.SetStopPointing(Ptg(10, 70));
        lim.StartSession(kT0 + 2000, Ptg(10, 70.05), nullptr); // 3 arc-minutes
        EXPECT_NEAR(lim.Net(kT0 + 2000, 60000).west, 24.0, 1e-9);
    }
    {
        MotionLimiter lim;
        const uint64_t s = StartEnabled(lim);
        RecordNet24(lim, s);
        lim.Deactivate();
        lim.SetStopPointing(Pointing()); // unknown stop pointing
        lim.StartSession(kT0 + 2000, Ptg(10, 75), nullptr);
        EXPECT_NEAR(lim.Net(kT0 + 2000, 60000).west, 24.0, 1e-9);
    }
    {
        MotionLimiter lim;
        const uint64_t s = StartEnabled(lim);
        RecordNet24(lim, s);
        lim.Deactivate();
        lim.SetStopPointing(Ptg(10, 70));
        lim.StartSession(kT0 + 2000, Pointing(), nullptr); // unknown new pointing
        EXPECT_NEAR(lim.Net(kT0 + 2000, 60000).west, 24.0, 1e-9);
    }
    {
        MotionLimiter lim;
        const uint64_t s = StartEnabled(lim);
        RecordNet24(lim, s);
        lim.Deactivate();
        Pointing bad = Ptg(10, 70);
        bad.decDeg = std::nan("");
        lim.SetStopPointing(bad); // non-finite pointing is as good as unknown
        lim.StartSession(kT0 + 2000, Ptg(10, 75), nullptr);
        EXPECT_NEAR(lim.Net(kT0 + 2000, 60000).west, 24.0, 1e-9);
    }
}

TEST(MotionLimiter, IneligibleSessionSendsAndRecordsNothing)
{
    MotionLimiter lim;
    lim.Configure(Cfg(true, 30, 60));
    const uint64_t s = lim.StartSession(kT0, Ptg(10, 70), "AO configured");
    EXPECT_FALSE(lim.SessionEligible());
    EXPECT_EQ(lim.IneligibleReason(), "AO configured");
    EXPECT_EQ(lim.Admit(s, Proto(1)).verdict, Verdict::Unchecked);
    lim.Record(kT0, s, Vec(24, 0));
    EXPECT_TRUE(lim.Net(kT0, 60000) == Vec(0, 0));
    const Decision d = lim.Check(kT0 + 1000, s, Vec(500, 0), Vec(0, 0), Proto(1));
    EXPECT_EQ(d.verdict, Verdict::Unchecked);
    EXPECT_FALSE(d.ceilingsApply);
    EXPECT_FALSE(lim.IsHeld());
}

TEST(MotionLimiter, EligibleSessionReportsNoReason)
{
    MotionLimiter lim;
    StartEnabled(lim);
    EXPECT_TRUE(lim.SessionEligible());
    EXPECT_EQ(lim.IneligibleReason(), "");
}

TEST(MotionLimiter, DecisionCarriesConfigAndSession)
{
    MotionLimiter lim;
    lim.Configure(Cfg(true, 42.5, 90));
    const uint64_t s = lim.StartSession(kT0, Ptg(10, 70), nullptr);
    Decision proto = Proto(9);
    proto.kind = MoveKind::Deduced;
    proto.frameNumber = 17;
    proto.raMs = 120;
    proto.raDir = AxisDir::West;
    const Decision d = lim.Check(kT0, s, Vec(1, 0), Vec(0, 1), proto);
    EXPECT_EQ(d.session, s);
    EXPECT_EQ(d.limitArcsec, 42.5);
    EXPECT_EQ(d.windowSec, 90);
    EXPECT_EQ(d.moveSeq, 9u);
    EXPECT_EQ(d.kind, MoveKind::Deduced);
    EXPECT_EQ(d.frameNumber, 17);
    EXPECT_EQ(d.raMs, 120);
    EXPECT_EQ(d.raDir, AxisDir::West);
}

TEST(MotionLimiter, RecordIgnoresSessionsThatAreNotTheActiveOne)
{
    MotionLimiter lim;
    const uint64_t s = StartEnabled(lim);
    lim.Record(kT0, s + 1, Vec(10, 0)); // unknown session
    lim.Deactivate();
    lim.Record(kT0, s, Vec(10, 0)); // inactive
    EXPECT_TRUE(lim.Net(kT0, 60000) == Vec(0, 0));
}

TEST(MotionLimiter, WindowComesFromConfiguration)
{
    MotionLimiter lim;
    lim.Configure(Cfg(true, 30, 10));
    const uint64_t s = lim.StartSession(kT0, Ptg(10, 70), nullptr);
    lim.Record(kT0, s, Vec(24, 0));
    // 20 s later the 24 arc-second move is outside the 10 s window.
    const Decision d = lim.Check(kT0 + 20000, s, Vec(7.2, 0), Vec(0, 0), Proto(1));
    EXPECT_EQ(d.verdict, Verdict::Send);
    EXPECT_NEAR(d.committed.west, 0.0, 1e-9);
}
