#include "pulse_policy.h"

#include <gtest/gtest.h>

#include <cmath>

using namespace MotionLimit;

namespace
{
MotionVec Vec(double west, double south)
{
    MotionVec m;
    m.west = west;
    m.south = south;
    return m;
}

AxisPulseDecision Decision(int durationMs, bool limited, bool suppressedByMode)
{
    AxisPulseDecision d;
    d.durationMs = durationMs;
    d.limited = limited;
    d.suppressedByMode = suppressedByMode;
    return d;
}

BacklashDecision Backlash(int extraMs, bool updatesLastDirection, AxisDir newLastDir)
{
    BacklashDecision d;
    d.extraMs = extraMs;
    d.updatesLastDirection = updatesLastDirection;
    d.newLastDir = newLastDir;
    return d;
}

bool SameDecision(const AxisPulseDecision& a, const AxisPulseDecision& b)
{
    return a.durationMs == b.durationMs && a.limited == b.limited && a.suppressedByMode == b.suppressedByMode;
}

bool SameBacklash(const BacklashDecision& a, const BacklashDecision& b)
{
    return a.extraMs == b.extraMs && a.updatesLastDirection == b.updatesLastDirection && a.newLastDir == b.newLastDir;
}
}

TEST(RaPulsePolicy, ClipsAlgorithmMovesToMax)
{
    EXPECT_TRUE(SameDecision(RaPulsePolicy(2500, true, 1000), Decision(1000, true, false)));
}

TEST(RaPulsePolicy, RecoveryMovesAreNotClipped)
{
    EXPECT_TRUE(SameDecision(RaPulsePolicy(3212, false, 1000), Decision(3212, false, false)));
}

TEST(RaPulsePolicy, MoveAtTheMaximumIsNotLimited)
{
    EXPECT_TRUE(SameDecision(RaPulsePolicy(1000, true, 1000), Decision(1000, false, false)));
}

// Expected values are the rules Scope::MoveAxis applied before they were extracted: an
// algorithm move in a direction the Dec guide mode forbids becomes 0 and is never "limited";
// otherwise a duration above the maximum is clipped and reported as limited; any other move
// passes through untouched.
TEST(DecPulsePolicy, MatchesPreviousMoveAxisRulesForAllModes)
{
    struct Case
    {
        AxisDir dir;
        DecPermit permit;
        int requestedMs;
        bool algoMove;
        int durationMs;
        bool limited;
        bool suppressedByMode;
    };
    const Case cases[] = {
        { AxisDir::North, DecPermit::Both, 0, true, 0, false, false },
        { AxisDir::North, DecPermit::Both, 0, false, 0, false, false },
        { AxisDir::North, DecPermit::Both, 300, true, 300, false, false },
        { AxisDir::North, DecPermit::Both, 300, false, 300, false, false },
        { AxisDir::North, DecPermit::Both, 800, true, 750, true, false },
        { AxisDir::North, DecPermit::Both, 800, false, 800, false, false },
        { AxisDir::North, DecPermit::Both, 3000, true, 750, true, false },
        { AxisDir::North, DecPermit::Both, 3000, false, 3000, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 0, true, 0, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 0, false, 0, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 300, true, 300, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 300, false, 300, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 800, true, 750, true, false },
        { AxisDir::North, DecPermit::NorthOnly, 800, false, 800, false, false },
        { AxisDir::North, DecPermit::NorthOnly, 3000, true, 750, true, false },
        { AxisDir::North, DecPermit::NorthOnly, 3000, false, 3000, false, false },
        { AxisDir::North, DecPermit::SouthOnly, 0, true, 0, false, true },
        { AxisDir::North, DecPermit::SouthOnly, 0, false, 0, false, false },
        { AxisDir::North, DecPermit::SouthOnly, 300, true, 0, false, true },
        { AxisDir::North, DecPermit::SouthOnly, 300, false, 300, false, false },
        { AxisDir::North, DecPermit::SouthOnly, 800, true, 0, false, true },
        { AxisDir::North, DecPermit::SouthOnly, 800, false, 800, false, false },
        { AxisDir::North, DecPermit::SouthOnly, 3000, true, 0, false, true },
        { AxisDir::North, DecPermit::SouthOnly, 3000, false, 3000, false, false },
        { AxisDir::North, DecPermit::None, 0, true, 0, false, true },
        { AxisDir::North, DecPermit::None, 0, false, 0, false, false },
        { AxisDir::North, DecPermit::None, 300, true, 0, false, true },
        { AxisDir::North, DecPermit::None, 300, false, 300, false, false },
        { AxisDir::North, DecPermit::None, 800, true, 0, false, true },
        { AxisDir::North, DecPermit::None, 800, false, 800, false, false },
        { AxisDir::North, DecPermit::None, 3000, true, 0, false, true },
        { AxisDir::North, DecPermit::None, 3000, false, 3000, false, false },
        { AxisDir::South, DecPermit::Both, 0, true, 0, false, false },
        { AxisDir::South, DecPermit::Both, 0, false, 0, false, false },
        { AxisDir::South, DecPermit::Both, 300, true, 300, false, false },
        { AxisDir::South, DecPermit::Both, 300, false, 300, false, false },
        { AxisDir::South, DecPermit::Both, 800, true, 750, true, false },
        { AxisDir::South, DecPermit::Both, 800, false, 800, false, false },
        { AxisDir::South, DecPermit::Both, 3000, true, 750, true, false },
        { AxisDir::South, DecPermit::Both, 3000, false, 3000, false, false },
        { AxisDir::South, DecPermit::NorthOnly, 0, true, 0, false, true },
        { AxisDir::South, DecPermit::NorthOnly, 0, false, 0, false, false },
        { AxisDir::South, DecPermit::NorthOnly, 300, true, 0, false, true },
        { AxisDir::South, DecPermit::NorthOnly, 300, false, 300, false, false },
        { AxisDir::South, DecPermit::NorthOnly, 800, true, 0, false, true },
        { AxisDir::South, DecPermit::NorthOnly, 800, false, 800, false, false },
        { AxisDir::South, DecPermit::NorthOnly, 3000, true, 0, false, true },
        { AxisDir::South, DecPermit::NorthOnly, 3000, false, 3000, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 0, true, 0, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 0, false, 0, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 300, true, 300, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 300, false, 300, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 800, true, 750, true, false },
        { AxisDir::South, DecPermit::SouthOnly, 800, false, 800, false, false },
        { AxisDir::South, DecPermit::SouthOnly, 3000, true, 750, true, false },
        { AxisDir::South, DecPermit::SouthOnly, 3000, false, 3000, false, false },
        { AxisDir::South, DecPermit::None, 0, true, 0, false, true },
        { AxisDir::South, DecPermit::None, 0, false, 0, false, false },
        { AxisDir::South, DecPermit::None, 300, true, 0, false, true },
        { AxisDir::South, DecPermit::None, 300, false, 300, false, false },
        { AxisDir::South, DecPermit::None, 800, true, 0, false, true },
        { AxisDir::South, DecPermit::None, 800, false, 800, false, false },
        { AxisDir::South, DecPermit::None, 3000, true, 0, false, true },
        { AxisDir::South, DecPermit::None, 3000, false, 3000, false, false },
    };
    for (const Case& c : cases)
    {
        SCOPED_TRACE(::testing::Message() << "dir " << (c.dir == AxisDir::North ? "N" : "S") << " permit "
                                          << static_cast<int>(c.permit) << " requested " << c.requestedMs << " algo "
                                          << c.algoMove);
        const AxisPulseDecision got = DecPulsePolicy(c.dir, c.requestedMs, c.algoMove, c.permit, 750);
        EXPECT_TRUE(SameDecision(got, Decision(c.durationMs, c.limited, c.suppressedByMode)))
            << "got " << got.durationMs << " limited " << got.limited << " suppressed " << got.suppressedByMode;
    }
}

TEST(BacklashRule, AddsPulseOnReversal)
{
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, 1.0, AxisDir::North), Backlash(333, true, AxisDir::South)));
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, -1.0, AxisDir::South), Backlash(333, true, AxisDir::North)));
}

TEST(BacklashRule, NoPulseWithoutReversal)
{
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, 1.0, AxisDir::South), Backlash(0, true, AxisDir::South)));
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, -1.0, AxisDir::North), Backlash(0, true, AxisDir::North)));
}

TEST(BacklashRule, FirstMoveSetsDirectionWithoutPulse)
{
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, 1.0, AxisDir::None), Backlash(0, true, AxisDir::South)));
    EXPECT_TRUE(SameBacklash(BacklashRule(true, true, 333, -1.0, AxisDir::None), Backlash(0, true, AxisDir::North)));
}

TEST(BacklashRule, EarlyReturnsLeaveDirectionUnchanged)
{
    EXPECT_FALSE(BacklashRule(false, true, 333, 1.0, AxisDir::North).updatesLastDirection);
    EXPECT_FALSE(BacklashRule(true, false, 333, 1.0, AxisDir::North).updatesLastDirection);
    EXPECT_FALSE(BacklashRule(true, true, 0, 1.0, AxisDir::North).updatesLastDirection);
    EXPECT_FALSE(BacklashRule(true, true, -5, 1.0, AxisDir::North).updatesLastDirection);
    EXPECT_FALSE(BacklashRule(true, true, 333, 0.0, AxisDir::North).updatesLastDirection);
    // None of them adds a pulse either.
    EXPECT_EQ(0, BacklashRule(false, true, 333, 1.0, AxisDir::North).extraMs);
    EXPECT_EQ(0, BacklashRule(true, false, 333, 1.0, AxisDir::North).extraMs);
    EXPECT_EQ(0, BacklashRule(true, true, 0, 1.0, AxisDir::North).extraMs);
    EXPECT_EQ(0, BacklashRule(true, true, 333, 0.0, AxisDir::North).extraMs);
}

namespace
{
// A rig with 1 px/s RA and Dec rates and 1 arcsec/px, so milliseconds map to arcseconds / 1000.
PreviewInputs BaseInputs()
{
    PreviewInputs in;
    in.raMs = 0;
    in.raDir = AxisDir::West;
    in.decMs = 0;
    in.decDir = AxisDir::South;
    in.yDistance = 1.0;
    in.guideOutputEnabled = true;
    in.maxRaMs = 2500;
    in.maxDecMs = 2500;
    in.permit = DecPermit::Both;
    in.useBlc = true;
    in.blcActive = true;
    in.blcPulseMs = 333;
    in.blcLastDir = AxisDir::South;
    in.raRatePxPerMs = 0.001;
    in.decRatePxPerMs = 0.001;
    in.decCalibrated = true;
    in.arcsecPerPx = 1.0;
    return in;
}
}

TEST(PreviewPulsePair, CompensationIsAddedBeforeClipping)
{
    PreviewInputs in = BaseInputs();
    in.decMs = 2400;
    in.decDir = AxisDir::South;
    in.yDistance = 1.0;

    in.blcLastDir = AxisDir::North;
    EXPECT_EQ(2500, PreviewPulsePair(in).decMs);

    in.blcLastDir = AxisDir::South;
    EXPECT_EQ(2400, PreviewPulsePair(in).decMs);
}

TEST(PreviewPulsePair, GuideOutputDisabledYieldsZero)
{
    PreviewInputs in = BaseInputs();
    in.raMs = 800;
    in.decMs = 800;
    in.guideOutputEnabled = false;
    const PulsePairPreview p = PreviewPulsePair(in);
    EXPECT_EQ(0, p.raMs);
    EXPECT_EQ(0, p.decMs);
    EXPECT_EQ(Vec(0, 0), p.ra);
    EXPECT_EQ(Vec(0, 0), p.dec);
}

TEST(PreviewPulsePair, SignsFollowDirections)
{
    PreviewInputs in = BaseInputs();
    in.raMs = 1000;
    in.decMs = 1000;

    in.raDir = AxisDir::West;
    in.decDir = AxisDir::South;
    PulsePairPreview p = PreviewPulsePair(in);
    EXPECT_NEAR(1.0, p.ra.west, 1e-9);
    EXPECT_NEAR(0.0, p.ra.south, 1e-9);
    EXPECT_NEAR(1.0, p.dec.south, 1e-9);
    EXPECT_NEAR(0.0, p.dec.west, 1e-9);

    in.raDir = AxisDir::East;
    in.decDir = AxisDir::North;
    in.yDistance = -1.0;
    in.blcLastDir = AxisDir::North;
    p = PreviewPulsePair(in);
    EXPECT_NEAR(-1.0, p.ra.west, 1e-9);
    EXPECT_NEAR(-1.0, p.dec.south, 1e-9);
}

TEST(PreviewPulsePair, UncalibratedDecContributesNoMotion)
{
    PreviewInputs in = BaseInputs();
    in.decMs = 1000;
    in.decCalibrated = false;
    const PulsePairPreview p = PreviewPulsePair(in);
    EXPECT_EQ(Vec(0, 0), p.dec);
}

TEST(PreviewPulsePair, DecModeSuppressionZeroesTheDecHalf)
{
    PreviewInputs in = BaseInputs();
    in.decMs = 1000;
    in.decDir = AxisDir::South;
    in.permit = DecPermit::NorthOnly;
    const PulsePairPreview p = PreviewPulsePair(in);
    EXPECT_EQ(0, p.decMs);
    EXPECT_EQ(Vec(0, 0), p.dec);
}

TEST(PreviewPulsePair, RaIsClippedToItsMaximum)
{
    PreviewInputs in = BaseInputs();
    in.raMs = 4000;
    in.maxRaMs = 1000;
    EXPECT_EQ(1000, PreviewPulsePair(in).raMs);
}

TEST(PreviewPulsePair, OppositeNetWithRaCannotBeAcceptedWhenClippedPairExceeds)
{
    // RA West at its 1000 ms maximum is worth 7", Dec North requested at 3000 ms is clipped to
    // 2500 ms, worth 36". The unclipped Dec pulse would be worth 43.2", so the preview must use
    // the clipped duration for the pair to be judged on what would really be issued.
    PreviewInputs in = BaseInputs();
    in.raMs = 1000;
    in.raDir = AxisDir::West;
    in.maxRaMs = 1000;
    in.raRatePxPerMs = 0.007;
    in.decMs = 3000;
    in.decDir = AxisDir::North;
    in.yDistance = -1.0;
    in.blcLastDir = AxisDir::North;
    in.maxDecMs = 2500;
    in.decRatePxPerMs = 0.0144;

    const PulsePairPreview p = PreviewPulsePair(in);
    EXPECT_EQ(1000, p.raMs);
    EXPECT_EQ(2500, p.decMs);
    EXPECT_NEAR(7.0, p.ra.west, 1e-9);
    EXPECT_NEAR(-36.0, p.dec.south, 1e-9);

    // RA-only ends at (24,17) = 29.4, Dec-only at (17,-19) = 25.5, both at (24,-19) = 30.6
    const EndpointCheck check = CheckPairEndpoints(Vec(17, 17), p.ra, p.dec, 30.0);
    EXPECT_FALSE(check.within);
    EXPECT_EQ(check.worst, Endpoint::Both);
}

TEST(AxisMotion, DurationTimesRateTimesScaleSignedByDirection)
{
    // 500 ms at 0.004 px/ms is 2 px, at 1.5 arc-sec/px is 3 arc-sec
    EXPECT_EQ(Vec(3, 0), AxisMotion(AxisDir::West, 500, 0.004, 1.5));
    EXPECT_EQ(Vec(-3, 0), AxisMotion(AxisDir::East, 500, 0.004, 1.5));
    EXPECT_EQ(Vec(0, 3), AxisMotion(AxisDir::South, 500, 0.004, 1.5));
    EXPECT_EQ(Vec(0, -3), AxisMotion(AxisDir::North, 500, 0.004, 1.5));
    EXPECT_EQ(Vec(0, 0), AxisMotion(AxisDir::None, 500, 0.004, 1.5));
    EXPECT_EQ(Vec(0, 0), AxisMotion(AxisDir::West, 0, 0.004, 1.5));
}
