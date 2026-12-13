#include "guide_motion_limit.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <ostream>

using namespace MotionLimit;

namespace MotionLimit
{
// Readable failure output for EXPECT_EQ on vectors.
void PrintTo(const MotionVec& m, std::ostream *os)
{
    *os << "{west " << m.west << ", south " << m.south << "}";
}
}

namespace
{
MotionVec Vec(double west, double south)
{
    MotionVec m;
    m.west = west;
    m.south = south;
    return m;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

EligibilityInputs C11Inputs()
{
    EligibilityInputs in;
    in.isPrimaryScope = true;
    in.aoConfigured = false;
    in.raCalibrated = true;
    in.raRatePxPerMs = 0.006537;
    in.cameraPresent = true;
    in.pixelSizeUm = 5.89;
    in.focalLengthMm = 1960;
    in.binning = 1;
    return in;
}
}

TEST(GuideMotionRecord, NetSumsOnlyEntriesInsideTheWindow)
{
    GuideMotionRecord r;
    r.Add(0, { 10, 0 });
    r.Add(30000, { 0, 5 });
    EXPECT_EQ(r.Net(65000, 60000), Vec(0, 5));
}

TEST(GuideMotionRecord, EntryExactlyAtWindowEdgeIsExcluded)
{
    GuideMotionRecord r;
    r.Add(0, { 10, 3 });
    EXPECT_EQ(r.Net(60000, 60000), Vec(0, 0));
}

TEST(GuideMotionRecord, EntriesOlderThanTenMinutesAreDropped)
{
    GuideMotionRecord r;
    r.Add(0, { 10, 0 });
    r.Add(600001, { 0, 7 });
    EXPECT_EQ(r.Net(600001, 700000), Vec(0, 7));
}

TEST(GuideMotionRecord, OppositeMovesCancel)
{
    GuideMotionRecord r;
    r.Add(1000, { 12, 0 });
    r.Add(2000, { -12, 0 });
    EXPECT_EQ(Magnitude(r.Net(3000, 60000)), 0.0);
}

TEST(GuideMotionRecord, NonFiniteMotionIsIgnored)
{
    GuideMotionRecord r;
    r.Add(1000, { kNaN, 0 });
    r.Add(2000, { kInf, 0 });
    EXPECT_TRUE(r.Empty());
}

TEST(GuideMotionRecord, ClearEmptiesTheRecord)
{
    GuideMotionRecord r;
    r.Add(1000, { 1, 1 });
    EXPECT_FALSE(r.Empty());
    r.Clear();
    EXPECT_TRUE(r.Empty());
    EXPECT_EQ(r.Net(2000, 60000), Vec(0, 0));
}

TEST(CheckPairEndpoints, RaHalfAloneEndsOutside)
{
    EndpointCheck c = CheckPairEndpoints({ 0, 24 }, { 20, 0 }, { 0, -10 }, 30);
    EXPECT_FALSE(c.within);
    EXPECT_NEAR(c.worstArcsec, 31.241, 0.001);
    EXPECT_EQ(c.worst, Endpoint::Ra);
}

TEST(CheckPairEndpoints, OnlyTheCombinedEndpointEndsOutside)
{
    // RA-only ends at (24,17) = 29.41, Dec-only at (17,-19) = 25.50, both at (24,-19) = 30.61
    EndpointCheck c = CheckPairEndpoints({ 17, 17 }, { 7, 0 }, { 0, -36 }, 30);
    EXPECT_FALSE(c.within);
    EXPECT_NEAR(c.worstArcsec, 30.61, 0.01);
    EXPECT_EQ(c.worst, Endpoint::Both);
}

TEST(CheckPairEndpoints, AcceptsWhenAllEndpointsInside)
{
    EndpointCheck c = CheckPairEndpoints({ 0, 10 }, { 5, 0 }, { 0, 5 }, 30);
    EXPECT_TRUE(c.within);
}

TEST(CheckPairEndpoints, LimitIsInclusive)
{
    EndpointCheck c = CheckPairEndpoints({ 0, 0 }, { 30, 0 }, { 0, 0 }, 30);
    EXPECT_TRUE(c.within);
}

TEST(CheckPairEndpoints, NonFiniteMotionIsNeverWithin)
{
    const MotionVec zero = Vec(0, 0);
    const MotionVec nanVec = Vec(kNaN, 0);
    const MotionVec infVec = Vec(kInf, 0);

    EndpointCheck c = CheckPairEndpoints(zero, nanVec, zero, 30);
    EXPECT_FALSE(c.within);
    EXPECT_EQ(c.worstArcsec, kInf);
    EXPECT_EQ(c.worst, Endpoint::Ra);

    c = CheckPairEndpoints(zero, zero, nanVec, 30);
    EXPECT_FALSE(c.within);
    EXPECT_EQ(c.worstArcsec, kInf);
    EXPECT_EQ(c.worst, Endpoint::Dec);

    c = CheckPairEndpoints(nanVec, zero, zero, 30);
    EXPECT_FALSE(c.within);
    EXPECT_EQ(c.worstArcsec, kInf);

    c = CheckPairEndpoints(zero, infVec, zero, 30);
    EXPECT_FALSE(c.within);
    EXPECT_EQ(c.worstArcsec, kInf);
    EXPECT_EQ(c.worst, Endpoint::Ra);

    EXPECT_FALSE(CheckPairEndpoints(zero, zero, zero, kNaN).within);
}

TEST(SkySeparation, WrapsAcrossZeroHoursRa)
{
    EXPECT_NEAR(SkySeparationDeg(23.99, 0, 0.01, 0), 0.3, 1e-4);
}

TEST(SkySeparation, RaDifferenceShrinksAtHighDec)
{
    // 12 h of RA at 89 deg dec is a path over the pole: 2 * (90 - 89) deg
    EXPECT_NEAR(SkySeparationDeg(1, 89, 13, 89), 2.0, 1e-4);
}

TEST(SkySeparation, FiveArcminBoundary)
{
    const double fiveArcmin = 5.0 / 60.0;
    EXPECT_LT(SkySeparationDeg(10, 70, 10, 70 + 4.9 / 60.0), fiveArcmin);
    EXPECT_GT(SkySeparationDeg(10, 70, 10, 70 + 5.1 / 60.0), fiveArcmin);
}

TEST(MotionEligibility, MissingFocalLengthIsImageScaleUnknown)
{
    EligibilityInputs in = C11Inputs();
    in.focalLengthMm = 0;
    EXPECT_STREQ(MotionEligibility(in), "image scale unknown");
    EXPECT_EQ(PixelScaleArcsec(in), 0.0);
}

TEST(MotionEligibility, MissingPixelSizeOrCameraIsImageScaleUnknown)
{
    EligibilityInputs in = C11Inputs();
    in.pixelSizeUm = 0;
    EXPECT_STREQ(MotionEligibility(in), "image scale unknown");
    EXPECT_EQ(PixelScaleArcsec(in), 0.0);

    in = C11Inputs();
    in.cameraPresent = false;
    EXPECT_STREQ(MotionEligibility(in), "image scale unknown");
    EXPECT_EQ(PixelScaleArcsec(in), 0.0);

    in = C11Inputs();
    in.binning = 0;
    EXPECT_STREQ(MotionEligibility(in), "image scale unknown");
    EXPECT_EQ(PixelScaleArcsec(in), 0.0);
}

TEST(MotionEligibility, AoConfiguredIsIneligible)
{
    EligibilityInputs in = C11Inputs();
    in.aoConfigured = true;
    EXPECT_STREQ(MotionEligibility(in), "AO configured");
}

TEST(MotionEligibility, NonPrimaryScopeIsIneligible)
{
    EligibilityInputs in = C11Inputs();
    in.isPrimaryScope = false;
    EXPECT_STREQ(MotionEligibility(in), "not the primary scope");
}

TEST(MotionEligibility, UncalibratedOrInvalidRaRateIsIneligible)
{
    EligibilityInputs in = C11Inputs();
    in.raCalibrated = false;
    EXPECT_STREQ(MotionEligibility(in), "RA not calibrated");

    for (double rate : { 0.0, -1.0, kNaN })
    {
        in = C11Inputs();
        in.raRatePxPerMs = rate;
        EXPECT_STREQ(MotionEligibility(in), "RA not calibrated") << "rate " << rate;
    }
}

TEST(MotionEligibility, C11ProfileIsEligible)
{
    EligibilityInputs in = C11Inputs();
    EXPECT_EQ(MotionEligibility(in), nullptr);
    EXPECT_NEAR(PixelScaleArcsec(in), 0.620, 0.001);
}
