#include "settle_gate.h"

#include <gtest/gtest.h>

using namespace MotionLimit;

TEST(SettleGate, WithheldDeferredMoveFailsOnce)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_TRUE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, true), GateAction::Fail);
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, true), GateAction::None);
}

TEST(SettleGate, AcceptedDeferredMoveSucceedsOnce)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_EQ(gate.OnMoveDecided(7, false), GateAction::Succeed);
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, false), GateAction::None);
}

TEST(SettleGate, UnrelatedMoveIsIgnored)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_EQ(gate.OnMoveDecided(6, true), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(6, false), GateAction::None);
    EXPECT_TRUE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, false), GateAction::Succeed);
}

TEST(SettleGate, ClearDropsPendingDecision)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    gate.Clear();
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, true), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(7, false), GateAction::None);
}

TEST(SettleGate, PendingDeferralIsNotReplaced)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_FALSE(gate.Defer(8));
    EXPECT_EQ(gate.OnMoveDecided(8, true), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(7, false), GateAction::Succeed);
}

TEST(SettleGate, NothingIsPendingBeforeADeferral)
{
    SettleGate gate;
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(0, true), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(1, false), GateAction::None);
}
