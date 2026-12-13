#include "settle_gate.h"

#include <gtest/gtest.h>

using namespace MotionLimit;

TEST(SettleGate, WithheldDeferredMoveFailsOnce)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_TRUE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Withheld), GateAction::FailWithheld);
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Withheld), GateAction::None);
}

TEST(SettleGate, AcceptedDeferredMoveSucceedsOnce)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Completed), GateAction::Succeed);
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Completed), GateAction::None);
}

// A move cancelled because its session ended (guiding stopped or the mount disconnected) never
// confirmed the settle, so the settle fails rather than succeeding.
TEST(SettleGate, CancelledDeferredMoveFailsOnce)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Cancelled), GateAction::FailCancelled);
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Cancelled), GateAction::None);
}

TEST(SettleGate, UnrelatedMoveIsIgnored)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_EQ(gate.OnMoveDecided(6, MoveOutcome::Withheld), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(6, MoveOutcome::Cancelled), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(6, MoveOutcome::Completed), GateAction::None);
    EXPECT_TRUE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Completed), GateAction::Succeed);
}

TEST(SettleGate, ClearDropsPendingDecision)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    gate.Clear();
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Withheld), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Completed), GateAction::None);
}

TEST(SettleGate, PendingDeferralIsNotReplaced)
{
    SettleGate gate;
    EXPECT_TRUE(gate.Defer(7));
    EXPECT_FALSE(gate.Defer(8));
    EXPECT_EQ(gate.OnMoveDecided(8, MoveOutcome::Withheld), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(7, MoveOutcome::Completed), GateAction::Succeed);
}

TEST(SettleGate, NothingIsPendingBeforeADeferral)
{
    SettleGate gate;
    EXPECT_FALSE(gate.Pending());
    EXPECT_EQ(gate.OnMoveDecided(0, MoveOutcome::Withheld), GateAction::None);
    EXPECT_EQ(gate.OnMoveDecided(1, MoveOutcome::Completed), GateAction::None);
}
