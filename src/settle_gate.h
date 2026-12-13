#ifndef SETTLE_GATE_H
#define SETTLE_GATE_H

// Holds back a settle success decided on a frame whose guide move is still outstanding. The
// motion limit decides that move on the worker thread, so the success may only be reported once
// the move has completed: a withheld move fails the settle instead, and so does a move cancelled
// because its guiding session ended before it ran. Each deferral is resolved at most once, and
// only by the move it waits for.

#include <cstdint>

namespace MotionLimit
{

// How the motion limit resolved a move
enum class MoveOutcome
{
    Completed, // sent, or allowed to run without a check
    Withheld, // the limit refused it
    Cancelled // its session had ended, or guiding was held, so nothing was sent
};

enum class GateAction
{
    None,
    Succeed,
    FailWithheld,
    FailCancelled
};

class SettleGate
{
public:
    // Success waits for the completion of this move. Returns false, and changes nothing, if a
    // deferral is already pending.
    bool Defer(uint64_t moveSeq)
    {
        if (m_pending)
            return false;
        m_pending = true;
        m_moveSeq = moveSeq;
        return true;
    }

    bool Pending() const { return m_pending; }

    // For the deferred move: a failure if it was withheld or cancelled, else Succeed, and the
    // deferral is resolved. None for any other move or when nothing is pending.
    GateAction OnMoveDecided(uint64_t moveSeq, MoveOutcome outcome)
    {
        if (!m_pending || moveSeq != m_moveSeq)
            return GateAction::None;
        Clear();
        switch (outcome)
        {
        case MoveOutcome::Withheld:
            return GateAction::FailWithheld;
        case MoveOutcome::Cancelled:
            return GateAction::FailCancelled;
        case MoveOutcome::Completed:
            break;
        }
        return GateAction::Succeed;
    }

    void Clear()
    {
        m_pending = false;
        m_moveSeq = 0;
    }

private:
    bool m_pending = false;
    uint64_t m_moveSeq = 0;
};

} // namespace MotionLimit

#endif
