#ifndef SETTLE_GATE_H
#define SETTLE_GATE_H

// Holds back a settle success decided on a frame whose guide move is still outstanding. The
// motion limit decides that move on the worker thread, so the success may only be reported once
// the move has completed: a withheld move fails the settle instead. Each deferral is resolved at
// most once, and only by the move it waits for.

#include <cstdint>

namespace MotionLimit
{

enum class GateAction
{
    None,
    Succeed,
    Fail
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

    // For the deferred move: Fail if it was withheld, else Succeed, and the deferral is resolved.
    // None for any other move or when nothing is pending.
    GateAction OnMoveDecided(uint64_t moveSeq, bool withheld)
    {
        if (!m_pending || moveSeq != m_moveSeq)
            return GateAction::None;
        Clear();
        return withheld ? GateAction::Fail : GateAction::Succeed;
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
