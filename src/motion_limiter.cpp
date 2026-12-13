#include "motion_limiter.h"

#include <cmath>

namespace MotionLimit
{

namespace
{
    // A mount slewed farther than this between sessions is looking at a different field.
    const double kSlewResetDeg = 5.0 / 60.0;

    bool UsablePointing(const Pointing& p)
    {
        return p.valid && std::isfinite(p.raHours) && std::isfinite(p.decDeg);
    }
} // namespace

bool MotionLimiter::IsActiveSessionLocked(uint64_t session) const
{
    return m_active && session != 0 && session == m_lastSessionId;
}

bool MotionLimiter::WasEligibleLocked(uint64_t session) const
{
    if (session == 0)
        return false;
    if (session == m_lastSessionId)
        return m_eligible;
    if (session == m_previousSessionId)
        return m_previousEligible;
    return false;
}

bool MotionLimiter::ShouldCancelLocked(uint64_t session) const
{
    if (session == 0)
        return false;
    if (m_config.enabled && WasEligibleLocked(session) && !IsActiveSessionLocked(session))
        return true;
    // Enforcing: the limit is on and the session it applies to is held.
    return m_config.enabled && IsActiveSessionLocked(session) && m_eligible && m_held;
}

HoldSummary MotionLimiter::ReleaseHoldLocked()
{
    HoldSummary s;
    s.wasHeld = m_held;
    s.heldFrames = m_heldFrames;
    s.session = m_lastSessionId;
    m_held = false;
    m_heldFrames = 0;
    return s;
}

void MotionLimiter::ClearRecordLocked()
{
    m_record.Clear();
    ++m_recordEpoch;
}

Decision MotionLimiter::Stamp(uint64_t session, Decision d) const
{
    d.session = session;
    d.recordEpoch = m_recordEpoch;
    d.algorithmsConsumed = false;
    d.limitArcsec = m_config.limitArcsec;
    d.windowSec = m_config.windowSec;
    d.ceilingsApply = false;
    d.worstArcsec = 0;
    d.worst = Endpoint::None;
    d.committed = MotionVec();
    return d;
}

ConfigChange MotionLimiter::Configure(const Config& cfg)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    ConfigChange change;
    if (cfg == m_config)
        return change;
    change.changed = true;
    const bool disabling = m_config.enabled && !cfg.enabled;
    m_config = cfg;
    if (disabling)
    {
        change.releasedHold = ReleaseHoldLocked();
        m_tripPending = false;
    }
    return change;
}

Config MotionLimiter::GetConfig() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_config;
}

uint64_t MotionLimiter::StartSession(const Pointing& start, const char *ineligibleReason)
{
    std::lock_guard<std::mutex> lock(m_mutex);

    if (UsablePointing(m_stopPointing) && UsablePointing(start) &&
        SkySeparationDeg(m_stopPointing.raHours, m_stopPointing.decDeg, start.raHours, start.decDeg) > kSlewResetDeg)
    {
        ClearRecordLocked();
    }

    m_previousSessionId = m_lastSessionId;
    m_previousEligible = m_eligible;
    ++m_lastSessionId;
    m_active = true;
    m_eligible = ineligibleReason == nullptr;
    m_ineligibleReason = ineligibleReason ? ineligibleReason : "";

    ReleaseHoldLocked();
    m_tripPending = false;

    // Until the next stop reports where the mount ended up, the best known position is where this
    // session began; an unknown start leaves nothing to compare with.
    m_stopPointing = start;
    return m_lastSessionId;
}

uint64_t MotionLimiter::CurrentSession() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSessionId;
}

HoldSummary MotionLimiter::Deactivate()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_active)
        return HoldSummary();
    m_active = false;
    return ReleaseHoldLocked();
}

void MotionLimiter::SetStopPointing(const Pointing& stop)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_stopPointing = stop;
}

HoldSummary MotionLimiter::Disconnect()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    HoldSummary s;
    if (m_active)
    {
        m_active = false;
        s = ReleaseHoldLocked();
    }
    ClearRecordLocked();
    m_tripPending = false;
    m_stopPointing = Pointing();
    return s;
}

void MotionLimiter::ClearRecord()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    ClearRecordLocked();
}

Decision MotionLimiter::Admit(uint64_t session, Decision proto)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    Decision d = Stamp(session, proto);
    if (ShouldCancelLocked(session))
    {
        d.verdict = Verdict::Cancel;
        return d;
    }
    d.verdict = Verdict::Unchecked;
    d.ceilingsApply = m_config.enabled && WasEligibleLocked(session);
    return d;
}

Decision MotionLimiter::Check(int64_t tMs, uint64_t session, MotionVec ra, MotionVec dec, Decision proto)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    Decision d = Stamp(session, proto);

    if (ShouldCancelLocked(session))
    {
        d.verdict = Verdict::Cancel;
        return d;
    }
    if (!WasEligibleLocked(session))
    {
        d.verdict = Verdict::Unchecked;
        return d;
    }

    const MotionVec net = m_record.Net(tMs, static_cast<int64_t>(m_config.windowSec) * 1000);
    const EndpointCheck check = CheckPairEndpoints(net, ra, dec, m_config.limitArcsec);
    d.committed = net;
    d.worstArcsec = check.worstArcsec;
    d.worst = check.worst;

    if (check.within)
    {
        d.verdict = Verdict::Send;
        d.ceilingsApply = m_config.enabled;
    }
    else if (m_config.enabled && IsActiveSessionLocked(session))
    {
        d.verdict = Verdict::Withhold;
        m_held = true;
        m_tripPending = true;
        m_tripSession = session;
        m_tripMoveSeq = proto.moveSeq;
    }
    else
    {
        d.verdict = Verdict::WouldTrip;
    }
    return d;
}

void MotionLimiter::Record(const Decision& authorised, int64_t tMs, MotionVec m)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (authorised.verdict == Verdict::Cancel || authorised.verdict == Verdict::Withhold)
        return;
    if (authorised.recordEpoch != m_recordEpoch || !WasEligibleLocked(authorised.session))
        return;
    m_record.Add(tMs, m);
}

bool MotionLimiter::TakePendingTrip(uint64_t session, uint64_t moveSeq)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_tripPending || m_tripSession != session || m_tripMoveSeq != moveSeq)
        return false;
    m_tripPending = false;
    return true;
}

bool MotionLimiter::IsHeld() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_config.enabled && m_active && m_held;
}

void MotionLimiter::CountHeldFrame()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_config.enabled && m_active && m_held)
        ++m_heldFrames;
}

bool MotionLimiter::SessionEligible() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSessionId != 0 && m_eligible;
}

std::string MotionLimiter::IneligibleReason() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_ineligibleReason;
}

MotionVec MotionLimiter::Net(int64_t tMs, int64_t windowMs) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_record.Net(tMs, windowMs);
}

} // namespace MotionLimit
