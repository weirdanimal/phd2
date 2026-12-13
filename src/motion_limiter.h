#ifndef MOTION_LIMITER_H
#define MOTION_LIMITER_H

// The guiding motion limit as a state machine with no dependency on wxWidgets or on PHD2
// classes. The worker thread asks it to admit, authorise and record guide moves; the main thread
// configures it, starts and ends guiding sessions and collects the trip. One mutex guards all
// state, and nothing is called back while it is held. Time is always passed in, never read.
//
// A guiding session is the span from guiding start to guiding stop. Session 0 means "no session":
// either none was ever started or the move was not tagged with one. It is never cancelled and
// never checked. The limiter remembers whether the current and the previous session were eligible
// for the limit; that is enough because only one session runs at a time and a stale move can only
// belong to the session just before.

#include "guide_motion_limit.h"
#include "pulse_policy.h"

#include <cstdint>
#include <mutex>
#include <string>
#include <type_traits>

namespace MotionLimit
{

struct Config
{
    bool enabled = false;
    double limitArcsec = 30;
    int windowSec = 60;
};

inline bool operator==(const Config& a, const Config& b)
{
    return a.enabled == b.enabled && a.limitArcsec == b.limitArcsec && a.windowSec == b.windowSec;
}

inline bool operator!=(const Config& a, const Config& b)
{
    return !(a == b);
}

struct Pointing
{
    bool valid = false;
    double raHours = 0;
    double decDeg = 0;
};

enum class Verdict : int
{
    // The move ran (or returned early) without a check: recovery, measurement, output off, zero
    // dead-reckoning, an early error, or an ineligible session. Admit's verdict for every move it
    // lets through.
    Unchecked,
    // Nothing was sent because the session is stale or the limiter is holding while enforcing.
    Cancel,
    // The move was within the limit; ceilingsApply says whether the previewed pulses are caps.
    Send,
    // The move would have broken the limit and was not sent; the hold is latched.
    Withhold,
    // The move would have broken the limit but the limit is disabled, so it was sent.
    WouldTrip
};

// Plain data: it is copied through memset-zeroed messages, so it must stay trivially copyable and
// hold no strings or other non-trivial members.
struct Decision
{
    Verdict verdict = Verdict::Unchecked;
    // Send: the previewed pulses are caps for the live pulses. Admit: the limit is enforcing for
    // the move's session, so an algorithm move that is not checked must send nothing.
    bool ceilingsApply = false;
    // A Cancel decided after the guide algorithms had already consumed the frame's measurement
    bool algorithmsConsumed = false;
    uint64_t session = 0;
    // The record generation when the move was authorised; 0 for a move never authorised
    uint64_t recordEpoch = 0;
    // When the move was authorised: the time its check measured the net against, and the time
    // its motion is recorded at
    int64_t authorisedMs = 0;
    uint64_t moveSeq = 0;
    long frameNumber = 0;
    bool lossAlreadyReported = false;
    double limitArcsec = 0;
    int windowSec = 0;
    MotionVec committed; // net motion over the window before this move
    double worstArcsec = 0; // distance of the farthest endpoint of the move from the start
    Endpoint worst = Endpoint::None;
    int raMs = 0;
    AxisDir raDir = AxisDir::None;
    int decMs = 0;
    AxisDir decDir = AxisDir::None;
};

static_assert(std::is_trivially_copyable<Decision>::value, "Decision is copied through memset-zeroed messages");

struct HoldSummary
{
    bool wasHeld = false;
    int heldFrames = 0;
    uint64_t session = 0; // the session whose hold this was
};

struct ConfigChange
{
    bool changed = false;
    HoldSummary releasedHold;
};

class MotionLimiter
{
public:
    // Unchanged configuration is a no-op. Disabling releases the hold and drops the pending trip;
    // the released hold is returned from the same lock acquisition that changed the setting.
    // The motion record is kept.
    ConfigChange Configure(const Config& cfg);
    Config GetConfig() const;

    // Begins a session and returns its ID. The record is cleared when the pointing stored at the
    // last stop and this one are both valid and more than five arc-minutes apart (the mount was
    // slewed, so earlier motion no longer describes this field). The stored stop pointing is then
    // forgotten: only a pointing read after this session ends is compared with the next start, so
    // a skipped stop read keeps the record rather than comparing start with start. The hold, the
    // held-frame count and any pending trip are cleared. ineligibleReason is nullptr when the
    // limit can be used.
    uint64_t StartSession(const Pointing& start, const char *ineligibleReason);
    uint64_t CurrentSession() const; // 0 before the first session

    // The session is inactive at once. Idempotent: the hold summary comes back only the first
    // time. A pending trip is kept so that the main thread can still report it.
    HoldSummary Deactivate();
    // Where the session ended, stored separately from Deactivate so that slow pointing I/O
    // happens after deactivation. Never set means unknown.
    void SetStopPointing(const Pointing& stop);
    // Deactivate, forget the motion record and drop any pending trip. Moves authorised before
    // this are no longer recorded.
    HoldSummary Disconnect();
    // The calibration was cleared or replaced, so earlier motion is in the wrong frame. Moves
    // authorised before this are no longer recorded.
    void ClearRecord();

    // Pre-algorithm guard. Cancel if the limit is enabled, the move's session was eligible and is
    // not the active session, or if enforcing and held; else Unchecked, with ceilingsApply set
    // when the limit is enabled and the session eligible.
    Decision Admit(int64_t tMs, uint64_t session, Decision proto);
    // Final authorisation, atomic under one lock: Cancel on the same rule as Admit, Unchecked if
    // the session is not eligible, else the endpoint test: Send (ceilingsApply = enforcing),
    // Withhold (latches the hold and stores the pending trip) or WouldTrip (limit disabled).
    Decision Check(int64_t tMs, uint64_t session, MotionVec ra, MotionVec dec, Decision proto);
    // Commits the motion a move authorised by Admit or Check actually commanded, at the time of
    // that authorisation: stamped when the driver calls finish, seconds later, an opposing entry
    // would stay in the window too long and later checks would under-count. It is recorded
    // when the move's session was eligible, even if that session has stopped since (the pulse
    // was sent), unless the record was cleared after the authorisation (disconnect, calibration
    // change, slew). Cancelled and withheld moves sent nothing and are never recorded.
    void Record(const Decision& authorised, MotionVec m);

    // True exactly once for the stored trip, also after its session was deactivated.
    bool TakePendingTrip(uint64_t session, uint64_t moveSeq);
    // Enabled, a session is active and the hold is latched.
    bool IsHeld() const;
    void CountHeldFrame();

    bool SessionEligible() const;
    std::string IneligibleReason() const;
    MotionVec Net(int64_t tMs, int64_t windowMs) const;

private:
    bool IsActiveSessionLocked(uint64_t session) const;
    bool WasEligibleLocked(uint64_t session) const;
    bool ShouldCancelLocked(uint64_t session) const;
    HoldSummary ReleaseHoldLocked();
    void ClearRecordLocked();
    Decision Stamp(int64_t tMs, uint64_t session, Decision d) const;

    mutable std::mutex m_mutex;
    Config m_config;
    GuideMotionRecord m_record;
    uint64_t m_recordEpoch = 1; // advanced whenever the record is cleared

    uint64_t m_lastSessionId = 0;
    bool m_active = false;
    bool m_eligible = false;
    std::string m_ineligibleReason;
    uint64_t m_previousSessionId = 0;
    bool m_previousEligible = false;

    bool m_held = false;
    int m_heldFrames = 0;

    bool m_tripPending = false;
    uint64_t m_tripSession = 0;
    uint64_t m_tripMoveSeq = 0;

    Pointing m_stopPointing;
};

} // namespace MotionLimit

#endif
