#ifndef PULSE_POLICY_H
#define PULSE_POLICY_H

// The rules that turn a requested guide pulse into the pulse actually issued: the per-axis
// maximum duration, the Dec guide mode, and the backlash compensation added when Dec reverses.
// They are pure functions of their arguments so the mount code and a preview of a correction
// pair apply exactly the same rules, and so they can be unit tested without PHD2 classes.

#include "guide_motion_limit.h"

namespace MotionLimit
{

// Which Dec directions the Dec guide mode lets an algorithm move use.
enum class DecPermit
{
    Both,
    NorthOnly,
    SouthOnly,
    None
};

enum class AxisDir
{
    None,
    West,
    East,
    North,
    South
};

struct AxisPulseDecision
{
    int durationMs;
    bool limited; // the duration was clipped to the axis maximum
    bool suppressedByMode; // the Dec guide mode forbids this direction, so the duration is 0
};

// Only algorithm moves (guide steps and deduced moves) are clipped; recovery and manual moves
// are issued as requested.
inline AxisPulseDecision RaPulsePolicy(int requestedMs, bool algoMove, int maxRaMs)
{
    AxisPulseDecision d;
    d.durationMs = requestedMs;
    d.limited = false;
    d.suppressedByMode = false;
    if (algoMove && d.durationMs > maxRaMs)
    {
        d.durationMs = maxRaMs;
        d.limited = true;
    }
    return d;
}

// As RaPulsePolicy, after first zeroing an algorithm move in a direction the Dec guide mode
// forbids. A suppressed move is never reported as limited. Directions other than North and South
// pass through unchanged.
inline AxisPulseDecision DecPulsePolicy(AxisDir dir, int requestedMs, bool algoMove, DecPermit permit, int maxDecMs)
{
    AxisPulseDecision d;
    d.durationMs = requestedMs;
    d.limited = false;
    d.suppressedByMode = false;
    if (!algoMove || (dir != AxisDir::North && dir != AxisDir::South))
        return d;

    if (permit == DecPermit::None || (dir == AxisDir::South && permit == DecPermit::NorthOnly) ||
        (dir == AxisDir::North && permit == DecPermit::SouthOnly))
    {
        d.durationMs = 0;
        d.suppressedByMode = true;
    }
    if (d.durationMs > maxDecMs)
    {
        d.durationMs = maxDecMs;
        d.limited = true;
    }
    return d;
}

struct BacklashDecision
{
    int extraMs; // pulse to add to the Dec move
    bool updatesLastDirection; // false when the rule returns early and leaves the last direction alone
    AxisDir newLastDir;
};

// Dec backlash compensation: when the Dec direction reverses, add the backlash pulse. A positive
// yDistance means South. Nothing is decided, and the last direction is left alone, when
// compensation is not requested or not active, the pulse width is not positive, or there is no
// Dec correction.
inline BacklashDecision BacklashRule(bool useBlc, bool compActive, int pulseWidthMs, double yDistance, AxisDir lastDir)
{
    BacklashDecision d;
    d.extraMs = 0;
    d.updatesLastDirection = false;
    d.newLastDir = lastDir;
    if (!useBlc || !compActive || pulseWidthMs <= 0 || yDistance == 0.0)
        return d;

    d.updatesLastDirection = true;
    d.newLastDir = yDistance > 0.0 ? AxisDir::South : AxisDir::North;
    if (lastDir != AxisDir::None && d.newLastDir != lastDir)
        d.extraMs = pulseWidthMs;
    return d;
}

// Sky motion of a pulse in arc-seconds, west and south positive: duration times the calibrated
// rate (pixels per ms) times the image scale (arc-seconds per pixel).
inline MotionVec AxisMotion(AxisDir dir, int durationMs, double ratePxPerMs, double arcsecPerPx)
{
    MotionVec m;
    const double arcsec = durationMs * ratePxPerMs * arcsecPerPx;
    switch (dir)
    {
    case AxisDir::West:
        m.west = arcsec;
        break;
    case AxisDir::East:
        m.west = -arcsec;
        break;
    case AxisDir::South:
        m.south = arcsec;
        break;
    case AxisDir::North:
        m.south = -arcsec;
        break;
    case AxisDir::None:
        break;
    }
    return m;
}

struct PreviewInputs
{
    int raMs;
    AxisDir raDir;
    int decMs;
    AxisDir decDir;
    double yDistance; // sign decides the backlash direction, as in the guide step
    bool guideOutputEnabled;
    int maxRaMs;
    int maxDecMs;
    DecPermit permit;
    bool useBlc;
    bool blcActive;
    int blcPulseMs;
    AxisDir blcLastDir;
    double raRatePxPerMs;
    double decRatePxPerMs;
    bool decCalibrated;
    double arcsecPerPx;
};

struct PulsePairPreview
{
    int raMs;
    AxisDir raDir;
    int decMs;
    AxisDir decDir;
    MotionVec ra; // sky motion of the RA half: west positive
    MotionVec dec; // sky motion of the Dec half: south positive
};

// The pulses a guide step would issue for the given requests, and their sky motion. Backlash
// compensation is added to the Dec request before the maximum and the guide mode are applied,
// as in a real guide step. Nothing is issued when guide output is disabled.
inline PulsePairPreview PreviewPulsePair(const PreviewInputs& in)
{
    PulsePairPreview p;
    p.raMs = 0;
    p.raDir = in.raDir;
    p.decMs = 0;
    p.decDir = in.decDir;
    if (!in.guideOutputEnabled)
        return p;

    p.raMs = RaPulsePolicy(in.raMs, true, in.maxRaMs).durationMs;

    const BacklashDecision blc = BacklashRule(in.useBlc, in.blcActive, in.blcPulseMs, in.yDistance, in.blcLastDir);
    p.decMs = DecPulsePolicy(in.decDir, in.decMs + blc.extraMs, true, in.permit, in.maxDecMs).durationMs;

    p.ra = AxisMotion(in.raDir, p.raMs, in.raRatePxPerMs, in.arcsecPerPx);
    if (in.decCalibrated)
        p.dec = AxisMotion(in.decDir, p.decMs, in.decRatePxPerMs, in.arcsecPerPx);
    return p;
}

} // namespace MotionLimit

#endif
