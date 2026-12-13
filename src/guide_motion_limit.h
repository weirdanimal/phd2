#ifndef GUIDE_MOTION_LIMIT_H
#define GUIDE_MOTION_LIMIT_H

// Pure arithmetic for the guiding motion limit: a rolling record of net guide motion, the
// endpoint test for a candidate pair of correction halves, sky separation, and the checks that
// decide whether the limit can be used at all. Nothing here depends on wxWidgets or on PHD2
// classes, so it is unit tested on its own.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>

namespace MotionLimit
{

// Guide motion in arcseconds on the sky: west positive, south positive.
struct MotionVec
{
    double west = 0;
    double south = 0;
};

inline MotionVec operator+(MotionVec a, MotionVec b)
{
    MotionVec r;
    r.west = a.west + b.west;
    r.south = a.south + b.south;
    return r;
}

inline bool operator==(MotionVec a, MotionVec b)
{
    return a.west == b.west && a.south == b.south;
}

inline double Magnitude(MotionVec m)
{
    return std::hypot(m.west, m.south);
}

inline bool IsFinite(MotionVec m)
{
    return std::isfinite(m.west) && std::isfinite(m.south);
}

// Timestamped guide moves. Net motion over a trailing window is the vector sum of the moves in
// it, so a move and its reversal cancel. Entries older than kRetentionMs are discarded.
class GuideMotionRecord
{
public:
    static constexpr int64_t kRetentionMs = 600000;

    // Non-finite motion is ignored: it would poison every later sum.
    void Add(int64_t tMs, MotionVec m)
    {
        if (!IsFinite(m))
            return;
        m_entries.emplace_back(tMs, m);
        while (!m_entries.empty() && m_entries.front().first < tMs - kRetentionMs)
            m_entries.pop_front();
    }

    // Sum of the entries with t > tMs - windowMs; an entry exactly windowMs old is outside.
    MotionVec Net(int64_t tMs, int64_t windowMs) const
    {
        MotionVec sum;
        for (const auto& e : m_entries)
        {
            if (e.first > tMs - windowMs)
                sum = sum + e.second;
        }
        return sum;
    }

    void Clear() { m_entries.clear(); }
    bool Empty() const { return m_entries.empty(); }

private:
    std::deque<std::pair<int64_t, MotionVec>> m_entries;
};

enum class Endpoint
{
    None,
    Ra,
    Dec,
    Both
};

struct EndpointCheck
{
    bool within;
    double worstArcsec; // distance of the farthest endpoint from the starting position
    Endpoint worst; // which endpoint that is; None if every endpoint is at the start
};

// A correction pair is an RA half and a Dec half that may be issued in either order or alone, so
// the guide position can end at net+ra, net+dec or net+ra+dec. The pair is acceptable only if all
// three stay within limitArcsec (inclusive) of the start. When the net is already beyond the
// limit (recovery moves are recorded unchecked, an opposing entry can age out of the window, the
// limit can be lowered), the bound is the net's own distance instead: a pair is refused only if
// it would push the net farther out, so a zero or corrective pair still passes. A non-finite
// motion or limit is never within: the check must refuse rather than pass what it cannot measure.
inline EndpointCheck CheckPairEndpoints(MotionVec net, MotionVec ra, MotionVec dec, double limitArcsec)
{
    const MotionVec raOnly = net + ra;
    const MotionVec decOnly = net + dec;
    const MotionVec both = net + ra + dec;

    EndpointCheck c;
    c.worst = Endpoint::None;
    c.worstArcsec = 0;

    const std::pair<Endpoint, MotionVec> endpoints[] = {
        { Endpoint::Ra, raOnly },
        { Endpoint::Dec, decOnly },
        { Endpoint::Both, both },
    };
    for (const auto& e : endpoints)
    {
        // A non-finite endpoint is infinitely far: every comparison with NaN is false, so it
        // must be mapped explicitly or it would pass as "within".
        const double mag = IsFinite(e.second) ? Magnitude(e.second) : std::numeric_limits<double>::infinity();
        if (mag > c.worstArcsec)
        {
            c.worstArcsec = mag;
            c.worst = e.first;
        }
    }
    const double bound = std::max(limitArcsec, Magnitude(net));
    c.within = std::isfinite(limitArcsec) && std::isfinite(c.worstArcsec) && c.worstArcsec <= bound;
    return c;
}

// Great-circle separation in degrees (haversine), RA in hours and Dec in degrees.
inline double SkySeparationDeg(double raHours1, double decDeg1, double raHours2, double decDeg2)
{
    const double kDegToRad = 3.14159265358979323846 / 180.0;
    const double dec1 = decDeg1 * kDegToRad;
    const double dec2 = decDeg2 * kDegToRad;
    const double dRa = (raHours2 - raHours1) * 15.0 * kDegToRad;
    const double dDec = dec2 - dec1;
    const double s1 = std::sin(dDec / 2);
    const double s2 = std::sin(dRa / 2);
    double h = s1 * s1 + std::cos(dec1) * std::cos(dec2) * s2 * s2;
    h = std::min(1.0, std::max(0.0, h));
    return 2.0 * std::asin(std::sqrt(h)) / kDegToRad;
}

// A calibrated rate in pixels per ms is usable when it is finite, positive and not the value
// that marks an axis as uncalibrated.
inline bool CalibratedRateUsable(double ratePxPerMs, double uncalibratedMarker)
{
    return std::isfinite(ratePxPerMs) && ratePxPerMs > 0 && ratePxPerMs != uncalibratedMarker;
}

struct EligibilityInputs
{
    bool aoConfigured;
    bool raCalibrated;
    double raRatePxPerMs;
    bool cameraPresent;
    double pixelSizeUm;
    int focalLengthMm;
    int binning;
};

inline bool ImageScaleKnown(const EligibilityInputs& in)
{
    return in.cameraPresent && std::isfinite(in.pixelSizeUm) && in.pixelSizeUm > 0 && in.focalLengthMm > 0 && in.binning >= 1;
}

// Arcseconds per (binned) pixel, or 0 when any input needed to compute it is invalid.
inline double PixelScaleArcsec(const EligibilityInputs& in)
{
    if (!ImageScaleKnown(in))
        return 0.0;
    return 206.265 * in.pixelSizeUm * in.binning / in.focalLengthMm;
}

// The reason the motion limit cannot be used, or nullptr when it can.
inline const char *MotionEligibility(const EligibilityInputs& in)
{
    if (in.aoConfigured)
        return "AO configured";
    if (!in.raCalibrated || !std::isfinite(in.raRatePxPerMs) || in.raRatePxPerMs <= 0)
        return "RA not calibrated";
    if (!ImageScaleKnown(in))
        return "image scale unknown";
    return nullptr;
}

} // namespace MotionLimit

#endif
