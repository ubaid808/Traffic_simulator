// green_wave.cpp - see green_wave.h
#include "green_wave.h"

#include <algorithm>
#include <cmath>

static double wrap(double x, double c)
{
    double r = std::fmod(x, c);
    return r < 0 ? r + c : r;
}

double greenWaveOffset(double distance, double speed, double cycle)
{
    if (speed <= 0 || cycle <= 0) return 0;
    return wrap(distance / speed, cycle);
}

std::vector<double> greenWaveOffsets(int n, double spacing, double speed, double cycle)
{
    std::vector<double> o;
    for (int i = 0; i < n; i++) o.push_back(greenWaveOffset(i * spacing, speed, cycle));
    return o;
}

double offsetDifference(double a, double b, double cycle)
{
    double d = wrap(a - b, cycle);
    return d > cycle / 2 ? d - cycle : d;
}

double greenBandwidth(const std::vector<double> &offsets, double spacing, double speed,
                      double cycle, double green)
{
    // Move along with a vehicle: in that view junction i is green during
    // [shift, shift + green). The band is the overlap of all these windows.
    double lo = 0, hi = green;
    for (size_t i = 1; i < offsets.size(); i++) {
        double shift = offsetDifference(offsets[i], i * spacing / speed, cycle);
        lo = std::max(lo, shift);
        hi = std::min(hi, shift + green);
    }
    return std::max(0.0, hi - lo);
}

void MovingAverage::add(double v)
{
    v_.push_back(v);
    if (v_.size() > n_) v_.pop_front();
}

double MovingAverage::value() const
{
    double s = 0;
    for (double v : v_) s += v;
    return v_.empty() ? 0 : s / v_.size();
}
