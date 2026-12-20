// green_wave.h - the calculations of Module 2 (pure functions, unit-tested).
// Owner: Bilal Fahad (242787)
#pragma once
#include <deque>
#include <vector>

// offset = (distance / speed) mod cycle
double greenWaveOffset(double distance, double speed, double cycle);

// Offsets for junctions 1..n; junction 1 is the reference and always gets 0.
std::vector<double> greenWaveOffsets(int n, double spacing, double speed, double cycle);

// Signed difference of two offsets on the circle of one cycle: (-cycle/2, cycle/2].
double offsetDifference(double a, double b, double cycle);

// Green bandwidth: how many seconds per cycle a vehicle can start at junction 1
// and then pass every junction without stopping when it drives at `speed`.
double greenBandwidth(const std::vector<double> &offsets, double spacing, double speed,
                      double cycle, double green);

// Average of the last five platoon speeds (speed-adaptive algorithm).
class MovingAverage {
public:
    explicit MovingAverage(size_t n = 5) : n_(n) {}
    void add(double v);
    bool full() const { return v_.size() == n_; }
    bool empty() const { return v_.empty(); }
    double value() const;
private:
    size_t n_;
    std::deque<double> v_;
};
