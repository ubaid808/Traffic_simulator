// scheduling.cpp - which direction gets the next green (Module 1)
//
// Analogy: a direction is a process, the junction is the CPU and the green
// phase is the time slice.
#include "intersection.h"

#include <algorithm>

// Round-Robin: the directions simply alternate, each with the same time slice.
Dir nextPhaseRoundRobin(Dir current) { return otherDir(current); }

// Longest-Queue-First: like a priority scheduler whose priority is the queue
// length. "Aging" prevents starvation: a direction with waiting vehicles that
// had no green for longer than the limit is served first. If both are over the
// limit, the one that waited longer wins.
Dir nextPhaseLQF(const SchedInput &in, double limit)
{
    bool starved[2];
    for (int d = 0; d < 2; d++) starved[d] = in.queue[d] > 0 && in.redFor[d] > limit;
    if (starved[DIR_NS] && starved[DIR_EW]) return in.redFor[DIR_NS] >= in.redFor[DIR_EW] ? DIR_NS : DIR_EW;
    if (starved[DIR_NS]) return DIR_NS;
    if (starved[DIR_EW]) return DIR_EW;
    return in.queue[DIR_NS] >= in.queue[DIR_EW] ? DIR_NS : DIR_EW;
}

// Two extra seconds (one vehicle's crossing time) per queued vehicle.
double greenTimeLQF(int queue, double minGreen, double maxGreen)
{
    return std::min(maxGreen, minGreen + 2.0 * queue);
}
