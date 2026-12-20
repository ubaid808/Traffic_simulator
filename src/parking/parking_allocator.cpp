// parking_allocator.cpp - First-Fit and Best-Fit (Module 3)
#include "parking.h"

#include <algorithm>

const char *parkName(int t) { return t == PK_BUS ? "bus" : t == PK_VAN ? "van" : "car"; }

// First-Fit: stop at the first free run that is long enough.
int firstFit(const std::vector<int> &s, int n)
{
    int run = 0;
    for (int i = 0; i < (int)s.size(); i++) {
        run = s[i] == 0 ? run + 1 : 0;
        if (run == n) return i - n + 1;
    }
    return -1;
}

// Best-Fit: look at every free run and take the shortest one that is long enough.
int bestFit(const std::vector<int> &s, int n)
{
    int best = -1, bestLen = (int)s.size() + 1;
    for (int i = 0; i < (int)s.size();) {
        if (s[i] != 0) { i++; continue; }
        int start = i;
        while (i < (int)s.size() && s[i] == 0) i++;
        int len = i - start;
        if (len >= n && len < bestLen) { best = start; bestLen = len; }
    }
    return best;
}

Fragmentation fragmentation(const std::vector<int> &s)
{
    Fragmentation f;
    for (int i = 0; i < (int)s.size();) {
        if (s[i] != 0) { i++; continue; }
        int start = i;
        while (i < (int)s.size() && s[i] == 0) i++;
        int len = i - start;
        f.freeSlots += len;
        f.runs++;
        f.largestRun = std::max(f.largestRun, len);
        if (len < parkSize(PK_BUS)) f.wasted += len;
    }
    f.external = f.freeSlots ? 1.0 - (double)f.largestRun / f.freeSlots : 0;
    return f;
}
