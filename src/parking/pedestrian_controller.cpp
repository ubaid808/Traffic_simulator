// pedestrian_controller.cpp - waiting pedestrians and batching (Module 3)
#include "parking.h"

#include <algorithm>

void PedestrianQueue::add(char s, int count, double now)
{
    for (int i = 0; i < count; i++) side(s).push_back({now, false});
}

std::vector<Batch> PedestrianQueue::takeBatches(double now)
{
    std::vector<Batch> out;
    for (char s : {'N', 'S'}) {
        auto &q = side(s);
        for (;;) {
            auto first = std::find_if(q.begin(), q.end(), [](const Person &p) { return !p.sent; });
            int n = (int)std::min<long>(BATCH, q.end() - first);
            if (n == 0 || (n < BATCH && now - first->since < 3)) break;
            for (int i = 0; i < n; i++) (first + i)->sent = true;
            out.push_back({s, n});
        }
    }
    return out;
}

void PedestrianQueue::served(char s, int count, double now)
{
    auto &q = side(s);
    while (count-- > 0 && !q.empty() && q.front().sent) {
        waitSum_ += now - q.front().since;
        served_++;
        q.pop_front();
    }
}

int PedestrianQueue::waiting(char s) const { return (int)(s == 'N' ? n_ : s_).size(); }

double PedestrianQueue::oldest(double now) const
{
    double w = 0;
    if (!n_.empty()) w = std::max(w, now - n_.front().since);
    if (!s_.empty()) w = std::max(w, now - s_.front().since);
    return w;
}
