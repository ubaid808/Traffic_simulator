// emergency_route.cpp - Module 2 part of the emergency preemption: the request is
// passed to the intersection, and for a corridor route the whole process group
// of the corridor is signalled so that every junction clears the road.
#include "../corridor/corridor_manager.h"
#include "logger.h"
#include "simulation_clock.h"

#include <cerrno>
#include <cstring>
#include <unistd.h>

static const double EMG_SPEED = 20;           // m/s of the emergency vehicle

void CorridorManager::startEmergency(const std::string &route)
{
    const bool corridor = route == "C";
    const std::string approach = corridor ? "W" : route;   // the corridor starts at the west approach
    if (laneFromName(approach) < 0) {
        logEvent("IPC_ERROR", "unknown emergency route %s", route.c_str());
        return;
    }
    if (corridor) {
        bool busy;
        {
            MutexLock l(state_);
            busy = emg_.active;
            if (!busy) {
                emg_ = {};
                emg_.active = true;
                emg_.start = simclk_now();
            }
        }
        if (busy) {
            out_.event("WARNING", "an emergency vehicle is already using the corridor");
            return;
        }
    }
    logEvent("EMERGENCY", "route %s: sending CMD PREEMPT %s", route.c_str(), approach.c_str());
    if (!cmd_.send("CMD PREEMPT " + approach + "\n")) {
        out_.event("ERROR", "the intersection did not receive the emergency request");
        if (corridor) endEmergency("failed");
        return;
    }
    if (corridor) {
        // One call reaches every junction_sim: they share this process group.
        // The manager itself ignores SIGUSR2.
        if (killpg(getpgrp(), SIGUSR2) < 0) logEvent("SIGNAL_ERROR", "killpg: %s", strerror(errno));
        else logEvent("SIGNAL", "killpg(%d, SIGUSR2): corridor junctions clear the route", (int)getpgrp());
    }
}

// Called regularly by the main thread while a corridor emergency is active.
void CorridorManager::moveEmergency(double now)
{
    int pass = 0;
    bool finished = false, lost = false;
    {
        MutexLock l(state_);
        if (!emg_.active) return;
        if (!emg_.travelling) {
            // Wait until the intersection has served it (STATE leaves EMG_EW).
            lost = now - emg_.start > cfg_.preempt_timeout + 30;
        } else {
            double pos = (now - emg_.travelStart) * EMG_SPEED;
            if (pos >= (emg_.nextJunction - 1) * cfg_.spacing) pass = emg_.nextJunction++;
            finished = emg_.nextJunction > cfg_.junctions;
        }
    }
    if (pass) {
        toChild(pass, FMT_EVP);                   // this junction may return to normal
        logEvent("EMERGENCY", "vehicle passed junction %d", pass);
    }
    if (finished) endEmergency("completed");
    else if (lost) endEmergency("timeout");
}

void CorridorManager::endEmergency(const char *why)
{
    double took;
    int n;
    {
        MutexLock l(state_);
        if (!emg_.active) return;
        emg_.active = emg_.travelling = false;
        took = simclk_now() - emg_.start;
        n = cfg_.junctions;
        recalc_ = force_ = true;                  // step 10: synchronise the corridor again
        pthread_cond_signal(&work_);
    }
    for (int j = 2; j <= n; j++) toChild(j, FMT_EVP);
    logEvent("EMERGENCY", "corridor route %s after %.1f s, resynchronising", why, took);
    out_.event("CORRIDOR_DONE", format("%s %.1f", why, took));
}
