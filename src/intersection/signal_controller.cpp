// signal_controller.cpp - the traffic-light state machine (Module 1)
#include "intersection.h"
#include "logger.h"

const char *phaseName(Phase p)
{
    static const char *n[PH_COUNT] = {"NS_GREEN", "NS_YELLOW", "ALL_RED_1", "EW_GREEN", "EW_YELLOW",
                                      "ALL_RED_2", "WALK", "PED_CLEAR", "EMG_NS", "EMG_EW"};
    return p >= 0 && p < PH_COUNT ? n[p] : "?";
}

// Every legal transition. Note what is missing: there is no way from a green of
// one direction to a green of the other without yellow and all-red in between.
bool phaseAllowed(Phase f, Phase t)
{
    switch (f) {
    case PH_NS_GREEN:  return t == PH_NS_YELLOW || t == PH_EMG_NS;
    case PH_EW_GREEN:  return t == PH_EW_YELLOW || t == PH_EMG_EW;
    case PH_NS_YELLOW: return t == PH_ALL_RED_1;
    case PH_EW_YELLOW: return t == PH_ALL_RED_2;
    case PH_ALL_RED_1:
    case PH_ALL_RED_2:
        return t == PH_NS_GREEN || t == PH_EW_GREEN || t == PH_WALK || t == PH_EMG_NS || t == PH_EMG_EW;
    case PH_WALK:      return t == PH_PED_CLEAR;
    case PH_PED_CLEAR: return t == PH_NS_GREEN || t == PH_EW_GREEN || t == PH_EMG_NS || t == PH_EMG_EW;
    case PH_EMG_NS:    return t == PH_NS_YELLOW;
    case PH_EMG_EW:    return t == PH_EW_YELLOW;
    default:           return false;
    }
}

bool phaseGreenFor(Phase p, int lane)
{
    return laneDir(lane) == DIR_NS ? (p == PH_NS_GREEN || p == PH_EMG_NS)
                                   : (p == PH_EW_GREEN || p == PH_EMG_EW);
}

void SignalController::go(Phase p, double now, double duration)
{
    if (!phaseAllowed(phase_, p)) {           // would be a programming error: fail safe
        bad_++;
        logEvent("PHASE_ERROR", "illegal transition %s -> %s refused", phaseName(phase_), phaseName(p));
        end_ = now + 1;
        return;
    }
    if (phase_ == PH_NS_GREEN || phase_ == PH_EMG_NS) lastGreenEnd_[DIR_NS] = now;
    if (phase_ == PH_EW_GREEN || phase_ == PH_EMG_EW) lastGreenEnd_[DIR_EW] = now;
    phase_ = p;
    start_ = now;
    end_ = now + duration;
}

void SignalController::start(double now)
{
    phase_ = PH_ALL_RED_2;                    // always begin with everything stopped
    lastDir_ = DIR_EW;                        // so Round-Robin starts with north-south
    start_ = now;
    end_ = now + cfg.all_red;
    lastGreenEnd_[0] = lastGreenEnd_[1] = now;
    preempting_ = false;
}

double SignalController::redFor(Dir d, double now) const
{
    bool green = d == DIR_NS ? (phase_ == PH_NS_GREEN || phase_ == PH_EMG_NS)
                             : (phase_ == PH_EW_GREEN || phase_ == PH_EMG_EW);
    return green ? 0 : now - lastGreenEnd_[d];
}

void SignalController::startGreen(Dir d, double now, const Inputs &in)
{
    double g = cfg.sched_algo == SCHED_LONGEST_QUEUE
                   ? greenTimeLQF(in.sched.queue[d], cfg.min_green, cfg.max_green)
                   : cfg.green;
    lastDir_ = d;
    greens_++;
    go(d == DIR_NS ? PH_NS_GREEN : PH_EW_GREEN, now, g);
}

bool SignalController::timerExpired(double now, const Inputs &in)
{
    const Phase before = phase_;
    switch (phase_) {
    case PH_NS_GREEN:  go(PH_NS_YELLOW, now, cfg.yellow); break;
    case PH_EW_GREEN:  go(PH_EW_YELLOW, now, cfg.yellow); break;
    case PH_NS_YELLOW: go(PH_ALL_RED_1, now, cfg.all_red); break;
    case PH_EW_YELLOW: go(PH_ALL_RED_2, now, cfg.all_red); break;
    case PH_WALK:      go(PH_PED_CLEAR, now, cfg.ped_clear); break;
    case PH_ALL_RED_1:
    case PH_ALL_RED_2:
    case PH_PED_CLEAR:
        if (!in.junctionEmpty) {              // never release cross traffic into a vehicle
            end_ = now + 0.25;
        } else if (preempting_) {
            lastDir_ = preemptDir_;
            go(preemptDir_ == DIR_NS ? PH_EMG_NS : PH_EMG_EW, now, 0);
        } else if (in.pedWaiting && phase_ != PH_PED_CLEAR) {
            walks_++;
            go(PH_WALK, now, cfg.walk);
        } else {
            startGreen(cfg.sched_algo == SCHED_LONGEST_QUEUE ? nextPhaseLQF(in.sched, cfg.starvation)
                                                   : nextPhaseRoundRobin(lastDir_), now, in);
        }
        break;
    default:
        break;                                // emergency green has no timer
    }
    return phase_ != before;
}

void SignalController::preempt(Dir d, double now)
{
    preempting_ = true;
    preemptDir_ = d;
    const Phase want = d == DIR_NS ? PH_EMG_NS : PH_EMG_EW;
    switch (phase_) {
    case PH_NS_GREEN:
    case PH_EW_GREEN:
        if (phaseAllowed(phase_, want)) go(want, now, 0);       // already green: just hold it
        else go(phase_ == PH_NS_GREEN ? PH_NS_YELLOW : PH_EW_YELLOW, now, cfg.yellow);
        break;
    case PH_WALK:
        go(PH_PED_CLEAR, now, cfg.ped_clear);                   // let people finish crossing
        break;
    case PH_EMG_NS:
    case PH_EMG_EW:
        if (phase_ != want) go(phase_ == PH_EMG_NS ? PH_NS_YELLOW : PH_EW_YELLOW, now, cfg.yellow);
        break;
    default:
        break;                                                  // clearance already running
    }
}

void SignalController::release(double now)
{
    preempting_ = false;
    if (phase_ == PH_EMG_NS) go(PH_NS_YELLOW, now, cfg.yellow);
    else if (phase_ == PH_EMG_EW) go(PH_EW_YELLOW, now, cfg.yellow);
}
