// intersection.h - the decision logic of Module 1 (no processes or threads here,
// so every part can be unit-tested). Owner: Ubaid Ullah (242736)
#pragma once
#include "common_types.h"

// ---- lane_queue.cpp -------------------------------------------------------

// Fixed-size ring buffer. It is NOT locked itself: the controller protects all
// four queues and the statistics with one queue mutex.
class LaneQueue {
public:
    static const int CAPACITY = 256;
    bool pushBack(const Vehicle &v);          // false when full
    bool pushFront(const Vehicle &v);         // emergency vehicle during preemption
    bool pop(Vehicle &v);
    int size() const { return len_; }
    int maxSize() const { return maxLen_; }
    const Vehicle &at(int i) const { return q_[(head_ + i) % CAPACITY]; }
private:
    Vehicle q_[CAPACITY];
    int head_ = 0, len_ = 0, maxLen_ = 0;
};

// ---- scheduling.cpp -------------------------------------------------------

// What the scheduler may look at when it chooses the next green.
struct SchedInput {
    int queue[2] = {0, 0};                    // NS and EW: combined queue lengths
    double redFor[2] = {0, 0};                // seconds since each direction last had green
};

Dir nextPhaseRoundRobin(Dir current);
Dir nextPhaseLQF(const SchedInput &in, double starvationLimit);
double greenTimeLQF(int queue, double minGreen, double maxGreen);

// ---- signal_controller.cpp ------------------------------------------------

enum Phase {
    PH_NS_GREEN, PH_NS_YELLOW, PH_ALL_RED_1,
    PH_EW_GREEN, PH_EW_YELLOW, PH_ALL_RED_2,
    PH_WALK, PH_PED_CLEAR,                    // pedestrians: all vehicles have red
    PH_EMG_NS, PH_EMG_EW,                     // emergency green, held until released
    PH_COUNT
};
const char *phaseName(Phase p);
bool phaseAllowed(Phase from, Phase to);      // the validated transition table
bool phaseGreenFor(Phase p, int lane);        // may this lane enter the junction?

// Signal state machine. The caller supplies the time, so it works the same with
// a real timer (SIGALRM) and in a unit test.
class SignalController {
public:
    Config cfg;                               // timings and algorithm, may change at any time

    void start(double now);
    Phase phase() const { return phase_; }
    double phaseStart() const { return start_; }
    double phaseEnd() const { return end_; }  // not meaningful while an emergency is held
    long cycles() const { return greens_ / 2; }
    long walks() const { return walks_; }
    Dir lastDir() const { return lastDir_; }
    double redFor(Dir d, double now) const;

    struct Inputs {
        SchedInput sched;
        bool junctionEmpty = true;            // no vehicle is inside the junction box
        bool pedWaiting = false;
    };
    // Call when phaseEnd() is reached. Returns true when the phase changed; a red
    // phase is extended instead while a vehicle is still inside the junction.
    bool timerExpired(double now, const Inputs &in);

    // Emergency preemption. A conflicting green is never switched directly to the
    // emergency green: yellow and all-red always come first.
    void preempt(Dir d, double now);
    bool preempting() const { return preempting_; }
    bool holding() const { return phase_ == PH_EMG_NS || phase_ == PH_EMG_EW; }
    Dir preemptDir() const { return preemptDir_; }
    void release(double now);                 // vehicle passed, timeout or cancelled

    long badTransitions() const { return bad_; }
private:
    void go(Phase p, double now, double duration);
    void startGreen(Dir d, double now, const Inputs &in);
    Phase phase_ = PH_ALL_RED_2;
    double start_ = 0, end_ = 0;
    Dir lastDir_ = DIR_EW;
    double lastGreenEnd_[2] = {0, 0};
    bool preempting_ = false;
    Dir preemptDir_ = DIR_NS;
    long greens_ = 0, walks_ = 0, bad_ = 0;
};
