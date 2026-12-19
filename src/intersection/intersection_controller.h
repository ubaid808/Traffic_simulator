// intersection_controller.h - shared state and threads of Module 1.
//
// Threads:  4 lane threads (joinable), 1 statistics logger (detached), plus the
//           main thread (signal phases) and the IPC thread in intersection_manager.
// Locks:    state mutex  - signal controller, vehicles in the junction, emergencies
//           queue mutex  - the four lane queues and all statistics
//           Fixed order: state mutex BEFORE queue mutex. Never the other way round.
// Semaphore: junction_ (initial value 2) - capacity of the junction box.
//           No thread ever holds a mutex while it blocks on the semaphore.
#pragma once
#include "../emergency/preemption_manager.h"
#include "intersection.h"
#include "ipc.h"

#include <deque>
#include <pthread.h>
#include <semaphore.h>

class IntersectionController {
public:
    explicit IntersectionController(StatusPipe &out);
    ~IntersectionController();

    bool startThreads(pthread_t wakeThread);       // wakeThread gets SIGUSR1 on events
    void stopThreads();                            // wakes, joins, waits for the logger

    // Called by the IPC thread.
    void vehicleArrived(const Vehicle &v);
    void addEmergency(int lane, bool preempt);
    void cancelEmergency();
    void pedRequest(char side, int count);
    void pedAck();
    void setConfig(const std::string &key, const std::string &value);
    void setCycle(double seconds);                 // CMD CYCLE from module 2
    void setOffset(int junction, double seconds);  // CMD OFFSET from module 2
    int  pollArrivals(double now);                 // moves emergencies to their queue; ms to next
    void report(const std::string &token);         // final numbers for the experiments

    // Called by the main thread after every wake-up. Runs the state machine and
    // arms the next timer. Returns true with a STATE message when the phase changed.
    void begin(double now);
    bool step(double now, PreemptionManager &pm, StateMsg &msg);

private:
    struct Crossing { Vehicle v; double start, end; };
    struct LaneArg { IntersectionController *self; int lane; };

    static void *laneEntry(void *arg);
    static void *loggerEntry(void *arg);
    void laneLoop(int lane);
    void loggerLoop();
    std::string statLine(double now);
    void wake();
    SignalController::Inputs inputs(double now);   // needs both mutexes
    static double crossingTime(int type);

    StatusPipe &out_;
    pthread_t wakeThread_;
    pthread_t lanes_[LANE_COUNT];
    int lanesRunning_ = 0;
    bool loggerRunning_ = false;
    LaneArg args_[LANE_COUNT];
    int stop_ = 0;                                 // accessed with __atomic builtins

    sem_t junction_;
    sem_t loggerDone_;                             // a detached thread cannot be joined
    pthread_mutex_t state_, queue_;
    pthread_cond_t go_;                            // phase changed or vehicle arrived (state_)

    // --- protected by state_ ---
    SignalController sig_;
    std::vector<Crossing> crossing_;
    std::deque<int> preempt_;                      // lanes with an unserved priority request
    double frontSince_ = 0;                        // when the current request became first
    double preemptStart_ = 0;
    std::vector<Vehicle> incoming_;                // emergencies still driving to the queue
    std::vector<bool> incomingPreempt_;
    bool waitAck_ = false;
    int pedN_ = 0, pedS_ = 0;
    long pedServed_ = 0;
    int released_ = 0;
    double offsets_[6] = {0};
    std::string lastPreempt_ = "none";

    // --- protected by queue_ ---
    LaneQueue q_[LANE_COUNT];
    long generated_ = 0, dropped_ = 0;
    long served_[LANE_COUNT] = {0};
    long normalServed_ = 0, emgServed_ = 0;
    double waitSum_ = 0, emgTravel_ = 0, waitMax_ = 0;
    int nextEmgId_ = 900000;
};
