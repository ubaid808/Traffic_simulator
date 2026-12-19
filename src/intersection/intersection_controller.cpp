// intersection_controller.cpp - lane threads, junction semaphore, statistics.
#include "intersection_controller.h"
#include "logger.h"
#include "simulation_clock.h"

#include <algorithm>
#include <cerrno>
#include <cstring>

static const double EMG_APPROACH = 8;     // s between detection and reaching the stop line

namespace {
struct Lock {                             // unlocks on every way out of a scope
    explicit Lock(pthread_mutex_t &m) : m_(m) { pthread_mutex_lock(&m_); }
    ~Lock() { pthread_mutex_unlock(&m_); }
    pthread_mutex_t &m_;
};
}

IntersectionController::IntersectionController(StatusPipe &out) : out_(out)
{
    sem_init(&junction_, 0, 2);
    sem_init(&loggerDone_, 0, 0);
    pthread_mutex_init(&state_, nullptr);
    pthread_mutex_init(&queue_, nullptr);
    pthread_cond_init(&go_, nullptr);
    wakeThread_ = pthread_self();
}

IntersectionController::~IntersectionController()
{
    sem_destroy(&junction_);
    sem_destroy(&loggerDone_);
    pthread_mutex_destroy(&state_);
    pthread_mutex_destroy(&queue_);
    pthread_cond_destroy(&go_);
}

double IntersectionController::crossingTime(int type)
{
    return type == VT_BUS ? 3.0 : type == VT_CAR ? 2.0 : 1.5;
}

void IntersectionController::wake() { pthread_kill(wakeThread_, SIGUSR1); }

// ------------------------------------------------------------------ threads

bool IntersectionController::startThreads(pthread_t wakeThread)
{
    wakeThread_ = wakeThread;
    for (int i = 0; i < LANE_COUNT; i++) {
        args_[i] = {this, i};
        int e = pthread_create(&lanes_[i], nullptr, laneEntry, &args_[i]);
        if (e) {
            logEvent("THREAD_ERROR", "lane thread %s: %s", laneName(i), strerror(e));
            out_.event("ERROR", "cannot create a lane thread");
            return false;
        }
        lanesRunning_++;
    }
    pthread_attr_t at;
    pthread_t t;
    pthread_attr_init(&at);
    pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
    int e = pthread_create(&t, &at, loggerEntry, this);
    pthread_attr_destroy(&at);
    if (e) {
        logEvent("THREAD_ERROR", "statistics logger: %s", strerror(e));
        return false;
    }
    loggerRunning_ = true;
    return true;
}

void IntersectionController::stopThreads()
{
    flag_set(&stop_, 1);
    {
        Lock l(state_);
        pthread_cond_broadcast(&go_);
    }
    for (int i = 0; i < lanesRunning_; i++) sem_post(&junction_);   // release blocked lanes
    for (int i = 0; i < lanesRunning_; i++) pthread_join(lanes_[i], nullptr);
    lanesRunning_ = 0;
    if (loggerRunning_)
        while (sem_wait(&loggerDone_) < 0 && errno == EINTR) {}
    loggerRunning_ = false;
}

void *IntersectionController::laneEntry(void *arg)
{
    LaneArg *a = static_cast<LaneArg *>(arg);
    a->self->laneLoop(a->lane);
    return nullptr;
}

void IntersectionController::laneLoop(int lane)
{
    static const char *names[] = {"north_lane", "south_lane", "east_lane", "west_lane"};
    pthread_setname_np(pthread_self(), names[lane]);

    for (;;) {
        // 1. Wait until this lane has green and a vehicle.
        {
            Lock l(state_);
            for (;;) {
                if (flag_get(&stop_)) return;
                if (phaseGreenFor(sig_.phase(), lane)) {
                    Lock k(queue_);
                    if (q_[lane].size() > 0) break;
                }
                pthread_cond_wait(&go_, &state_);
            }
        }
        // 2. Reserve a place in the junction box. No mutex is held here.
        while (sem_wait(&junction_) < 0 && errno == EINTR) {}
        if (flag_get(&stop_)) return;

        // 3. The light may have changed while we waited: check again, then enter.
        Vehicle v;
        bool entered = false;
        double start = simclk_now(), end = 0;
        {
            Lock l(state_);
            if (phaseGreenFor(sig_.phase(), lane)) {
                Lock k(queue_);
                if (q_[lane].pop(v)) {
                    end = start + crossingTime(v.type);
                    crossing_.push_back({v, start, end});
                    released_++;
                    double w = std::max(0.0, start - v.tArrive);
                    if (v.emergency()) emgServed_++;
                    else {
                        normalServed_++;
                        waitSum_ += w;
                        waitMax_ = std::max(waitMax_, w);
                    }
                    served_[lane]++;
                    entered = true;
                }
            }
        }
        // 4. Cross (takes simulated time), then leave the box.
        if (entered) {
            simclk_sleep_until(end, &stop_);
            bool priorityDone = false;
            {
                Lock l(state_);
                for (size_t i = 0; i < crossing_.size(); i++)
                    if (crossing_[i].v.id == v.id) { crossing_.erase(crossing_.begin() + i); break; }
                if (v.emergency()) {
                    auto it = std::find(preempt_.begin(), preempt_.end(), lane);
                    if (it != preempt_.end()) {
                        if (it == preempt_.begin()) frontSince_ = end;
                        preempt_.erase(it);
                        priorityDone = true;
                    }
                    Lock k(queue_);
                    emgTravel_ += end - v.tDetect;
                }
            }
            logEvent("VEHICLE_CROSS", "vehicle %d (%s) crossed, waited %.1f s", v.id, laneName(lane),
                     start - v.tArrive);
            if (v.emergency()) out_.event("EMERGENCY_PASSED", format("vehicle %d from %s", v.id, laneName(lane)));
            if (priorityDone) wake();
        }
        sem_post(&junction_);
    }
}

void *IntersectionController::loggerEntry(void *arg)
{
    auto *self = static_cast<IntersectionController *>(arg);
    pthread_setname_np(pthread_self(), "stats_logger");
    self->loggerLoop();
    sem_post(&self->loggerDone_);         // last access to the object
    return nullptr;
}

void IntersectionController::loggerLoop()
{
    double nextLog = simclk_now() + 60;
    while (!flag_get(&stop_)) {
        double now = simclk_now();
        out_.stat(statLine(now));
        if (now >= nextLog) {
            Lock k(queue_);
            logEvent("STATS", "generated %ld, served %ld, avg wait %.1f s", generated_,
                     normalServed_ + emgServed_, normalServed_ ? waitSum_ / normalServed_ : 0.0);
            nextLog = now + 60;
        }
        struct timespec ts = {0, 80 * 1000 * 1000};
        nanosleep(&ts, nullptr);
    }
}

// --------------------------------------------------------------- IPC thread

void IntersectionController::vehicleArrived(const Vehicle &v)
{
    bool ok;
    {
        Lock k(queue_);
        generated_++;
        ok = q_[v.lane].pushBack(v);
        if (!ok) dropped_++;
    }
    if (!ok) {
        logEvent("QUEUE_FULL", "vehicle %d dropped, lane %s is full", v.id, laneName(v.lane));
        return;
    }
    logEvent("VEHICLE_ARRIVE", "vehicle %d joined lane %s", v.id, laneName(v.lane));
    Lock l(state_);                       // after queue_ was released: order is respected
    pthread_cond_broadcast(&go_);
}

void IntersectionController::addEmergency(int lane, bool preempt)
{
    double now = simclk_now();
    Vehicle v;
    v.lane = lane;
    v.type = VT_EMERGENCY;
    v.tDetect = now;
    v.tArrive = now + EMG_APPROACH;
    {
        Lock l(state_);
        {
            Lock k(queue_);
            v.id = nextEmgId_++;
            generated_++;
        }
        incoming_.push_back(v);
        incomingPreempt_.push_back(preempt);
        if (preempt) {
            if (preempt_.empty()) frontSince_ = now;
            preempt_.push_back(lane);
            lastPreempt_ = laneName(lane);
        }
    }
    logEvent("EMERGENCY", "vehicle %d detected on approach %s, preemption %s", v.id, laneName(lane),
             preempt ? "requested" : "off");
    wake();
}

void IntersectionController::cancelEmergency()
{
    {
        Lock l(state_);
        preempt_.clear();
    }
    logEvent("EMERGENCY", "preemption cancelled");
    wake();
}

int IntersectionController::pollArrivals(double now)
{
    double next = 1e18;
    bool moved = false;
    {
        Lock l(state_);
        for (size_t i = 0; i < incoming_.size();) {
            const Vehicle v = incoming_[i];
            if (v.tArrive > now) { next = std::min(next, v.tArrive); i++; continue; }
            Lock k(queue_);
            // With preemption other drivers let it through, otherwise it queues up.
            bool ok = incomingPreempt_[i] ? q_[v.lane].pushFront(v) : q_[v.lane].pushBack(v);
            if (!ok) dropped_++;
            incoming_.erase(incoming_.begin() + i);
            incomingPreempt_.erase(incomingPreempt_.begin() + i);
            moved = true;
        }
        if (moved) pthread_cond_broadcast(&go_);
    }
    return simclk_ms_until(next, 20);
}

void IntersectionController::pedRequest(char side, int count)
{
    Lock l(state_);
    (side == 'N' ? pedN_ : pedS_) += count;
    logEvent("PED_REQUEST", "%d pedestrian(s) on side %c", count, side);
}

void IntersectionController::pedAck()
{
    {
        Lock l(state_);
        waitAck_ = false;
    }
    logEvent("IPC", "module 3 acknowledged the pedestrian clearance");
    wake();
}

void IntersectionController::setConfig(const std::string &key, const std::string &value)
{
    std::string err;
    {
        Lock l(state_);
        int before = sig_.cfg.sched_algo;
        sig_.cfg.set(key, value, &err);
        if (sig_.cfg.sched_algo != before)
            logEvent("ALGORITHM", "signal scheduling is now %s",
                     sig_.cfg.sched_algo == SCHED_LONGEST_QUEUE ? "Longest-Queue-First" : "Round-Robin");
    }
    if (!err.empty()) { logEvent("CONFIG_ERROR", "%s", err.c_str()); out_.event("ERROR", err); }
}

void IntersectionController::setCycle(double seconds)
{
    Lock l(state_);
    double g = seconds / 2 - sig_.cfg.yellow - sig_.cfg.all_red;
    if (g < 5) { logEvent("IPC_ERROR", "CMD CYCLE %.1f is too short, ignored", seconds); return; }
    if (g != sig_.cfg.green) logEvent("IPC", "CMD CYCLE %.1f: green is now %.1f s", seconds, g);
    sig_.cfg.green = g;
}

void IntersectionController::setOffset(int junction, double seconds)
{
    Lock l(state_);
    offsets_[junction] = seconds;
}

// -------------------------------------------------------------- main thread

SignalController::Inputs IntersectionController::inputs(double now)
{
    SignalController::Inputs in;
    in.sched.queue[DIR_NS] = q_[LANE_N].size() + q_[LANE_S].size();
    in.sched.queue[DIR_EW] = q_[LANE_E].size() + q_[LANE_W].size();
    in.sched.redFor[DIR_NS] = sig_.redFor(DIR_NS, now);
    in.sched.redFor[DIR_EW] = sig_.redFor(DIR_EW, now);
    in.junctionEmpty = crossing_.empty();
    in.pedWaiting = pedN_ + pedS_ > 0;
    return in;
}

void IntersectionController::begin(double now)
{
    Lock l(state_);
    sig_.start(now);
}

bool IntersectionController::step(double now, PreemptionManager &pm, StateMsg &msg)
{
    std::string event, text;
    int walkN = 0, walkS = 0;
    bool changed;
    double deadline;
    {
        Lock l(state_);
        const Phase before = sig_.phase();

        // --- emergency requests ---
        if (!preempt_.empty()) {
            if (!sig_.preempting()) {
                pm.begin();
                preemptStart_ = now;
                waitAck_ = before == PH_WALK;      // module 3 must confirm the clearance
                event = "PREEMPT_START";
                text = laneName(preempt_.front());
            }
            if (!sig_.preempting() || sig_.preemptDir() != laneDir(preempt_.front()))
                sig_.preempt(laneDir(preempt_.front()), now);
            if (now - frontSince_ > sig_.cfg.preempt_timeout) {
                logEvent("EMERGENCY", "timeout: vehicle on %s never passed, request dropped",
                         laneName(preempt_.front()));
                out_.event("PREEMPT_TIMEOUT", laneName(preempt_.front()));
                preempt_.pop_front();
                frontSince_ = now;
            }
        }
        if (preempt_.empty() && sig_.preempting()) {
            sig_.release(now);
            pm.end();
            event = "PREEMPT_END";
            text = format("%.1f", now - preemptStart_);
        }

        // --- normal timer ---
        bool ackPending = sig_.preempting() && waitAck_ && sig_.phase() == PH_PED_CLEAR &&
                          now < sig_.phaseEnd() + 2;
        if (!sig_.holding() && now >= sig_.phaseEnd() && !ackPending) {
            Lock k(queue_);
            sig_.timerExpired(now, inputs(now));
        }

        changed = sig_.phase() != before;
        if (changed) {
            if (sig_.phase() == PH_WALK) {
                walkN = pedN_;
                walkS = pedS_;
                pedServed_ += pedN_ + pedS_;
                pedN_ = pedS_ = 0;
            }
            Lock k(queue_);
            msg.phase = phaseName(sig_.phase());
            for (int i = 0; i < LANE_COUNT; i++) msg.q[i] = q_[i].size();
            msg.released = released_;
            released_ = 0;
            pthread_cond_broadcast(&go_);          // lanes look at the new colour
        }
        if (sig_.holding()) deadline = frontSince_ + sig_.cfg.preempt_timeout + 0.1;
        else if (ackPending) deadline = now + 0.2;
        else deadline = sig_.phaseEnd();
    }
    if (changed) logEvent("SIGNAL_PHASE", "phase %s", msg.phase.c_str());
    if (!event.empty()) {
        logEvent("EMERGENCY", "%s %s", event.c_str(), text.c_str());
        out_.event(event.c_str(), text);
    }
    if (walkN + walkS > 0) out_.event("WALK", format("%d %d", walkN, walkS));
    pm.arm(std::max(1, simclk_ms_until(deadline, 1000)));
    return changed;
}

// --------------------------------------------------------------- statistics

static std::string vehicleList(const LaneQueue &q, double now)
{
    std::string s;
    for (int i = 0; i < q.size() && i < 12; i++)
        s += format("%s%d:%d:%.0f", i ? "," : "", q.at(i).id, q.at(i).type, std::max(0.0, now - q.at(i).tArrive));
    return s.empty() ? "-" : s;
}

std::string IntersectionController::statLine(double now)
{
    Lock l(state_);
    Lock k(queue_);
    long served = normalServed_ + emgServed_;
    int maxQ = 0, total = 0;
    double pendingWait = 0, oldest = 0;
    for (auto &q : q_) {
        maxQ = std::max(maxQ, q.maxSize());
        total += q.size();
        for (int i = 0; i < q.size(); i++) {
            if (q.at(i).emergency()) continue;
            double w = std::max(0.0, now - q.at(i).tArrive);
            pendingWait += w;
            oldest = std::max(oldest, w);
        }
    }
    int normalWaiting = 0;
    for (auto &q : q_) for (int i = 0; i < q.size(); i++) normalWaiting += !q.at(i).emergency();
    std::string cross;
    for (auto &c : crossing_)
        cross += format("%s%d:%d:%d:%.2f", cross.empty() ? "" : ",", c.v.id, c.v.lane, c.v.type,
                        std::min(1.0, (now - c.start) / (c.end - c.start)));
    std::string incoming;
    for (auto &v : incoming_)
        incoming += format("%s%d:%d:%.2f", incoming.empty() ? "" : ",", v.id, v.lane,
                           std::min(1.0, (now - v.tDetect) / EMG_APPROACH));
    int sem = 0;
    sem_getvalue(&junction_, &sem);
    const bool hold = sig_.holding();
    std::string s = format(
        "t=%.1f phase=%s left=%.1f algo=%d green=%g yellow=%g allred=%g cycles=%ld walks=%ld bad=%ld "
        "qN=%d qS=%d qE=%d qW=%d servedN=%ld servedS=%ld servedE=%ld servedW=%ld "
        "generated=%ld served=%ld dropped=%ld waiting=%d maxq=%d avgwait=%.2f maxwait=%.1f oldest=%.1f sem=%d ",
        now, phaseName(sig_.phase()), hold ? 0.0 : std::max(0.0, sig_.phaseEnd() - now), sig_.cfg.sched_algo,
        sig_.cfg.green, sig_.cfg.yellow, sig_.cfg.all_red, sig_.cycles(), sig_.walks(), sig_.badTransitions(),
        q_[0].size(), q_[1].size(), q_[2].size(), q_[3].size(), served_[0], served_[1], served_[2], served_[3],
        generated_, served, dropped_, total, maxQ, normalServed_ ? waitSum_ / normalServed_ : 0.0, waitMax_,
        oldest, sem);
    // avgwaitall also counts vehicles that are still queued. Without them an
    // overloaded intersection would look better than it is.
    long all = normalServed_ + normalWaiting;
    s += format("avgwaitall=%.2f emgserved=%ld emgtravel=%.2f emgpending=%zu ", all ? (waitSum_ + pendingWait) / all : 0.0,
                emgServed_, emgServed_ ? emgTravel_ / emgServed_ : 0.0, preempt_.size());
    s += format("preempt=%d preemptlane=%s preemptfor=%.1f pedpending=%d pedserved=%ld ",
                sig_.preempting() ? 1 : 0, preempt_.empty() ? "-" : laneName(preempt_.front()),
                sig_.preempting() ? now - preemptStart_ : 0.0, pedN_ + pedS_, pedServed_);
    s += "cross=" + (cross.empty() ? "-" : cross) + " incoming=" + (incoming.empty() ? "-" : incoming);
    for (int i = 0; i < LANE_COUNT; i++) s += format(" list%s=", laneName(i)) + vehicleList(q_[i], now);
    return s;
}

void IntersectionController::report(const std::string &token)
{
    out_.stat(statLine(simclk_now()) + " report=" + token);
}
