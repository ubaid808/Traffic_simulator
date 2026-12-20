// corridor_manager.cpp - the process of Module 2: Signal Corridor (Green Wave).
// Owner: Bilal Fahad (242787)
#include "corridor_manager.h"
#include "logger.h"
#include "simulation_clock.h"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <unistd.h>

static volatile sig_atomic_t sawInt, sawChild;
static void onSignal(int sig)
{
    if (sig == SIGCHLD) sawChild = 1;
    else sawInt = 1;
}

CorridorManager::CorridorManager() : rng_(std::random_device{}())
{
    pthread_mutex_init(&state_, nullptr);
    pthread_mutex_init(&offsets_, nullptr);
    pthread_mutex_init(&child_, nullptr);
    pthread_cond_init(&work_, nullptr);
}

CorridorManager::~CorridorManager()
{
    pthread_cond_destroy(&work_);
    pthread_mutex_destroy(&state_);
    pthread_mutex_destroy(&offsets_);
    pthread_mutex_destroy(&child_);
}

// ---------------------------------------------------------------- processes

bool CorridorManager::spawnJunction(int j)
{
    double headway;
    {
        MutexLock l(state_);
        headway = cfg_.headway;
    }
    ChildProcess c;
    std::string err;
    // The child stays in our process group, so killpg() reaches all junctions.
    if (!spawnProcess("junction_sim", {format("%d", j), format("%g", headway)}, false, c, err)) {
        logEvent("PROCESS_ERROR", "%s", err.c_str());
        out_.event("ERROR", err);
        return false;
    }
    logEvent("PROCESS_START", "junction_sim %d pid %d", j, (int)c.pid);
    MutexLock l(child_);
    sim_[j] = c;
    reader_[j] = LineReader();
    return true;
}

void CorridorManager::toChild(int j, const std::string &line)
{
    MutexLock l(child_);
    if (j < 2 || j > MAX_JUNCTIONS || sim_[j].in < 0) return;
    if (!writeAll(sim_[j].in, line) && !(errno == EPIPE && sawInt))   // at shutdown they may be gone
        logEvent("IPC_ERROR", "pipe to junction %d: %s", j, strerror(errno));
}

void CorridorManager::signalChildren(int sig)
{
    MutexLock l(child_);
    for (auto &c : sim_)
        if (c.pid > 0) kill(c.pid, sig);
}

void CorridorManager::reapDead()
{
    std::vector<pid_t> pids;
    {
        MutexLock l(child_);
        for (auto &c : sim_) pids.push_back(c.pid);
    }
    for (auto &x : reapChildren(pids)) {
        int j = 0;
        {
            MutexLock l(child_);
            for (int i = 2; i <= MAX_JUNCTIONS; i++)
                if (sim_[i].pid == x.pid) {
                    j = i;
                    sim_[i].pid = -1;
                    closeFd(sim_[i].in);
                    closeFd(sim_[i].out);
                }
        }
        logEvent("PROCESS_EXIT", "junction_sim %d pid %d %s", j, (int)x.pid, x.text().c_str());
        if (x.clean() || sawInt) continue;
        out_.event("WARNING", format("junction %d ", j) + x.text() + ", restarting it");
        {
            MutexLock l(state_);                  // vehicles inside that process are lost
            for (auto it = groups_.begin(); it != groups_.end();)
                it = it->second.to == j ? groups_.erase(it) : std::next(it);
        }
        if (restarts_++ < 10 && spawnJunction(j)) {
            MutexLock l(state_);
            recalc_ = force_ = true;
            pthread_cond_signal(&work_);
        }
    }
}

// ------------------------------------------------------------------ threads

bool CorridorManager::startThreads()
{
    int e = pthread_create(&offsetThread_, nullptr, offsetEntry, this);
    if (!e) { threads_++; e = pthread_create(&trackerThread_, nullptr, trackerEntry, this); }
    if (!e) {
        threads_++;
        pthread_attr_t at;                        // the GUI feeder gets a 256 KB stack
        pthread_attr_init(&at);
        e = pthread_attr_setstacksize(&at, 256 * 1024);
        if (!e) e = pthread_create(&feederThread_, &at, feederEntry, this);
        pthread_attr_getstacksize(&at, &feederStack_);
        pthread_attr_destroy(&at);
        if (!e) threads_++;
    }
    if (e) {
        logEvent("THREAD_ERROR", "pthread_create: %s", strerror(e));
        out_.event("ERROR", std::string("cannot create a corridor thread: ") + strerror(e));
    }
    return !e;
}

void *CorridorManager::feederEntry(void *a)
{
    pthread_setname_np(pthread_self(), "gui_feeder");
    static_cast<CorridorManager *>(a)->feederLoop();
    return nullptr;
}

void CorridorManager::feederLoop()
{
    while (!flag_get(&stop_)) {
        out_.stat(statLine(simclk_now()));
        struct timespec ts = {0, 80 * 1000 * 1000};
        nanosleep(&ts, nullptr);
    }
}

// ----------------------------------------------------------------- messages

void CorridorManager::control(const std::string &line)
{
    auto w = split(line, ' ');
    if (w.empty()) return;
    if (w[0] == "SET" && w.size() == 3) {
        std::string err;
        bool timing = false, started;
        double cyc;
        {
            MutexLock l(state_);
            double oldCycle = cycle(), oldGreen = cfg_.green;
            int oldAlgo = cfg_.offset_algo, n = cfg_.junctions;
            cfg_.set(w[1], w[2], &err);
            started = begun_;
            if (started) cfg_.junctions = n;      // the number of processes is fixed while running
            if (w[1] == "seed" && cfg_.seed) {
                rng_.seed(cfg_.seed);
                sweepPhase_ = std::uniform_real_distribution<>(0, 2 * M_PI)(rng_);
            }
            cyc = cycle();
            timing = cyc != oldCycle || cfg_.green != oldGreen;
            if (oldAlgo != cfg_.offset_algo)
                logEvent("ALGORITHM", "offsets are now %s", cfg_.offset_algo ? "speed-adaptive" : "fixed");
            if (started) {
                recalc_ = true;
                if (timing) force_ = true;
                pthread_cond_signal(&work_);
            }
        }
        if (!err.empty()) { logEvent("CONFIG_ERROR", "%s", err.c_str()); out_.event("ERROR", err); }
        if (timing && started) cmd_.send(format("CMD CYCLE %.2f\n", cyc));
    } else if (w[0] == "BEGIN") {
        int n;
        double cyc;
        {
            MutexLock l(state_);
            n = cfg_.junctions;
            cyc = cycle();
            lastStateAt_ = lastRelease_ = simclk_now();
        }
        for (int j = 2; j <= n; j++) spawnJunction(j);
        {
            MutexLock l(state_);
            begun_ = recalc_ = force_ = true;
            pthread_cond_signal(&work_);
        }
        cmd_.send(format("CMD CYCLE %.2f\n", cyc));
    } else if (w[0] == "RESYNC") {
        MutexLock l(state_);
        recalc_ = force_ = true;
        pthread_cond_signal(&work_);
    } else if (w[0] == "EMG" && w.size() == 2) {
        startEmergency(w[1]);
    } else if (w[0] == "CANCEL") {
        cmd_.send("CMD PREEMPT CANCEL\n");
        endEmergency("cancelled");
    } else if (w[0] == "REPORT" && w.size() == 2) {
        out_.stat(statLine(simclk_now()) + " report=" + w[1]);
    } else if (w[0] != "CLOCK") {
        logEvent("IPC_ERROR", "unknown control line: %s", line.c_str());
    }
}

// STATE from the Intersection Core, which is junction 1 of the corridor.
void CorridorManager::stateLine(const std::string &line)
{
    StateMsg m;
    if (!parseState(line, m)) { logEvent("IPC_ERROR", "malformed STATE message: %s", line.c_str()); return; }
    double now = simclk_now();
    bool green = false;
    {
        MutexLock l(state_);
        j1Phase_ = m.phase;
        lastStateAt_ = now;
        freeRunning_ = false;
        if (!cfg_.coupled) return;
        if (m.phase == "EW_GREEN") green = true;
        if (m.phase == "EW_YELLOW") fromM1_ += (m.released + 1) / 2;   // the eastbound half
        if (emg_.active && !emg_.travelling) {
            if (m.phase == "EMG_EW") emg_.sawGreen = true;
            else if (emg_.sawGreen) { emg_.travelling = true; emg_.travelStart = now; }
        }
    }
    if (green) referenceGreen(now);
}

void CorridorManager::junctionLine(const std::string &line)
{
    PlatoonEvent e;
    JstMsg s;
    if (parseArr(line, e.arr)) { e.kind = PlatoonEvent::Arrive; events_.put(e); }
    else if (parseDep(line, e.dep)) { e.kind = PlatoonEvent::Depart; events_.put(e); }
    else if (parseJst(line, s)) {
        MutexLock l(state_);
        jState_[s.junction] = s.state;
        jWaiting_[s.junction] = s.waiting;
    } else logEvent("IPC_ERROR", "malformed junction message: %s", line.c_str());
}

// ------------------------------------------------------- reference junction

// Junction 1 turned green. If its cycle has drifted from what the downstream
// junctions assume, restart them; then release the waiting vehicles as a platoon.
void CorridorManager::referenceGreen(double t)
{
    bool resync;
    {
        MutexLock l(state_);
        drift_ = ref_ < 0 ? 0 : offsetDifference(t, ref_, cycle());
        resync = ref_ < 0 || std::fabs(drift_) > 1.0;
        if (resync) ref_ = t;
        cycles_++;
        recalc_ = true;                           // the adaptive algorithm runs every cycle
        pthread_cond_signal(&work_);
        MutexLock k(offsets_);
        if (!table_.empty()) {
            bandSum_ += greenBandwidth(table_, cfg_.spacing, currentTrafficSpeed(t), cycle(), cfg_.green);
            bandN_++;
        }
    }
    if (resync) {
        logEvent("RESYNC", "reference green at %.1f s, SIGUSR1 to all junctions", t);
        sendTiming(false);
    }
    releasePlatoon(t);
}

double CorridorManager::currentTrafficSpeed(double t) const
{
    if (!cfg_.speed_sweep) return cfg_.traffic_speed;
    return 15 + 5 * std::sin(2 * M_PI * t / 600 + sweepPhase_);    // 10..20 m/s
}

void CorridorManager::releasePlatoon(double t)
{
    int n;
    double speed, headway;
    {
        MutexLock l(state_);
        double mean = cfg_.volume * std::max(0.0, t - lastRelease_) / 60;
        if (mean > 0) queued_ += std::poisson_distribution<>(mean)(rng_);
        queued_ = std::min(queued_ + fromM1_, 500);
        fromM1_ = 0;
        lastRelease_ = t;
        headway = cfg_.headway;
        n = std::min(queued_, (int)(cfg_.green / headway));
        queued_ -= n;
        speed = currentTrafficSpeed(t) + std::normal_distribution<>(0, 0.5)(rng_);
        speed = std::max(3.0, speed);
    }
    for (int k = 0; k < n; k += 5) {
        double dep = t + k * headway;
        forward(2, std::min(5, n - k), dep, dep, speed, 0, k == 0);
    }
}

void CorridorManager::tick(double now)
{
    bool grid = false;
    double at = 0;
    {
        MutexLock l(state_);
        if (!begun_) return;
        if (cfg_.coupled && now - lastStateAt_ > 4 * cfg_.max_green + 60 && !freeRunning_) {
            freeRunning_ = true;                  // module 1 is silent: run on our own
            logEvent("WARNING", "no STATE messages from module 1, corridor runs free");
            out_.event("WARNING", "no data from the intersection, corridor runs on its own clock");
        }
        if (!cfg_.coupled || freeRunning_) {
            at = std::floor(now / cycle()) * cycle();
            grid = at > lastRelease_ || (ref_ < 0 && now >= at);
        }
    }
    if (grid) referenceGreen(at);
    moveEmergency(now);
}

// --------------------------------------------------------------- statistics

std::string CorridorManager::statLine(double now)
{
    MutexLock l(state_);
    std::string off, st, wt, pl;
    double band;
    long updates;
    const double v = currentTrafficSpeed(now);
    {
        MutexLock k(offsets_);
        for (double o : table_) off += format("%s%.2f", off.empty() ? "" : ",", o);
        band = table_.empty() ? 0 : greenBandwidth(table_, cfg_.spacing, v, cycle(), cfg_.green);
        updates = updates_;
    }
    for (int j = 1; j <= cfg_.junctions; j++) {
        std::string s = jState_[j].empty() ? "RED" : jState_[j];
        if (j == 1) {
            if (cfg_.coupled && !freeRunning_)
                s = j1Phase_ == "EW_GREEN" || j1Phase_ == "EMG_EW" ? "GREEN" : j1Phase_ == "EW_YELLOW" ? "YELLOW" : "RED";
            else {
                double p = std::fmod(now, cycle());
                s = p < cfg_.green ? "GREEN" : p < cfg_.green + cfg_.yellow ? "YELLOW" : "RED";
            }
        }
        st += (j > 1 ? "," : "") + s;
    }
    // Positions for the animation; a group that arrived stands at the stop line.
    int shown = 0;
    for (auto &g : groups_) {
        const Group &x = g.second;
        double from = (x.to - 2) * cfg_.spacing;
        if (now < x.depart || ++shown > 60) continue;
        double pos = std::min(from + (now - x.depart) * x.speed, from + cfg_.spacing);
        pl += format("%s%.0f:%d", pl.empty() ? "" : ",", pos, x.count - x.taken);
    }
    double epos = -1;
    if (emg_.active) epos = emg_.travelling ? (now - emg_.travelStart) * 20 : 0;
    std::string pids;
    {
        MutexLock k(child_);
        for (int j = 2; j <= cfg_.junctions; j++) pids += format("%s%d", j > 2 ? "," : "", (int)sim_[j].pid);
    }
    return format("t=%.1f n=%d cycle=%.1f green=%g yellow=%g spacing=%g ref=%.1f off=%s jst=%s algo=%d design=%.1f "
                  "speed=%.1f measured=%.1f volume=%g queued=%d band=%.1f avgband=%.2f resyncs=%ld updates=%ld "
                  "cycles=%ld drift=%.1f synced=%d done=%ld stops=%.3f travel=%.1f buffer=%d stack=%zu free=%d ",
                  now, cfg_.junctions, cycle(), cfg_.green, cfg_.yellow, cfg_.spacing, ref_,
                  off.empty() ? "-" : off.c_str(), st.c_str(), cfg_.offset_algo, cfg_.design_speed, v,
                  speed_.value(), cfg_.volume, queued_, band, bandN_ ? bandSum_ / bandN_ : 0.0, resyncs_, updates,
                  cycles_, drift_, ref_ >= 0 && !emg_.active ? 1 : 0, done_,
                  done_ ? stopsSum_ / done_ : 0.0, done_ ? travelSum_ / done_ : 0.0, events_.used(), feederStack_,
                  !cfg_.coupled || freeRunning_) +
           format("emg=%d emgpos=%.0f emgfor=%.1f cmdsent=%ld simpids=%s plat=", emg_.active ? 1 : 0, epos,
                  emg_.active ? now - emg_.start : 0.0, cmd_.sent(), pids.c_str()) + (pl.empty() ? "-" : pl);
}

// --------------------------------------------------------------------- main

int CorridorManager::run()
{
    std::string err;
    int stateFd = -1;
    if (!fifoCreate(TSIM_FIFO_M1_STATE, err) || !fifoCreate(TSIM_FIFO_M2_CMD, err) ||
        (stateFd = fifoOpenReader(TSIM_FIFO_M1_STATE, err)) < 0) {
        logEvent("IPC_ERROR", "%s", err.c_str());
        out_.event("ERROR", err);
        return 1;
    }
    // All of these signals are blocked except inside ppoll(), so a flag can
    // never be missed between testing it and going to sleep.
    sigset_t blocked, waiting;
    sigemptyset(&blocked);
    for (int s : {SIGCHLD, SIGINT, SIGTERM}) sigaddset(&blocked, s);
    sigprocmask(SIG_BLOCK, &blocked, &waiting);
    for (int s : {SIGCHLD, SIGINT, SIGTERM}) sigdelset(&waiting, s);

    bool ok = startThreads();
    out_.stat(format("pid=%d ready=1", (int)getpid()));
    LineReader ctl, st;
    while (ok && !sawInt) {
        if (sawChild) { sawChild = 0; reapDead(); }
        struct pollfd p[2 + MAX_JUNCTIONS + 1] = {{STDIN_FILENO, POLLIN, 0}, {stateFd, POLLIN, 0}};
        for (int j = 0; j <= MAX_JUNCTIONS; j++) p[2 + j] = {sim_[j].out, POLLIN, 0};  // only we change these
        struct timespec ts = {0, 10 * 1000 * 1000};
        int r = ppoll(p, 2 + MAX_JUNCTIONS + 1, &ts, &waiting);
        if (r < 0 && errno != EINTR) { logEvent("IPC_ERROR", "ppoll: %s", strerror(errno)); break; }
        if (r > 0) {
            std::vector<std::string> lines;
            if (p[0].revents) {
                bool open = ctl.read(STDIN_FILENO, lines);
                for (auto &l : lines) control(l);
                if (!open) break;                 // the main application is gone
                lines.clear();
            }
            if (p[1].revents) {
                st.read(stateFd, lines);
                for (auto &l : lines) stateLine(l);
            }
            for (int j = 2; j <= MAX_JUNCTIONS; j++) {
                if (!p[2 + j].revents) continue;
                lines.clear();
                if (!reader_[j].read(p[2 + j].fd, lines)) {
                    MutexLock l(child_);
                    closeFd(sim_[j].out);
                }
                for (auto &l : lines) junctionLine(l);
            }
        }
        tick(simclk_now());
    }
    shutdown();
    closeFd(stateFd);
    fifoRemove(TSIM_FIFO_M2_CMD);
    return ok ? 0 : 1;
}

void CorridorManager::shutdown()
{
    logEvent("SHUTDOWN", "stopping threads and junction processes");
    flag_set(&stop_, 1);
    {
        MutexLock l(state_);
        pthread_cond_broadcast(&work_);
    }
    if (threads_ >= 2) events_.put(PlatoonEvent());      // Quit for the tracker
    if (threads_ >= 1) pthread_join(offsetThread_, nullptr);
    if (threads_ >= 2) pthread_join(trackerThread_, nullptr);
    if (threads_ >= 3) pthread_join(feederThread_, nullptr);
    for (int j = 2; j <= MAX_JUNCTIONS; j++) {
        if (sim_[j].pid <= 0) continue;
        ExitInfo x;
        stopChild(sim_[j], SIGTERM, 1000, &x);
        logEvent("PROCESS_EXIT", "junction_sim %d pid %d %s", j, (int)x.pid, x.text().c_str());
    }
    cmd_.close();
}

int main()
{
    for (int s : {SIGCHLD, SIGINT, SIGTERM}) installHandler(s, onSignal);
    for (int s : {SIGPIPE, SIGUSR1, SIGUSR2}) installHandler(s, SIG_IGN);
    logOpen("CORRIDOR");
    if (simclk_attach() < 0) { perror("corridor_manager: clock"); return 1; }
    logEvent("STARTUP", "corridor manager started, process group %d", (int)getpgrp());
    int r;
    {
        CorridorManager m;
        r = m.run();
    }
    logEvent("SHUTDOWN", "corridor manager finished");
    logClose();
    simclk_destroy();
    return r;
}
