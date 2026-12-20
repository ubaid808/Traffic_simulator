// parking_manager.cpp - the process of Module 3: Parking & Pedestrians.
// Owner: Danish Niaz (24270)
//
// Main thread:     pipes, control messages and signals
// entry_gate:      arriving vehicles (joinable)
// exit_gate:       expired tickets and manual exits (DETACHED)
// ped_wait:        batches pedestrians and sends them to module 1 (joinable)
//
// Semaphore freeSlots_: one permit per free slot. A vehicle of size n needs n
//   permits before it may look for a place, so it never searches a lot that
//   cannot hold it. No mutex is held while taking permits.
// Mutex parking_:  slot table, tickets, pedestrian queue, statistics.
//
// SIGALRM fires once per simulated second. Its handler only sets a flag; the
// exit-gate thread does the work. SIGUSR2 switches the "LOT FULL" sign.
#include "ipc.h"
#include "logger.h"
#include "parking.h"
#include "process_manager.h"
#include "simulation_clock.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <pthread.h>
#include <random>
#include <semaphore.h>
#include <sys/time.h>
#include <unistd.h>

static volatile sig_atomic_t sawInt, sawChild, sawAlarm, sawUsr2;
static void onSignal(int sig)
{
    if (sig == SIGALRM) sawAlarm = 1;
    else if (sig == SIGCHLD) sawChild = 1;
    else if (sig == SIGUSR2) sawUsr2++;
    else sawInt = 1;
}

namespace {
struct Lock {
    explicit Lock(pthread_mutex_t &m) : m_(m) { pthread_mutex_lock(&m_); }
    ~Lock() { pthread_mutex_unlock(&m_); }
    pthread_mutex_t &m_;
};
}

class ParkingManager {
public:
    ParkingManager();
    ~ParkingManager();
    int run();
private:
    struct Request { int type; double minutes; };

    static void *entryEntry(void *);
    static void *exitEntry(void *);
    static void *pedEntry(void *);
    void entryLoop();
    void exitLoop();
    void pedLoop();
    void control(const std::string &line);
    void pedLine(const std::string &line);
    void tryPark(int type, double minutes, double age);
    void armTimer();
    void startGenerator();
    std::string statLine(double now);
    bool stopped() { return flag_get(&stop_); }

    StatusPipe out_{STDOUT_FILENO, "parking"};
    FifoWriter ped_{TSIM_FIFO_PED_REQ};
    ChildProcess gen_;                              // main thread only
    int restarts_ = 0;
    int stop_ = 0;

    sem_t freeSlots_;
    bool semReady_ = false;
    sem_t exitWork_, exitDone_;
    pthread_t entry_{}, pedWait_{};

    pthread_mutex_t parking_;
    pthread_cond_t changed_;                        // request, pedestrian or shutdown
    // --- protected by parking_ ---
    Config cfg_;
    ParkingLot lot_;
    PedestrianQueue peds_;
    std::deque<Request> requests_;                  // manual entries from the GUI
    std::deque<int> exits_;                         // manual exits
    bool emergency_ = false, closed_ = false, fullShown_ = false;
    std::mt19937 rng_;
    int nextId_ = 1;
    double nextArrival_ = 1e18;
    long arrived_ = 0, parked_ = 0, rejectedFull_ = 0, rejectedFrag_ = 0, expired_ = 0, left_ = 0;
    double allocNs_ = 0;
    long allocs_ = 0;
    double fragSum_ = 0, wasteSum_ = 0, occSum_ = 0;
    long samples_ = 0;
};

ParkingManager::ParkingManager() : rng_(std::random_device{}())
{
    sem_init(&exitWork_, 0, 0);
    sem_init(&exitDone_, 0, 0);
    pthread_mutex_init(&parking_, nullptr);
    pthread_condattr_t a;                           // timed waits use CLOCK_MONOTONIC
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&changed_, &a);
    pthread_condattr_destroy(&a);
}

ParkingManager::~ParkingManager()
{
    if (semReady_) sem_destroy(&freeSlots_);
    sem_destroy(&exitWork_);
    sem_destroy(&exitDone_);
    pthread_cond_destroy(&changed_);
    pthread_mutex_destroy(&parking_);
}

static void waitMs(pthread_cond_t *c, pthread_mutex_t *m, int ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_nsec += ms * 1000000L;
    ts.tv_sec += ts.tv_nsec / 1000000000L;
    ts.tv_nsec %= 1000000000L;
    pthread_cond_timedwait(c, m, &ts);
}

// -------------------------------------------------------------- entry gate

void *ParkingManager::entryEntry(void *a)
{
    pthread_setname_np(pthread_self(), "entry_gate");
    static_cast<ParkingManager *>(a)->entryLoop();
    return nullptr;
}

static double expInterval(std::mt19937 &r, double perMinute)
{
    return perMinute > 0 ? std::exponential_distribution<>(perMinute / 60)(r) : 1e18;
}

void ParkingManager::entryLoop()
{
    double target;
    {
        Lock l(parking_);
        nextArrival_ = simclk_now() + expInterval(rng_, cfg_.park_rate);
        target = cfg_.prefill * lot_.size();
    }
    // Experiments start with a partly filled lot: vehicles that "arrived earlier".
    for (int guard = 0; guard < 400 && !stopped(); guard++) {
        Request r;
        double age;
        {
            Lock l(parking_);
            if (lot_.occupied() >= target) break;
            int x = std::uniform_int_distribution<>(0, 99)(rng_);
            r.type = x < 60 ? PK_CAR : x < 85 ? PK_VAN : PK_BUS;
            r.minutes = std::uniform_real_distribution<>(cfg_.ticket_min, cfg_.ticket_max)(rng_);
            age = std::uniform_real_distribution<>(0, 1)(rng_) * r.minutes * 60;
        }
        tryPark(r.type, r.minutes, age);
    }
    if (target > 0) {
        Lock l(parking_);                           // the filling is not part of the result
        arrived_ = parked_ = rejectedFull_ = rejectedFrag_ = allocs_ = 0;
        allocNs_ = 0;
    }
    while (!stopped()) {
        Request r{-1, 0};
        {
            Lock l(parking_);
            const double now = simclk_now();
            if (!requests_.empty()) {
                r = requests_.front();
                requests_.pop_front();
            } else if (now >= nextArrival_) {
                nextArrival_ += expInterval(rng_, cfg_.park_rate);
                int x = std::uniform_int_distribution<>(0, 99)(rng_);
                r.type = x < 60 ? PK_CAR : x < 85 ? PK_VAN : PK_BUS;
                r.minutes = std::uniform_real_distribution<>(cfg_.ticket_min, cfg_.ticket_max)(rng_);
            } else {
                waitMs(&changed_, &parking_, std::max(1, simclk_ms_until(nextArrival_, 50)));
            }
        }
        if (r.type >= 0) tryPark(r.type, r.minutes, 0);
    }
}

void ParkingManager::tryPark(int type, double minutes, double age)
{
    const int n = parkSize(type);
    // 1. Take one permit per slot. If the lot cannot hold the vehicle it is
    //    rejected instead of blocking the gate for everybody behind it.
    int got = 0;
    while (got < n && sem_trywait(&freeSlots_) == 0) got++;
    const bool room = got == n;

    Ticket t;
    int start = -1;
    bool closed;
    {
        Lock l(parking_);
        arrived_++;
        t.id = nextId_++;
        t.type = type;
        t.size = n;
        t.entry = simclk_now() - age;
        t.duration = minutes * 60;
        closed = closed_;
        if (room && !closed) {
            // 2. Look for consecutive slots. The search is repeated to get a
            //    measurable time; it does not change anything.
            const AllocAlgo a = (AllocAlgo)cfg_.alloc_algo;
            struct timespec t0, t1;
            const int REPEAT = 32;
            clock_gettime(CLOCK_MONOTONIC, &t0);
            for (int i = 0; i < REPEAT; i++) {
                start = lot_.find(a, n);
                __asm__ volatile("" : : "r"(start) : "memory");   // keep the loop
            }
            clock_gettime(CLOCK_MONOTONIC, &t1);
            allocNs_ += ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / REPEAT;
            allocs_++;
            if (start >= 0 && !lot_.park(t, start)) start = -1;
        }
        if (start >= 0) parked_++;
        else if (!room || closed) rejectedFull_++;
        else rejectedFrag_++;
    }
    if (start < 0) {
        for (int i = 0; i < got; i++) sem_post(&freeSlots_);      // give the permits back
        const char *why = closed ? "lot closed" : room ? "no consecutive slots" : "lot full";
        logEvent("PARK_REJECT", "%s %d rejected: %s", parkName(type), t.id, why);
        out_.event("REJECTED", format("%s %d rejected: %s", parkName(type), t.id, why));
        return;
    }
    logEvent("PARK_ALLOC", "%s %d got slots %d-%d for %.1f min", parkName(type), t.id, start + 1, start + n, minutes);
    if (age == 0) out_.event("PARKED", format("%s %d parked in slot %d", parkName(type), t.id, start + 1));
}

// --------------------------------------------------------------- exit gate

void *ParkingManager::exitEntry(void *a)
{
    auto *self = static_cast<ParkingManager *>(a);
    pthread_setname_np(pthread_self(), "exit_gate");
    self->exitLoop();
    sem_post(&self->exitDone_);                     // a detached thread cannot be joined
    return nullptr;
}

void ParkingManager::exitLoop()
{
    for (;;) {
        while (sem_wait(&exitWork_) < 0 && errno == EINTR) {}
        if (stopped()) return;
        std::vector<Ticket> out, soon;
        std::vector<int> manual;
        int freed = 0;
        {
            Lock l(parking_);
            const double now = simclk_now();
            out = lot_.expired(now);
            for (auto &t : out) { freed += lot_.leave(t.id); expired_++; }
            while (!exits_.empty()) {
                int id = exits_.front(), n = lot_.leave(id);
                exits_.pop_front();
                if (n) { freed += n; left_++; manual.push_back(id); }
            }
            soon = lot_.expiringSoon(now, 15);
            Fragmentation f = fragmentation(lot_.slots());
            fragSum_ += f.external;
            wasteSum_ += f.wasted;
            occSum_ += (double)lot_.occupied() / lot_.size();
            samples_++;
        }
        for (int i = 0; i < freed; i++) sem_post(&freeSlots_);   // after the slots are really free
        for (auto &t : out) {
            logEvent("PARK_RELEASE", "ticket of %s %d expired, slots %d-%d are free", parkName(t.type), t.id,
                     t.start + 1, t.start + t.size);
            out_.event("EXPIRED", format("%s %d: ticket expired, slot %d free", parkName(t.type), t.id, t.start + 1));
        }
        for (int id : manual) {
            logEvent("PARK_RELEASE", "vehicle %d left by request", id);
            out_.event("LEFT", format("vehicle %d left", id));
        }
        for (auto &t : soon) out_.event("EXPIRING", format("%s %d: ticket ends soon", parkName(t.type), t.id));
    }
}

// -------------------------------------------------------------- pedestrians

void *ParkingManager::pedEntry(void *a)
{
    pthread_setname_np(pthread_self(), "ped_wait");
    static_cast<ParkingManager *>(a)->pedLoop();
    return nullptr;
}

void ParkingManager::pedLoop()
{
    while (!stopped()) {
        std::vector<Batch> b;
        {
            Lock l(parking_);
            if (!emergency_) b = peds_.takeBatches(simclk_now());   // nobody is sent out during an emergency
            if (b.empty()) waitMs(&changed_, &parking_, 20);
        }
        for (auto &x : b) {
            const std::string line = format("PED %c %d\n", x.side, x.count);
            // Keep trying while module 1 is still starting; the request must not get lost.
            while (!ped_.send(line) && !stopped()) {
                struct timespec ts = {0, 20 * 1000 * 1000};
                nanosleep(&ts, nullptr);
            }
            logEvent("PED_REQUEST", "forwarded %d pedestrian(s), side %c", x.count, x.side);
        }
    }
}

void ParkingManager::pedLine(const std::string &line)
{
    PedMsg m;
    if (!parsePed(line, m)) { logEvent("IPC_ERROR", "malformed pedestrian message: %s", line.c_str()); return; }
    Lock l(parking_);
    peds_.add(m.side, m.count, m.time >= 0 ? m.time : simclk_now());
    pthread_cond_broadcast(&changed_);
}

// -------------------------------------------------------------- main thread

void ParkingManager::armTimer()
{
    struct itimerval t;
    memset(&t, 0, sizeof t);
    if (simclk_running()) {                         // one simulated second
        long us = std::max(5000L, (long)(1e6 / simclk_speed()));
        t.it_interval.tv_sec = t.it_value.tv_sec = us / 1000000;
        t.it_interval.tv_usec = t.it_value.tv_usec = us % 1000000;
    }
    setitimer(ITIMER_REAL, &t, nullptr);
}

void ParkingManager::startGenerator()
{
    double rate;
    int seed;
    {
        Lock l(parking_);
        rate = cfg_.ped_rate;
        seed = cfg_.seed ? cfg_.seed + 7 + restarts_ : 0;
    }
    std::string err;
    if (!spawnProcess("ped_gen", {format("%g", rate), format("%d", seed)}, false, gen_, err)) {
        logEvent("PROCESS_ERROR", "%s", err.c_str());
        out_.event("ERROR", err);
        return;
    }
    logEvent("PROCESS_START", "ped_gen pid %d", (int)gen_.pid);
    out_.stat(format("genpid=%d", (int)gen_.pid));
}

void ParkingManager::control(const std::string &line)
{
    auto w = split(line, ' ');
    if (w.empty()) return;
    if (w[0] == "SET" && w.size() == 3) {
        std::string err;
        {
            Lock l(parking_);
            int old = cfg_.alloc_algo, slots = cfg_.slots;
            double rate = cfg_.park_rate;
            cfg_.set(w[1], w[2], &err);
            if (semReady_) cfg_.slots = slots;      // the lot cannot change size while running
            if (w[1] == "seed" && cfg_.seed) rng_.seed(cfg_.seed);
            if (cfg_.park_rate != rate) nextArrival_ = simclk_now() + expInterval(rng_, cfg_.park_rate);
            if (cfg_.alloc_algo != old)
                logEvent("ALGORITHM", "slot allocation is now %s", cfg_.alloc_algo ? "Best-Fit" : "First-Fit");
            pthread_cond_broadcast(&changed_);
        }
        if (!err.empty()) { logEvent("CONFIG_ERROR", "%s", err.c_str()); out_.event("ERROR", err); }
        else if (w[1] == "ped_rate" && gen_.in >= 0) writeAll(gen_.in, format(FMT_RATE, atof(w[2].c_str())));
    } else if (w[0] == "BEGIN" && !semReady_) {
        int slots;
        {
            Lock l(parking_);
            lot_ = ParkingLot(cfg_.slots);
            slots = cfg_.slots;
        }
        sem_init(&freeSlots_, 0, slots);
        semReady_ = true;
        pthread_attr_t at;
        pthread_t t;
        pthread_attr_init(&at);
        pthread_attr_setdetachstate(&at, PTHREAD_CREATE_DETACHED);
        int e = pthread_create(&t, &at, exitEntry, this);
        pthread_attr_destroy(&at);
        if (!e) e = pthread_create(&entry_, nullptr, entryEntry, this);
        if (!e) e = pthread_create(&pedWait_, nullptr, pedEntry, this);
        if (e) {
            logEvent("THREAD_ERROR", "pthread_create: %s", strerror(e));
            out_.event("ERROR", std::string("cannot create a parking thread: ") + strerror(e));
            _exit(1);                               // the application notices and reports it
        }
        startGenerator();
        armTimer();
    } else if (w[0] == "CLOCK") {
        armTimer();
    } else if (w[0] == "PARK" && w.size() == 3) {   // PARK <type 0-2> <minutes>
        Lock l(parking_);
        int type = atoi(w[1].c_str());
        double min = atof(w[2].c_str());
        if (type >= PK_CAR && type <= PK_BUS && min > 0 && min <= 240) requests_.push_back({type, min});
        pthread_cond_broadcast(&changed_);
    } else if (w[0] == "LEAVE" && w.size() == 2) {
        {
            Lock l(parking_);
            exits_.push_back(atoi(w[1].c_str()));
        }
        sem_post(&exitWork_);
    } else if (w[0] == "PED" && w.size() == 3) {    // button in the GUI
        pedLine(line);
    } else if (w[0] == "WALK" && w.size() == 3) {   // module 1 granted a walk phase
        Lock l(parking_);
        const double now = simclk_now();
        peds_.served('N', atoi(w[1].c_str()), now);
        peds_.served('S', atoi(w[2].c_str()), now);
    } else if (w[0] == "EMG_BEGIN") {
        {
            Lock l(parking_);
            emergency_ = true;
        }
        logEvent("EMERGENCY", "pedestrians are held back, clearance acknowledged");
        ped_.send("ACK PEDCLEAR\n");
    } else if (w[0] == "EMG_END") {
        Lock l(parking_);
        emergency_ = false;
        pthread_cond_broadcast(&changed_);
    } else if (w[0] == "REPORT" && w.size() == 2) {
        out_.stat(statLine(simclk_now()) + " report=" + w[1]);
    } else {
        logEvent("IPC_ERROR", "unknown control line: %s", line.c_str());
    }
}

std::string ParkingManager::statLine(double now)
{
    Lock l(parking_);
    const Fragmentation f = fragmentation(lot_.slots());
    const long rejected = rejectedFull_ + rejectedFrag_;
    int sem = 0;
    if (semReady_) sem_getvalue(&freeSlots_, &sem);
    std::string v;
    for (auto &p : lot_.tickets()) {
        const Ticket &t = p.second;
        v += format("%s%d:%d:%d:%.0f:%.0f", v.empty() ? "" : ",", t.id, t.type, t.start,
                    std::max(0.0, t.expiry() - now), t.duration);
    }
    const bool full = f.freeSlots == 0;
    if (full && !fullShown_) out_.event("FULL", "the parking lot is full");
    fullShown_ = full;
    return format("t=%.1f slots=%d occupied=%d free=%d largest=%d runs=%d wasted=%d frag=%.3f algo=%d sem=%d "
                  "arrived=%ld parked=%ld rejected=%ld rejfull=%ld rejfrag=%ld expired=%ld left=%ld allocns=%.1f "
                  "avgfrag=%.4f avgwaste=%.3f avgocc=%.4f closed=%d pedN=%d pedS=%d pedserved=%ld pedwait=%.1f "
                  "pedoldest=%.1f held=%d fifosent=%ld usr2=%d veh=",
                  now, lot_.size(), lot_.occupied(), f.freeSlots, f.largestRun, f.runs, f.wasted, f.external,
                  cfg_.alloc_algo, sem, arrived_, parked_, rejected, rejectedFull_, rejectedFrag_, expired_, left_,
                  allocs_ ? allocNs_ / allocs_ : 0.0, samples_ ? fragSum_ / samples_ : 0.0,
                  samples_ ? wasteSum_ / samples_ : 0.0, samples_ ? occSum_ / samples_ : 0.0, closed_ ? 1 : 0,
                  peds_.waiting('N'), peds_.waiting('S'), peds_.servedCount(), peds_.averageWait(), peds_.oldest(now),
                  emergency_ ? 1 : 0, ped_.sent(), (int)sawUsr2) + (v.empty() ? "-" : v);
}

int ParkingManager::run()
{
    std::string err;
    if (!fifoCreate(TSIM_FIFO_PED_REQ, err)) {
        logEvent("IPC_ERROR", "%s", err.c_str());
        out_.event("ERROR", err);
        return 1;
    }
    sigset_t blocked, waiting;
    sigemptyset(&blocked);
    for (int s : {SIGCHLD, SIGINT, SIGTERM, SIGALRM, SIGUSR2}) sigaddset(&blocked, s);
    sigprocmask(SIG_BLOCK, &blocked, &waiting);
    for (int s : {SIGCHLD, SIGINT, SIGTERM, SIGALRM, SIGUSR2}) sigdelset(&waiting, s);

    out_.stat(format("pid=%d ready=1", (int)getpid()));
    LineReader ctl, pr;
    double nextStat = 0;
    int usr2 = 0;
    while (!sawInt) {
        if (sawAlarm) {
            sawAlarm = 0;
            sem_post(&exitWork_);                   // the exit gate frees expired tickets
        }
        if (usr2 != sawUsr2) {
            usr2 = sawUsr2;
            Lock l(parking_);
            closed_ = !closed_;
            logEvent("SIGNAL", "SIGUSR2: LOT FULL sign is %s", closed_ ? "on" : "off");
        }
        if (sawChild) {
            sawChild = 0;
            for (auto &x : reapChildren({gen_.pid})) {
                gen_.pid = -1;
                closeFd(gen_.in);
                closeFd(gen_.out);
                logEvent("PROCESS_EXIT", "ped_gen pid %d %s", (int)x.pid, x.text().c_str());
                if (!x.clean() && !sawInt) {
                    out_.event("WARNING", "ped_gen " + x.text() + ", restarting it");
                    if (restarts_++ < 3) startGenerator();
                }
            }
        }
        struct pollfd p[2] = {{STDIN_FILENO, POLLIN, 0}, {gen_.out, POLLIN, 0}};
        struct timespec ts = {0, 50 * 1000 * 1000};
        int r = ppoll(p, 2, &ts, &waiting);
        if (r < 0 && errno != EINTR) { logEvent("IPC_ERROR", "ppoll: %s", strerror(errno)); break; }
        if (r > 0) {
            std::vector<std::string> lines;
            if (p[0].revents) {
                bool open = ctl.read(STDIN_FILENO, lines);
                for (auto &l : lines) control(l);
                if (!open) break;
                lines.clear();
            }
            if (p[1].revents && gen_.out >= 0) {
                if (!pr.read(gen_.out, lines)) closeFd(gen_.out);
                for (auto &l : lines) pedLine(l);
            }
        }
        double real = simclk_mono();
        if (semReady_ && real >= nextStat) {
            nextStat = real + 0.08;
            out_.stat(statLine(simclk_now()));
        }
    }
    // ---- clean shutdown ----
    logEvent("SHUTDOWN", "stopping threads and ped_gen");
    struct itimerval off;
    memset(&off, 0, sizeof off);
    setitimer(ITIMER_REAL, &off, nullptr);
    flag_set(&stop_, 1);
    {
        Lock l(parking_);
        pthread_cond_broadcast(&changed_);
    }
    if (semReady_) {
        pthread_join(entry_, nullptr);
        pthread_join(pedWait_, nullptr);
        sem_post(&exitWork_);
        while (sem_wait(&exitDone_) < 0 && errno == EINTR) {}
    }
    if (gen_.pid > 0) {
        ExitInfo x;
        stopChild(gen_, SIGTERM, 1000, &x);
        logEvent("PROCESS_EXIT", "ped_gen pid %d %s", (int)x.pid, x.text().c_str());
    }
    ped_.close();
    fifoRemove(TSIM_FIFO_PED_REQ);
    return 0;
}

int main()
{
    for (int s : {SIGCHLD, SIGINT, SIGTERM, SIGALRM, SIGUSR2}) installHandler(s, onSignal);
    for (int s : {SIGPIPE, SIGUSR1}) installHandler(s, SIG_IGN);
    logOpen("PARKING");
    if (simclk_attach() < 0) { perror("parking_manager: clock"); return 1; }
    logEvent("STARTUP", "parking manager started, process group %d", (int)getpgrp());
    int r;
    {
        ParkingManager m;
        r = m.run();
    }
    logEvent("SHUTDOWN", "parking manager finished");
    logClose();
    simclk_destroy();
    return r;
}
