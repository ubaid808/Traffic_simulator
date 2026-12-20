// corridor_manager.h - shared state and threads of Module 2.
//
// Threads:  main thread        - reads all pipes/FIFOs (producer of platoon events)
//           offset_calculator  - fixed or speed-adaptive offsets
//           platoon_tracker    - consumer of platoon events, moves platoons on
//           gui_feeder         - STAT lines; created with a 256 KB stack
// Locks:    state mutex -> offset mutex -> child mutex (fixed order)
// Semaphores: the bounded platoon-event buffer (free slots / filled slots)
#pragma once
#include "common_types.h"
#include "green_wave.h"
#include "ipc.h"
#include "process_manager.h"

#include <deque>
#include <map>
#include <pthread.h>
#include <random>
#include <semaphore.h>

const int MAX_JUNCTIONS = 5;

struct PlatoonEvent {
    enum Kind { Arrive, Depart, Quit } kind = Quit;
    ArrMsg arr{};
    DepMsg dep{};
};

// Classic producer-consumer buffer: two counting semaphores and one mutex.
// The mutex is only taken after the semaphore wait has finished.
class EventBuffer {
public:
    EventBuffer();
    ~EventBuffer();
    void put(const PlatoonEvent &e);      // blocks while the buffer is full
    PlatoonEvent take();                  // blocks while it is empty
    int used();
    static const int SIZE = 32;
private:
    PlatoonEvent buf_[SIZE];
    int in_ = 0, out_ = 0;
    sem_t free_, filled_;
    pthread_mutex_t m_;
};

class CorridorManager {
public:
    CorridorManager();
    ~CorridorManager();
    int run();

private:
    // corridor_manager.cpp (main thread)
    bool startThreads();
    bool spawnJunction(int j);
    void control(const std::string &line);
    void stateLine(const std::string &line);
    void junctionLine(const std::string &line);
    void tick(double now);
    void referenceGreen(double t);
    void releasePlatoon(double t);
    void reapDead();
    void shutdown();
    void toChild(int j, const std::string &line);
    void signalChildren(int sig);
    double currentTrafficSpeed(double t) const;   // state mutex held
    double cycle() const { return cfg_.cycle(); } // state mutex held

    // corridor emergency (emergency_route.cpp)
    void startEmergency(const std::string &route);
    void moveEmergency(double now);
    void endEmergency(const char *why);

    // offset_calculator.cpp
    static void *offsetEntry(void *);
    void offsetLoop();
    void sendTiming(bool announce);

    // platoon_tracker.cpp
    static void *trackerEntry(void *);
    void trackerLoop();
    void onArrive(const ArrMsg &a);
    void onDepart(const DepMsg &d);
    void forward(int toJunction, int count, double depart, double entry, double speed, double stops, bool lead);

    // gui feeder (corridor_manager.cpp)
    static void *feederEntry(void *);
    void feederLoop();
    std::string statLine(double now);

    StatusPipe out_{1, "corridor"};
    FifoWriter cmd_{TSIM_FIFO_M2_CMD};
    EventBuffer events_;
    int stop_ = 0;                        // __atomic
    pthread_t offsetThread_{}, trackerThread_{}, feederThread_{};
    int threads_ = 0;
    size_t feederStack_ = 0;

    pthread_mutex_t state_;
    pthread_cond_t work_;                 // wakes the offset calculator (state_)
    // --- state_ ---
    Config cfg_;
    bool begun_ = false;
    bool recalc_ = false, force_ = false;
    double ref_ = -1;                     // start of the reference green all cycles use
    double lastRelease_ = -1;
    double lastStateAt_ = 0;
    bool freeRunning_ = false;
    std::string j1Phase_ = "-";
    long resyncs_ = 0, cycles_ = 0;
    double drift_ = 0;
    int queued_ = 0;                      // vehicles waiting at junction 1
    int fromM1_ = 0;
    std::mt19937 rng_;
    double sweepPhase_ = 0;
    MovingAverage speed_{5};
    struct Group {                        // vehicles between two junctions
        int to; int count; int taken;
        double depart, entry, speed, stops; // stops per vehicle so far
        bool lead, arrived;
    };
    std::map<int, Group> groups_;
    int nextGroup_ = 1;
    long done_ = 0;
    double stopsSum_ = 0, travelSum_ = 0, bandSum_ = 0;
    long bandN_ = 0;
    std::string jState_[MAX_JUNCTIONS + 1];
    int jWaiting_[MAX_JUNCTIONS + 1] = {0};
    struct {
        bool active = false, travelling = false, sawGreen = false;
        double start = 0, travelStart = 0;
        int nextJunction = 2;
    } emg_;

    pthread_mutex_t offsets_;
    std::vector<double> table_;           // --- offsets_ ---
    long updates_ = 0;

    pthread_mutex_t child_;
    ChildProcess sim_[MAX_JUNCTIONS + 1]; // --- child_ --- index = junction 2..n
    int restarts_ = 0;
    LineReader reader_[MAX_JUNCTIONS + 1];
};

struct MutexLock {
    explicit MutexLock(pthread_mutex_t &m) : m_(m) { pthread_mutex_lock(&m_); }
    ~MutexLock() { pthread_mutex_unlock(&m_); }
    pthread_mutex_t &m_;
};
