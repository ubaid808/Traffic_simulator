// preemption_manager.h - signal sets that hold the normal phase timer.
//
// Normal operation:  the phase timer is SIGALRM (setitimer).
// During preemption: SIGALRM is blocked with sigprocmask(), so the normal timer
//                    cannot change a phase. Clearance times use a second timer
//                    (SIGRTMIN) and the main thread waits in sigsuspend() with a
//                    mask that still admits SIGUSR1, SIGCHLD and SIGINT.
//
// Outside of wait() all of these signals are blocked. A signal that arrives
// while the controller is busy therefore stays pending and wakes the next
// sigsuspend() at once: no wake-up can be lost.
#pragma once
#include <signal.h>
#include <time.h>

class PreemptionManager {
public:
    PreemptionManager();
    ~PreemptionManager();
    void begin();                  // block SIGALRM, switch to the clearance timer
    void end();                    // restore normal operation
    bool active() const { return active_; }
    void arm(int ms);              // wake wait() after ms (0: no timer)
    void wait();                   // sigsuspend until any admitted signal arrives
private:
    sigset_t normalWait_, preemptWait_;
    timer_t clearance_;
    bool active_ = false, haveTimer_ = false;
};
