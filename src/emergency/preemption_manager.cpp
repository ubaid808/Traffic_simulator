// preemption_manager.cpp - see preemption_manager.h
#include "preemption_manager.h"
#include "logger.h"

#include <cerrno>
#include <cstring>
#include <sys/time.h>

PreemptionManager::PreemptionManager()
{
    // normalWait_: what is blocked while waiting in normal operation = nothing we use.
    sigfillset(&normalWait_);
    for (int s : {SIGALRM, SIGUSR1, SIGCHLD, SIGINT, SIGTERM}) sigdelset(&normalWait_, s);
    // preemptWait_: the same, but SIGALRM stays blocked and SIGRTMIN is admitted.
    preemptWait_ = normalWait_;
    sigaddset(&preemptWait_, SIGALRM);
    sigdelset(&preemptWait_, SIGRTMIN);

    struct sigevent ev;
    memset(&ev, 0, sizeof ev);
    ev.sigev_notify = SIGEV_SIGNAL;
    ev.sigev_signo = SIGRTMIN;
    haveTimer_ = timer_create(CLOCK_MONOTONIC, &ev, &clearance_) == 0;
    if (!haveTimer_) logEvent("SIGNAL_ERROR", "timer_create: %s", strerror(errno));
}

PreemptionManager::~PreemptionManager()
{
    if (haveTimer_) timer_delete(clearance_);
}

void PreemptionManager::begin()
{
    if (active_) return;
    sigset_t alrm;
    sigemptyset(&alrm);
    sigaddset(&alrm, SIGALRM);
    sigprocmask(SIG_BLOCK, &alrm, nullptr);
    active_ = true;
    logEvent("SIGNAL", "SIGALRM blocked (sigprocmask): normal phase changes are held");
}

void PreemptionManager::end()
{
    if (!active_) return;
    arm(0);
    active_ = false;                // wait() admits SIGALRM again
    logEvent("SIGNAL", "SIGALRM admitted again: normal phase timer restored");
}

void PreemptionManager::arm(int ms)
{
    if (active_) {
        struct itimerspec t;
        memset(&t, 0, sizeof t);
        t.it_value.tv_sec = ms / 1000;
        t.it_value.tv_nsec = (ms % 1000) * 1000000L;
        if (haveTimer_) timer_settime(clearance_, 0, &t, nullptr);
    } else {
        struct itimerval t;
        memset(&t, 0, sizeof t);
        t.it_value.tv_sec = ms / 1000;
        t.it_value.tv_usec = (ms % 1000) * 1000L;
        setitimer(ITIMER_REAL, &t, nullptr);
    }
}

void PreemptionManager::wait() { sigsuspend(active_ ? &preemptWait_ : &normalWait_); }
