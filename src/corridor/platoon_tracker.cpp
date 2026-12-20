// platoon_tracker.cpp - bounded event buffer and the thread that follows the
// platoons from junction to junction (Module 2)
#include "corridor_manager.h"
#include "logger.h"
#include "simulation_clock.h"

#include <cerrno>

// --------------------------------------------------------------- EventBuffer

EventBuffer::EventBuffer()
{
    sem_init(&free_, 0, SIZE);
    sem_init(&filled_, 0, 0);
    pthread_mutex_init(&m_, nullptr);
}

EventBuffer::~EventBuffer()
{
    sem_destroy(&free_);
    sem_destroy(&filled_);
    pthread_mutex_destroy(&m_);
}

void EventBuffer::put(const PlatoonEvent &e)
{
    while (sem_wait(&free_) < 0 && errno == EINTR) {}
    pthread_mutex_lock(&m_);
    buf_[in_] = e;
    in_ = (in_ + 1) % SIZE;
    pthread_mutex_unlock(&m_);
    sem_post(&filled_);
}

PlatoonEvent EventBuffer::take()
{
    while (sem_wait(&filled_) < 0 && errno == EINTR) {}
    pthread_mutex_lock(&m_);
    PlatoonEvent e = buf_[out_];
    out_ = (out_ + 1) % SIZE;
    pthread_mutex_unlock(&m_);
    sem_post(&free_);
    return e;
}

int EventBuffer::used()
{
    int n = 0;
    sem_getvalue(&filled_, &n);
    return n;
}

// ------------------------------------------------------------ tracker thread

void *CorridorManager::trackerEntry(void *a)
{
    pthread_setname_np(pthread_self(), "platoon_track");
    static_cast<CorridorManager *>(a)->trackerLoop();
    return nullptr;
}

void CorridorManager::trackerLoop()
{
    for (;;) {
        PlatoonEvent e = events_.take();
        if (e.kind == PlatoonEvent::Quit) return;
        if (e.kind == PlatoonEvent::Arrive) onArrive(e.arr);
        else onDepart(e.dep);
    }
}

// A group reached a junction: distance / driving time is its measured speed.
void CorridorManager::onArrive(const ArrMsg &a)
{
    MutexLock l(state_);
    for (auto &g : groups_) {                     // oldest group first
        Group &x = g.second;
        if (x.to != a.junction || x.arrived) continue;
        x.arrived = true;
        if (x.lead && a.time > x.depart) speed_.add(cfg_.spacing / (a.time - x.depart));
        return;
    }
}

// Part of a group (or all of it) left a junction: send it on to the next one.
void CorridorManager::onDepart(const DepMsg &d)
{
    int to = 0;
    double entry = 0, speed = 0, stops = 0;
    bool lead = false;
    {
        MutexLock l(state_);
        auto it = groups_.find(d.platoon);
        if (it == groups_.end()) return;          // the junction process was restarted
        Group &g = it->second;
        entry = g.entry + g.taken * cfg_.headway;
        speed = g.speed;
        stops = g.stops + (double)d.stops / d.count;
        lead = g.lead && g.taken == 0;
        g.taken += d.count;
        if (g.taken >= g.count) groups_.erase(it);
        if (d.junction >= cfg_.junctions) {       // left the corridor
            done_ += d.count;
            stopsSum_ += stops * d.count;
            travelSum_ += (d.time - entry) * d.count;
        } else {
            to = d.junction + 1;
        }
    }
    if (to) forward(to, d.count, d.time, entry, speed, stops, lead);
}

void CorridorManager::forward(int to, int count, double depart, double entry, double speed, double stops, bool lead)
{
    int id;
    double arrive;
    {
        MutexLock l(state_);
        id = nextGroup_++;
        arrive = depart + cfg_.spacing / speed;
        groups_[id] = Group{to, count, 0, depart, entry, speed, stops, lead, false};
    }
    toChild(to, format(FMT_PLT, id, arrive, count));
}
