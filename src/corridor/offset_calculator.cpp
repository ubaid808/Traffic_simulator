// offset_calculator.cpp - thread that computes the green-wave offsets (Module 2)
#include "corridor_manager.h"
#include "logger.h"
#include "simulation_clock.h"

#include <cmath>

void *CorridorManager::offsetEntry(void *a)
{
    pthread_setname_np(pthread_self(), "offset_calc");
    static_cast<CorridorManager *>(a)->offsetLoop();
    return nullptr;
}

void CorridorManager::offsetLoop()
{
    for (;;) {
        Config c;
        double speed;
        bool force;
        {
            MutexLock l(state_);
            while (!recalc_ && !flag_get(&stop_)) pthread_cond_wait(&work_, &state_);
            if (flag_get(&stop_)) return;
            recalc_ = false;
            force = force_;
            force_ = false;
            c = cfg_;
            // Fixed algorithm: always the design speed.
            // Adaptive: moving average of the last five measured platoons.
            speed = c.offset_algo == OFF_ADAPTIVE && speed_.full() ? speed_.value() : c.design_speed;
        }
        auto fresh = greenWaveOffsets(c.junctions, c.spacing, speed, c.cycle());
        bool changed = false;
        {
            MutexLock l(offsets_);
            if (table_.size() != fresh.size()) { table_ = fresh; force = true; }
            for (size_t i = 1; i < fresh.size(); i++) {
                // Corrections of up to one second are not worth a resynchronisation.
                if (!force && std::fabs(offsetDifference(fresh[i], table_[i], c.cycle())) <= 1.0) continue;
                if (fresh[i] == table_[i] && !force) continue;
                table_[i] = fresh[i];
                changed = true;
                updates_++;
            }
        }
        if (changed) {
            std::string t;
            for (double o : fresh) t += format(" %.1f", o);
            logEvent("OFFSET", "%s offsets at %.1f m/s:%s", c.offset_algo == OFF_ADAPTIVE ? "adaptive" : "fixed",
                     speed, t.c_str());
            sendTiming(true);
        }
    }
}

// Give every junction its timing, then restart all cycles with SIGUSR1.
// With `announce` the offsets also go to the Intersection Core over the FIFO.
void CorridorManager::sendTiming(bool announce)
{
    Config c;
    double ref;
    std::vector<double> off;
    {
        MutexLock l(state_);
        c = cfg_;
        ref = ref_;
        resyncs_++;
        MutexLock k(offsets_);
        off = table_;
    }
    for (size_t i = 1; i < off.size(); i++) {
        int j = (int)i + 1;
        toChild(j, format(FMT_CYC, c.cycle(), c.green, c.yellow, c.all_red) + format(FMT_OFF, off[i]) +
                       format(FMT_REF, ref < 0 ? 0.0 : ref));
        if (announce) cmd_.send(format("CMD OFFSET %d %.2f\n", j, off[i]));
    }
    signalChildren(SIGUSR1);
}
