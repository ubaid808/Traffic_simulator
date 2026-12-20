// emergency_controller.h - application side of the group feature: history of all
// requests and the messages that coordinate the three modules.
#pragma once
#include <functional>
#include <pthread.h>
#include <string>
#include <vector>

struct EmergencyRecord {
    double requested = 0;              // simulated time
    std::string route;                 // N S E W or C (corridor)
    bool priority = true;              // preemption on/off
    double duration = -1;              // seconds until the vehicle had passed
    std::string status = "active";     // active, completed, timeout, cancelled, failed
};

class EmergencyController {
public:
    // send(module, line) writes to the control pipe of a manager.
    using Sender = std::function<bool(const std::string &, const std::string &)>;
    explicit EmergencyController(Sender s);
    ~EmergencyController();

    bool request(const std::string &route, bool priority, double now);
    void cancel(double now);
    void onEvent(const std::string &module, const std::string &type, const std::string &text, double now);
    void reset(double now);            // simulation stopped
    std::vector<EmergencyRecord> history();
    static bool validRoute(const std::string &r) { return r == "N" || r == "S" || r == "E" || r == "W" || r == "C"; }
private:
    void finish(EmergencyRecord &r, const char *status, double now);
    Sender send_;
    pthread_mutex_t m_;
    std::vector<EmergencyRecord> log_;
};
