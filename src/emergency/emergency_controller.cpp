// emergency_controller.cpp - see emergency_controller.h
//
// Sequence of one request (report, section 9.1):
//   GUI -> M2 (EMG) -> FIFO CMD PREEMPT -> M1,  M2 killpg(SIGUSR2) -> corridor
//   GUI -> M3 (EMG_BEGIN) -> FIFO ACK PEDCLEAR -> M1
//   M1: yellow + all-red (or pedestrian clearance), emergency green, vehicle passes
//   M1 -> GUI (PREEMPT_END) -> M3 (EMG_END);  M2 resynchronises the corridor
#include "emergency_controller.h"
#include "logger.h"

#include <cstdio>

EmergencyController::EmergencyController(Sender s) : send_(std::move(s)) { pthread_mutex_init(&m_, nullptr); }
EmergencyController::~EmergencyController() { pthread_mutex_destroy(&m_); }

bool EmergencyController::request(const std::string &route, bool priority, double now)
{
    if (!validRoute(route)) return false;
    bool ok;
    if (priority) {
        ok = send_("parking", "EMG_BEGIN");
        ok = send_("corridor", "EMG " + route) && ok;
    } else {
        ok = send_("intersection", "EMV " + (route == "C" ? std::string("W") : route));
    }
    EmergencyRecord r;
    r.requested = now;
    r.route = route;
    r.priority = priority;
    if (!ok) r.status = "failed";
    pthread_mutex_lock(&m_);
    log_.push_back(r);
    pthread_mutex_unlock(&m_);
    logEvent("EMERGENCY", "request: route %s, preemption %s%s", route.c_str(), priority ? "on" : "off",
             ok ? "" : " - could not be delivered");
    return ok;
}

void EmergencyController::cancel(double now)
{
    send_("corridor", "CANCEL");
    send_("parking", "EMG_END");
    pthread_mutex_lock(&m_);
    for (auto &r : log_)
        if (r.status == "active" && r.priority) finish(r, "cancelled", now);
    pthread_mutex_unlock(&m_);
}

void EmergencyController::finish(EmergencyRecord &r, const char *status, double now)
{
    r.status = status;
    r.duration = now - r.requested;
}

void EmergencyController::onEvent(const std::string &module, const std::string &type, const std::string &text,
                                  double now)
{
    bool end = false;
    pthread_mutex_lock(&m_);
    if (module == "intersection" && type == "EMERGENCY_PASSED" && !text.empty()) {
        const std::string lane(1, text.back());       // "vehicle <id> from <lane>"
        for (auto &r : log_)
            if (r.status == "active" && (r.route == lane || (r.route == "C" && !r.priority && lane == "W"))) {
                finish(r, "completed", now);
                break;
            }
    } else if (module == "intersection" && type == "PREEMPT_TIMEOUT") {
        for (auto &r : log_)
            if (r.status == "active" && r.priority && (r.route == text || (r.route == "C" && text == "W"))) {
                finish(r, "timeout", now);
                break;
            }
    } else if (module == "intersection" && type == "PREEMPT_END") {
        end = true;
    } else if (module == "corridor" && type == "CORRIDOR_DONE") {
        char why[32] = "completed";
        sscanf(text.c_str(), "%31s", why);
        for (auto &r : log_)
            if (r.status == "active" && r.route == "C" && r.priority) finish(r, why, now);
    }
    pthread_mutex_unlock(&m_);
    if (end) send_("parking", "EMG_END");             // pedestrians may walk again
}

void EmergencyController::reset(double now)
{
    pthread_mutex_lock(&m_);
    for (auto &r : log_)
        if (r.status == "active") finish(r, "cancelled", now);
    pthread_mutex_unlock(&m_);
}

std::vector<EmergencyRecord> EmergencyController::history()
{
    pthread_mutex_lock(&m_);
    auto h = log_;
    pthread_mutex_unlock(&m_);
    return h;
}
