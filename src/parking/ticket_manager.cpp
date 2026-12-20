// ticket_manager.cpp - slot table and parking tickets (Module 3)
#include "parking.h"

bool ParkingLot::park(Ticket t, int start)
{
    if (start < 0 || t.id <= 0 || t.size < 1 || start + t.size > size() || tickets_.count(t.id)) return false;
    for (int i = 0; i < t.size; i++)
        if (slots_[start + i] != 0) return false;        // never hand out a slot twice
    for (int i = 0; i < t.size; i++) slots_[start + i] = t.id;
    t.start = start;
    occupied_ += t.size;
    tickets_[t.id] = t;
    return true;
}

int ParkingLot::leave(int id)
{
    auto it = tickets_.find(id);
    if (it == tickets_.end()) return 0;
    const int n = it->second.size;
    for (int i = 0; i < n; i++) slots_[it->second.start + i] = 0;
    occupied_ -= n;
    tickets_.erase(it);
    return n;
}

std::vector<Ticket> ParkingLot::expired(double now) const
{
    std::vector<Ticket> v;
    for (auto &t : tickets_)
        if (t.second.expiry() <= now) v.push_back(t.second);
    return v;
}

std::vector<Ticket> ParkingLot::expiringSoon(double now, double within)
{
    std::vector<Ticket> v;
    for (auto &t : tickets_) {
        if (t.second.warned || t.second.expiry() - now > within) continue;
        t.second.warned = true;
        v.push_back(t.second);
    }
    return v;
}
