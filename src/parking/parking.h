// parking.h - logic of Module 3 without processes or threads (unit-tested).
// Owner: Danish Niaz (24270)
#pragma once
#include "common_types.h"
#include <deque>
#include <map>

enum ParkType { PK_CAR = 0, PK_VAN, PK_BUS };
inline int parkSize(int type) { return type + 1; }        // 1, 2 or 3 consecutive slots
const char *parkName(int type);

// ---- parking_allocator.cpp ------------------------------------------------
// The row of slots is treated like memory: 0 = free, otherwise the vehicle id.

int firstFit(const std::vector<int> &slots, int n);       // first run >= n, or -1
int bestFit(const std::vector<int> &slots, int n);        // smallest run >= n, or -1

struct Fragmentation {
    int freeSlots = 0, largestRun = 0, runs = 0;
    int wasted = 0;                // free slots in runs too short for a bus
    double external = 0;           // 1 - largest free run / all free slots
};
Fragmentation fragmentation(const std::vector<int> &slots);

// ---- ticket_manager.cpp ---------------------------------------------------

struct Ticket {
    int id = 0, type = 0, size = 1, start = -1;
    double entry = 0, duration = 0;
    bool warned = false;
    double expiry() const { return entry + duration; }
};

// Slot table and tickets belong together: a slot is freed exactly when its
// ticket is removed. Not locked itself; the manager holds the parking mutex.
class ParkingLot {
public:
    explicit ParkingLot(int slots = 40) : slots_(slots, 0) {}
    int size() const { return (int)slots_.size(); }
    int occupied() const { return occupied_; }
    const std::vector<int> &slots() const { return slots_; }
    const std::map<int, Ticket> &tickets() const { return tickets_; }

    int find(AllocAlgo a, int n) const { return a == ALLOC_BEST ? bestFit(slots_, n) : firstFit(slots_, n); }
    bool park(Ticket t, int start);                 // false if any slot is taken
    int leave(int id);                              // slots freed, 0 if unknown
    std::vector<Ticket> expired(double now) const;
    std::vector<Ticket> expiringSoon(double now, double within);   // each one only once
private:
    std::vector<int> slots_;
    std::map<int, Ticket> tickets_;
    int occupied_ = 0;
};

// ---- pedestrian_controller.cpp --------------------------------------------

struct Batch { char side; int count; };

// Pedestrians waiting on the two sides. Requests are merged into batches of up
// to five; a batch is sent when it is full or its first person waited 3 s.
class PedestrianQueue {
public:
    static const int BATCH = 5;
    void add(char side, int count, double now);
    std::vector<Batch> takeBatches(double now);     // marks them as forwarded
    void served(char side, int count, double now);  // a walk phase was granted
    int waiting(char side) const;
    double oldest(double now) const;
    long servedCount() const { return served_; }
    double averageWait() const { return served_ ? waitSum_ / served_ : 0; }
private:
    struct Person { double since; bool sent; };
    std::deque<Person> &side(char s) { return s == 'N' ? n_ : s_; }
    std::deque<Person> n_, s_;
    long served_ = 0;
    double waitSum_ = 0;
};
