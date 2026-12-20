// test_parking.cpp - Module 3: allocation, tickets, pedestrians
#include "../src/parking/parking.h"
#include "check.h"
#include <cstdlib>

static std::vector<int> lot(const char *s)
{
    std::vector<int> v;
    for (; *s; s++) v.push_back(*s == '.' ? 0 : 1);
    return v;
}

int main()
{
    TEST("First-Fit and Best-Fit on fixed patterns");
    auto a = lot("X....X..X...");
    CHECK(firstFit(a, 1) == 1);
    CHECK(bestFit(a, 1) == 6);
    CHECK(firstFit(a, 2) == 1);
    CHECK(bestFit(a, 2) == 6);
    CHECK(firstFit(a, 3) == 1);
    CHECK(bestFit(a, 3) == 9);
    CHECK(firstFit(a, 5) == -1);
    CHECK(bestFit(a, 5) == -1);
    CHECK(firstFit(lot("XXXX"), 1) == -1);
    CHECK(bestFit(lot("XXXX"), 1) == -1);
    CHECK(firstFit(lot("...."), 4) == 0);
    CHECK(bestFit(lot("...."), 4) == 0);
    CHECK(firstFit(lot("X.X.X.X"), 2) == -1);          // 3 free slots, but not consecutive
    CHECK(bestFit(lot("X.X.X.X"), 2) == -1);

    TEST("Fragmentation");
    Fragmentation f = fragmentation(a);
    CHECK(f.freeSlots == 9 && f.largestRun == 4 && f.runs == 3 && f.wasted == 2);
    CHECK_NEAR(f.external, 1 - 4.0 / 9, 1e-9);
    CHECK_NEAR(fragmentation(lot("XX")).external, 0, 1e-9);

    TEST("Slots never overlap and are always released (20000 random steps)");
    for (AllocAlgo algo : {ALLOC_FIRST, ALLOC_BEST}) {
        ParkingLot p(40);
        srand(7);
        int id = 1;
        bool ok = true;
        for (int i = 0; i < 10000; i++) {
            if (rand() % 100 < 60) {
                Ticket t;
                t.id = id++;
                t.type = rand() % 3;
                t.size = parkSize(t.type);
                int at = p.find(algo, t.size);
                if (at >= 0) ok = ok && p.park(t, at);
            } else if (!p.tickets().empty()) {
                auto it = p.tickets().begin();
                std::advance(it, rand() % p.tickets().size());
                int n = it->second.size;
                ok = ok && p.leave(it->first) == n;
            }
            int used = 0, sum = 0;
            for (int s : p.slots()) used += s != 0;
            for (auto &t : p.tickets()) sum += t.second.size;
            ok = ok && used == sum && used == p.occupied();
        }
        CHECK(ok);
    }

    TEST("A slot cannot be given away twice");
    ParkingLot p(10);
    Ticket t;
    t.id = 1; t.size = 3;
    CHECK(p.park(t, 2));
    t.id = 2;
    CHECK(!p.park(t, 4));
    CHECK(!p.park(t, 8));                              // past the end
    CHECK(p.park(t, 5));
    CHECK(p.leave(99) == 0);

    TEST("Ticket expiry");
    ParkingLot e(10);
    Ticket k;
    k.id = 5; k.size = 2; k.entry = 100; k.duration = 60;
    CHECK(e.park(k, 0));
    CHECK(e.expired(159.9).empty());
    CHECK(e.expiringSoon(150, 15).size() == 1);
    CHECK(e.expiringSoon(151, 15).empty());            // warned only once
    CHECK(e.expired(160).size() == 1);
    CHECK(e.leave(5) == 2);
    CHECK(e.occupied() == 0);

    TEST("Pedestrian batches of up to five");
    PedestrianQueue q;
    q.add('N', 2, 0);
    CHECK(q.takeBatches(1).empty());                   // not full and not old enough
    auto b = q.takeBatches(3.1);
    CHECK(b.size() == 1 && b[0].side == 'N' && b[0].count == 2);
    q.add('S', 12, 10);
    b = q.takeBatches(10);
    CHECK(b.size() == 2 && b[0].count == 5 && b[1].count == 5);
    CHECK(q.waiting('S') == 12);
    q.served('S', 10, 20);
    CHECK(q.waiting('S') == 2 && q.servedCount() == 10);
    CHECK_NEAR(q.averageWait(), 10, 1e-9);
    q.served('S', 5, 21);                              // the rest was never forwarded
    CHECK(q.waiting('S') == 2);
    return testResult();
}
