// test_scheduling.cpp - Module 1: scheduling, queues, phases, waiting time
#include "../src/intersection/intersection.h"
#include "check.h"

int main()
{
    TEST("Round-Robin alternates");
    CHECK(nextPhaseRoundRobin(DIR_NS) == DIR_EW);
    CHECK(nextPhaseRoundRobin(DIR_EW) == DIR_NS);

    TEST("Longest-Queue-First picks the longer combined queue");
    SchedInput in;
    in.queue[DIR_NS] = 3; in.queue[DIR_EW] = 7;
    CHECK(nextPhaseLQF(in, 90) == DIR_EW);
    in.queue[DIR_NS] = 8;
    CHECK(nextPhaseLQF(in, 90) == DIR_NS);
    in.queue[DIR_EW] = 8;
    CHECK(nextPhaseLQF(in, 90) == DIR_NS);            // tie

    TEST("LQF starvation limit");
    in.queue[DIR_NS] = 50; in.queue[DIR_EW] = 1;
    in.redFor[DIR_EW] = 89;
    CHECK(nextPhaseLQF(in, 90) == DIR_NS);
    in.redFor[DIR_EW] = 91;
    CHECK(nextPhaseLQF(in, 90) == DIR_EW);
    in.queue[DIR_EW] = 0;                              // nobody waits there
    CHECK(nextPhaseLQF(in, 90) == DIR_NS);
    in.queue[DIR_EW] = 1; in.redFor[DIR_NS] = 95;      // both starve: longer wait wins
    CHECK(nextPhaseLQF(in, 90) == DIR_NS);

    TEST("LQF green time");
    CHECK_NEAR(greenTimeLQF(0, 10, 40), 10, 1e-9);
    CHECK_NEAR(greenTimeLQF(6, 10, 40), 22, 1e-9);
    CHECK_NEAR(greenTimeLQF(100, 10, 40), 40, 1e-9);

    TEST("Lane queue: FIFO order, front insertion, capacity");
    LaneQueue q;
    Vehicle v;
    CHECK(!q.pop(v));
    for (int i = 0; i < LaneQueue::CAPACITY; i++) { v.id = i; CHECK(q.pushBack(v)); }
    CHECK(!q.pushBack(v));
    CHECK(!q.pushFront(v));
    for (int i = 0; i < 10; i++) { q.pop(v); CHECK(v.id == i); }
    v.id = 999;
    CHECK(q.pushFront(v));
    CHECK(q.size() == LaneQueue::CAPACITY - 9);
    q.pop(v);
    CHECK(v.id == 999);
    CHECK(q.maxSize() == LaneQueue::CAPACITY);

    TEST("Vehicle waiting time is kept through the queue");
    LaneQueue w;
    Vehicle a;
    a.tArrive = 12.5;
    w.pushBack(a);
    Vehicle b;
    w.pop(b);
    CHECK_NEAR(40.0 - b.tArrive, 27.5, 1e-9);

    TEST("Default cycle lasts 50 seconds in the right order");
    SignalController s;
    SignalController::Inputs none;
    s.start(0);
    double t = s.phaseEnd();
    s.timerExpired(t, none);
    const Phase order[] = {PH_NS_GREEN, PH_NS_YELLOW, PH_ALL_RED_1, PH_EW_GREEN, PH_EW_YELLOW, PH_ALL_RED_2};
    const double len[] = {20, 3, 2, 20, 3, 2};
    const double begin = t;
    for (int i = 0; i < 12; i++) {
        CHECK(s.phase() == order[i % 6]);
        CHECK_NEAR(s.phaseEnd() - s.phaseStart(), len[i % 6], 1e-9);
        t = s.phaseEnd();
        s.timerExpired(t, none);
    }
    CHECK_NEAR(t - begin, 100, 1e-9);
    CHECK(s.badTransitions() == 0);

    TEST("No direct change between conflicting greens");
    CHECK(!phaseAllowed(PH_NS_GREEN, PH_EW_GREEN));
    CHECK(!phaseAllowed(PH_EW_GREEN, PH_NS_GREEN));
    CHECK(!phaseAllowed(PH_NS_GREEN, PH_EMG_EW));
    CHECK(!phaseAllowed(PH_NS_GREEN, PH_WALK));
    CHECK(!phaseAllowed(PH_NS_YELLOW, PH_EW_GREEN));
    for (int p = 0; p < PH_COUNT; p++) {
        bool ns = phaseGreenFor((Phase)p, LANE_N) || phaseGreenFor((Phase)p, LANE_S);
        bool ew = phaseGreenFor((Phase)p, LANE_E) || phaseGreenFor((Phase)p, LANE_W);
        CHECK(!(ns && ew));
    }

    TEST("Pedestrian phase is inserted at the next all-red");
    SignalController p;
    SignalController::Inputs ped;
    ped.pedWaiting = true;
    p.start(0);
    p.timerExpired(2, none);                           // NS green
    p.timerExpired(p.phaseEnd(), ped);
    CHECK(p.phase() == PH_NS_YELLOW);                  // never cuts the yellow
    p.timerExpired(p.phaseEnd(), ped);
    CHECK(p.phase() == PH_ALL_RED_1);
    p.timerExpired(p.phaseEnd(), ped);
    CHECK(p.phase() == PH_WALK);
    for (int l = 0; l < LANE_COUNT; l++) CHECK(!phaseGreenFor(p.phase(), l));
    p.timerExpired(p.phaseEnd(), none);
    CHECK(p.phase() == PH_PED_CLEAR);
    p.timerExpired(p.phaseEnd(), none);
    CHECK(p.phase() == PH_EW_GREEN);

    TEST("All-red is extended while the junction is occupied");
    SignalController j;
    SignalController::Inputs busy;
    busy.junctionEmpty = false;
    j.start(0);
    CHECK(!j.timerExpired(2, busy));
    CHECK(j.phase() == PH_ALL_RED_2);
    CHECK(j.phaseEnd() > 2);
    CHECK(j.timerExpired(j.phaseEnd(), none));
    return testResult();
}
