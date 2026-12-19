// test_emergency.cpp - preemption of the signal state machine from every phase
#include "../src/intersection/intersection.h"
#include "check.h"

static SignalController at(Phase want, double &t)
{
    SignalController s;
    SignalController::Inputs in;
    s.start(0);
    for (int i = 0; i < 40 && s.phase() != want; i++) {
        in.pedWaiting = want == PH_WALK || want == PH_PED_CLEAR;
        t = s.phaseEnd();
        s.timerExpired(t, in);
    }
    t += 0.5;
    return s;
}

int main()
{
    const SignalController::Inputs none;
    TEST("Emergency green is reached safely from every phase");
    for (Phase from : {PH_NS_GREEN, PH_NS_YELLOW, PH_ALL_RED_1, PH_EW_GREEN, PH_EW_YELLOW, PH_ALL_RED_2, PH_WALK,
                       PH_PED_CLEAR})
        for (Dir d : {DIR_NS, DIR_EW}) {
            double t = 0;
            SignalController s = at(from, t);
            CHECK(s.phase() == from);
            const bool conflict = (from == PH_NS_GREEN && d == DIR_EW) || (from == PH_EW_GREEN && d == DIR_NS);
            const double asked = t;
            s.preempt(d, t);
            bool yellow = s.phase() == PH_NS_YELLOW || s.phase() == PH_EW_YELLOW, red = false;
            for (int i = 0; i < 10 && !s.holding(); i++) {
                t = s.phaseEnd();
                s.timerExpired(t, none);
                red = red || s.phase() == PH_ALL_RED_1 || s.phase() == PH_ALL_RED_2;
            }
            CHECK(s.phase() == (d == DIR_NS ? PH_EMG_NS : PH_EMG_EW));
            if (conflict) { CHECK(yellow && red); CHECK_NEAR(t - asked, 5, 1e-9); }
            CHECK(t - asked <= 12);
            // The normal timer must not end the emergency green.
            s.timerExpired(t + 100, none);
            CHECK(s.holding());
            // Back to normal: yellow, all-red, then the other direction.
            s.release(t + 100);
            CHECK(s.phase() == (d == DIR_NS ? PH_NS_YELLOW : PH_EW_YELLOW));
            s.timerExpired(s.phaseEnd(), none);
            s.timerExpired(s.phaseEnd(), none);
            CHECK(s.phase() == (d == DIR_NS ? PH_EW_GREEN : PH_NS_GREEN));
            CHECK(s.badTransitions() == 0);
        }

    TEST("A second emergency from the crossing direction also gets clearance");
    double t = 0;
    SignalController s = at(PH_NS_GREEN, t);
    s.preempt(DIR_NS, t);
    CHECK(s.phase() == PH_EMG_NS);
    s.preempt(DIR_EW, t + 3);
    CHECK(s.phase() == PH_NS_YELLOW);
    s.timerExpired(s.phaseEnd(), none);
    CHECK(s.phase() == PH_ALL_RED_1);
    s.timerExpired(s.phaseEnd(), none);
    CHECK(s.phase() == PH_EMG_EW);

    TEST("Emergency green waits until the junction is empty");
    s = at(PH_ALL_RED_1, t);
    s.preempt(DIR_EW, t);
    SignalController::Inputs busy;
    busy.junctionEmpty = false;
    s.timerExpired(s.phaseEnd(), busy);
    CHECK(!s.holding());
    s.timerExpired(s.phaseEnd(), none);
    CHECK(s.holding());

    TEST("Cancelling during the clearance returns to the normal cycle");
    s = at(PH_NS_GREEN, t);
    s.preempt(DIR_EW, t);
    s.release(t + 1);
    CHECK(s.phase() == PH_NS_YELLOW);
    s.timerExpired(s.phaseEnd(), none);
    s.timerExpired(s.phaseEnd(), none);
    CHECK(s.phase() == PH_EW_GREEN);
    CHECK(s.badTransitions() == 0);
    return testResult();
}
