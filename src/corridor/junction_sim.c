/*
 * junction_sim.c - child process of the Corridor Manager (Module 2).
 * One process simulates one downstream junction with its own signal cycle.
 *
 * stdin  (unnamed pipe, from the manager): REF, OFF, CYC, PLT, EVP
 * stdout (unnamed pipe, to the manager):   ARR, DEP, JST
 *
 * SIGUSR1 - restart the cycle: take over the REF/OFF/CYC values received so far
 * SIGUSR2 - emergency: clear the cross street and hold the corridor green until
 *           EVP arrives (or a timeout passes)
 *
 * Both handlers only set a flag. Vehicles are simulated in event time: every
 * vehicle's departure is calculated exactly, so the result does not depend on
 * how often this process gets the CPU.
 *
 * Usage: junction_sim <junction number> <headway>
 */
#include "child_common.h"

#define MAXQ 4096
#define CHUNK 5                     /* vehicles per DEP message            */
#define HOLD_LIMIT 120.0            /* s before an emergency is given up   */

typedef struct { double arrive; int platoon; int first; } veh_t;

static volatile sig_atomic_t want_sync, want_preempt;
static void on_usr1(int s) { (void)s; want_sync = 1; }
static void on_usr2(int s) { (void)s; want_preempt = 1; }

static int junction;
static double headway = 0.5;
static double cycle = 50, green = 20, yellow = 3, allred = 2, offset, ref;
static double new_cycle = 50, new_green = 20, new_yellow = 3, new_allred = 2, new_offset, new_ref;
static int synced, preempt;
static double hold_from, hold_since;     /* emergency green starts / was requested */
static double blocked_until;             /* clearance after a resynchronisation    */

static veh_t q[MAXQ];
static int head, len;
static double last_dep = -1e9;

/* the group of departures that will be sent as one DEP message */
static int ch_platoon, ch_count, ch_stops;
static double ch_first, ch_last, ch_delay;

static double cycle_pos(double t)
{
    double p = fmod(t - ref - offset, cycle);
    return p < 0 ? p + cycle : p;
}

static int is_green(double t)
{
    if (preempt) return t >= hold_from;
    return t >= blocked_until && cycle_pos(t) < green;
}

static double next_green(double t)
{
    if (is_green(t)) return t;
    if (preempt) return hold_from;
    double p = cycle_pos(t);
    double n = p < green ? blocked_until : t + cycle - p;
    if (n < blocked_until) n = blocked_until;
    return is_green(n + 1e-6) ? n + 1e-6 : n + cycle - cycle_pos(n);
}

static int flush_chunk(void)
{
    char line[128];
    if (!ch_count) return 0;
    snprintf(line, sizeof line, FMT_DEP, junction, ch_platoon, ch_first, ch_count, ch_stops, ch_delay);
    ch_count = 0;
    return child_send(line);
}

/* Let every vehicle leave whose departure time is not later than now. */
static int advance(double now)
{
    char line[128];
    for (int i = 0; i < len; i++) {              /* report arrivals */
        veh_t *v = &q[(head + i) % MAXQ];
        if (v->arrive > now) break;
        if (v->first) {
            snprintf(line, sizeof line, FMT_ARR, junction, v->arrive, v->first);
            v->first = 0;
            if (child_send(line) < 0) return -1;
        }
    }
    while (len) {
        veh_t *v = &q[head];
        double d = v->arrive > last_dep + headway ? v->arrive : last_dep + headway;
        d = next_green(d);
        if (d > now) break;
        double delay = d - v->arrive;
        int stop = delay > 1.0;                  /* less than 1 s: only slowed down */
        if (ch_count && (v->platoon != ch_platoon || d - ch_last > headway * 1.5 || ch_count >= CHUNK))
            if (flush_chunk() < 0) return -1;
        if (!ch_count) { ch_platoon = v->platoon; ch_first = d; ch_stops = 0; ch_delay = 0; }
        ch_count++;
        ch_stops += stop;
        ch_delay += delay;
        ch_last = last_dep = d;
        head = (head + 1) % MAXQ;
        len--;
    }
    if (ch_count && now > ch_last + headway * 1.5) return flush_chunk();
    return 0;
}

static void command(const char *s)
{
    int id, n;
    double t, a, b, c;
    if (sscanf(s, "REF %lf", &t) == 1) new_ref = t;
    else if (sscanf(s, "OFF %lf", &t) == 1) new_offset = t;
    else if (sscanf(s, "CYC %lf %lf %lf %lf", &t, &a, &b, &c) == 4 && t > a && a > 0) {
        new_cycle = t; new_green = a; new_yellow = b; new_allred = c;
    } else if (sscanf(s, "PLT %d %lf %d", &id, &t, &n) == 3 && n > 0) {
        for (int i = 0; i < n && len < MAXQ; i++)
            q[(head + len++) % MAXQ] = (veh_t){t + i * headway, id, i == 0 ? n : 0};
    } else if (strncmp(s, "EVP", 3) == 0) {
        preempt = 0;
    } else {
        fprintf(stderr, "junction_sim %d: unknown command: %s\n", junction, s);
    }
}

int main(int argc, char **argv)
{
    char line[256];
    const char *shown = "";
    junction = argc > 1 ? atoi(argv[1]) : 2;
    if (argc > 2 && atof(argv[2]) > 0) headway = atof(argv[2]);

    child_handle(SIGUSR1, on_usr1);
    child_handle(SIGUSR2, on_usr2);
    child_init(0);
    if (simclk_attach() < 0) { perror("junction_sim: clock"); return 1; }

    while (!child_stop) {
        int r = child_read_line(line, sizeof line, 10);
        if (r < 0) break;
        double now = simclk_now();
        if (advance(now) < 0) break;             /* with the old timing */
        while (r > 0) {
            command(line);
            r = child_read_line(line, sizeof line, 0);
        }
        if (want_sync) {
            /* The manager writes the values first and sends the signal after
             * that, so everything it wrote has been read above or is read now. */
            want_sync = 0;
            while (child_read_line(line, sizeof line, 0) > 0) command(line);
            int was = is_green(now);
            ref = new_ref; offset = new_offset;
            cycle = new_cycle; green = new_green; yellow = new_yellow; allred = new_allred;
            /* If the restart turns red into green, the cross street needs its
             * yellow and all-red time first. */
            if (synced && !preempt && !was && is_green(now)) blocked_until = now + yellow + allred;
            synced = 1;
        }
        if (want_preempt) {
            want_preempt = 0;
            hold_from = is_green(now) ? now : now + yellow + allred;
            hold_since = now;
            preempt = 1;
        }
        if (preempt && now - hold_since > HOLD_LIMIT) preempt = 0;

        const char *state = is_green(now) ? "GREEN"
                          : !preempt && cycle_pos(now) >= green && cycle_pos(now) < green + yellow ? "YELLOW" : "RED";
        if (state != shown && strcmp(state, shown)) {
            int waiting = 0;
            while (waiting < len && q[(head + waiting) % MAXQ].arrive <= now) waiting++;
            snprintf(line, sizeof line, FMT_JST, junction, state, now, waiting);
            if (child_send(line) < 0) break;
            shown = state;
        }
    }
    flush_chunk();
    return 0;
}
