/*
 * ped_gen.c - child process of the Parking Manager (Module 3).
 *
 * Generates pedestrian crossing requests at random times on the north or south
 * side and writes "PED <side> <count> <time>" to standard output, which is an
 * unnamed pipe. A new rate arrives on standard input as "RATE <per minute>".
 *
 * Usage: ped_gen <requests per minute> <seed>
 */
#include "child_common.h"

int main(int argc, char **argv)
{
    double rate = argc > 1 ? atof(argv[1]) : 4;
    char line[128];

    child_init(argc > 2 ? (unsigned)atoi(argv[2]) : 0);
    if (simclk_attach() < 0) { perror("ped_gen: clock"); return 1; }

    double next = rate > 0 ? simclk_now() + child_exp_interval(rate) : INFINITY;
    while (!child_stop) {
        int r = child_read_line(line, sizeof line, simclk_ms_until(next, 50));
        if (r < 0) break;
        if (r > 0) {
            double v;
            if (sscanf(line, "RATE %lf", &v) == 1 && v >= 0 && v != rate) {
                rate = v;
                next = rate > 0 ? simclk_now() + child_exp_interval(rate) : INFINITY;
            }
            continue;
        }
        while (!child_stop && simclk_now() >= next) {
            snprintf(line, sizeof line, FMT_PED, lrand48() & 1 ? "N" : "S", 1, next);
            if (child_send(line) < 0) return 0;
            next += child_exp_interval(rate);
        }
    }
    return 0;
}
