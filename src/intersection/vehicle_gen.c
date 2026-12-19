/*
 * vehicle_gen.c - child process of the Intersection Manager (Module 1).
 *
 * Generates vehicle arrivals as a Poisson process (random exponential gaps),
 * picks a random approach and writes "VEH <lane> <id> <time>" to its standard
 * output, which the manager connected to an unnamed pipe. New arrival rates
 * come in on standard input as "RATE <vehicles per minute>".
 *
 * Usage: vehicle_gen <rate> <seed> <first id>
 */
#include "child_common.h"

int main(int argc, char **argv)
{
    static const char *lanes[] = {"N", "S", "E", "W"};
    double rate = argc > 1 ? atof(argv[1]) : 20;
    unsigned seed = argc > 2 ? (unsigned)atoi(argv[2]) : 0;
    int id = argc > 3 ? atoi(argv[3]) : 1;
    char line[128];

    child_init(seed);
    if (simclk_attach() < 0) {
        perror("vehicle_gen: clock");
        return 1;
    }
    double next = rate > 0 ? simclk_now() + child_exp_interval(rate) : INFINITY;
    while (!child_stop) {
        int r = child_read_line(line, sizeof line, simclk_ms_until(next, 50));
        if (r < 0) break;                                /* the manager is gone */
        if (r > 0) {
            double v;
            if (sscanf(line, "RATE %lf", &v) == 1 && v >= 0 && v != rate) {
                rate = v;
                next = rate > 0 ? simclk_now() + child_exp_interval(rate) : INFINITY;
            }
            continue;
        }
        while (!child_stop && simclk_now() >= next) {
            snprintf(line, sizeof line, FMT_VEH, lanes[lrand48() % 4], id++, next);
            if (child_send(line) < 0) return 0;
            next += child_exp_interval(rate);
        }
    }
    return 0;
}
