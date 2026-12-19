// prio_test.c - test of setpriority(pid, level), Member 1 (Ubaid Ullah)
//
// 1. wrong arguments must be refused
// 2. children with a high priority finish before children with a low one
// 3. children with the same priority share the CPU (round-robin)
#include "kernel/types.h"
#include "user/user.h"

#define GROUP 3                 // children per level; as many as CPUs in QEMU
#define HIGH 8
#define LOW 2

static int failed;
static int done[2];             // pipe: every child writes its number when it finishes

static void
check(int ok, const char *what)
{
  printf("  %s: %s\n", ok ? "ok" : "FAILED", what);
  if(!ok)
    failed = 1;
}

// CPU-bound work, the same amount for every child
static void
work(int rounds)
{
  volatile uint x = 1;
  for(int r = 0; r < rounds; r++)
    for(int i = 0; i < 1000000; i++)
      x = x * 1103515245 + 12345;
}

// How many rounds take about `ticks` clock ticks on this computer?
static int
calibrate(int ticks)
{
  int rounds = 0, start = uptime();
  while(uptime() == start)
    ;
  start = uptime();
  while(uptime() - start < 5){
    work(1);
    rounds++;
  }
  return rounds * ticks / 5 + 1;
}

// Starts a child that waits at the gate (a pipe) and then works.
static int
start(int gate[2], int number, int rounds)
{
  int pid = fork();
  if(pid < 0){
    printf("fork failed\n");
    exit(1);
  }
  if(pid == 0){
    char c;
    close(gate[1]);
    if(read(gate[0], &c, 1) != 1)
      exit(1);
    work(rounds);
    c = number;
    write(done[1], &c, 1);
    exit(0);
  }
  return pid;
}

static void
openGate(int gate[2], int n)
{
  close(gate[0]);
  for(int i = 0; i < n; i++)
    write(gate[1], "x", 1);
  close(gate[1]);
}

int
main(void)
{
  int gate[2], first = 0, order = 1;
  char c;

  printf("prio_test: wrong arguments\n");
  check(setpriority(-1, 5) == -1, "pid -1 is refused");
  check(setpriority(30000, 5) == -1, "unknown pid is refused");
  check(setpriority(getpid(), 10) == -1, "level 10 is refused");
  check(setpriority(getpid(), -1) == -1, "level -1 is refused");
  check(setpriority(getpid(), 9) == 0, "level 9 is accepted");

  // wait() returns children in the order of the process table, not in the order
  // in which they finished. The pipe keeps the true order.
  pipe(done);
  int rounds = calibrate(20);

  printf("prio_test: %d children at level %d, %d at level %d\n", GROUP, LOW, GROUP, HIGH);
  pipe(gate);
  for(int i = 0; i < 2 * GROUP; i++){         // the low ones are created first
    int pid = start(gate, i, rounds);
    if(setpriority(pid, i < GROUP ? LOW : HIGH) < 0)
      check(0, "setpriority on a child");
  }
  openGate(gate, 2 * GROUP);
  for(int n = 0; n < 2 * GROUP; n++){
    read(done[0], &c, 1);
    int high = c >= GROUP;
    printf("  finished %d: child %d, %s priority\n", n + 1, c + 1, high ? "high" : "low");
    if(high != (n < GROUP))
      order = 0;
  }
  for(int n = 0; n < 2 * GROUP; n++)
    wait(0);
  check(order, "all high-priority children finished first");

  printf("prio_test: %d children at the same level\n", GROUP);
  pipe(gate);
  for(int i = 0; i < GROUP; i++)
    start(gate, i, 2 * rounds);
  int begin = uptime();
  openGate(gate, GROUP);
  for(int n = 0; n < GROUP; n++){
    read(done[0], &c, 1);
    if(n == 0)
      first = uptime() - begin;
  }
  int last = uptime() - begin;
  for(int n = 0; n < GROUP; n++)
    wait(0);
  printf("  first finished after %d ticks, last after %d ticks\n", first, last);
  // Without sharing, the first of three would finish after a third of the time.
  check(first * 10 >= last * 6, "equal priorities share the CPU");

  printf("prio_test: %s\n", failed ? "FAIL" : "PASS");
  exit(failed);
}
