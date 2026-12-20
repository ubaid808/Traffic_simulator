// runtime_test.c - test of getruntime(pid), Member 2 (Bilal Fahad)
//
// A busy child and a sleeping child live for the same time. The busy one must
// have used clearly more clock ticks of the CPU.
#include "kernel/types.h"
#include "user/user.h"

static int failed;

static void
check(int ok, const char *what)
{
  printf("  %s: %s\n", ok ? "ok" : "FAILED", what);
  if(!ok)
    failed = 1;
}

int
main(void)
{
  printf("runtime_test: wrong arguments\n");
  check(getruntime(-1) == -1, "pid -1 gives -1");
  check(getruntime(30000) == -1, "unknown pid gives -1");
  check(getruntime(0) == -1, "pid 0 gives -1");

  int busy = fork();
  if(busy == 0){
    volatile int x = 0;
    for(;;)
      x++;
  }
  int idle = fork();
  if(idle == 0){
    for(;;)
      pause(1000);
  }
  if(busy < 0 || idle < 0){
    printf("fork failed\n");
    exit(1);
  }
  pause(30);
  int b = getruntime(busy), i = getruntime(idle);
  printf("runtime_test: after 30 ticks\n");
  printf("  busy child %d: %d ticks\n", busy, b);
  printf("  idle child %d: %d ticks\n", idle, i);
  check(b >= 10, "the busy child used the CPU");
  check(i >= 0 && i <= 3, "the idle child used almost nothing");
  check(b > i, "busy > idle");

  kill(busy);
  kill(idle);
  wait(0);
  wait(0);
  check(getruntime(busy) == -1, "a reaped child gives -1");

  printf("runtime_test: %s\n", failed ? "FAIL" : "PASS");
  exit(failed);
}
