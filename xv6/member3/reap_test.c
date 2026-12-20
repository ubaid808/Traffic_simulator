// reap_test.c - test of getreapcount(), Member 3 (Danish Niaz)
//
// The counter starts at 0, grows by one for every child that wait() returns,
// is not changed by a failing wait() and is not inherited by a child.
#include "kernel/types.h"
#include "user/user.h"

#define N 10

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
  printf("reap_test: start\n");
  check(getreapcount() == 0, "a new process has reaped nobody");

  for(int i = 0; i < N; i++){
    int pid = fork();
    if(pid < 0){
      printf("fork failed\n");
      exit(1);
    }
    if(pid == 0)
      exit(0);
  }
  check(getreapcount() == 0, "fork alone does not count");
  int good = 1;
  for(int i = 1; i <= N; i++){
    if(wait(0) < 0 || getreapcount() != i)
      good = 0;
  }
  check(good, "the counter grows by one for every wait()");
  printf("  %d children created, %d reaped\n", N, getreapcount());
  check(getreapcount() == N, "the counter equals the number of children");
  check(wait(0) == -1 && getreapcount() == N, "a failing wait() does not count");

  int status = -1;
  if(fork() == 0)
    exit(getreapcount());                  // the child starts again at 0
  wait(&status);
  check(status == 0, "a child does not inherit the counter");

  printf("reap_test: %s\n", failed ? "FAIL" : "PASS");
  exit(failed);
}
