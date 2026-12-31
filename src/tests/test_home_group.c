#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/lcec_home_group.h"
#include "tests.h"

TESTGLOBALSETUP;

#define P      250000L   // servo period, 4 kHz
#define P_LONG 1000000L  // 1 ms, for the tests that wait for seconds: fewer cycles for the same time
#define MAXN   4

// What a driver knows about one drive.  The inputs of the group are copied from here.
typedef struct {
  int ready;                  // servo on and in homing mode
  int ready_ignores_request;  // a driver whose ready_now() does not look at the homing request
  int settings;               // stands for the homing settings that have to be alike in a group
  int group;
  double max_skew;
  double timeout;
  int requested;
  int switched_off;
  const char *failed;
  double travel;

  // what came back
  int aborted;    // calls of ops->aborted
  int go;         // what lcec_home_group_write() returned in the last cycle
  int start_bit;  // the drive had its start bit set in the last cycle
  int starts;     // how often lcec_home_group_started() said that a run starts
  int was_ready;  // ready when it was written last, for the next read
} fake_drive_t;

typedef struct {
  lcec_home_group_member_t *list;
  lcec_home_group_member_t m[MAXN];
  fake_drive_t d[MAXN];
  int n;
  int lazy;  // the driver does not fill in the inputs of all drives before the first write
} rig_t;

static int scope_a, scope_b;

static int fake_ready_now(const void *drive) {
  const fake_drive_t *d = drive;
  return d->ready && (d->requested || d->ready_ignores_request);
}

static const char *fake_compare(const void *x, const void *y, double *a, double *b) {
  const fake_drive_t *dx = x, *dy = y;
  if (dx->settings == dy->settings) return NULL;
  *a = dx->settings;
  *b = dy->settings;
  return "homing speed";
}

static void fake_aborted(void *drive) {
  fake_drive_t *d = drive;
  d->aborted++;
  d->start_bit = 0;
}

static void fake_inputs(lcec_home_group_member_t *m) {
  const fake_drive_t *d = m->drive;
  m->group = d->group;
  m->max_skew = d->max_skew;
  m->timeout = d->timeout;
  m->requested = d->requested;
  m->switched_off = d->switched_off;
  m->failed = d->failed;
  m->travel = d->travel;
}

#define FAKE_OPS                                                                                                        \
  .ready_now = fake_ready_now, .compare = fake_compare, .aborted = fake_aborted, .msg_prefix = "TEST: ", .kind = "slave", \
  .group_name = "homeGroup", .skew_name = "homeMaxSkew", .home_name = "srv-home", .scope_hint = "the same master"

// the driver fills in the inputs of all drives before the first write
static const lcec_home_group_ops_t fake_ops = {FAKE_OPS};
// the group asks for the inputs
static const lcec_home_group_ops_t fake_ops_inputs = {FAKE_OPS, .inputs = fake_inputs};

static const char *names[MAXN] = {"A", "B", "C", "D"};
static const char *full_names[MAXN] = {"0.A", "0.B", "0.C", "0.D"};

// n drives in one list and one scope, all in homing group -1, not asked to home and not ready.
static void rig_init(rig_t *r, int n, const lcec_home_group_ops_t *ops) {
  int i;

  memset(r, 0, sizeof(*r));
  r->n = n;
  // add the last one first, so that the list has the order of the array
  for (i = n - 1; i >= 0; i--) {
    r->d[i].settings = 1;
    r->d[i].group = -1;
    r->d[i].max_skew = 0.5;
    r->m[i].ops = ops;
    r->m[i].drive = &r->d[i];
    r->m[i].scope = &scope_a;
    r->m[i].scope_label = "master 0";
    r->m[i].name = names[i];
    r->m[i].full_name = full_names[i];
    lcec_home_group_add(&r->list, &r->m[i]);
  }
}

// One servo cycle, the way a driver goes through it.  order 0 writes the drives as they are in the array,
// order 1 the other way round.
static void cycle(rig_t *r, int order, long period) {
  int i, k;

  // read phase, for all drives before any is written
  for (i = 0; i < r->n; i++) lcec_home_group_read(&r->m[i], r->d[i].was_ready);

  if (!r->lazy) {
    for (i = 0; i < r->n; i++) fake_inputs(&r->m[i]);
  }

  // write phase
  for (k = 0; k < r->n; k++) {
    fake_drive_t *d;
    lcec_home_group_member_t *m;

    i = order ? r->n - 1 - k : k;
    d = &r->d[i];
    m = &r->m[i];

    if (r->lazy && m->ops->inputs == NULL) fake_inputs(m);
    d->go = lcec_home_group_write(r->list, m, period);
    d->was_ready = fake_ready_now(d);
    d->start_bit = 0;
    if (d->go && d->ready && d->requested) {
      if (lcec_home_group_started(m)) {
        d->travel = 0.0;
        d->starts++;
      }
      d->start_bit = 1;
    }
  }
}

static void cycles(rig_t *r, int order, long period, int count) {
  while (count-- > 0) cycle(r, order, period);
}

// Like cycles(), and tells whether any drive got a go or a fault on the way.
static int cycles_quiet(rig_t *r, int order, long period, int count) {
  int i, quiet = 1;

  while (count-- > 0) {
    cycle(r, order, period);
    for (i = 0; i < r->n; i++) {
      if (r->d[i].go || lcec_home_group_fault(&r->m[i])) quiet = 0;
    }
  }
  return quiet;
}

// Ask all drives to home, with all of them ready: after two cycles the run is under way.
static int start_run(rig_t *r, int order) {
  int i, ok = 1;

  for (i = 0; i < r->n; i++) {
    r->d[i].requested = 1;
    r->d[i].ready = 1;
  }
  cycles(r, order, P, 2);
  for (i = 0; i < r->n; i++) {
    if (!r->m[i].tracking || !r->d[i].start_bit || lcec_home_group_fault(&r->m[i])) ok = 0;
  }
  return ok;
}

static int faults(rig_t *r) {
  int i, count = 0;
  for (i = 0; i < r->n; i++) count += lcec_home_group_fault(&r->m[i]) ? 1 : 0;
  return count;
}

static int aborts(rig_t *r) {
  int i, count = 0;
  for (i = 0; i < r->n; i++) count += r->d[i].aborted;
  return count;
}

static int gos(rig_t *r) {
  int i, count = 0;
  for (i = 0; i < r->n; i++) count += r->d[i].go ? 1 : 0;
  return count;
}

static int milli(double x) { return (int)(x * 1000.0 + (x < 0 ? -0.5 : 0.5)); }

// 1. A drive that is not in a group may start as soon as it is written.
TESTFUNC(test_hg_not_in_group) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, &fake_ops);
  r.d[0].group = 0;
  r.d[1].group = 3;

  // not asked to home, not ready: that is up to the driver
  cycle(&r, 0, P);
  TESTINT(r.d[0].go, 1);
  TESTINT(r.d[1].go, 1);
  TESTINT(faults(&r), 0);
  TESTINT(lcec_home_group_started(&r.m[0]), 0);
  TESTINT(r.m[0].tracking, 0);

  // a fault of a group that the drive has left since is still in the way
  r.d[0].group = -1;
  r.d[1].group = -1;
  TESTINT(start_run(&r, 0), 1);
  r.d[1].failed = "reports a fault";
  cycle(&r, 0, P);
  TESTINT(faults(&r), 2);
  r.d[1].failed = NULL;
  r.d[0].group = 0;
  cycles(&r, 0, P, 1000);
  TESTINT(r.d[0].go, 0);
  TESTINT(lcec_home_group_fault(&r.m[0]), 1);
  r.d[0].switched_off = 1;
  cycle(&r, 0, P);
  TESTINT(r.d[0].go, 1);
  TESTINT(lcec_home_group_fault(&r.m[0]), 0);

  TESTRESULTS;
}

// 2. Both drives start in the same cycle, and only once both were ready at the end of the cycle before.
TESTFUNC(test_hg_normal_start) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    // both ready from the same cycle on
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    r.d[0].travel = r.d[1].travel = 3.0;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
    TESTINT(r.m[0].tracking + r.m[1].tracking, 0);
    cycle(&r, order, P);
    TESTINT(r.d[0].go, 1);
    TESTINT(r.d[1].go, 1);
    TESTINT(r.d[0].start_bit, 1);
    TESTINT(r.d[1].start_bit, 1);
    TESTINT(r.m[0].tracking, 1);
    TESTINT(r.m[1].tracking, 1);
    TESTINT(r.d[0].starts, 1);
    TESTINT(r.d[1].starts, 1);
    // travel counts from the start
    TESTINT(milli(r.d[0].travel), 0);
    TESTINT(milli(r.d[1].travel), 0);
    // the run goes on, and starts only once
    cycles(&r, order, P, 100);
    TESTINT(gos(&r), 2);
    TESTINT(r.d[0].starts + r.d[1].starts, 2);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 0);

    // B is ready one cycle after A
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = 1;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    r.d[1].ready = 1;
    cycle(&r, order, P);  // A was ready at the end of the last cycle, B was not
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
    cycle(&r, order, P);
    TESTINT(gos(&r), 2);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 2);
    TESTINT(faults(&r), 0);
  }

  TESTRESULTS;
}

// 3. A drive that is never ready keeps the other one waiting, for 5 s.
TESTFUNC(test_hg_one_not_ready) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = 1;
    // 1 ms cycles here, so that 5 s are 5000 cycles
    TESTINT(cycles_quiet(&r, order, P_LONG, 5000), 1);
    TESTINT(aborts(&r), 0);
    cycle(&r, order, P_LONG);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    TESTINT(gos(&r), 0);
    // also when B gets ready after all
    r.d[1].ready = 1;
    cycles(&r, order, P_LONG, 100);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    TESTINT(r.m[0].tracking + r.m[1].tracking, 0);
  }

  TESTRESULTS;
}

// 4. Only one drive of the group is asked to home.
TESTFUNC(test_hg_one_requested) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    TESTINT(cycles_quiet(&r, order, P_LONG, 5000), 1);
    TESTINT(r.d[0].start_bit, 0);
    cycle(&r, order, P_LONG);
    TESTINT(faults(&r), 2);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    cycles(&r, order, P_LONG, 100);
    TESTINT(gos(&r), 0);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 4b. The same with a driver whose ready_now() does not look at the homing request.
TESTFUNC(test_hg_one_requested_ready_ignores_request) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, &fake_ops);
  r.d[0].ready_ignores_request = r.d[1].ready_ignores_request = 1;
  r.d[0].requested = 1;
  r.d[0].ready = r.d[1].ready = 1;
  cycle(&r, 0, P);
  TESTINT(gos(&r), 0);
  cycle(&r, 0, P);
  // NOTE: the header says that the start bit is set "once all of them are asked to home and are ready".  The
  // module does not look at `requested` of the other drives for that, only at ready_snap and ready_now().
  // So it is ready_now() that has to say "not ready" for a drive that is not asked to home; if it does not,
  // A gets its go alone here (and so does B, which is not asked to home at all).
  TESTINT(r.d[0].go, 1);
  TESTINT(r.d[1].go, 1);
  TESTINT(r.d[0].start_bit, 1);
  TESTINT(r.d[1].start_bit, 0);
  TESTINT(faults(&r), 0);
  // it is caught one cycle later: B has not started with A
  cycle(&r, 0, P);
  TESTINT(gos(&r), 0);
  TESTINT(faults(&r), 2);
  TESTINT(r.d[0].aborted, 1);
  TESTINT(r.d[1].aborted, 1);

  TESTRESULTS;
}

// 5. Both were ready at the end of the last cycle, but one is not any more when the start bits are due.
TESTFUNC(test_hg_readiness_lost_in_start_cycle) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    cycle(&r, order, P);
    r.d[1].ready = 0;
    cycle(&r, order, P);
    TESTINT(r.m[0].ready_snap, 1);
    TESTINT(r.m[1].ready_snap, 1);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
    TESTINT(r.m[0].tracking + r.m[1].tracking, 0);
    TESTINT(faults(&r), 0);
    // nothing is lost: when B is back, they start
    r.d[1].ready = 1;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    cycle(&r, order, P);
    TESTINT(gos(&r), 2);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 2);
    TESTINT(faults(&r), 0);
  }

  TESTRESULTS;
}

// 6. One drive has started and the other has not.
TESTFUNC(test_hg_started_alone) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    // not ready, so that the cycles below do not start B
    cycle(&r, order, P);
    TESTINT(lcec_home_group_started(&r.m[0]), 1);
    TESTINT(lcec_home_group_started(&r.m[0]), 0);
    TESTINT(faults(&r), 0);
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);

    // the same with both ready: no go for B to catch up one cycle late
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    cycle(&r, order, P);
    TESTINT(lcec_home_group_started(&r.m[0]), 1);
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(r.m[1].tracking, 0);
    TESTINT(faults(&r), 2);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 7. A drive stops homing before it is done.
TESTFUNC(test_hg_stopped_early) {
  TESTSETUP;
  rig_t r;
  int order, how;

  for (order = 0; order < 2; order++) {
    for (how = 0; how < 2; how++) {
      rig_init(&r, 2, &fake_ops);
      TESTINT(start_run(&r, order), 1);
      cycles(&r, order, P, 10);
      TESTINT(faults(&r), 0);
      TESTINT(gos(&r), 2);
      if (how == 0) {
        r.d[1].ready = 0;  // servo off
      } else {
        r.d[1].requested = 0;  // homing request taken back
      }
      cycle(&r, order, P);
      TESTINT(gos(&r), 0);
      TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
      TESTINT(lcec_home_group_fault(&r.m[0]), 1);
      TESTINT(lcec_home_group_fault(&r.m[1]), 1);
      TESTINT(r.d[0].aborted, 1);
      TESTINT(r.d[1].aborted, 1);
    }
  }

  TESTRESULTS;
}

// 8. A drive fails.
TESTFUNC(test_hg_member_failure) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    cycles(&r, order, P, 10);
    r.d[1].failed = "reports a fault";
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    // once per drive, however long it lasts
    cycles(&r, order, P, 100);
    TESTINT(aborts(&r), 2);
    TESTINT(gos(&r), 0);

    // a failure before the run has started ends it as well
    rig_init(&r, 2, &fake_ops);
    r.d[0].requested = r.d[1].requested = 1;
    r.d[1].failed = "reports a fault";
    cycle(&r, order, P);
    TESTINT(faults(&r), 2);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 9. The drives get too far apart.
TESTFUNC(test_hg_skew) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    TESTINT(milli(r.m[0].skew), 0);

    // exactly max_skew apart is fine
    r.d[0].travel = 1.0;
    r.d[1].travel = 1.5;
    cycles(&r, order, P, 10);
    TESTINT(faults(&r), 0);
    TESTINT(gos(&r), 2);
    TESTINT(milli(r.m[0].skew), 500);
    TESTINT(milli(r.m[1].skew), 500);

    // the sign does not matter
    r.d[0].travel = -1.25;
    r.d[1].travel = -1.5;
    cycle(&r, order, P);
    TESTINT(faults(&r), 0);
    TESTINT(milli(r.m[0].skew), 250);
    TESTINT(milli(r.m[1].skew), 250);

    r.d[0].travel = 1.0;
    r.d[1].travel = 1.75;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    TESTINT(milli(r.m[0].skew), 750);
    TESTINT(milli(r.m[1].skew), 750);

    // max_skew 0: not checked, but still reported
    rig_init(&r, 2, &fake_ops);
    r.d[0].max_skew = r.d[1].max_skew = 0.0;
    TESTINT(start_run(&r, order), 1);
    r.d[1].travel = 1000.0;
    cycles(&r, order, P, 100);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 0);
    TESTINT(gos(&r), 2);
    TESTINT(milli(r.m[0].skew), 1000000);
    TESTINT(milli(r.m[1].skew), 1000000);
  }

  TESTRESULTS;
}

// 10. A drive that is done stays where it is, and the other one must not go on much further: one side
// has found its switch or stop and the other one has not.
TESTFUNC(test_hg_done_member_stays_in_comparison) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    r.d[0].travel = r.d[1].travel = 10.0;
    cycle(&r, order, P);
    lcec_home_group_done(&r.m[0]);
    r.d[0].ready = 0;  // a drive that is done is not ready to start, and that is no failure

    r.d[1].travel = 10.5;
    cycles(&r, order, P, 10);
    TESTINT(faults(&r), 0);
    TESTINT(r.d[1].go, 1);
    TESTINT(r.d[1].start_bit, 1);
    TESTINT(milli(r.m[1].skew), 500);

    r.d[1].travel = 10.75;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    TESTINT(milli(r.m[0].skew), 750);
  }

  TESTRESULTS;
}

// 11. A run that takes too long.
TESTFUNC(test_hg_run_timeout) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].timeout = r.d[1].timeout = 1.0;
    TESTINT(start_run(&r, order), 1);
    // 3999 cycles of 250 us after the start: just short of 1 s
    cycles(&r, order, P, 3999);
    TESTINT(faults(&r), 0);
    TESTINT(gos(&r), 2);
    // 4001 cycles: just over
    cycles(&r, order, P, 2);
    TESTINT(gos(&r), 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);

    // a drive that is done has all the time, but the one that is not done has not
    rig_init(&r, 2, &fake_ops);
    r.d[0].timeout = r.d[1].timeout = 1.0;
    TESTINT(start_run(&r, order), 1);
    lcec_home_group_done(&r.m[0]);
    cycles(&r, order, P, 3999);
    TESTINT(faults(&r), 0);
    cycles(&r, order, P, 2);
    TESTINT(faults(&r), 2);
    TESTINT(aborts(&r), 2);

    // no timeout: 20 s and still at it
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    cycles(&r, order, P_LONG, 20000);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 0);
    TESTINT(gos(&r), 2);
  }

  TESTRESULTS;
}

// 12. A run that ends well, and the next one.
TESTFUNC(test_hg_normal_completion) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    r.d[0].timeout = r.d[1].timeout = 1.0;
    TESTINT(start_run(&r, order), 1);
    r.d[0].travel = 20.0;
    r.d[1].travel = 20.25;
    cycles(&r, order, P, 100);
    lcec_home_group_done(&r.m[1]);
    cycles(&r, order, P, 100);
    lcec_home_group_done(&r.m[0]);
    // LinuxCNC takes its time to take the request back; the timeout is for drives that are not done.
    // NOTE: the run time goes on for a drive that is done, so a request that stays for longer than `timeout`
    // after both are done gives up a run that has ended well.  Shown in test_hg_timeout_after_done.
    cycles(&r, order, P, 100);
    TESTINT(faults(&r), 0);
    TESTINT(gos(&r), 2);

    r.d[0].requested = r.d[1].requested = 0;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(r.m[0].tracking + r.m[1].tracking, 0);
    TESTINT(r.m[0].done + r.m[1].done, 0);
    TESTINT(faults(&r), 0);
    cycles(&r, order, P, 100);
    TESTINT(gos(&r), 0);

    // the next run
    r.d[0].requested = r.d[1].requested = 1;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    cycle(&r, order, P);
    TESTINT(gos(&r), 2);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 2);
    TESTINT(r.d[0].starts, 2);
    TESTINT(r.d[1].starts, 2);
    TESTINT(milli(r.d[0].travel), 0);
    TESTINT(milli(r.d[1].travel), 0);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 0);
  }

  TESTRESULTS;
}

// 12b. What the timeout does once all drives are done and the request is still there.
TESTFUNC(test_hg_timeout_after_done) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, &fake_ops);
  r.d[0].timeout = r.d[1].timeout = 1.0;
  TESTINT(start_run(&r, 0), 1);
  lcec_home_group_done(&r.m[0]);
  lcec_home_group_done(&r.m[1]);
  cycles(&r, 0, P, 3999);
  TESTINT(faults(&r), 0);
  cycles(&r, 0, P, 2);
  // NOTE: both drives have completed homing, and the group still gives the run up "not done after 1 s"
  // because the homing request has not been taken back within `timeout` of the start.  The header says
  // "a run that takes longer than `timeout`"; whether a run that is done still counts is not said.
  TESTINT(faults(&r), 2);
  TESTINT(aborts(&r), 2);

  TESTRESULTS;
}

// 13. Drives that are not set up alike, before a run.
TESTFUNC(test_hg_settings_mismatch_before_run) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    // nobody asks for homing: the fault shows all the same, after 1 s
    rig_init(&r, 2, &fake_ops);
    r.d[1].settings = 2;
    TESTINT(cycles_quiet(&r, order, P, 4000), 1);
    cycle(&r, order, P);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(gos(&r), 0);
    TESTINT(aborts(&r), 0);
    // it goes with its reason
    r.d[1].settings = 1;
    cycle(&r, order, P);
    TESTINT(faults(&r), 0);
    // a difference that does not last does not count, and the time starts again
    r.d[1].settings = 2;
    cycles(&r, order, P, 3000);
    r.d[1].settings = 1;
    cycle(&r, order, P);
    r.d[1].settings = 2;
    cycles(&r, order, P, 3000);
    TESTINT(faults(&r), 0);

    // both ask for homing and are ready: no go from the first cycle on
    rig_init(&r, 2, &fake_ops);
    r.d[1].settings = 2;
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    TESTINT(cycles_quiet(&r, order, P, 4000), 1);
    TESTINT(r.m[0].tracking + r.m[1].tracking, 0);
    cycle(&r, order, P);
    TESTINT(faults(&r), 2);
    TESTINT(gos(&r), 0);
    // with a request the run is given up as well
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    // NOTE: so this fault does not clear when the settings match again, as it does without a request: it
    // is latched like any other run that was given up, until the drive is switched off.
    r.d[1].settings = 1;
    cycles(&r, order, P, 1000);
    TESTINT(faults(&r), 2);
    TESTINT(gos(&r), 0);
    r.d[0].switched_off = r.d[1].switched_off = 1;
    cycle(&r, order, P);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 14. Drives that are not set up alike any more, during a run.
TESTFUNC(test_hg_settings_mismatch_during_run) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    cycles(&r, order, P, 10);
    r.d[1].settings = 2;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);
    cycles(&r, order, P, 5000);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 15. The fault of a run that was given up stays until the drive is switched off, and for 100 ms at least.
TESTFUNC(test_hg_fault_release) {
  TESTSETUP;
  rig_t r;

  // switched off right away: 100 ms
  rig_init(&r, 2, &fake_ops);
  TESTINT(start_run(&r, 0), 1);
  r.d[1].failed = "reports a fault";
  cycle(&r, 0, P);
  TESTINT(faults(&r), 2);
  r.d[1].failed = NULL;
  r.d[0].switched_off = r.d[1].switched_off = 1;
  cycles(&r, 0, P, 398);
  TESTINT(lcec_home_group_fault(&r.m[0]), 1);
  TESTINT(lcec_home_group_fault(&r.m[1]), 1);
  cycle(&r, 0, P);
  // NOTE: the 100 ms count in the drive's own write, from the abort on.  A drive that is written after the
  // one that noticed the failure counts the cycle of the abort already, so it lets go one cycle earlier.
  TESTINT(lcec_home_group_fault(&r.m[0]), 1);
  TESTINT(lcec_home_group_fault(&r.m[1]), 0);
  cycle(&r, 0, P);
  TESTINT(faults(&r), 0);
  // the fault is gone, the run is not back
  cycles(&r, 0, P, 100);
  TESTINT(gos(&r), 0);
  TESTINT(aborts(&r), 2);

  // not switched off: it stays, and each drive lets go of it on its own
  rig_init(&r, 2, &fake_ops);
  TESTINT(start_run(&r, 0), 1);
  r.d[1].failed = "reports a fault";
  cycle(&r, 0, P);
  r.d[1].failed = NULL;
  cycles(&r, 0, P, 4000);
  TESTINT(faults(&r), 2);
  r.d[0].switched_off = 1;
  cycle(&r, 0, P);
  TESTINT(lcec_home_group_fault(&r.m[0]), 0);
  TESTINT(lcec_home_group_fault(&r.m[1]), 1);
  r.d[1].switched_off = 1;
  cycle(&r, 0, P);
  TESTINT(faults(&r), 0);

  TESTRESULTS;
}

// 16. A group of one.
TESTFUNC(test_hg_single_member) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 1, &fake_ops);
  // nothing to say while nobody asks for homing
  r.d[0].ready = 1;
  cycles(&r, 0, P, 5000);
  TESTINT(faults(&r), 0);
  TESTINT(r.d[0].go, 0);
  r.d[0].requested = 1;
  cycle(&r, 0, P);
  TESTINT(r.d[0].go, 0);
  TESTINT(lcec_home_group_fault(&r.m[0]), 1);
  TESTINT(r.d[0].aborted, 1);
  cycles(&r, 0, P, 100);
  TESTINT(r.d[0].go, 0);
  TESTINT(r.d[0].start_bit, 0);
  TESTINT(r.m[0].tracking, 0);
  TESTINT(r.d[0].aborted, 1);

  TESTRESULTS;
}

// 17. A group is the drives of one scope with the same number.
TESTFUNC(test_hg_scope) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    // the same number in two scopes: two groups of one
    rig_init(&r, 2, &fake_ops);
    r.m[1].scope = &scope_b;
    r.m[1].scope_label = "master 1";
    r.d[1].settings = 2;  // nothing to compare with
    r.d[0].ready = r.d[1].ready = 1;
    r.d[0].requested = 1;
    cycles(&r, order, P, 5000);
    TESTINT(r.d[0].go, 0);
    TESTINT(lcec_home_group_fault(&r.m[0]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(lcec_home_group_fault(&r.m[1]), 0);
    TESTINT(r.d[1].aborted, 0);
    r.d[1].requested = 1;
    cycle(&r, order, P);
    TESTINT(r.d[1].go, 0);
    TESTINT(lcec_home_group_fault(&r.m[1]), 1);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);

    // two groups in one scope
    rig_init(&r, 4, &fake_ops);
    r.d[2].group = r.d[3].group = -2;
    r.d[2].settings = r.d[3].settings = 7;
    // the first group homes, the second is not asked to
    r.d[0].requested = r.d[1].requested = 1;
    r.d[0].ready = r.d[1].ready = 1;
    cycles(&r, order, P, 2);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 2);
    TESTINT(r.d[2].go + r.d[3].go, 0);
    TESTINT(r.m[2].tracking + r.m[3].tracking, 0);
    // the settings are compared in a group, not between groups
    cycles(&r, order, P, 5000);
    TESTINT(faults(&r), 0);
    // now the second one as well, and it fails
    r.d[2].requested = r.d[3].requested = 1;
    r.d[2].ready = r.d[3].ready = 1;
    cycles(&r, order, P, 2);
    TESTINT(r.d[2].start_bit + r.d[3].start_bit, 2);
    r.d[0].travel = 100.0;  // far from the drives of the other group
    r.d[1].travel = 100.0;
    r.d[3].failed = "reports a fault";
    cycle(&r, order, P);
    TESTINT(lcec_home_group_fault(&r.m[0]), 0);
    TESTINT(lcec_home_group_fault(&r.m[1]), 0);
    TESTINT(lcec_home_group_fault(&r.m[2]), 1);
    TESTINT(lcec_home_group_fault(&r.m[3]), 1);
    TESTINT(r.d[0].go + r.d[1].go, 2);
    TESTINT(r.d[2].go + r.d[3].go, 0);
    TESTINT(r.d[0].aborted + r.d[1].aborted, 0);
    TESTINT(r.d[2].aborted, 1);
    TESTINT(r.d[3].aborted, 1);
    TESTINT(milli(r.m[0].skew), 0);
    cycles(&r, order, P, 100);
    TESTINT(r.d[0].go + r.d[1].go, 2);
    TESTINT(faults(&r), 2);
  }

  TESTRESULTS;
}

// 18. After a run was given up, the request has to go off for all drives before the next run.
TESTFUNC(test_hg_restart_after_abort) {
  TESTSETUP;
  rig_t r;
  int order;

  for (order = 0; order < 2; order++) {
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    r.d[1].failed = "reports a fault";
    cycle(&r, order, P);
    TESTINT(faults(&r), 2);

    // all is well again, the fault is released, but the request is still there
    r.d[1].failed = NULL;
    r.d[0].switched_off = r.d[1].switched_off = 1;
    cycles(&r, order, P, 1000);
    r.d[0].switched_off = r.d[1].switched_off = 0;
    cycles(&r, order, P, 1000);
    TESTINT(faults(&r), 0);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 0);

    // the request of one drive goes off and on: not enough
    r.d[1].requested = 0;
    cycles(&r, order, P, 100);
    r.d[1].requested = 1;
    cycles(&r, order, P, 100);
    TESTINT(gos(&r), 0);
    TESTINT(r.d[0].starts + r.d[1].starts, 2);

    // off for both, for one cycle
    r.d[0].requested = r.d[1].requested = 0;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    r.d[0].requested = r.d[1].requested = 1;
    cycle(&r, order, P);
    TESTINT(gos(&r), 0);
    cycle(&r, order, P);
    TESTINT(gos(&r), 2);
    TESTINT(r.d[0].start_bit + r.d[1].start_bit, 2);
    TESTINT(r.d[0].starts, 2);
    TESTINT(r.d[1].starts, 2);
    TESTINT(faults(&r), 0);
    TESTINT(aborts(&r), 2);
  }

  TESTRESULTS;
}

// 19. ops->inputs: the drive that is written first sees the others as they are in this cycle.
TESTFUNC(test_hg_inputs_callback) {
  TESTSETUP;
  rig_t r;
  int with;

  // with == 0 is the driver that this is for, and that goes wrong: it fills in the inputs of a drive only
  // when the drive is written and has no `inputs`, so A (written first) sees B as it was in the last cycle.
  // (It starts the run the right way in both cases, as the group number is an input as well.)
  for (with = 0; with < 2; with++) {
    // Both drives are done and the request is taken back for both in the same cycle.  Nobody asks for
    // homing any more, so nobody may get a go.
    rig_init(&r, 2, with ? &fake_ops_inputs : &fake_ops);
    TESTINT(start_run(&r, 0), 1);
    r.lazy = 1;
    lcec_home_group_done(&r.m[0]);
    lcec_home_group_done(&r.m[1]);
    cycle(&r, 0, P);
    TESTINT(gos(&r), 2);
    r.d[0].requested = r.d[1].requested = 0;
    cycle(&r, 0, P);
    TESTINT(r.d[0].go, (with ? 0 : 1));
    TESTINT(r.m[0].tracking, (with ? 0 : 1));
    TESTINT(r.d[1].go, 0);
    TESTINT(r.m[1].tracking, 0);
    TESTINT(faults(&r), 0);

    // B fails: A must not get another go in that cycle
    rig_init(&r, 2, with ? &fake_ops_inputs : &fake_ops);
    TESTINT(start_run(&r, 0), 1);
    r.lazy = 1;
    r.d[1].failed = "reports a fault";
    cycle(&r, 0, P);
    TESTINT(r.d[0].go, (with ? 0 : 1));
    TESTINT(r.d[1].go, 0);
    TESTINT(faults(&r), 2);
    TESTINT(r.d[0].aborted, 1);
    TESTINT(r.d[1].aborted, 1);

    // the skew is that of this cycle for both
    rig_init(&r, 2, with ? &fake_ops_inputs : &fake_ops);
    TESTINT(start_run(&r, 0), 1);
    r.lazy = 1;
    r.d[1].travel = 0.25;
    cycle(&r, 0, P);
    TESTINT(milli(r.m[0].skew), (with ? 250 : 0));
    TESTINT(milli(r.m[1].skew), 250);
  }

  // with `inputs` the whole of a run works without the driver filling in anything, in both orders
  for (with = 0; with < 2; with++) {
    rig_init(&r, 2, &fake_ops_inputs);
    r.lazy = 1;
    TESTINT(start_run(&r, with), 1);
    r.d[0].travel = 1.0;
    r.d[1].travel = 1.75;
    cycle(&r, with, P);
    TESTINT(faults(&r), 2);
    TESTINT(aborts(&r), 2);
    TESTINT(gos(&r), 0);
  }

  TESTRESULTS;
}

// One drive asked to home holds all drives of its group, also one that the request does not reach: it would
// follow its position command otherwise, while the others wait for it.
TESTFUNC(test_hg_hold) {
  TESTSETUP;
  rig_t r;
  int order, lazy;

  for (order = 0; order < 2; order++) {
    for (lazy = 0; lazy < 2; lazy++) {
      // A and B in group -1, C in group -2, D in no group
      rig_init(&r, 4, lazy ? &fake_ops_inputs : &fake_ops);
      r.lazy = lazy;
      r.d[2].group = -2;
      r.d[3].group = 0;
      cycle(&r, order, P);
      TESTINT(r.m[0].hold + r.m[1].hold + r.m[2].hold + r.m[3].hold, 0);

      // only A is asked: B is held in the same cycle, whichever of them is written first
      r.d[0].requested = 1;
      r.d[0].ready = 1;
      cycle(&r, order, P);
      TESTINT(r.m[0].hold, 1);
      TESTINT(r.m[1].hold, 1);
      TESTINT(r.m[2].hold, 0);
      TESTINT(r.m[3].hold, 0);
      TESTINT(gos(&r) - r.d[3].go, 0);

      // it lasts as long as the request, through the fault that ends the wait
      cycles(&r, order, P_LONG, 5100);
      TESTINT(lcec_home_group_fault(&r.m[1]), 1);
      TESTINT(r.m[1].hold, 1);
      r.d[0].requested = 0;
      cycle(&r, order, P);
      TESTINT(r.m[0].hold + r.m[1].hold, 0);

      // a request to the drive without a group holds nobody
      r.d[3].requested = 1;
      cycle(&r, order, P);
      TESTINT(r.m[0].hold + r.m[1].hold + r.m[2].hold + r.m[3].hold, 0);
    }

    // a drive that is done is let go, the one that is still homing is not
    rig_init(&r, 2, &fake_ops);
    TESTINT(start_run(&r, order), 1);
    TESTINT(r.m[0].hold + r.m[1].hold, 2);
    lcec_home_group_done(&r.m[0]);
    r.d[0].requested = 0;
    cycle(&r, order, P);
    TESTINT(r.m[0].hold, 0);
    TESTINT(r.m[1].hold, 1);
    lcec_home_group_done(&r.m[1]);
    r.d[1].requested = 0;
    cycle(&r, order, P);
    TESTINT(r.m[0].hold + r.m[1].hold, 0);
  }

  TESTRESULTS;
}

TESTMAIN
