// Homing groups of the cia402 HAL component: instances with the same negative `home-group` start
// drive-internal homing together, and a drive that can't go on ends the run for all of them.
//
// The component is compiled into this test and its read and write functions are called on instances whose
// pins are plain memory, against a small model of a CiA 402 drive.  That needs pins that are pointers to
// their value, so with the new HAL API (opaque pin references) there is nothing to run here.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <hal.h>

#include "../lcec_hal_compat.h"
#include "tests.h"

TESTGLOBALSETUP;

#ifndef LCEC_HAL_NEW_API

#include "../cia402.c"

// Only there in realtime.  The test calls the functions itself.
int hal_export_funct(const char *name, void (*funct)(void *, long), void *arg, int uses_fp, int reentrant, int comp_id) {
  (void)name, (void)funct, (void)arg, (void)uses_fp, (void)reentrant, (void)comp_id;
  return 0;
}

#define P    1000000L  // servo period, 1 ms
#define MAXN 3

// A drive, as far as homing goes.
typedef struct {
  int speed;        // counts per cycle while homing
  int distance;     // counts from the start to the home position
  int fault;        // the drive reports a fault
  int homing_error; // the drive reports a homing error instead of completing
  int jump;         // position that the drive redefines its position to when homing is complete
  int jump_early;   // the drive redefines its position this many counts before it is there (0: when it is there)

  int pos;
  int remaining;
  int active;      // homing under way
  int attained;    // homing complete
  int redefined;   // the position has been redefined, the status follows a cycle later
  int errored;
  int start_old;
  int mode;
  // what the component did
  int start_cycles;  // cycles with the start bit set
  int first_start;   // cycle in which the start bit was set first, -1: never
  int halted;        // the controlword had halt set in the last cycle
  int moved;         // counts moved since the start
} sim_t;

typedef struct {
  cia402_inst_t *inst[MAXN];
  sim_t sim[MAXN];
  int n;
  int now;
} rig_t;

static void *pin(size_t size) { return calloc(1, size); }

static cia402_inst_t *inst_new(const char *name) {
  cia402_inst_t *inst = calloc(1, sizeof(cia402_inst_t));

  inst->statusword = pin(sizeof(hal_u32_t));
  inst->opmode_display = pin(sizeof(hal_s32_t));
  inst->drv_actual_position = pin(sizeof(hal_s32_t));
  inst->drv_actual_velocity = pin(sizeof(hal_s32_t));
  inst->controlword = pin(sizeof(hal_u32_t));
  inst->opmode = pin(sizeof(hal_s32_t));
  inst->drv_target_position = pin(sizeof(hal_s32_t));
  inst->drv_target_velocity = pin(sizeof(hal_s32_t));
  inst->enable = pin(sizeof(hal_bit_t));
  inst->pos_cmd = pin(sizeof(hal_float_t));
  inst->velocity_cmd = pin(sizeof(hal_float_t));
  inst->pos_fb = pin(sizeof(hal_float_t));
  inst->velocity_fb = pin(sizeof(hal_float_t));
  inst->drv_fault = pin(sizeof(hal_bit_t));
  inst->home = pin(sizeof(hal_bit_t));
  inst->stat_homed = pin(sizeof(hal_bit_t));
  inst->stat_homing = pin(sizeof(hal_bit_t));
  inst->home_group_fault = pin(sizeof(hal_bit_t));
  inst->home_group_skew = pin(sizeof(hal_float_t));
  inst->stat_switchon_ready = pin(sizeof(hal_bit_t));
  inst->stat_switched_on = pin(sizeof(hal_bit_t));
  inst->stat_op_enabled = pin(sizeof(hal_bit_t));
  inst->stat_voltage_enabled = pin(sizeof(hal_bit_t));
  inst->stat_fault = pin(sizeof(hal_bit_t));
  inst->stat_quick_stop = pin(sizeof(hal_bit_t));
  inst->stat_switchon_disabled = pin(sizeof(hal_bit_t));
  inst->stat_warning = pin(sizeof(hal_bit_t));
  inst->stat_remote = pin(sizeof(hal_bit_t));
  inst->stat_target_reached = pin(sizeof(hal_bit_t));
  inst->opmode_no_mode = pin(sizeof(hal_bit_t));
  inst->opmode_homing = pin(sizeof(hal_bit_t));
  inst->opmode_cyclic_position = pin(sizeof(hal_bit_t));
  inst->opmode_cyclic_velocity = pin(sizeof(hal_bit_t));
  inst->stat_following_error = pin(sizeof(hal_bit_t));
  inst->stat_homing_error = pin(sizeof(hal_bit_t));
  inst->fault_reset = pin(sizeof(hal_bit_t));

  // as export() sets them
  inst->pos_scale = 1000.0;  // counts per mm
  inst->velo_scale = 1.0;
  inst->auto_fault_reset = 1;
  inst->csp_mode = 1;
  inst->pos_scale_old = 2.0;
  inst->pos_scale_rcpt = 1.0;
  inst->velo_scale_old = 2.0;
  inst->velo_scale_rcpt = 1.0;

  rtapi_snprintf(inst->name, sizeof(inst->name), "%s", name);
  inst->home_group_member.ops = &cia402_home_group_ops;
  inst->home_group_member.drive = inst;
  inst->home_group_member.scope = &cia402_home_group_scope;
  inst->home_group_member.scope_label = "the cia402 component";
  inst->home_group_member.name = inst->name;
  inst->home_group_member.full_name = inst->name;
  lcec_home_group_add(&cia402_instances, &inst->home_group_member);
  return inst;
}

/// @brief n drives at 1000 counts per mm that home over 2 mm in 200 ms, switched on and in homing group `group`.
static void rig_init(rig_t *r, int n, int group) {
  static const char *names[MAXN] = {"cia402.0", "cia402.1", "cia402.2"};
  int i;

  memset(r, 0, sizeof(*r));
  cia402_instances = NULL;
  r->n = n;
  for (i = 0; i < n; i++) {
    r->inst[i] = inst_new(names[i]);
    r->inst[i]->home_group = group;
    r->inst[i]->home_group_max_skew = 0.5;
    *r->inst[i]->enable = 1;
    r->sim[i].speed = 10;
    r->sim[i].distance = 2000;
    r->sim[i].pos = 50000 + 1000 * i;
    r->sim[i].first_start = -1;
  }
}

/// @brief One cycle of a drive: act on what the component wrote last, and say what the drive reports.
static void sim_cycle(rig_t *r, int i) {
  sim_t *s = &r->sim[i];
  cia402_inst_t *inst = r->inst[i];
  unsigned cw = *inst->controlword, sw = 0;
  int ready, on, op, start;

  // the state machine, one step per cycle
  ready = (cw & 6) == 6;
  on = ready && (cw & 1) && (*inst->statusword & 1);
  op = on && (cw & 8) && (*inst->statusword & 2);
  if (s->fault) {
    ready = on = op = 0;
    sw |= 1 << 3;
    s->active = 0;
  }
  if (ready) sw |= (1 << 0) | (1 << 4) | (1 << 5);
  if (on) sw |= 1 << 1;
  if (op) sw |= 1 << 2;
  if (!ready && !s->fault) sw |= 1 << 6;

  s->mode = *inst->opmode;
  start = op && s->mode == OPMODE_HOMING && (cw & (1 << 4));
  s->halted = (cw >> 8) & 1;
  if (cw & (1 << 4)) {
    s->start_cycles++;
    if (s->first_start < 0) s->first_start = r->now;
  }

  if (s->mode == OPMODE_HOMING) {
    if (s->redefined) {
      // the status follows the new position by a cycle
      s->redefined = 0;
      s->attained = 1;
    } else if (start && !s->start_old && !s->attained) {
      s->active = 1;
      s->remaining = s->distance;
      s->moved = 0;
      s->errored = 0;
    } else if (s->active && !start) {
      s->active = 0;  // interrupted
    } else if (s->active && !s->halted) {
      s->pos += s->speed;
      s->moved += s->speed;
      s->remaining -= s->speed;
      // like a Delta ASDA-B3: the position is redefined when the reference is found, with some way left to go
      if (s->jump_early > 0 && s->remaining <= s->jump_early && s->remaining + s->speed > s->jump_early) s->pos = s->jump - s->remaining;
      if (s->homing_error && s->remaining <= s->distance / 2) {
        s->active = 0;
        s->errored = 1;
      } else if (s->remaining <= 0 && s->speed > 0) {
        s->active = 0;
        if (s->jump_early == 0) s->pos = s->jump;
        s->redefined = 1;
      }
    }
    if (!start) s->attained = s->attained && op;
    if (s->attained) sw |= (1 << 10) | (1 << 12);
    if (s->errored) sw |= 1 << 13;
    if (!s->active && !s->redefined && !s->attained) sw |= 1 << 10;  // at standstill
  } else {
    s->active = s->attained = s->redefined = s->errored = 0;
  }
  s->start_old = start;

  *inst->statusword = sw;
  *inst->opmode_display = s->mode;
  *inst->drv_actual_position = s->pos;
}

/// @brief One servo cycle: the drives, then every read before the first write, as the group needs it.
static void cycle(rig_t *r) {
  int i;

  for (i = 0; i < r->n; i++) sim_cycle(r, i);
  for (i = 0; i < r->n; i++) read_all(r->inst[i], P);
  for (i = 0; i < r->n; i++) write_all(r->inst[i], P);
  r->now++;
}

static void cycles(rig_t *r, int n) {
  while (n-- > 0) cycle(r);
}

static void home_all(rig_t *r, int v) {
  int i;
  for (i = 0; i < r->n; i++) *r->inst[i]->home = v;
}

static int homes(rig_t *r) {
  int i, n = 0;
  for (i = 0; i < r->n; i++) n += *r->inst[i]->home;
  return n;
}

static int faults(rig_t *r) {
  int i, n = 0;
  for (i = 0; i < r->n; i++) n += *r->inst[i]->drv_fault && *r->inst[i]->home_group_fault;
  return n;
}

static int attained(rig_t *r) {
  int i, n = 0;
  for (i = 0; i < r->n; i++) n += r->sim[i].attained;
  return n;
}

static int started(rig_t *r) {
  int i, n = 0;
  for (i = 0; i < r->n; i++) n += r->sim[i].first_start >= 0;
  return n;
}

// Without a group nothing changes: the drive homes as soon as it is ready.
TESTFUNC(test_cia402_no_group) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, 0);
  cycles(&r, 10);
  TESTINT(*r.inst[0]->stat_op_enabled, 1);
  TESTINT(*r.inst[0]->opmode, OPMODE_CYCLIC_POSITION);

  // one of them alone
  *r.inst[0]->home = 1;
  cycles(&r, 5);
  TESTINT(r.sim[0].active, 1);
  TESTINT(r.sim[1].first_start, -1);
  cycles(&r, 300);
  TESTINT(*r.inst[0]->home, 0);
  TESTINT(r.sim[0].moved, 2000);
  TESTINT(*r.inst[0]->opmode, OPMODE_CYCLIC_POSITION);
  TESTINT(*r.inst[0]->drv_fault, 0);
  TESTINT(*r.inst[0]->home_group_fault, 0);
  TESTINT(*r.inst[1]->drv_fault, 0);

  TESTRESULTS;
}

// The drives of a group start in the same cycle, however far apart they get ready, and complete.
TESTFUNC(test_cia402_group_starts_together) {
  TESTSETUP;
  rig_t r;
  int late;

  for (late = 0; late < 4; late++) {
    int early = late >= 2;
    late &= 1;
    rig_init(&r, 2, -2);
    // one of the drives redefines its position on the way, the other one at the end
    r.sim[0].jump_early = early ? 700 : 0;
    // the positions that the drives redefine theirs to are far from where they are: no skew may come of it
    r.sim[0].jump = 0;
    r.sim[1].jump = -123456;
    *r.inst[late]->enable = 0;
    cycles(&r, 10);

    home_all(&r, 1);
    cycles(&r, 50);
    // the one that is ready waits in homing mode, without the start bit
    TESTINT(*r.inst[!late]->opmode, OPMODE_HOMING);
    TESTINT(started(&r), 0);
    TESTINT(faults(&r), 0);

    *r.inst[late]->enable = 1;
    cycles(&r, 20);
    TESTINT(started(&r), 2);
    TESTINT(r.sim[0].first_start, r.sim[1].first_start);
    TESTINT(r.sim[0].active + r.sim[1].active, 2);

    cycles(&r, 300);
    TESTINT(homes(&r), 0);
    TESTINT(r.sim[0].moved, 2000);
    TESTINT(r.sim[1].moved, 2000);
    TESTINT(faults(&r), 0);
    TESTINT(*r.inst[0]->drv_fault + *r.inst[1]->drv_fault, 0);
    TESTINT(*r.inst[0]->opmode, OPMODE_CYCLIC_POSITION);
    TESTINT(*r.inst[1]->opmode, OPMODE_CYCLIC_POSITION);
    // the step in which a position is redefined is left out, so the drives may end a few steps apart
    TESTINT(*r.inst[0]->home_group_skew < 0.05, 1);
    late += early ? 2 : 0;
  }

  TESTRESULTS;
}

// A drive that only one of the group is asked to home for does not start.
TESTFUNC(test_cia402_group_needs_all_requests) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 3, -1);
  r.inst[2]->home_group = 0;
  cycles(&r, 10);
  *r.inst[0]->home = 1;
  cycles(&r, 1000);
  TESTINT(started(&r), 0);
  TESTINT(faults(&r), 0);
  // The one that is not asked is held in homing mode as well, without the start bit: in its normal mode it
  // would follow pos-cmd while the other one waits.  A drive that is not in the group is left alone.
  TESTINT(*r.inst[0]->opmode, OPMODE_HOMING);
  TESTINT(*r.inst[1]->opmode, OPMODE_HOMING);
  TESTINT(*r.inst[1]->controlword, 0xf);
  TESTINT(*r.inst[2]->opmode, OPMODE_CYCLIC_POSITION);
  // not for longer than 5 s
  cycles(&r, 4100);
  TESTINT(started(&r), 0);
  TESTINT(*r.inst[0]->drv_fault + *r.inst[1]->drv_fault, 2);
  TESTINT(*r.inst[2]->drv_fault, 0);
  TESTINT(*r.inst[1]->opmode, OPMODE_HOMING);
  // LinuxCNC switches off and takes the request back: back to normal
  *r.inst[0]->enable = *r.inst[1]->enable = 0;
  *r.inst[0]->home = 0;
  cycles(&r, 200);
  *r.inst[0]->enable = *r.inst[1]->enable = 1;
  cycles(&r, 20);
  TESTINT(*r.inst[0]->opmode, OPMODE_CYCLIC_POSITION);
  TESTINT(*r.inst[1]->opmode, OPMODE_CYCLIC_POSITION);
  TESTINT(*r.inst[0]->drv_fault + *r.inst[1]->drv_fault, 0);

  TESTRESULTS;
}

// A drive that reports a fault or a homing error ends the run for the others, which stop where they are.
TESTFUNC(test_cia402_group_fault_stops_all) {
  TESTSETUP;
  rig_t r;
  int error, moved;

  for (error = 0; error < 2; error++) {
    rig_init(&r, 2, -1);
    r.sim[1].homing_error = error;
    cycles(&r, 10);
    home_all(&r, 1);
    cycles(&r, 50);
    TESTINT(r.sim[0].active + r.sim[1].active, 2);
    if (!error) r.sim[1].fault = 1;
    cycles(&r, 100);

    TESTINT(faults(&r), 2);
    TESTINT(attained(&r), 0);
    TESTINT(r.sim[0].active, 0);
    // the drive that was fine holds still in homing mode: no start bit, halt
    TESTINT(*r.inst[0]->opmode, OPMODE_HOMING);
    TESTINT((*r.inst[0]->controlword >> 4) & 1, 0);
    TESTINT((*r.inst[0]->controlword >> 8) & 1, 1);
    moved = r.sim[0].moved;
    TESTINT(moved < 2000, 1);
    cycles(&r, 500);
    TESTINT(r.sim[0].moved, moved);
    TESTINT(faults(&r), 2);

    // The fault holds until the drives are switched off, whatever happens to the request.
    *r.inst[0]->enable = *r.inst[1]->enable = 0;
    cycles(&r, 5);
    TESTINT(faults(&r), 0);
    TESTINT(*r.inst[0]->controlword, 0);

    // and the next run works
    r.sim[1].fault = 0;
    r.sim[1].homing_error = 0;
    home_all(&r, 0);
    *r.inst[0]->enable = *r.inst[1]->enable = 1;
    cycles(&r, 20);
    home_all(&r, 1);
    cycles(&r, 400);
    TESTINT(homes(&r), 0);
    TESTINT(faults(&r), 0);
    TESTINT(attained(&r) + (*r.inst[0]->stat_homed && *r.inst[1]->stat_homed), 1);
  }

  TESTRESULTS;
}

// One side that does not move stops the other within home-group-max-skew.
TESTFUNC(test_cia402_group_skew) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, -1);
  r.sim[1].speed = 0;  // held
  cycles(&r, 10);
  home_all(&r, 1);
  cycles(&r, 200);
  TESTINT(faults(&r), 2);
  TESTINT(r.sim[0].active, 0);
  // 0.5 mm are 500 counts; what is on top is the cycles that it takes to notice and to stop
  TESTINT(r.sim[0].moved > 500, 1);
  TESTINT(r.sim[0].moved <= 500 + 4 * r.sim[0].speed, 1);
  TESTINT(r.sim[1].moved, 0);

  // a slower side that stays within the limit is fine: 2 mm at 10 and at 9 counts per cycle
  rig_init(&r, 2, -1);
  r.sim[1].speed = 9;
  cycles(&r, 10);
  home_all(&r, 1);
  cycles(&r, 400);
  TESTINT(faults(&r), 0);
  TESTINT(homes(&r), 0);

  // The side that is done first stays where it is, and the other one goes on: that counts as well.
  rig_init(&r, 2, -1);
  r.sim[1].distance = 4000;
  cycles(&r, 10);
  home_all(&r, 1);
  cycles(&r, 600);
  TESTINT(faults(&r), 2);
  // (the last two cycles of the side that is done are not counted, see read_all())
  TESTINT(r.sim[1].moved > 2500 - 2 * r.sim[0].speed, 1);
  TESTINT(r.sim[1].moved <= 2500 + 4 * r.sim[1].speed, 1);

  // home-group-max-skew 0: not checked
  rig_init(&r, 2, -1);
  r.inst[0]->home_group_max_skew = r.inst[1]->home_group_max_skew = 0.0;
  r.sim[1].distance = 4000;
  cycles(&r, 10);
  home_all(&r, 1);
  cycles(&r, 600);
  TESTINT(faults(&r), 0);
  TESTINT(homes(&r), 0);

  TESTRESULTS;
}

// A run that takes longer than home-group-timeout is given up.
TESTFUNC(test_cia402_group_timeout) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, -1);
  r.inst[0]->home_group_timeout = r.inst[1]->home_group_timeout = 0.1;
  cycles(&r, 10);
  home_all(&r, 1);
  cycles(&r, 90);
  TESTINT(faults(&r), 0);
  cycles(&r, 30);
  TESTINT(faults(&r), 2);
  TESTINT(r.sim[0].active + r.sim[1].active, 0);

  TESTRESULTS;
}

// Instances of a group that are not set up alike do not home, and say so before anybody asks.
TESTFUNC(test_cia402_group_setup_differs) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 2, -1);
  r.inst[1]->home_group_max_skew = 1.0;
  cycles(&r, 900);
  TESTINT(faults(&r), 0);
  cycles(&r, 200);
  TESTINT(faults(&r), 2);
  home_all(&r, 1);
  cycles(&r, 100);
  TESTINT(started(&r), 0);

  // the sign of the scale may differ, its size may not
  rig_init(&r, 2, -1);
  r.inst[1]->pos_scale = -1000.0;
  cycles(&r, 1200);
  TESTINT(faults(&r), 0);
  home_all(&r, 1);
  cycles(&r, 400);
  TESTINT(homes(&r), 0);
  TESTINT(faults(&r), 0);

  rig_init(&r, 2, -1);
  r.inst[1]->pos_scale = 2000.0;
  cycles(&r, 1200);
  TESTINT(faults(&r), 2);

  TESTRESULTS;
}

// Two groups do not wait for each other, and a group of one does not home.
TESTFUNC(test_cia402_groups_apart) {
  TESTSETUP;
  rig_t r;

  rig_init(&r, 3, -1);
  r.inst[2]->home_group = -2;
  cycles(&r, 10);
  *r.inst[0]->home = *r.inst[1]->home = 1;
  cycles(&r, 400);
  TESTINT(*r.inst[0]->home + *r.inst[1]->home, 0);
  TESTINT(r.sim[2].first_start, -1);
  TESTINT(*r.inst[2]->drv_fault, 0);

  *r.inst[2]->home = 1;
  cycles(&r, 20);
  TESTINT(r.sim[2].first_start, -1);
  TESTINT(*r.inst[2]->home_group_fault, 1);
  TESTINT(*r.inst[0]->drv_fault + *r.inst[1]->drv_fault, 0);

  TESTRESULTS;
}

#endif

TESTMAIN
