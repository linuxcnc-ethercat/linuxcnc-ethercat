//
//    Copyright (C) 2026 linuxcnc-ethercat contributors
//
//    This program is free software; you can redistribute it and/or modify
//    it under the terms of the GNU General Public License as published by
//    the Free Software Foundation; either version 2 of the License, or
//    (at your option) any later version.
//
//    This program is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//    GNU General Public License for more details.
//
//    You should have received a copy of the GNU General Public License
//    along with this program; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301 USA
//

/// @file
/// @brief Homing groups, see lcec_home_group.h.

#include "lcec_home_group.h"

#include <rtapi.h>
#include <stddef.h>

// A drive of a homing group that is ready has to wait for the others; not for longer than this.  The drives
// are asked in the same cycle and only have to change into homing mode, which takes some milliseconds.
#define HOME_GROUP_START_TIMEOUT_NS (1000000000LL)
// A fault of a homing group is reported for at least this long, so that nobody misses it.
#define HOME_GROUP_FAULT_HOLD_NS (100000000LL)
// The settings of the drives of a group are not set in the same instant, so a difference has to last
// for this long before it counts.
#define HOME_GROUP_CONFIG_WAIT_NS (1000000000LL)

/// @brief Whether two drives are in the same homing group.
///
/// Drives of different drivers are never in one group: the group has no way to compare their setup.
static int home_group_member(const lcec_home_group_member_t *x, const lcec_home_group_member_t *y) {
  return x->ops == y->ops && x->scope == y->scope && x->group == y->group;
}

/// @brief Give up the run of a homing group: no drive of the group homes on, and all of them report a fault.
static void home_group_abort(lcec_home_group_member_t *list, lcec_home_group_member_t *self) {
  lcec_home_group_member_t *m;

  for (m = list; m != NULL; m = m->next) {
    if (m != self && m->ops->inputs != NULL) m->ops->inputs(m);
    if (!home_group_member(self, m)) continue;
    m->fault_latched = 1;
    m->fault_time = 0;
    m->run_aborted = 1;
    // like a fault of the drive: the run is over, and the request has to go off before the next one
    if (m->ops->aborted != NULL) m->ops->aborted(m->drive);
  }
}

void lcec_home_group_add(lcec_home_group_member_t **list, lcec_home_group_member_t *m) {
  m->next = *list;
  *list = m;
}

void lcec_home_group_read(lcec_home_group_member_t *m, int ready) {
  // every drive of a group has to decide on the same state, whatever the order of the drives
  m->ready_snap = ready;
  m->tracking_snap = m->tracking;
}

int lcec_home_group_started(lcec_home_group_member_t *m) {
  if (m->group >= 0 || m->tracking) return 0;
  m->tracking = 1;
  m->run_time = 0;
  return 1;
}

void lcec_home_group_done(lcec_home_group_member_t *m) { m->done = 1; }

int lcec_home_group_write(lcec_home_group_member_t *list, lcec_home_group_member_t *self, long period) {
  const lcec_home_group_ops_t *ops = self->ops;
  int group;
  double max_skew, timeout;
  lcec_home_group_member_t *m;
  const char *waiting_for = NULL, *failed = NULL, *failed_why = NULL;
  const char *differs = NULL;
  lcec_home_group_member_t *differs_from = NULL;
  int members = 0, requested = 0, tracking = 0, go = 1;
  int started = 0, not_started = 0, first = 0;
  const char *not_started_name = NULL;
  double travel, travel_min = 0.0, travel_max = 0.0, differs_a = 0.0, differs_b = 0.0;

  if (ops->inputs != NULL) ops->inputs(self);
  group = self->group;
  max_skew = self->max_skew;
  timeout = self->timeout;

  // The fault has done its job once the drive is switched off.  LinuxCNC only takes the homing request back
  // when the machine is switched on again, and with the fault still set it could not be.
  if (self->fault_latched) {
    self->fault_time += period;
    if (self->switched_off && self->fault_time >= HOME_GROUP_FAULT_HOLD_NS) {
      self->fault_latched = 0;
    }
  }

  if (group >= 0) {
    // not in a group: homing starts as soon as the drive is ready
    self->tracking = 0;
    self->done = 0;
    self->run_aborted = 0;
    self->config_fault = 0;
    self->config_reported = 0;
    self->config_time = 0;
    self->wait_time = 0;
    self->run_time = 0;
    self->hold = 0;
    return !self->fault_latched;
  }

  for (m = list; m != NULL; m = m->next) {
    int ready;

    // the other drives as they are now, whether or not they have been written in this cycle
    if (m != self && m->ops->inputs != NULL) m->ops->inputs(m);
    if (!home_group_member(self, m)) continue;
    // the first drive of the group in the list speaks for the group where one message is enough
    if (members == 0) first = (m == self);
    members++;

    if (m != self && differs == NULL) {
      differs = ops->compare(self->drive, m->drive, &differs_a, &differs_b);
      differs_from = m;
    }
    if (m->requested) requested++;

    // Ready means: it was ready at the end of the last cycle (which covers what only the drive's own write
    // function works out), and nothing has changed since - it is still asked to home, the drive is still in
    // homing mode with the servo on, and it still holds its settings.
    ready = m->ready_snap && ops->ready_now(m->drive);
    if (!m->done && !ready) {
      go = 0;
      if (waiting_for == NULL) waiting_for = m->name;
    }

    // who had set the start bit by the end of the last cycle
    if (m->tracking_snap) {
      started++;
    } else if (!m->done) {
      not_started++;
      if (not_started_name == NULL) not_started_name = m->name;
    }

    if (m->tracking) {
      travel = m->travel;
      if (tracking == 0 || travel < travel_min) travel_min = travel;
      if (tracking == 0 || travel > travel_max) travel_max = travel;
      tracking++;
    }

    if (failed == NULL) {
      if (m->failed != NULL) {
        failed = m->name;
        failed_why = m->failed;
      } else if (m->tracking_snap && !m->done && !ready) {
        // without this the others would lose their start bit as well, and stop without a word
        failed = m->name;
        failed_why = "stopped homing before it was done (srv-home taken back, servo off or a homing setting changed)";
      }
    }
  }

  // The start bits are set in one cycle, so one cycle later all drives have started or none has.
  if (failed == NULL && started > 0 && not_started > 0) {
    failed = not_started_name;
    failed_why = "has not started with the others";
  }

  // A difference in the setup stops the start right away.  It is only reported as a fault after a while
  // (below), as the settings of the drives are not set in the same instant.  During a run there is no time
  // for that.
  if (differs != NULL) {
    go = 0;
    if (failed == NULL && started > 0) {
      failed = differs_from->name;
      failed_why = "is not set up like the other drive(s) of the group any more";
    }
  }

  // The drives of a group have to be set up alike.  This is checked all the time, so it shows before anybody
  // asks for homing: the machine can't be switched on with a fault set.
  if (differs != NULL) {
    if (self->config_time < HOME_GROUP_CONFIG_WAIT_NS) {
      self->config_time += period;
    } else {
      self->config_fault = 1;
      // both drives notice it, one of them says so
      if (!self->config_reported && first) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "%shoming group %d of %s: %ss %s and %s are not set up alike, %s is %g and %g; the drives of a "
            "group need the same settings, so the group does not home and reports a fault\n",
            ops->msg_prefix, group, self->scope_label, ops->kind, self->name, differs_from->name, differs, differs_a, differs_b);
      }
      self->config_reported = 1;
    }
  } else {
    self->config_fault = 0;
    self->config_reported = 0;
    self->config_time = 0;
  }

  // One drive asked to home is enough to hold all of them: a drive that the request has not reached would
  // go on following its position command while the others wait for it, and twist the axis.  A drive that
  // is done is left alone, it has its new position and nothing to wait for.
  self->hold = requested > 0 && !self->done;

  if (requested == 0) {
    // the run is over, or there is none
    self->tracking = 0;
    self->done = 0;
    self->run_aborted = 0;
    self->wait_time = 0;
    self->run_time = 0;
    self->skew_warned = 0;
    return 0;
  }

  if (tracking > 0) self->skew = travel_max - travel_min;

  // a run that has been given up stays that way, whatever the drives do next
  if (self->run_aborted) return 0;

  // Drives that are not set up alike don't home.  Give the run up like for any other failure, so the
  // drives are taken out of homing by the driver and not only by whatever the fault is wired to.
  if (self->config_fault) {
    home_group_abort(list, self);
    return 0;
  }

  if (self->requested && !self->tracking) {
    self->wait_time += period;
  } else {
    self->wait_time = 0;
  }
  if (self->tracking) self->run_time += period;

  if (members < 2) {
    rtapi_print_msg(RTAPI_MSG_ERR,
        "%s%s %s: homing group %d has no other drive, not homing; set %s of the other drive(s) "
        "of the axis to the same value (they have to be in %s), or to 0 for a drive that homes "
        "on its own\n",
        ops->msg_prefix, ops->kind, self->full_name, group, ops->group_name, ops->scope_hint);
  } else if (failed != NULL) {
    rtapi_print_msg(RTAPI_MSG_ERR, "%shoming group %d of %s stopped: %s %s %s\n", ops->msg_prefix, group, self->scope_label, ops->kind,
        failed, failed_why);
  } else if (tracking >= 2 && max_skew > 0.0 && travel_max - travel_min > max_skew) {
    rtapi_print_msg(RTAPI_MSG_ERR, "%shoming group %d of %s stopped: the drives are %f apart, %s of %s is %f\n", ops->msg_prefix, group,
        self->scope_label, travel_max - travel_min, ops->skew_name, self->name, max_skew);
  } else if (self->wait_time > HOME_GROUP_START_TIMEOUT_NS) {
    rtapi_print_msg(RTAPI_MSG_ERR,
        "%shoming group %d of %s stopped: %s %s is not ready to home (is it switched on, and is %s "
        "set for it together with the others?)\n",
        ops->msg_prefix, group, self->scope_label, ops->kind, waiting_for != NULL ? waiting_for : self->name, ops->home_name);
  } else if (timeout > 0.0 && (double)self->run_time * 1e-9 > timeout) {
    rtapi_print_msg(RTAPI_MSG_ERR, "%shoming group %d of %s stopped: %s %s is not done after %f s\n", ops->msg_prefix, group,
        self->scope_label, ops->kind, self->name, timeout);
  } else {
    if (go && max_skew <= 0.0 && !self->skew_warned) {
      self->skew_warned = 1;
      rtapi_print_msg(RTAPI_MSG_WARN, "%s%s %s: %s is 0, the drives of homing group %d are not checked against each other\n",
          ops->msg_prefix, ops->kind, self->full_name, ops->skew_name, group);
    }
    return go;
  }

  home_group_abort(list, self);
  return 0;
}
