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
/// @brief Homing groups: drives that move one axis together (a gantry) and so have to home together.
///
/// Each drive still homes on its own (drive-internal homing).  The group only makes sure that the drives do
/// so side by side:
///
/// - the homing start bit is set for all drives in the same cycle, once all of them are asked to home and
///   are ready in that cycle;
/// - from the moment that one drive is asked to home, the others are to hold still as well (`hold`): a drive
///   that the request has not reached would go on following its position command, while the others wait;
/// - a drive that fails, that stops homing before it is done or that has not started with the others ends
///   the run for all of them;
/// - so does a difference of more than `max_skew` in the way that the drives have moved since the start, a
///   run that takes longer than `timeout`, and a drive that waits for the others for more than 5 s;
/// - drives that are not set up alike do not home, and report a fault.
///
/// This file knows nothing about a particular drive, about HAL or about EtherCAT.  The driver keeps one
/// `lcec_home_group_member_t` per drive, fills in what it knows about the drive in every cycle and asks for
/// the answer:
///
/// - read function:  lcec_home_group_read() for every drive, before any drive is written;
/// - write function: lcec_home_group_write(), which says whether the drive may set its start bit (and asks
///   for the current state of every drive of the group through `ops->inputs`), then
///   lcec_home_group_started() if it does;
/// - lcec_home_group_done() when the drive has completed homing.
///
/// All drives of a group have to be read and written in the same thread, all reads before any write.

#ifndef _LCEC_HOME_GROUP_H_
#define _LCEC_HOME_GROUP_H_

typedef struct lcec_home_group_member lcec_home_group_member_t;

/// @brief What the group needs from the driver, the same for all drives of a driver.
typedef struct {
  /// @brief Whether the drive can set its homing start bit in this cycle, as far as that shows from outside.
  ///
  /// It is called for every drive of a group by every drive of the group, so it must only read, and it must
  /// give the same answer whether or not the drive has already been written in this cycle.  A drive that is
  /// not asked to home is not ready: the group relies on that to hold the others back.
  int (*ready_now)(const void *drive);

  /// @brief Compare the setup of two drives of a group.
  /// @return NULL if they are alike, else the name of the setting that differs, with its values in `a` and `b`.
  const char *(*compare)(const void *x, const void *y, double *a, double *b);

  /// @brief The run of the group has been given up.  Called once for every drive of the group.
  void (*aborted)(void *drive);

  const char *msg_prefix;   ///< In front of every message, i.e. "LCEC: ".
  const char *kind;         ///< What a drive is called in the messages, i.e. "slave".
  const char *group_name;   ///< Name of the setting behind `group`, for the messages.
  const char *skew_name;    ///< Name of the setting behind `max_skew`.
  const char *home_name;    ///< Name of the pin behind `requested`.
  const char *scope_hint;   ///< What has to be the same for drives to be in one group, i.e. "the same Sync Unit".

  /// @brief Bring the inputs of a drive (see `lcec_home_group_member`) up to date, from `m->drive`.
  ///
  /// Every drive of a group looks at all drives of the group, and it has to see them as they are in this
  /// cycle, also those that are written later in the cycle.  So the group asks for the inputs of every
  /// drive whenever it looks at it.  Like `ready_now` this must only read the drive.
  ///
  /// May be NULL if the driver fills in the inputs of all drives before the first drive is written (and
  /// keeps `group` as it is until lcec_home_group_started() has been called).
  void (*inputs)(lcec_home_group_member_t *m);
} lcec_home_group_ops_t;

/// @brief One drive, as the group sees it.
struct lcec_home_group_member {
  // Set once by the driver, before lcec_home_group_add().
  const lcec_home_group_ops_t *ops;
  void *drive;              ///< The data of the driver for this drive, handed to the functions in `ops`.
  const void *scope;        ///< Only drives with the same scope and `ops` can form a group (same cycle, same thread).
  const char *scope_label;  ///< The scope in the messages, i.e. "master 0".
  const char *name;         ///< The drive in the messages, i.e. "Y1".
  const char *full_name;    ///< The drive with what it belongs to, i.e. "0.Y1".

  // Inputs: filled in by `ops->inputs`, or by the driver for all drives before the first one is written.
  int group;           ///< Negative: grouped with the drives of the scope that have the same value.
  double max_skew;     ///< How far the drives may get apart, in the unit of `travel`.  0: not checked.
  double timeout;      ///< How long a run may take [s].  0: no limit.
  int requested;       ///< The drive is asked to home.
  int switched_off;    ///< The drive is not asked to be switched on; a fault of the group is released then.
  const char *failed;  ///< NULL, or why this drive can't go on, to follow its name: "reports a fault".
  double travel;       ///< Movement of the drive since lcec_home_group_started() said so.

  // Answers.
  double skew;  ///< Difference of `travel` in the group, as of the last cycle of a run.
  /// A drive of the group is asked to home, and this one is not done: after lcec_home_group_write() the
  /// driver has to keep the drive in homing mode, whether or not it is asked to home itself, so that it
  /// stands still instead of following a position command.  Without the start bit it does not home.
  int hold;

  // State, not to be touched by the driver.
  lcec_home_group_member_t *next;
  int ready_snap;     ///< Ready at the end of the last cycle; the same for every drive of the group.
  int tracking;       ///< A run is under way for this drive: it has set its start bit.
  int tracking_snap;  ///< `tracking` at the end of the last cycle.
  int done;           ///< Homing is complete, while other drives of the group may still be at it.
  int fault_latched;  ///< The group gave the run up; reported until the drive is switched off.
  long long fault_time;
  int run_aborted;    ///< The run has been given up; nothing more is checked until nobody is asked to home.
  int config_fault;   ///< The drives of the group are not set up alike.
  int config_reported;
  long long config_time;
  int skew_warned;
  long long wait_time;
  long long run_time;
};

/// @brief Add a drive to the list of the driver.
void lcec_home_group_add(lcec_home_group_member_t **list, lcec_home_group_member_t *m);

/// @brief Read phase: remember the state of the drive at the end of the last cycle.
/// @param ready Whether the drive was ready to set its start bit when it was written last.
void lcec_home_group_read(lcec_home_group_member_t *m, int ready);

/// @brief Write phase: check the group.
/// @param list The list that the drive was added to.
/// @param period The cycle time in ns.
/// @return true if this drive may set its homing start bit.  That is the answer of the group only: the driver
/// still has to check that the drive itself is asked to home and ready (a drive that is not in a group
/// always gets true, unless it reports a fault of a group that it was in).
int lcec_home_group_write(lcec_home_group_member_t *list, lcec_home_group_member_t *m, long period);

/// @brief The drive sets its homing start bit.
/// @return true if this starts the run for the drive: `travel` has to count from here.
int lcec_home_group_started(lcec_home_group_member_t *m);

/// @brief The drive has completed homing.
void lcec_home_group_done(lcec_home_group_member_t *m);

/// @brief Whether the drive has to report a fault for its group.
static inline int lcec_home_group_fault(const lcec_home_group_member_t *m) { return m->fault_latched || m->config_fault; }

#endif
