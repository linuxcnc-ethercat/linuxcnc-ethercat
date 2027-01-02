# Driver for Delta ASDA-Ax-E Series Servos (A2-E, A3-E and B3-E)

The [`lcec_deasda`](../src/devices/lcec_deasda.c) driver supports Delta Automation ASDA-Ax-E series drives. 

It currently supports 3 families of devices:

- ASDA-A2-E series drives (type "DeASDA")
- ASDA-A3-E series of drives (type "DeASDA3")
- ASDA-B3-E Series of Drives (type "DeASDB3")

Note that to support the legacy driver, DeASDA at CSV mode is the default setting of the driver.

See the [source code](../src/devices/lcec_deasda.c) or [device
documentation](devices/) for precise details on which hardware is
currently supported. We aim to provide support for both CSV (cyclic synchronous velocity) and CSP (cyclic synchronous position) modes. 

## General Setup 
The servo setup is fairly basic.  To configure them, add a line
like this to your `ethercat.xml` file:

```xml
    <slave idx="1" type="DeASDA" name="x-axis"/>
```
type: specifies which device this is: A2 (type="DeASDA"), A3 (type="DeASDA3"), B3 (type="DeASDB3")

name: whatever you want to call this ethercat slave, e.g. "x-axis"

Example for A3 series:

```xml
    <slave idx="1" type="DeASDA3" name="A3"/>
```

The drives run synchronized to the distributed clock of the EtherCAT bus. The driver sets this up
with the values from the ESI file of the drives (assignActivate 0x300, SYNC0 once per cycle of the Sync Unit
of the slave, which is the bus cycle unless the slave is in a slower Sync Unit), so no `<dcConf>` is
needed. The SYNC0 shift is 0 then. Add a `<dcConf>` to the slave to use other values; with
`refClockSyncCycles="-1"` do so to set a SYNC0 shift (see below):

```xml
    <slave idx="1" type="DeASDA3" name="A3">
      <dcConf assignActivate="300" sync0Cycle="*1" sync0Shift="500000"/>
    </slave>
```

`sync0Shift` is in ns and is not scaled with the cycle, so it has to be set to match the cycle time
when the `<dcConf>` is written out. Set it to half of the cycle time (or three quarters), not to 0.
SYNC0 is the moment at which the drive takes over the new setpoint. With a shift of 0 it falls
together with the arrival of the frame, and the drive then uses a setpoint one cycle earlier or later
depending on the jitter of the servo thread.

Measured on a test bench with two ASDA-B3-E drives in CSP mode, at cycle times of 1 ms, 500 µs,
250 µs and 125 µs, with `refClockSyncCycles` of -1, 1 and 5, recording every cycle of a 20 s program:

| sync0Shift | Result |
|---|---|
| 0 | with -1: one more cycle of delay at every cycle time, sometimes with single cycles used early; with 1 and 5: fine in some runs, thousands of setpoints used a cycle off in others, and once the two drives a full cycle apart |
| 25 % of the cycle | fine at 1 ms and 500 µs, setpoints used a cycle off at 250 µs and 125 µs with 1 and 5 |
| 50 % of the cycle | no setpoint used a cycle off in any of the 12 combinations |
| 75 % of the cycle | no setpoint used a cycle off in any of the 12 combinations |

A setpoint that is used a cycle off is a jump of the speed times the cycle time, which can be heard
as a tick at speed. With a shift of 50 % or 75 % the delay that the following error of LinuxCNC
corresponds to (`joint.N.f-error` divided by `joint.N.vel-cmd`) was two cycles plus about 0.05 ms:
2.05 ms at a 1 ms cycle, 0.3 ms at 125 µs.

Use `refClockSyncCycles="-1"` on the `<master>`, so that the servo thread follows the clock of the
drives (see [Distributed Clocks](distributed-clocks.md)). Small positive values keep the clocks in
sync as well, but large ones do not: with 1000 the clocks of two ASDA-B3-E drives drifted apart
steadily on a test bench, while they stayed within 0.5 µs with 1, 5 and 100 and within a few ns
with -1. `lcec.0.dc-sync-converged` and `lcec.0.dc-sync-diff` show whether the clocks are in sync.

To ensure that a change in operational mode does not occur during the linuxcnc runtime, mode setting is done using modParam in the configuration file. This setting is optional. The default mode is CSV (Cyclic Synchronous Velocity).

```xml
    <slave idx="1" type="DeASDA" name="x-axis">
      <modParam name="opmode" value="CSV"/>
    </slave>
```

The following `<modParam>` settings are available:

- `opmode`: controls the operational mode based on Object 6060h: Modes of operation.
  Supported modes are:
  - `CSV`: Cyclic Synchronous Velocity mode (Value for 0x6060: 9) DEFAULT when modParam not used.
  - `CSP`: Cyclic Synchronous Position mode (Value for 0x6060: 8)

  `lcec_configgen` writes `<modParam name="opmode" value="CSP"/>` into the configurations it generates, so new
  configurations run in CSP. CSV is only what the driver falls back to when a configuration has no `opmode`
  modParam, which keeps older handwritten configurations working.
- `enableDigitalOutput`: `true`/`false`, maps the digital outputs (A2 and A3 only, default `true`).
- `enableHM`: `true`/`false`, enables drive-internal homing (default `false`). See [Homing Mode](#homing-mode).
- `homeMethod`: homing method, written to Object 6098h at startup. See [Homing Mode](#homing-mode).
- `homeOffset`: home offset in PUU, written to Object 607Ch at startup. See [Homing Mode](#homing-mode).
- `homeVelocityFast`, `homeVelocitySlow`: homing speeds in 0.1 rpm, written to Object 6099h sub 1 and 2 at
  startup. See [Homing Mode](#homing-mode).
- `homeAccel`: homing acceleration, written to Object 609Ah at startup. See [Homing Mode](#homing-mode).
- `homeTorqueLevel_pct`: A3 and B3 only. Torque level in % for homing on a hard stop (1 to 300), written to
  drive parameter P1.087 at startup. See [Homing Mode](#homing-mode).
- `homeTorqueTime_ms`: A3 and B3 only. Time in ms the torque has to stay above the level (2 to 2000), written
  to drive parameter P1.088 at startup. See [Homing Mode](#homing-mode).
- `eGearRatio`: E-Gear ratio, written to Object 6093h at startup. See [Setting Pulses per Rev with Egear](#setting-pulses-per-rev-with-egear).

The `opmode` values are case insensitive.

## Encoder count and Axis Movement Scale

### Motor Encoder resolution - Different between ASDA-A2 and ASDA-A3/B3 series - 

The standard motors that come with either series of drives differ slightly. A2 drives will have a default encoder resolution of 1,280,000, whereas A3 and B3 series (henceforth X3) motors have a resolution of 16,777,216. Note that X3 drives support both x2 and x3 series motors.

The driver sets the default of the HAL parameter %s.%s.%s.srv-pulses-per-rev (also known as pprev) to match the drive type: 1,280,000 for `DeASDA` and 16,777,216 for `DeASDA3` and `DeASDB3`. It only needs to be set if the motor has a different resolution than the default for its drive series, for example an x2 series motor on an X3 drive:
```
setp lcec.0.A3.srv-pulses-per-rev 1280000
```
If the `eGearRatio` modParam is used, the driver scales this default accordingly, see below.

### Setting Pulses per Revolution with Scale

To set the correct scaling to account for ball screw pitch or gear reduction use hal pin: %s.%s.%s.pos-scale

For example: Using an A3 servo with 24 bit (16,777,216 count) encoder, directly coupled to a 5mm pitch ball screw:
```
lcec.0.A3.srv-pulses-per-rev 16777216
lcec.0.A3.pos-scale 5
```

### External encoder / full-closed loop - A2 and A3

A2 and A3 drives can use a second external encoder. Usually a linear encoder is used. The number of pulses of the external encoder per motor revolution can be set by hal pin %s.%s.%s.extenc-scale

The units are pulses per revolution and depend on:
1. The resolution of the scale (e.g. 5um, 1um, 0.1um)
2. the Linear distance moved by the axis per revolution of the motor

Example:
5mm (=5000um) pitch ball screw. 0.5um linear scale:
5000/0.5 = 10000
```
lcec.0.A3.extenc-scale 10000
```
Another example:
16mm (=16000um) pitch ball screw, 5um linear scale:
16,000/5 = 3200
```
lcec.0.A3.extenc-scale 3200
```

### Setting Pulses per Rev with Egear

ASDA drives use an electronic gear ("E-Gear") to translate between the position unit used on the bus
(PUU, "pulse of user unit") and encoder pulses:

```
encoder pulses = PUU * N / M
```

`N` is the numerator (Object 6093h sub 1, drive parameter P1.044) and `M` the denominator (Object
6093h sub 2, P1.045). All position objects of the drive (target position, actual position, home
offset) are in PUU, so one motor revolution is `encoder resolution * M / N` PUU.

In EtherCAT mode the drive resets the E-Gear ratio to 1:1 on every power cycle (unless P3.012.Z is
set to 1), which is what this driver assumes by default. To use a different ratio, set it with
the `eGearRatio` modParam, written as `numerator/denominator` (`numerator:denominator` also works):

```xml
    <slave idx="1" type="DeASDA3" name="A3">
      <modParam name="opmode" value="CSP"/>
      <modParam name="eGearRatio" value="16777216/100000"/>
    </slave>
```

This example makes an A3 motor with a 24 bit encoder use 100,000 PUU per revolution.

Notes:
- The driver adjusts the default of `srv-pulses-per-rev` to match: default encoder resolution *
  M / N (100,000 in the example above). If your motor does not have the default encoder resolution
  of the drive series, set `srv-pulses-per-rev` yourself to `encoder resolution * M / N`.
- Pick a ratio where `encoder resolution * M / N` is an integer, otherwise the position scaling
  is slightly off.
- The drive limits the ratio to 1 < N/M < 262144 on A3/B3 (N: 1 to 2^29-1, M: 1 to 2^31-1), see
  P1.044/P1.045 in the drive manual.
- The drive only accepts a new ratio while the servo is off. The driver writes it during startup.
- Changing the ratio re-defines the position system of the drive, so the axis needs to be homed
  again.
- Velocities (0.1 rpm) are not affected by the E-Gear ratio.

## Homing Mode

The drive can home itself (CiA 402 Homing mode, Object 6060h = 6), using the home switch, the
limit switches, the encoder Z pulse or a hard stop. Add `enableHM` to enable this:

```xml
    <slave idx="1" type="DeASDA3" name="A3">
      <modParam name="opmode" value="CSP"/>
      <modParam name="enableHM" value="true"/>
      <modParam name="homeMethod" value="1"/>
      <modParam name="homeOffset" value="0"/>
      <modParam name="homeVelocityFast" value="1000"/>
      <modParam name="homeVelocitySlow" value="200"/>
      <modParam name="homeAccel" value="100"/>
    </slave>
```

`enableHM` adds Objects 6060h (Modes of operation) and 6061h (Modes of operation display) to the
PDO mapping, so the driver can switch between homing mode and CSP/CSV while running, and adds
these pins:

```
bit   I/O lcec.0.A3.srv-home               | Start homing. The driver clears it when homing is complete.
bit   OUT lcec.0.A3.srv-homed              | Drive reports "homing is complete" (statusword bit 12 in homing mode)
bit   OUT lcec.0.A3.srv-homing             | Homing is running
bit   OUT lcec.0.A3.srv-homing-error       | Drive reports a homing error (statusword bit 13 in homing mode)
bit   OUT lcec.0.A3.srv-sw-limit-armed     | The software limits of the drive are active, see below
s32   OUT lcec.0.A3.srv-opmode-display     | Active mode of the drive (6061h): 6 = homing, 8 = CSP, 9 = CSV
float OUT lcec.0.A3.srv-pos-fb             | Position feedback for joint.N.motor-pos-fb, see below
float IN  lcec.0.A3.srv-pos-cmd            | CSV only: position command of the joint, see below
s32   IN  lcec.0.A3.srv-home-method        | Homing method (6098h)
u32   IN  lcec.0.A3.srv-home-velocity-fast | Speed during search for the switch (6099h sub 1)
u32   IN  lcec.0.A3.srv-home-velocity-slow | Speed during search for zero / the Z pulse (6099h sub 2)
u32   IN  lcec.0.A3.srv-home-accel         | Homing acceleration (609Ah)
bit   OUT lcec.0.A3.srv-home-group-fault   | The homing group of the drive gave up its run, see "Homing groups"
float OUT lcec.0.A3.srv-home-group-skew    | Largest difference in the movement of the drives of the group
```

The four `srv-home-*` setting pins start out with the values that are set in the drive (after
`homeMethod`, `homeVelocityFast`, `homeVelocitySlow` and `homeAccel` have been applied; without
these modParams the drive keeps the values it has). Changing a pin writes the new value to the drive. Don't change
them while homing is running.

Homing only starts once the drive has all four values of the pins. If the drive does not accept a
value, the driver keeps trying and homing does not start. `srv-home-method` has to be between -128
and 127; other values are not sent to the drive, and homing does not start with them either.

The drive limits the speeds and the acceleration to its range without reporting an error: a
speed of 6000 on a B3 is used as 5000. A modParam with such a value stops the configuration from
loading, with a message that tells which value the drive would use. A pin is not checked this way;
there the drive runs with the limited value.

Units and values, see the description of the objects in the EtherCAT chapter of the drive manual:
- `homeMethod` / `srv-home-method`: 1 to 35 are the CiA 402 methods (15, 16, 31 and 32 are
  reserved), 35 defines the current position as the origin. A3 and B3 also accept -1 to -4 for
  homing on a hard stop; the A2 has no hard stop methods. The drive default is 0, so a method has
  to be set before homing.
- `homeOffset`: PUU.
- `homeVelocityFast` / `srv-home-velocity-fast` and `homeVelocitySlow` / `srv-home-velocity-slow`:
  0.1 rpm by default (range 1 to 20000 and 1 to 5000 on A3/B3, 1 to 2000 and 1 to 500 on A2).
- `homeAccel` / `srv-home-accel`: by default the time in ms to accelerate from 0 to 3000 rpm.

### Homing sequence

1. Turn the servo on as usual (`srv-switch-on`, `srv-enable-volt`, `srv-enable`).
2. Set `srv-home`. The driver requests homing mode, waits until the drive reports it in
   `srv-opmode-display` and then sets the homing start bit (controlword bit 4).
3. The drive moves on its own. `srv-homing` is on. The driver ignores `srv-pos-cmd` / `srv-vel-cmd`
   while the drive is not in CSP/CSV mode.
4. When the drive reports that homing is complete, the driver sets `srv-homed`, clears `srv-home`
   and switches back to CSP/CSV.

`srv-homed` stays on after that, until the next homing run starts or the drive drops off the bus
(it may have been power cycled and lost its position then). When the drive is back on the bus, the
driver writes the values of the homing setting pins to it again.

That only clears `srv-homed`. LinuxCNC keeps its own homed state (`joint.N.homed`, the homed mark in
the GUI), and the driver can't clear it: after a power cycle of the drive the joint still shows as
homed, at a position that the drive no longer has. Home the joint again after the drive has been
without power. To let LinuxCNC drop its homed state by itself, set `VOLATILE_HOME = 1` in the
`[JOINT_n]` section of the INI file: the joint is then unhomed every time the machine is switched
off, which also happens when a drive loses power (through `joint.N.amp-fault-in`).

The driver only clears `srv-home` when homing is complete. If the drive reports a fault during
homing, the run is aborted and `srv-home` stays on; the driver does not start another run until
`srv-home` has been off. On a homing error `srv-homing-error` is set and `srv-home` stays on as
well; clear it to leave homing mode.

LinuxCNC takes a falling edge of `joint.N.index-enable` as "homing is done", so it is up to
LinuxCNC to end a failed run. Connect `srv-fault` to `joint.N.amp-fault-in`: LinuxCNC then aborts
homing on a drive fault and clears `joint.N.index-enable` itself, with the joint not homed.

A homing run that ends before it is complete, by a fault or by switching the machine off, leaves
the joint not homed. `srv-home` stays set until the machine is switched on again, which is when
LinuxCNC takes it back. While the drive is switched off, `srv-pos-fb` is the actual position of the
drive, also with `srv-home` set, so LinuxCNC follows the drive to where it stopped and the machine
can be switched on again without a following error.

Homing changes the actual position of the drive (Object 6064h), so the position feedback jumps
when homing completes. The commanded position has to follow that jump, which is what LinuxCNC does
when it homes on an encoder index. So connect `srv-home` like an index-enable pin and use
`srv-pos-fb` as the position feedback:

```
net x-index-enable joint.0.index-enable <=> lcec.0.A3.srv-home
net x-pos-fb       lcec.0.A3.srv-pos-fb  => joint.0.motor-pos-fb
```

and set up the joint in the INI file to home on index without a switch search (`HOME_SEARCH_VEL = 0`,
a small non-zero `HOME_LATCH_VEL`, `HOME_USE_INDEX = YES`). `HOME_LATCH_VEL` is not used to move
the motor, the drive uses its own homing speeds.

`srv-pos-fb` is the actual position of the drive, in the same units as `srv-pos-cmd`. While
`srv-home` is set it reports `srv-pos-cmd` instead: the drive moves on its own during homing and
LinuxCNC would otherwise stop with a following error. `enc-pos` and `enc-pos-abs` always show the
real position.

#### CSV mode

In CSV mode the position loop is closed in HAL, usually with a `pid` component, and the drive only
gets a velocity. The driver then has no position command to report while the drive is homing, so
`enableHM` adds a `srv-pos-cmd` input in CSV mode as well. Connect the position command of the
joint to it, next to the PID, and connect `srv-home` to the `index-enable` pin of the PID as well:

```
net x-pos-cmd      joint.0.motor-pos-cmd => pid.x.command lcec.0.A3.srv-pos-cmd
net x-pos-fb       lcec.0.A3.srv-pos-fb  => pid.x.feedback joint.0.motor-pos-fb
net x-vel-cmd      pid.x.output          => lcec.0.A3.srv-vel-cmd
net x-index-enable joint.0.index-enable <=> lcec.0.A3.srv-home
net x-index-enable pid.x.index-enable
```

The driver sends a velocity of 0 instead of `srv-vel-cmd` while the drive is homing and until it
is back in CSV mode. In CSV mode `srv-pos-cmd` is not sent to the drive, it is only used for
`srv-pos-fb`.

After homing, the joint position is the position of the drive plus `HOME_OFFSET`.

### Homing groups (gantry)

Two (or more) drives that move one axis together have to home together. Each drive homes on its
own, onto its own switch or hard stop, which is what squares a gantry. But nothing in the drives
keeps the two sides together on the way: if one side does not start, runs at another speed or
stops early, the other side keeps going and twists the gantry.

A homing group makes the driver watch over that. `enableHM` adds three parameters for it:

```
s32   RW lcec.0.A3.srv-home-group          | Homing group of the drive. Negative: grouped with the drives that have the same value. 0 or positive: not in a group (default 0)
float RW lcec.0.A3.srv-home-group-max-skew | How far the drives of the group may get apart while homing, in joint units. 0 = not checked (default 0)
float RW lcec.0.A3.srv-home-group-timeout  | How long a homing run of the group may take [s]. 0 = no limit (default 0)
```

Drives of the same master with the same negative `srv-home-group` form a group. They also have to
be in the same Sync Unit (they are, unless the XML file sets up more than one): only then are they
exchanged in the same cycle. A negative
`HOME_SEQUENCE` has the same meaning for LinuxCNC (joints with the same negative value are
synchronized), so set the parameter from the INI file and there is only one place that says which
joints belong together:

```
[JOINT_1]
HOME_SEQUENCE = -2
[JOINT_2]
HOME_SEQUENCE = -2
```

```
# "J1" and "J2" are the names of the two slaves in the XML file (name="J1", name="J2"), here
# named after the joints that they drive: each drive gets HOME_SEQUENCE of the joint that its
# srv-pos-cmd, srv-pos-fb and srv-home are connected to.  (On a machine they could be the two
# sides of the Y axis.)
setp lcec.0.J1.srv-home-group          [JOINT_1]HOME_SEQUENCE
setp lcec.0.J2.srv-home-group          [JOINT_2]HOME_SEQUENCE
setp lcec.0.J1.srv-home-group-max-skew 2
setp lcec.0.J2.srv-home-group-max-skew 2
setp lcec.0.J1.srv-home-group-timeout  60
setp lcec.0.J2.srv-home-group-timeout  60
```

The order of homing still comes from `HOME_SEQUENCE` alone. A drive whose `setp` line is missing is
not in a group and homes without any of the checks below.

In a group

- the drives get the homing start bit in the same cycle, once all of them are asked to home
  (`srv-home`) and are ready (switched on, in homing mode, homing settings written). None starts
  while another one is not ready, and should one have started without the others all the same, the
  run ends in the next cycle;
- a drive that reports a fault or a homing error, that drops off the bus, or that stops homing
  before it is done (`srv-home` taken back, servo off, a homing setting changed) ends the run for
  all drives of the group within a cycle;
- the driver adds up how far each drive has moved since the start. If the drives get further apart
  than `srv-home-group-max-skew`, the run ends for all of them. `srv-home-group-skew` shows the
  difference. This also catches a side that stands still or runs at another speed. Only the
  movement during homing counts: every drive starts at 0, so a gantry that is already out of square
  when homing starts is not noticed, and the value is no check of the alignment. The drives
  normally reach their switch or stop at different times, by as much as the gantry is out of
  square, so the value has to be larger than that; it is also the most that homing can twist the
  gantry. With 0 the drives are not checked against each other, and the driver says so at the start
  of homing;
- the run ends if it takes longer than `srv-home-group-timeout`, or if a drive has been waiting
  for another one for more than 1 s (for example because `srv-home` was only set for one of them);
- a group with a single drive does not home, as that is most likely a wrong value.

One drive that is asked to home is enough to hold all drives of its group. A drive of the group whose
`srv-home` is not connected would otherwise stay in its normal mode and follow the position command
of LinuxCNC, which moves at `HOME_LATCH_VEL` while LinuxCNC waits, and one side of the gantry would
move while the other one waits for it. So such a drive is put into homing mode as well, without the
start bit: it holds its position. The other drives do not start, and the run ends after that second.

A run that ends this way is reported by every drive of the group: `srv-home-group-fault` and
`srv-fault` are set until the drive is switched off (`srv-switch-on`). With `srv-fault` connected to
`joint.N.amp-fault-in`, as described above, LinuxCNC then aborts homing and switches the machine
off, and whatever is connected to `joint.N.faulted` (an E-stop chain) trips as for a fault of a
drive. The reason is written to the log (`dmesg` or the terminal that LinuxCNC was started from).

The drives of a group have to be set up alike. The driver compares them all the time, not only
when homing starts:

- the type of the drive, `srv-pulses-per-rev` (the E-Gear ratio) and `pos-scale`, apart from its sign;
- `srv-home-velocity-fast`, `srv-home-velocity-slow` and `srv-home-accel`;
- the hard stop torque level and time of the drive (`homeTorqueLevel_pct`, `homeTorqueTime_ms`);
- `srv-home-group-max-skew` and `srv-home-group-timeout`.

While one of them differs the drives do not start homing, and a run that is under way ends as
described above. If it differs for more than a second, the drives of the group set
`srv-home-group-fault` and `srv-fault`, and the log says which setting of which drives it is. With
`srv-fault` set the machine can't be switched on, so a wrong setup shows right after the start of
LinuxCNC. The fault goes away when the settings match.

The homing method and the home offset are not compared: a motor that is mounted the other way
round needs the method for the other direction (and a negative `pos-scale`), and different offsets
are how a gantry is squared. A wrong method shows as skew as soon as the drives move.

### Software limits of the drive

The drive has its own software position limits (Object 607Dh). With drive-internal homing the
driver can set them from the limits of the machine, as a backstop behind LinuxCNC's own limits: the
drive then stops the axis by itself if anything on the controller side (HAL wiring, scaling, a
position loop in CSV mode) sends it out of its travel.

`enableHM` adds four parameters for this, in joint coordinates. Set them from the INI file:

```
setp lcec.0.A3.srv-sw-limit-min    [JOINT_0]MIN_LIMIT
setp lcec.0.A3.srv-sw-limit-max    [JOINT_0]MAX_LIMIT
setp lcec.0.A3.srv-sw-limit-offset [JOINT_0]HOME_OFFSET
setp lcec.0.A3.srv-sw-limit-margin 1
```

- `srv-sw-limit-min` / `srv-sw-limit-max`: the limits of the joint. The feature is off while both
  are equal (the default, 0).
- `srv-sw-limit-offset`: the joint position of the drive's zero, which is `HOME_OFFSET` of the joint.
- `srv-sw-limit-margin`: how far the limits of the drive are outside of the limits of the joint.
  It has to be greater than 0: LinuxCNC should stop at its own limits first, and with the same
  values the drive could stop a normal move to the end of the travel.

The driver converts these to PUU with `pos-scale` and `srv-pulses-per-rev` and writes them to the
drive. `srv-sw-limit-armed` shows that the drive has them.

The limits have to be inside of the 32 bit position range of the drive (-2147483648 to 2147483647
PUU). The position of the drive wraps at the ends of that range, so a limit that is further out
could never stop the axis. With the full resolution of a 24 bit encoder the range is only +/-128
motor revolutions, which is +/-640 mm with 5 mm per revolution. If the limits don't fit, the driver
reports an error, does not arm them and `srv-sw-limit-armed` stays off. Use an
[E-Gear ratio](#setting-pulses-per-rev-with-egear) with less pulses per revolution then: 500000 pulses per revolution give
+/-4294 revolutions.

The limits are only armed while the drive is homed, because the position of the drive has no
relation to the machine before that:
- After startup, and after the drive has dropped off the bus, the limits are off until homing is
  done.
- When homing starts, the driver takes the limits out first, as homing may have to move beyond
  them (i.e. onto a hard stop), and arms them again when homing is complete.

An axis that is not homed is not protected, and neither is one that was homed to the wrong
position.

At a limit the drive stops the axis and shows AL283 (positive) or AL285 (negative). This is a
warning, not a fault: the servo stays on, `srv-warning` is set and `srv-alarm-code` reads 0x0283 or
0x0285. LinuxCNC keeps commanding, so it stops with a following error and switches the machine off.
To recover, switch the machine on and home the axis again; homing takes the limits out, so the axis
can move.

The home position has to be inside the limits, or the drive stops as soon as homing is done.

Homing on a hard stop (methods -1 to -4, A3 and B3) also needs the drive parameters P1.087 and
P1.088. The drive takes the stop as reached when the motor torque has been above the level of
P1.087 (% of rated torque, drive default 1) for the time of P1.088 (ms, drive default 2000). Set
them with `homeTorqueLevel_pct` and `homeTorqueTime_ms`:

```xml
      <modParam name="homeMethod" value="-1"/>
      <modParam name="homeTorqueLevel_pct" value="5"/>
      <modParam name="homeTorqueTime_ms" value="100"/>
```

A level that is too low makes the drive take friction for the stop; start low and raise it until
the axis reliably reaches the stop.

See [examples/deasdb3-homing-csp](../examples/deasdb3-homing-csp) for a complete configuration with two
B3 drives in CSP mode, and [examples/deasdb3-homing-csv](../examples/deasdb3-homing-csv) for the
same machine in CSV mode.

## Exposed Pins Common

The following pins are exposed in both modes (CSV and CSP) and for all drives. The pin names below contain "0.A3" - this will depend on the naming in your xml file.

Encoder values (servo motor and external encoder at CN5)

_Encoder Pins_
```
u32   I/O lcec.0.A3.enc-ext-hi
u32   I/O lcec.0.A3.enc-ext-lo
bit   I/O lcec.0.A3.enc-index-ena
bit   OUT lcec.0.A3.enc-on-home-neg
bit   OUT lcec.0.A3.enc-on-home-pos
float OUT lcec.0.A3.enc-pos
float OUT lcec.0.A3.enc-pos-abs 
float OUT lcec.0.A3.enc-pos-enc
bit   IN  lcec.0.A3.enc-pos-reset
s32   OUT lcec.0.A3.enc-raw
u32   OUT lcec.0.A3.enc-ref-hi
u32   OUT lcec.0.A3.enc-ref-lo
u32   I/O lcec.0.A3.extenc-ext-hi
u32   I/O lcec.0.A3.extenc-ext-lo
bit   I/O lcec.0.A3.extenc-index-ena
bit   OUT lcec.0.A3.extenc-on-home-neg
bit   OUT lcec.0.A3.extenc-on-home-pos
float OUT lcec.0.A3.extenc-pos
float OUT lcec.0.A3.extenc-pos-abs
float OUT lcec.0.A3.extenc-pos-enc
bit   IN  lcec.0.A3.extenc-pos-reset
s32   OUT lcec.0.A3.extenc-raw
u32   OUT lcec.0.A3.extenc-ref-hi
u32   OUT lcec.0.A3.extenc-ref-lo
```
_Slave Status_
```
bit   OUT lcec.0.A3.slave-online
bit   OUT lcec.0.A3.slave-oper
bit   OUT lcec.0.A3.slave-state-init
bit   OUT lcec.0.A3.slave-state-op
bit   OUT lcec.0.A3.slave-state-preop
bit   OUT lcec.0.A3.slave-state-safeop
```
_Drive Status and Control_
```
u32   OUT lcec.0.A3.srv-alarm-code
bit   OUT lcec.0.A3.srv-at-speed
bit   IN  lcec.0.A3.srv-enable 
bit   IN  lcec.0.A3.srv-enable-volt
u32   OUT lcec.0.A3.srv-error-code
bit   OUT lcec.0.A3.srv-fault
bit   IN  lcec.0.A3.srv-fault-reset 
bit   IN  lcec.0.A3.srv-halt
bit   OUT lcec.0.A3.srv-on-disabled
bit   OUT lcec.0.A3.srv-limit-active
bit   OUT lcec.0.A3.srv-oper-enabled
u32   OUT lcec.0.A3.srv-operation-mode
bit   IN  lcec.0.A3.srv-quick-stop
bit   OUT lcec.0.A3.srv-quick-stoped
bit   OUT lcec.0.A3.srv-ready
bit   OUT lcec.0.A3.srv-remote
bit   IN  lcec.0.A3.srv-switch-on
bit   OUT lcec.0.A3.srv-switched-on
float OUT lcec.0.A3.srv-torque-rel
float IN  lcec.0.A3.srv-vel-cmd 
float OUT lcec.0.A3.srv-vel-fb
float OUT lcec.0.A3.srv-vel-fb-rpm
float OUT lcec.0.A3.srv-vel-fb-rpm-abs
float OUT lcec.0.A3.srv-vel-rpm
bit   OUT lcec.0.A3.srv-volt-enabled
bit   OUT lcec.0.A3.srv-warning
bit   OUT lcec.0.A3.srv-zero-speed
```
Notes:
- `srv-error-code` and `srv-alarm-code` tell which alarm the drive has while it reports a fault or
  a warning, and are 0 otherwise. `srv-alarm-code` is the alarm as shown on the display of the
  drive (drive parameter P0-01): 0x0009 is AL009, 0x0180 is AL180. `srv-error-code` is the CiA 402
  error code (Object 603Fh); the alarm list in the EtherCAT chapter of the drive manual has both.
  The codes are read from the drive when the alarm shows up and every 0.5 s after that, so they
  lag `srv-fault` by a few cycles. They are also 0 while the drive is not operational on the bus.
- `srv-zero-speed` is true while the actual speed is below the zero speed detection level of the
  drive (Object 606Fh, drive parameter P1.038, default 10 rpm). The level is read from the drive at
  startup.
- `srv-limit-active` is statusword bit 11 (internal limit active). On A3 and B3 it is also true
  while the drive reports the positive or negative limit (statusword bits 14 and 15). The A2 does
  not support this status bit, so the pin stays false there; use `din-neg-lim` and `din-pos-lim`.
- On the A2, `din-1` to `din-7` only follow the digital inputs if drive parameter P3-18 U is set to
  1 or 2.

_Digital Inputs and Outputs at CN1_
```
bit   OUT lcec.0.A3.din-1
bit   OUT lcec.0.A3.din-2
bit   OUT lcec.0.A3.din-3
bit   OUT lcec.0.A3.din-4
bit   OUT lcec.0.A3.din-5
bit   OUT lcec.0.A3.din-6
bit   OUT lcec.0.A3.din-7
bit   OUT lcec.0.A3.din-home
bit   OUT lcec.0.A3.din-neg-lim
bit   OUT lcec.0.A3.din-pos-lim
bit   IN lcec.0.A3.dout-d01
bit   IN lcec.0.A3.dout-d02
bit   IN lcec.0.A3.dout-d03
bit   IN lcec.0.A3.dout-d04
```


## CSV Mode (Default)

When the CSV mode is chosen, the driver exposes the following additional pin:

```
float IN     lcec.0.A3.srv-vel-cmd| Connect to velocity command from either joint or PID
```

Note: 
- To support easy migration from legacy linuxcnc-ethercat, CSV mode has been made the default setting.
- x.x.x.srv-operation-mode is set to 9 by the driver 


## CSP Mode

When the CSP mode is chosen, the driver exposes the following additional pin:

```
float IN     lcec.0.A3.srv-pos-cmd| Connect to position command from either joint or PID
```

Note: 
- x.x.x.srv-operation-mode is set to 8 by the driver 
- The position of the drive is a 32 bit value in PUU. With the default E-Gear ratio of 1:1 and a
  24 bit encoder that is only +/-128 motor revolutions. Beyond that the position wraps around; the
  driver lets the command wrap the same way and extends the feedback (`enc-pos`, `enc-pos-abs`,
  `srv-pos-fb`) to 64 bit. For long axes, consider a lower resolution with `eGearRatio`.

## How to file a bug

Please file an
[issue](http://github.com/linuxcnc-ethercat/linuxcnc-ethercat/issues)
if you have any problems with this driver, including:

- hardware that should work but doesn't.
- unexpected limitations.
- features that the hardware supports but the driver does not.
