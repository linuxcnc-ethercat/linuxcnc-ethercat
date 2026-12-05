# LinuxCNC Ethercat XML Configuration Reference

LinuxCNC-Ethercat needs an XML configuration file to tell it about the
EtherCAT hardware in the system.  This configuration file provides
naming information and tells it how to map specific LinuxCNC pin names
to specific hardware.

LinuxCNC-Ethercat provides a [long list of drivers](DEVICES.md) for
specific hardware, and also provides a way to talk to *generic*
EtherCAT hardware, with all of the configuration specified in the
`ethercat.xml` configuration file.

In general, compiled-in drivers are easier to work with and can have
extra error checking, but they're harder to create in the first place.
The generic driver maps specific LinuxCNC
[pins](https://linuxcnc.org/docs/html/hal/intro.html) directly to
EtherCAT
[PDOs](https://infosys.beckhoff.com/english.php?content=../content/1033/bk51x0/2519207947.html&id=),
without needing any code.  In many cases this is sufficient to get
arbitrary hardware working.

The basic structure of `ethercat.xml` looks like this:

```xml
<masters>
  <master idx="0" appTimePeriod="1000000" refClockSyncCycles="-1">
    <slave .../>
	...
  </master>
</masters>
```

There is a `<masters>` tag at the top, which contains one or more
`<master>` tags, each of which describe an EtherCAT bus.  Each
`<master>` then has one or more slaves, each of which may have some
additional configuration provided.

LinuxCNC systems with multiple Ethernet interfaces may be configured
with EtherCAT devices on multiple interfaces; in this case there will
be multiple `<master>`s listed.

## Master Configuration

The `<master>` tag has a few attributes, some of which are optional
and some of which are required:

- `idx="<number>"`: (optional, defaults to 0) the index number of the master that this refers
  to.  Systems with a single master (most common) will use `idx="0"`.
  When in doubt, run `ethercat slaves` and look at the addresses
  listed; systems with multiple masters will have sections labeled
  `Master0`, `Master1`, and so forth.
- `name="<name>"`: (optional, defaults to `idx`) the name of the master.
- `appTimePeriod="<time>"`: (optional, defaults to 1,000,000 = 1 ms) how
  frequently EtherCAT masters are updated, in nanoseconds.  This should
  match the period set on the servo thread in the LinuxCNC `.hal` files.
  If this does not match the servo thread period, an error is logged at
  the first servo cycle.  Omitting this attribute uses the 1 ms default
  and the value is replaced at runtime with the actual HAL servo
  period when they differ.
- `refClockSyncCycles="<n>"`: (required) selects the distributed-clock
  sync mode. The sign picks the direction; the magnitude is the
  number of servo cycles between syncs.

  | Value | Mode | Behavior |
  |---|---|---|
  | `0` | none | no DC sync |
  | positive (e.g. `1000`) | **R2M** | every `n` cycles, master pushes its `app_time` into the DC reference slave (master is authoritative) |
  | `-1` | **M2R** | LinuxCNC's servo thread is pulled toward the DC reference clock by a bang-bang PLL (DC is authoritative). `-1` is the only valid negative value; the parser rejects anything else negative. |

  Most systems with at least one DC-sync'd slave (servo / stepper)
  want **M2R**: set `refClockSyncCycles="-1"`. See
  [Distributed Clocks](distributed-clocks.md) for which mode to pick
  and how to tune the PLL.

- `syncToRefClock="true|false"`: **deprecated**, will be removed in
  v1.50.0. Alternate spelling of the sign of `refClockSyncCycles`:
  `"true"` means negative cycles (M2R), `"false"` means positive
  cycles (R2M). Use the sign-based form instead. If you specify both
  they must agree, otherwise the parser errors out. (See
  [#471](https://github.com/linuxcnc-ethercat/linuxcnc-ethercat/issues/471)
  for the deprecation discussion.)

Generally, for "normal" systems with DC-sync'd drives, this will look like

```xml
  <master idx="0" appTimePeriod="1000000" refClockSyncCycles="-1">
```

## Slave Configuration

The `<slave>` tag has a number of attributes, some of which are only
usable with generic devices, and others which are usable with any
device:

- `type="<type>"`: (required).  The device type.  This should either
  be `generic` or one of the device types from the [device
  list](DEVICES.md), such at `EL1008` or `EP2338`.
- `idx="<index>"`: (required): The index number of the slave.  This
  should match the output from `ethercat slaves`.  This is how
  LinuxCNC-Ethercat matches configs to specific, physical devices.
- `name="<name>"`: (optional but strongly recommended, defaults to the
  value of `idx`): The name of the device.  This is used in naming HAL
  pins in LinuxCNC.
- `syncUnit="<name>"`: (optional, defaults to `default`): Places the slave
  in a named process-data Sync Unit. Each Sync Unit owns a separate EtherCAT
  domain. Slaves with the same Sync Unit name must use the same cycle.
- `syncUnitCycle="<time|*N>"`: (optional, defaults to the master cycle):
  Process-data exchange period for this Sync Unit. It must be a positive
  integer multiple of the master's `appTimePeriod`; for example, `*2` means
  every second master cycle.
- `syncUnitPhase="<n>"`: (optional, defaults to `0`): The master cycle within
  the Sync Unit cycle on which the unit is exchanged, from `0` to
  `syncUnitCycle / appTimePeriod - 1`. Cycles are counted on the DC grid, so
  phase `0` is the master cycle a SYNC0 of the unit's period is aligned to.
  Slaves with the same Sync Unit name must use the same phase. See
  [Distributed Clocks](distributed-clocks.md#process-data-sync-units).
-  `vid="<vid>"`: (required for generic, usable but not recommended for others): the Vendor ID for the
   device.  You can determine this via `ethercat slaves -v`.
- `pid="<pid>"`: (required for generic, usable but not recommended for others): the product ID for the
  device.  You can also get this from `ethercat slaves -v`.
- `configPdos="true|false"`: (generic-only, optional): allow
  LinuxCNC-Ethercat to configure PDOs for the generic device.
  
Non-generic devices cannot use the generic-only options, but they have
an additional configuration mechanism available to them.  You can add
additional `<modParam name="<name>" value="<value>"/>` tags.  The
exact meaning of these is driver-defined.

It is possible to specify `vid` and `pid` for non-generic devices.
This overrides the built-in VID and PID that each `type` provides;
it's really only useful with the `basic-cia402` driver.
  
Generic devices generally have `configPdos="true"`, and then define a
set of `<syncManager>`, `<pdo>`, `<pdoEntry>`, and possibly
`<complexEntry>` tags that describe the PDOs used on the device.

Here is a simple example, for a Beckhoff EL1008 digital input device.
Note that there is a compiled driver for the `EL1008`, but it's possible to use
`generic` to talk to the hardware instead:

```xml
    <slave idx="2" type="generic" vid="00000002" pid="03fa3052" name="D2" configPdos="true">
      <syncManager idx="0" dir="in">
	<pdo idx="1a00">
	  <pdoEntry idx="6000" subIdx="01" bitLen="1" halPin="din-0" halType="bit"/>
	</pdo>
	<pdo idx="1a01">
	  <pdoEntry idx="6010" subIdx="01" bitLen="1" halPin="din-1" halType="bit"/>
	</pdo>
	<pdo idx="1a02">
	  <pdoEntry idx="6020" subIdx="01" bitLen="1" halPin="din-2" halType="bit"/>
	</pdo>
	<pdo idx="1a03">
	  <pdoEntry idx="6030" subIdx="01" bitLen="1" halPin="din-3" halType="bit"/>
	</pdo>
	<pdo idx="1a04">
	  <pdoEntry idx="6040" subIdx="01" bitLen="1" halPin="din-4" halType="bit"/>
	</pdo>
	<pdo idx="1a05">
	  <pdoEntry idx="6050" subIdx="01" bitLen="1" halPin="din-5" halType="bit"/>
	</pdo>
	<pdo idx="1a06">
	  <pdoEntry idx="6060" subIdx="01" bitLen="1" halPin="din-6" halType="bit"/>
	</pdo>
	<pdo idx="1a07">
	  <pdoEntry idx="6070" subIdx="01" bitLen="1" halPin="din-7" halType="bit"/>
	</pdo>
      </syncManager>
    </slave>
```

Compare with the PDOs listed in the [LinuxCNC-Ethercat device PDO
explorer](https://linuxcnc-ethercat.github.io/esi-data/devices/EL1008),
and you'll see that there's a nearly direct mapping from the PDO
documentation to the XML file.

In order to get this correct for any given device, you'll need to
refer to the manufacturer's documentation, and some trial and error
may be required.

### `<subModule>`

Some EtherCAT devices are *modular*: a single slave (typically a bus
coupler) hosts a number of pluggable modules on a backplane, and each
module is configured independently.  The Leadshine `R2EC`/`R3EC`
digital-I/O couplers are an example — one coupler is a single slave
that can carry up to 32 (R2EC) or 64 (R3EC) input, output, analog, or
encoder modules.

For these devices you describe each populated slot with a
`<subModule>` tag inside the `<slave>`:

- `id="<slot>"`: (required): the backplane slot the module is plugged
  into, starting at `0`.  Accepts decimal or `0x`-prefixed hex.  Used
  when naming the module's HAL pins.
- `ident="<ident>"`: (required): the module's type identifier, as
  reported by the coupler and listed in the manufacturer's ESI/module
  documentation.  Accepts decimal or `0x`-prefixed hex.  The driver
  validates this against the modules it knows about, so an unknown
  `ident` (or a `<subModule>` under a slave type that isn't modular)
  is rejected at parse time.
- `name="<name>"`: (optional, defaults to the value of `id`): the name
  used when naming this module's HAL pins.

Each `<subModule>` may contain its own `<modParam name="..."
value="..."/>` tags.  These work exactly like the slave-level
`<modParam>` tags described above, except that the allowed names and
values are defined by the *module type* (the `ident`) rather than by
the coupler.  Slave-level `<modParam>` tags only work if the coupler
type defines its own modparams (the `R2EC`/`R3EC` define none, so a
slave-level `<modParam>` there is rejected at parse time).

Here is an example for a Leadshine `R2EC` coupler carrying a 16-channel
digital-input module in slot 0 and a 16-channel digital-output module
in slot 1:

```xml
    <slave idx="0" type="R2EC" name="io">
      <subModule id="0" ident="0x61100025" name="in0">
        <modParam name="inputFilter0" value="20"/>
      </subModule>
      <subModule id="1" ident="0x61100205" name="out0">
        <modParam name="safeState" value="0"/>
      </subModule>
    </slave>
```

Refer to the specific driver's documentation (for example
[leadshine_ec.md](leadshine_ec.md) for the R2EC/R3EC, or
[mdp_coupler.md](mdp_coupler.md) for the UC20/GL20) for the list of
supported module `ident`s and the `<modParam>`s available for each.

### `<syncManagers>`

The `<syncManager>` tag sets up an EtherCAT sync manager.  (link
needed)

The following attributes are available:

- `idx="<idx>"`: the sync manager index, from the manufactuer's
  documentation.
- `dir="in|out"`: the direction for syncing.  Must be either `in` or
  `out`.  You will need multiple sync managers if your device handles
  both input and output.

### `<pdo>`

The `<pdo>` tag has a single attribute:

- `idx="<idx>"`.  This needs to match the manufacturer's
  documentation.  Beckhoff devices generally have values in the `1xxx`
  range.

### `<pdoEntry>`

The `<pdoEntry>` tag sets up a specific PDO entry and maps it to a
LinuxCNC pin.

Attributes:

- `idx="<index>"` the PDO index; usually between `0x6000` and `0x7fff`.
  See the manufacturer documentation or our [PDO
  explorer](http://linuxcnc-ethercat.github.io/esi-data/devices).
  This is implicitly assumed to be a hexidecimal number.
- `subIdx="<subIndex>"`: the PDO subindex, usually a small number
  between 2 and 0xff.  It is assumed to be a hexidecimal number.
- `bitLen="<bit length>"`: The number of bits in the PDO.  Must match
  the manufacturer's documentation.
- `halType="<type>"`: the numeric type used for this PDO's pin in
  LinuxCNC.  Options are:
  - `bit`: a single bit.
  - `s32`: a signed 32-bit integer.
  - `u32`: an unsigned 32-bit integer.
  - `float`: the value is treated as a floating point number in
    LinuxCNC, but is communicated as a signed 32-bit integer with the
    hardware.
  - `float-unsigned`: the value is treated as a floating point number
    in LinuxCNC, but is communicated as an unsigned 32-bit integer
    with the hardware.
  - `complex`: the type is composed of multiple sub-fields defined
    with a `<complexEntry>` tag.  *Not* a complex number.
  - `float-ieee`: the value is a 32-bit floating point number.
  - `float-double-ieee`: the value is a 64-bit floating point number.
- `scale="<scale>"`: tells LinuxCNC to multiple the read value by
  `<scale>` when reading and divide by `<scale>` when setting the
  value in hardware.
- `offset="<offset>"`: tells LinuxCNC to add `<offset>` when reading
  (and subtract when writing).
- `halPin`: the name of the HAL pin in LinuxCNC.  Has `lcec.<master
  name>.<slave name>.` prepended.  Do not specify for
  `halType="complex"`.

### `<complexEntry>`

In some cases, multiple logical values are packed into a single PDO.
The `<complexEntry>` tag provides a way to extract these into
individual pins.

Attributes:

- `bitLen="<len>"`: number of bits in the field.
- `halType="<type>"`: the HAL pin type, same as above.
- `scale="<scale>"`: same as above.
- `offset="<offset>"`: same as above.
- `halPin="<name>"`: same as above.

### `<sdoConfig>`

`<sdoConfig>` writes a Service Data Object (SDO) while configuring a slave.
This is frequently used for device-specific parameters, such as homing speeds
or current limits. The `idx` and `subIdx` attributes are hexadecimal object
indexes from the hardware documentation.

The object value can be written as raw bytes with `<sdoDataRaw>`:

```xml
<sdoConfig idx="6099" subIdx="01">
  <sdoDataRaw data="80 38 01 00"/>
</sdoConfig>
```

Alternatively, `<sdoData>` accepts a typed, human-readable value:

```xml
<sdoConfig idx="6099" subIdx="01">
  <sdoData type="u32" value="80000"/>
</sdoConfig>
```

Both examples write the same four bytes. `<sdoData>` converts numeric values
to the little-endian representation required by CANopen over EtherCAT.

The available types are `bool`, `u8`, `u16`, `u32`, `u64`, `s8`, `s16`,
`s32`, and `s64`. The type must match the size and signedness expected by the
drive object. Unsigned and signed integer values may be decimal, hexadecimal
with a `0x` prefix, or binary with a `0b` prefix. Signed types accept a
leading minus sign. Values outside the selected type's range are rejected.

A `bool` occupies one byte and accepts `true`, `false`, `1`, or `0`. For
bitfields, use an unsigned integer of the required size and a binary value:

```xml
<sdoData type="u16" value="0b0000000000000101"/>
```

An SDO write supplies the complete object value; it does not modify only the
selected bits.

`<sdoDataRaw>` remains available for TwinCAT exports, complete-access writes,
strings, and other data that is not a single numeric value.

## Other tags, not yet documented.

In addition to the above tags, there are a handful of others available
that will be useful in specific situations:

- `<dcConf>`: controls Distributed Clocks on EtherCAT.
- `<watchdog>`: controls EtherCAT watchdog timers, used to detect
  hangs and stop operation.
- `<idnConfig>`: sets the IDN config for a device.
- `<idnDataRaw>`: additional IDN configuration?
- `<initCmds>`: passes in a filename with additional init commands,
  see [`examples/initcmds/`](../examples/initcmds/).
