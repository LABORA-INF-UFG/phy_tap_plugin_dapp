OCUDU - PHY TAP Plugin Example
==============================

This project provides a C++ plugin example designed to be used with the PHY TAP Plugin Interface exposed by OUCDU.
The PHY TAP Plugin interface exposes the upper physical layer uplink symbols to an external processor.

## Overview

The PHY TAP defines a decorator for the physical layer receive symbol handler. This is the point in the uplink
processing chain in which the symbols are passed to the upper physical layer for processing. This decorator calls 
an external uplink processor object that can be used to insert custom processing algorithms.

## How to add your own processing algorithms

A toy example external uplink processor implementation is provided in this plugin example project. This dummy 
processor scales the received symbols by a constant, and serves as an implementation example. 
To quickly test the plugin, the `process` method of this dummy processor can be extended to implement custom processing
logic.

The external UL processor is instantiated following the factory design pattern, allowing multiple implementations to be
added.
All external UL processors must implement the interface defined in `/include/external_ul_processor.h`. You can add your
own implementation of the external UL processor
in `/lib/external_processors/`. In order to instantiate it, a factory must be defined in
`/lib/external_processors/external_processor_factories.cpp`. This factory must implement the interface defined in
`/include/external_ul_processor_factory.h`. A factory creation function must also be declared in this file, and defined
in `/lib/external_processor_factories.cpp`.

To instantiate your own implementation instead of the dummy processor, replace the call to the factory creation function
in the `upper_phy_rx_symbol_handler_tap_factory_impl` constructor:

```cpp
// [EXTERNAL CODE INSERTION START] Use your own external UL processor factory creation function here.

// Create the external UL processor factory.
processor_factory = create_external_ul_procesor_dummy_factory(nof_rb_, nof_ports_, processor_arguments_);

// [EXTERNAL CODE INSERTION END]
```

All the sections of the code that may be modifed to extend the plugin as described are wrapped in comments:

```cpp
// [EXTERNAL CODE INSERTION START]
// [EXTERNAL CODE INSERTION END]
```

Modifications in other parts of the code need to be adequately assessed, as they might disrupt the operation 
of the OCUDU stack.

## Configuration of the external UL processor

Currently, two main features can be configured using the `phy_tap_arguments` parameter:

- Enable processing of quiet (i.e., unallocated) UL symbols, by setting `enable_quiet_processing=true`. By default, this is disabled.
- Set a specific log level using `log_level=$LEVEL$`. Supported log levels (`$LEVEL$` values) are (from lowest to highest detail): `none`, `error`, `warning`, `info`, and `debug`.

The following example shows an excerpt from a gNB configuration file (yml) that enables quiet UL symbol processing and sets the log level to `warning`:

```
expert_phy:
  enable_phy_tap: true
  phy_tap_arguments: enable_quiet_processing=true,log_level=warning
```

Alternatively, those same configuration parameters can be passed through the console when starting the gNB binary by adding `expert_phy --enable_phy_tap=true --enable_quiet_processing=true,log_level=warning`

## Dynamic blocked CRBs from the dApp (incumbent detection closed loop)

The PHY tap can also act as the receiving end of the blocked-CRB control loop: when an incumbent is detected in the
spectrum, the dApp (`zmq_ul_symbol_server.py`) PUSHes a simple indication message (no encoding/decoding) that updates
the scheduler's blocked CRBs on the gNB.

- On the gNB, enable the indication subscriber thread by adding `blocked_crbs_indication=$BIND$` to `phy_tap_arguments`
  (the ZMQ PULL bind address the dApp connects to, e.g. `tcp://*:5560`):

  ```
  expert_phy:
    enable_phy_tap: true
    phy_tap_arguments: tap_ul_symbol=tcp://*:5556,blocked_crbs_indication=tcp://*:5560,log_level=info
  ```

- On the dApp side, run the incumbent detector pointing its indication PUSH socket at the gNB address:

  ```bash
  python3 zmq_ul_symbol_server.py --address tcp://localhost:5556 --indication-address tcp://localhost:5560
  ```

The indication message is a plain-text, comma-separated line: `frame,slot[,prb0,prb1,...]`. An empty PRB list clears
the previously blocked CRBs. The dApp analyses every received capture and emits an indication on every one, so a sudden
incumbent is reflected within one capture period (~1 frame). The last non-empty list is held for `--hold-ms` after the
last detection, so a marginal threshold does not alternate between blocking and clearing. The received PRBs are
interpreted as CRB indices and take precedence over the static `OCUDU_BLOCKED_CRBS_MOCK`/yml mock configuration. A
dedicated subscriber thread updates a mutex-protected shared provider; the scheduler only reads it briefly at each slot
boundary, so the loop never disrupts the scheduling path. The scheduler discards CRBs outside the carrier, logs a
warning, and prints both the received and the effective blocked set.

Useful dApp options (`python3 zmq_ul_symbol_server.py --help`):
`--noise-floor-threshold` (dB, default 53) flags subcarriers above this level; `--average-window` (default 3) sets the
rolling-average size; `--subcarrier-offset` (default 0) shifts the subcarrier→PRB mapping; `--prb-guard` (default 0)
blocks `N` guard PRBs on each side of every detected PRB; `--hold-ms` (default 200) keeps the last blocked set after
the last detection; `--nof-crbs` (default 0, no check) discards detected PRBs outside `[0, nof_crbs)`, e.g. `52` for
10 MHz at 15 kHz.

## Scheduler-result visualizer (blocked CRBs + allocations)

In addition to the PHY tap, OCUDU can publish the per-slot scheduling decisions (and the blocked CRBs) over ZeroMQ.
This is a visualization/testing aid for the blocked-CRB feature. It lets you visually confirm that the blocked CRBs are
propagated to the UEs and do not disrupt the operation of the UEs: the blocked region is shaded in the grid and no
PDSCH/PUSCH/PUCCH allocation is placed on it.

### Enable the publisher in the gNB

The publisher is compiled in when ZeroMQ is available. Enable it at runtime with the `OCUDU_SCHED_VISUALIZER_ZMQ`
environment variable, which holds the ZMQ bind address:

```bash
OCUDU_SCHED_VISUALIZER_ZMQ=tcp://*:5557 ./gnb -c gnb.yml
```

### Configure the blocked-CRB mock

Blocked CRBs can be configured (this is a testing mock, meant to be replaced by an external policy source):

- Through the cell configuration (gnb yml), under `cell_cfg.scheduler`:

```yaml
cell_cfg:
  scheduler:
    blocked_crbs: ["0-15", "40-45"]
```

  Each entry is a `start-stop` CRB range. A CRB in any of these ranges is treated as occupied on all symbols, so no
  allocation (data, control or fallback) is scheduled on it.

- Or with the `OCUDU_BLOCKED_CRBS_MOCK` environment variable, which takes precedence over the yml configuration and
  accepts a comma-separated list of ranges (e.g. `OCUDU_BLOCKED_CRBS_MOCK="0-15,40-45"`). The legacy value `1` blocks
  the middle third of the carrier.

### Run the visualizer

```bash
python3 zmq_sched_grid_visualizer.py --address tcp://localhost:5557
```

It connects with a ZMQ PULL socket and renders a live per-slot grid (OFDM symbol x CRB) with the blocked CRBs shaded
and the allocations colored per channel (PDSCH, PUSCH, PUCCH, SSB, SIB, RAR, Paging). It also keeps running counters of
allocations that overlap the blocked region; they must stay at zero if the blocked-CRB policy is respected.

Useful options:

- `--save-dir DIR` to dump a PNG of every slot to `DIR` (works headless without a display).
- `--no-live` to disable the interactive window.
- `--print-every N` to control how often the verification counters are printed (`0` disables).

The `zmq_ul_symbol_server.py` script (UL symbol tap) can be run alongside the visualizer to cross-check the received
UL spectrum: the blocked CRBs appear as a low-energy region where the UE does not transmit.
