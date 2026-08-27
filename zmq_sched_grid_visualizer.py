#!/usr/bin/env python3
"""
ZMQ visualizer for the OCUDU scheduler result (blocked CRBs + allocations).

This server connects to the scheduler-result ZMQ publisher of OCUDU via a ZMQ
PULL socket (enable it with the OCUDU_SCHED_VISUALIZER_ZMQ environment variable
when launching the gNB, e.g. OCUDU_SCHED_VISUALIZER_ZMQ=tcp://*:5557). For every
scheduled slot it renders a live time-frequency grid showing:

  * the blocked CRBs (shaded/hatched across all symbols),
  * the scheduled allocations (PDSCH, PUSCH, PUCCH, SSB, SIB, RAR, Paging)
    colored per channel.

It also keeps running counters of allocations that overlap the blocked region;
they must stay at zero if the blocked-CRB policy is respected.

Message format (all integers are packed as uint32 in the bit pattern of a float,
matching the convention of zmq_ul_symbol_server.py):
  [frame, slot, pci, nof_crbs,
   nof_blocked_intervals, (blocked_start, blocked_stop) x N,
   nof_pdcch_dl, nof_pdcch_ul, nof_prach, nof_srs,
   nof_allocs,
   (type, rnti, crb_start, crb_len, sym_start, sym_len) x M]

Allocation types: 0=PDSCH, 1=PUSCH, 2=PUCCH, 3=SSB, 4=SIB, 5=RAR, 6=PAGING.
"""

import argparse
import os
import struct
import sys
import time

import numpy as np
import zmq

try:
    import matplotlib

    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap, BoundaryNorm
except ImportError:
    plt = None

NOF_SYMBOLS_PER_SLOT = 14

# Allocation type -> (name, color index into the colormap).
CHANNELS = {
    0: ("PDSCH", 1),
    1: ("PUSCH", 2),
    2: ("PUCCH", 3),
    3: ("SSB", 4),
    4: ("SIB", 5),
    5: ("RAR", 6),
    6: ("PAGING", 7),
}
# First index (0) is unused (empty), last index (8) is the blocked marker.
CMAP_COLORS = [
    "#ffffff",  # 0: empty
    "#1f77b4",  # 1: PDSCH
    "#2ca02c",  # 2: PUSCH
    "#ff7f0e",  # 3: PUCCH
    "#ffd700",  # 4: SSB
    "#17becf",  # 5: SIB
    "#9467bd",  # 6: RAR
    "#e377c2",  # 7: PAGING
    "#555555",  # 8: blocked
]


def unpack_uint32_from_float(f: float) -> int:
    """Unpack a uint32 that was stored in a float's bit pattern."""
    return struct.unpack("I", struct.pack("f", f))[0]


class SchedGridVisualizer:
    """Renders the per-slot scheduler grid and accumulates blocked-overlap statistics."""

    def __init__(self, save_dir=None, live=True, print_every=20, max_slots_png=0):
        self.save_dir = save_dir
        self.live = live and plt is not None
        self.print_every = print_every
        self.slot_count = 0

        # Verification counters: allocations overlapping the blocked region.
        self.overlapping = {"PDSCH": 0, "PUSCH": 0, "PUCCH": 0, "SSB": 0, "SIB": 0, "RAR": 0, "PAGING": 0}
        self.total_allocations = 0

        if self.live:
            self.fig, self.ax = plt.subplots(figsize=(10, 6))
            plt.ion()

        if save_dir is not None:
            os.makedirs(save_dir, exist_ok=True)

    def overlaps_blocked(self, crb_start, crb_len, blocked):
        stop = crb_start + crb_len
        for (bs, be) in blocked:
            if crb_start < be and bs < stop:
                return True
        return False

    def render_slot(self, frame, slot, pci, nof_crbs, blocked, pdcch_dl, pdcch_ul, nof_prach, nof_srs, allocs):
        """Build and render the grid for one slot."""
        self.slot_count += 1

        # Grid of channel color indices: symbol x CRB.
        grid = np.zeros((NOF_SYMBOLS_PER_SLOT, nof_crbs), dtype=np.int8)

        blocked_intervals = []
        for i in range(0, len(blocked) - 1, 2):
            bs, be = blocked[i], blocked[i + 1]
            blocked_intervals.append((bs, be))
            for sym in range(NOF_SYMBOLS_PER_SLOT):
                grid[sym, bs:min(be, nof_crbs)] = 8  # blocked marker

        for alloc in allocs:
            atype, rnti, crb_start, crb_len, sym_start, sym_len = alloc
            name = CHANNELS.get(atype, (f"TYPE{atype}", 0))[0]
            self.total_allocations += 1
            if self.overlaps_blocked(crb_start, crb_len, blocked_intervals):
                self.overlapping[name] += 1

            color = CHANNELS.get(atype, (None, 0))[1]
            if color:
                sym_stop = min(sym_start + sym_len, NOF_SYMBOLS_PER_SLOT)
                crb_stop = min(crb_start + crb_len, nof_crbs)
                grid[sym_start:sym_stop, crb_start:crb_stop] = color

        if self.print_every and self.slot_count % self.print_every == 0:
            total_bad = sum(self.overlapping.values())
            print(
                f"[SchedVisualizer] slot {self.slot_count}: "
                f"allocations={self.total_allocations}, "
                f"overlapping_blocked={self.overlapping} (total={total_bad})",
                flush=True,
            )

        title = (
            f"frame={frame} slot={slot} pci={pci} | "
            f"PDCCH DL={pdcch_dl} UL={pdcch_ul}, PRACH={nof_prach}, SRS={nof_srs} | "
            f"blocked_intervals={len(blocked_intervals)}"
        )
        if self.live:
            self._draw_live(grid, blocked_intervals, nof_crbs, title)
        if self.save_dir:
            self._save_png(grid, blocked_intervals, nof_crbs, title, frame, slot)

    def _draw_live(self, grid, blocked, nof_crbs, title):
        cmap = ListedColormap(CMAP_COLORS)
        norm = BoundaryNorm(np.arange(-0.5, len(CMAP_COLORS)), cmap.N)
        self.ax.clear()
        self.ax.imshow(grid, aspect="auto", cmap=cmap, norm=norm, origin="lower", interpolation="nearest")
        self.ax.set_yticks(range(NOF_SYMBOLS_PER_SLOT))
        self.ax.set_xticks(range(0, nof_crbs, max(1, nof_crbs // 20)))
        self.ax.set_xlabel("CRB")
        self.ax.set_ylabel("OFDM symbol")
        self.ax.set_title(title, fontsize=9)
        handles = [plt.Rectangle((0, 0), 1, 1, color=CMAP_COLORS[idx]) for (_, idx) in CHANNELS.items()]
        labels = [name for (name, _) in CHANNELS.items()]
        handles.append(plt.Rectangle((0, 0), 1, 1, color=CMAP_COLORS[8]))
        labels.append("blocked")
        self.ax.legend(handles, labels, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8)
        self.fig.tight_layout()
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        plt.pause(0.001)

    def _save_png(self, grid, blocked, nof_crbs, title, frame, slot):
        cmap = ListedColormap(CMAP_COLORS)
        norm = BoundaryNorm(np.arange(-0.5, len(CMAP_COLORS)), cmap.N)
        fig, ax = plt.subplots(figsize=(10, 6))
        ax.imshow(grid, aspect="auto", cmap=cmap, norm=norm, origin="lower", interpolation="nearest")
        ax.set_yticks(range(NOF_SYMBOLS_PER_SLOT))
        ax.set_xticks(range(0, nof_crbs, max(1, nof_crbs // 20)))
        ax.set_xlabel("CRB")
        ax.set_ylabel("OFDM symbol")
        ax.set_title(title, fontsize=9)
        fig.savefig(os.path.join(self.save_dir, f"slot_{frame}_{slot}.png"), dpi=120, bbox_inches="tight")
        plt.close(fig)

    def finish(self):
        if self.print_every:
            print(
                f"[SchedVisualizer] Done. total_allocations={self.total_allocations}, "
                f"overlapping_blocked={self.overlapping}",
                flush=True,
            )


def main():
    parser = argparse.ArgumentParser(
        description="ZMQ visualizer for OCUDU scheduler results (blocked CRBs + allocations)"
    )
    parser.add_argument(
        "--address",
        type=str,
        default="tcp://localhost:5557",
        help="ZMQ address to connect to (default: tcp://localhost:5557)",
    )
    parser.add_argument("--save-dir", type=str, default=None, help="If set, dump a PNG of every slot to this directory")
    parser.add_argument(
        "--no-live", action="store_true", help="Disable the live matplotlib window (still saves PNGs if --save-dir set)"
    )
    parser.add_argument(
        "--print-every", type=int, default=20, help="Print verification counters every N slots (0 disables)"
    )
    args = parser.parse_args()

    if plt is None and args.save_dir is None:
        print("matplotlib is not available and no --save-dir was given; nothing can be rendered.", file=sys.stderr)
        return 1

    visualizer = SchedGridVisualizer(
        save_dir=args.save_dir,
        live=not args.no_live,
        print_every=args.print_every,
    )

    context = zmq.Context()
    socket = context.socket(zmq.PULL)
    if "*" in args.address:
        socket.bind(args.address)
        print(f"[SchedVisualizer] Bound (PULL) on {args.address}")
    else:
        socket.connect(args.address)
        print(f"[SchedVisualizer] Connected (PULL) to {args.address}")
    print("[SchedVisualizer] Waiting for scheduler data from OCUDU...")
    print("-" * 80)

    msg_count = 0
    try:
        while True:
            raw = socket.recv()
            floats = np.frombuffer(raw, dtype=np.float32)
            if floats.size < 5:
                print(f"[SchedVisualizer] Message too short ({floats.size} floats)", file=sys.stderr)
                continue

            pos = 0
            frame = unpack_uint32_from_float(floats[pos]); pos += 1
            slot = unpack_uint32_from_float(floats[pos]); pos += 1
            pci = unpack_uint32_from_float(floats[pos]); pos += 1
            nof_crbs = unpack_uint32_from_float(floats[pos]); pos += 1

            nof_blocked = unpack_uint32_from_float(floats[pos]); pos += 1
            blocked = [unpack_uint32_from_float(floats[pos + i]) for i in range(2 * nof_blocked)]
            pos += 2 * nof_blocked

            pdcch_dl = unpack_uint32_from_float(floats[pos]); pos += 1
            pdcch_ul = unpack_uint32_from_float(floats[pos]); pos += 1
            nof_prach = unpack_uint32_from_float(floats[pos]); pos += 1
            nof_srs = unpack_uint32_from_float(floats[pos]); pos += 1

            nof_allocs = unpack_uint32_from_float(floats[pos]); pos += 1
            allocs = []
            for _ in range(nof_allocs):
                atype = unpack_uint32_from_float(floats[pos]); pos += 1
                rnti = unpack_uint32_from_float(floats[pos]); pos += 1
                crb_start = unpack_uint32_from_float(floats[pos]); pos += 1
                crb_len = unpack_uint32_from_float(floats[pos]); pos += 1
                sym_start = unpack_uint32_from_float(floats[pos]); pos += 1
                sym_len = unpack_uint32_from_float(floats[pos]); pos += 1
                allocs.append((atype, rnti, crb_start, crb_len, sym_start, sym_len))

            msg_count += 1
            visualizer.render_slot(
                frame, slot, pci, nof_crbs, blocked, pdcch_dl, pdcch_ul, nof_prach, nof_srs, allocs
            )
    except KeyboardInterrupt:
        print("\n[SchedVisualizer] Shutting down...")
    finally:
        visualizer.finish()
        print(f"[SchedVisualizer] Received {msg_count} slot messages")
        socket.close()
        context.term()


if __name__ == "__main__":
    sys.exit(main())
