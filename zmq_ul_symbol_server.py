#!/usr/bin/env python3
"""
ZMQ server for receiving UL symbol tap data, detecting incumbent signals and reporting
the blocked PRBs to the gNB over a plain-text ZeroMQ indication.

This server connects to the srsRAN/ocudu PHY tap plugin via a ZMQ PULL socket, processes the
received I/Q samples from the UL resource grid and detects the presence of an incumbent
(external interferer) in the spectrum.

The detection logic mirrors SignalProcessor from /home/yuregsf/dev/dapp-wasm/main.cpp. Every
received capture is analysed and a simple plain-text indication is pushed to the gNB, closing
the loop:

    phy_tap (UL I/Q, PUSH) --> this dApp (detection) --> indication (PUSH, text) -->
    gNB blocked_crbs_subscriber thread --> scheduler blocked_crbs

The C++ side (tap_ul_symbol_zmq) sends messages in the following format (unchanged):
  [frame (uint32 as float), slot (uint32 as float), symbol (uint32 as float),
   I0, Q0, I1, Q1, ...]

The indication message emitted to the gNB is a comma-separated text line:
  frame,slot            -> clear the blocked CRBs (no incumbent detected)
  frame,slot,prb0,prb1  -> block the given PRBs (interpreted as CRB indices)
Example: "79,8,13,36,45"

The last non-empty PRB list is held for --hold-ms (default 200 ms) after the
last detection. This prevents a marginal threshold from alternating between
blocking and clearing on consecutive captures. Use --nof-crbs to discard
indices outside the cell (e.g. 52 for 10 MHz at 15 kHz).
"""

import argparse
import collections
import struct
import sys
import time
import zmq
import numpy as np


def unpack_uint32_from_float(f: float) -> int:
    """Unpack a uint32 that was stored in a float's bit pattern (PHY tap metadata)."""
    return struct.unpack("I", struct.pack("f", f))[0]


class SignalProcessor:
    """Incumbent detection, mirrors SignalProcessor in main.cpp."""

    def __init__(self, fft_size=1536, average_window=3, num_car_prb=12,
                 noise_floor_threshold=53.0, subcarrier_offset=0, prb_guard=0,
                 hold_ms=200, nof_crbs=0):
        self.FFT_SIZE = fft_size
        self.Average_window = average_window
        self.Num_car_prb = num_car_prb
        self.noise_floor_threshold = noise_floor_threshold
        self.Subcarrier_offset = subcarrier_offset
        self.Prb_guard = prb_guard
        self.Hold_ms = hold_ms
        self.Nof_crbs = nof_crbs

        # Rolling window of the last `average_window` captures (|I/Q| per subcarrier).
        self.abs_iq_window = collections.deque(maxlen=average_window)
        self.n_incumbents = 0

        # Last non-empty detection. It is reused by --hold-ms to avoid clearing the block when the
        # threshold is crossed on alternating captures.
        self.last_detection_time = None
        self.last_prb_list = []

        # Diagnostics for unexpected changes of the captured grid size.
        self.last_capture_size = None
        self.size_change_warned = False

        # Optional callback invoked after every capture with
        # (frame, slot, blocked_prb_list). When set, the caller forwards the
        # blocked PRBs to the gNB.
        self.on_indication = None

    def process_iq(self, iq_data, frame=0, slot=0, symbol=0):
        """Feed one symbol of interleaved I/Q floats and emit the current blocked PRB set."""
        if iq_data.size == 0:
            return

        iq_real = iq_data[0::2]
        iq_imag = iq_data[1::2]
        iq_comp = iq_real + 1j * iq_imag
        abs_iq = np.abs(iq_comp)

        # The subcarrier->PRB mapping assumes a constant capture size. Warn once if it changes,
        # since that also resets the rolling average and can make the detection unstable.
        if self.last_capture_size is None:
            print(f"[ZMQ Server] Capture size: {iq_comp.size} subcarriers "
                  f"(~{iq_comp.size // self.Num_car_prb} PRBs)")
        elif self.last_capture_size != iq_comp.size and not self.size_change_warned:
            print(f"[WARN] Capture size changed from {self.last_capture_size} to "
                  f"{iq_comp.size} subcarriers; resetting the average window")
            self.size_change_warned = True
        self.last_capture_size = iq_comp.size

        # Sliding average over the last `average_window` captures.
        if self.abs_iq_window and self.abs_iq_window[0].size != abs_iq.size:
            self.abs_iq_window.clear()
        self.abs_iq_window.append(abs_iq)
        abs_iq_av = np.sum(self.abs_iq_window, axis=0) / len(self.abs_iq_window)

        # Log-scale magnitude (dB).
        abs_iq_av_db = 20 * np.log10(abs_iq_av + 1)

        max_power_db = np.max(abs_iq_av_db)
        print(f"[DEBUG] Max power (dB): {max_power_db:.2f}")

        # Identify subcarriers exceeding the noise floor threshold.
        blklist_sub_carrier = np.where(abs_iq_av_db > self.noise_floor_threshold)[0]

        # Map to PRBs: PRB = floor((subcarrier + offset) / subcarriers_per_prb).
        prb_blk_list = np.floor(
            (blklist_sub_carrier + self.Subcarrier_offset) / self.Num_car_prb).astype(int)
        prb_blk_list = np.unique(prb_blk_list)

        # Expand each blocked PRB with a guard band (PRBs on each side), clamped to >= 0.
        if self.Prb_guard > 0 and prb_blk_list.size > 0:
            expanded = []
            for prb in prb_blk_list:
                expanded.extend(range(max(0, prb - self.Prb_guard), prb + self.Prb_guard + 1))
            prb_blk_list = np.unique(np.asarray(expanded, dtype=int))

        # Sanity check: a PRB index must fit in the captured grid and, if configured, in the cell.
        # This catches a wrong --subcarrier-offset / capture format before invalid indices reach the gNB.
        if prb_blk_list.size > 0:
            max_grid_prb = iq_comp.size // self.Num_car_prb
            if prb_blk_list.max() >= max_grid_prb:
                print(f"[WARN] Detected PRB {int(prb_blk_list.max())} exceeds the captured grid "
                      f"({max_grid_prb} PRBs); check --subcarrier-offset/--num-car-prb")
            if self.Nof_crbs > 0:
                valid = (prb_blk_list >= 0) & (prb_blk_list < self.Nof_crbs)
                if not np.all(valid):
                    print(f"[WARN] Discarding PRB(s) outside [0, {self.Nof_crbs}): "
                          f"{prb_blk_list[~valid].tolist()}")
                    prb_blk_list = prb_blk_list[valid]

        detected = prb_blk_list.size > 0
        now = time.monotonic()
        if detected:
            self.n_incumbents += 1
            self.last_detection_time = now
            self.last_prb_list = prb_blk_list.astype(int).tolist()
            print(f"[INCIDENT #{self.n_incumbents}] Incumbent detected "
                  f"(frame={frame}, slot={slot}, symbol={symbol})")
            print(f"  Blacklist sub-carriers ({blklist_sub_carrier.size}): "
                  f"{blklist_sub_carrier.tolist()}")
            print(f"  PRB blacklist ({prb_blk_list.size}): {prb_blk_list.tolist()}")
            print("-" * 80)
        elif (self.Hold_ms > 0 and self.last_detection_time is not None
              and (now - self.last_detection_time) * 1000.0 < self.Hold_ms
              and self.last_prb_list):
            # Keep the previous block across short threshold gaps; otherwise the gNB would
            # clear and re-apply the block on alternating captures.
            prb_blk_list = np.asarray(self.last_prb_list, dtype=int)
        else:
            self.last_prb_list = []

        # Emit on every capture: the held list keeps the gNB block stable, an empty list clears it.
        if self.on_indication is not None:
            self.on_indication(frame, slot, prb_blk_list.astype(int).tolist())


def main():
    parser = argparse.ArgumentParser(
        description="ZMQ server for receiving UL symbol tap data from ocudu PHY tap plugin"
    )
    parser.add_argument(
        "--address",
        type=str,
        default="tcp://localhost:5556",
        help="ZMQ address to connect to (default: tcp://localhost:5556). "
             "Use tcp://*:PORT to bind instead.",
    )
    parser.add_argument(
        "--fft-size",
        type=int,
        default=1536,
        help="FFT size (default: 1536)",
    )
    parser.add_argument(
        "--average-window",
        type=int,
        default=3,
        help="Number of captures used for the rolling average before detection (default: 3)",
    )
    parser.add_argument(
        "--num-car-prb",
        type=int,
        default=12,
        help="Subcarriers per PRB (default: 12)",
    )
    parser.add_argument(
        "--noise-floor-threshold",
        type=float,
        default=53.0,
        help="Noise floor threshold in dB: subcarriers above this are flagged as interfered "
             "(default: 53.0)",
    )
    parser.add_argument(
        "--subcarrier-offset",
        type=int,
        default=0,
        help="Offset (in subcarriers) added before mapping subcarriers to PRBs (default: 0)",
    )
    parser.add_argument(
        "--prb-guard",
        type=int,
        default=0,
        help="Number of guard PRBs to block on each side of every detected PRB (default: 0)",
    )
    parser.add_argument(
        "--hold-ms",
        type=int,
        default=200,
        help="Keep the last blocked-PRB list for this many milliseconds after the last detection, to avoid "
             "clearing the block between marginal detections (default: 200; set 0 to disable)",
    )
    parser.add_argument(
        "--nof-crbs",
        type=int,
        default=0,
        help="Number of CRBs in the cell. Detected PRBs outside [0, nof_crbs) are discarded with a warning "
             "(default: 0 = no check; use the actual cell width, e.g. 52 for 10 MHz at 15 kHz)",
    )
    parser.add_argument(
        "--indication-address",
        type=str,
        default="tcp://localhost:5560",
        help="ZMQ address to PUSH the blocked-CRB indication to (default: "
             "tcp://localhost:5560). Set to empty to disable the indication.",
    )
    # Deprecated options, accepted for backward compatibility with earlier invocations. They have
    # no effect: the subcarrier->PRB mapping now uses --subcarrier-offset directly (no roll), and
    # all detected PRBs are reported (no PRB-index threshold filter).
    parser.add_argument("--prb-thrs", type=int, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--first-carrier-offset", type=int, default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.prb_thrs is not None or args.first_carrier_offset is not None:
        print("[WARN] --prb-thrs/--first-carrier-offset are deprecated and ignored; "
              "use --noise-floor-threshold/--subcarrier-offset instead")

    if args.average_window < 1:
        parser.error("--average-window must be >= 1")
    if args.num_car_prb < 1:
        parser.error("--num-car-prb must be >= 1")
    if args.prb_guard < 0:
        parser.error("--prb-guard must be >= 0")
    if args.hold_ms < 0:
        parser.error("--hold-ms must be >= 0")
    if args.nof_crbs < 0:
        parser.error("--nof-crbs must be >= 0")

    processor = SignalProcessor(
        fft_size=args.fft_size,
        average_window=args.average_window,
        num_car_prb=args.num_car_prb,
        noise_floor_threshold=args.noise_floor_threshold,
        subcarrier_offset=args.subcarrier_offset,
        prb_guard=args.prb_guard,
        hold_ms=args.hold_ms,
        nof_crbs=args.nof_crbs,
    )

    context = zmq.Context()
    socket = context.socket(zmq.PULL)

    # If address contains '*', bind (for standalone use with external pushers).
    # Otherwise, connect to an existing ZMQ PUSH bind (the gNB C++ side).
    if '*' in args.address:
        socket.bind(args.address)
        print(f"[ZMQ Server] Bound (PULL) on {args.address}")
    else:
        socket.connect(args.address)
        print(f"[ZMQ Server] Connected (PULL) to {args.address}")

    # Optional PUSH socket that forwards the blocked-CRB indication to the gNB.
    indication_socket = None
    if args.indication_address:
        indication_socket = context.socket(zmq.PUSH)
        indication_socket.connect(args.indication_address)
        # Never block the detection loop: drop the indication if the gNB cannot
        # keep up (important for the sub-10 ms dApp SLA).
        indication_socket.setsockopt(zmq.SNDTIMEO, 5)
        print(f"[ZMQ Server] Sending blocked-CRB indications (PUSH) to {args.indication_address}")

    def send_indication(frame, slot, prbs):
        if indication_socket is None:
            return
        suffix = "," + ",".join(str(int(p)) for p in prbs) if prbs else ""
        line = f"{frame},{slot}{suffix}"
        print(f"[SEND] {line}")
        try:
            indication_socket.send_string(line)
        except zmq.error.ZMQError:
            pass

    processor.on_indication = send_indication

    print("[ZMQ Server] Waiting for data from PHY tap...")
    print("-" * 80)

    msg_count = 0

    try:
        while True:
            # Receive raw bytes from ZMQ
            raw = socket.recv()

            # Parse the buffer: first 3 floats are metadata (uint32 stored as float bits)
            if len(raw) < 12:
                print(f"[WARN] Received message too short: {len(raw)} bytes")
                continue

            floats = np.frombuffer(raw, dtype=np.float32)
            if len(floats) < 3:
                print(f"[WARN] Not enough floats: {len(floats)}")
                continue

            # Decode metadata
            frame  = unpack_uint32_from_float(floats[0])
            slot   = unpack_uint32_from_float(floats[1])
            symbol = unpack_uint32_from_float(floats[2])

            # Remaining floats are I/Q pairs
            iq_data = floats[3:]

            msg_count += 1
            processor.process_iq(iq_data, frame=frame, slot=slot, symbol=symbol)

    except KeyboardInterrupt:
        print("\n[ZMQ Server] Shutting down...")
    finally:
        if indication_socket is not None:
            indication_socket.close()
        print(f"[ZMQ Server] Received {msg_count} messages, "
              f"{processor.n_incumbents} incumbent(s) detected")
        socket.close()
        context.term()


if __name__ == "__main__":
    main()
