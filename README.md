# iCE40 NN SysArray

A compact convolutional-neural-network inference accelerator for the Lattice
**iCE40UP5K** FPGA. The design runs a five-layer 1-D CNN entirely on-chip using
the device's eight hardened DSP blocks and four 256 Kbit single-port RAMs — no
external memory and no external clock.

## Highlights

- **Systolic DSP cluster** — six MAC cores compute six spatial output pixels per
  pass, with weights broadcast and inputs streamed through a shift-register chain.
- **On-chip requantization** — a dedicated time-multiplexed 32×32 multiplier
  applies per-channel `(accumulator × scale) >> shift`, then saturates to `int8`.
- **Ping-pong buffering** — layers alternate reading/writing between two SPRAM
  banks, so intermediate feature maps never leave the chip.
- **Self-contained** — internal `SB_HFOSC` oscillator and power-on reset; the
  only external signals are UART, status LEDs, and optional debug buses.
- **Open toolchain** — synthesizes with Yosys + nextpnr + IceStorm.

The eight DSP blocks are used as **six convolution cores + one requantization
multiplier** (seven `SB_MAC16` instances total).

## Network

| Layer | Type            | In→Out ch | Kernel | Pooling          |
|:-----:|:----------------|:---------:|:------:|:-----------------|
| 0     | Conv 1-D        | 1 → 16    | 9      | Max              |
| 1     | Conv 1-D        | 16 → 32   | 9      | Max              |
| 2     | Conv 1-D        | 32 → 64   | 9      | Max              |
| 3     | Conv 1-D        | 64 → 128  | 5      | Global average   |
| 4     | Fully connected | 128 → 3   | 1      | —                |

The final layer exposes three 64-bit class accumulators, which are captured into
a small result RAM and streamed out over UART on request.

## Repository layout

```
ice40-nn-sysarray/
├── rtl/                 # Synthesizable Verilog
│   ├── top_system.v     # Top level: UART, memories, sequencer, datapath
│   ├── mem_controller.v # Per-layer convolution sequencer + requantization
│   ├── dsp_cluster.v    # Systolic array of 6 MAC cores
│   ├── mac32single.v    # Single MAC core (SB_MAC16, dual 8x8 mode)
│   ├── mul64_v2.v       # Time-multiplexed signed 32x32 multiplier
│   ├── uart_loader.v    # Standalone UART-to-memory loader
│   ├── uart_rx.v        # UART receiver
│   ├── uart_tx.v        # UART transmitter
│   └── sync_fifo.v      # Parameterisable synchronous FIFO
├── constraints/
│   └── pinmap.pcf       # iCE40UP5K (SG48) pin constraints — UPDuino v3.0
├── docs/
│   └── ARCHITECTURE.md  # Datapath, memory map, and control detail
└── Makefile             # Yosys → nextpnr → icepack → iceprog flow
```

## Building

Requires an open-source iCE40 flow on your `PATH`
([OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) provides all of
it): `yosys`, `nextpnr-ice40`, `icepack`, `iceprog`.

```bash
make        # synthesize, place & route, and pack -> build/nn_sys_array.bin
make flash  # program the board with iceprog
make clean
```

## UART command interface

The board listens at **38400 baud, 8-N-1**. Single-byte commands:

| Byte | Command  | Action                                             |
|:----:|:---------|:---------------------------------------------------|
| `L`  | Load     | Enter loader mode and stream a weight/feature image |
| `C`  | Check    | Poll loader status (`D` = done, `w` = busy)         |
| `V`  | Verify   | Reset the readback pointer                           |
| `N`  | Next     | Dump the next 256-byte block of memory              |
| `G`  | Go       | Start inference (and auto-restart ~1×/second)       |
| `S`  | Stop     | Halt the auto-restart loop                          |

The `L` load frame is: magic `55 AA 55 AA`, 4-byte big-endian length, 2-byte
little-endian start word address, then the payload as 16-bit words
(`{high byte, low byte}`).

## License

No license is included yet. Add a `LICENSE` file before publishing — without one,
the default is "all rights reserved" and others cannot reuse the code.

See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the datapath and control
internals.
