# Architecture

This document describes the datapath, control flow, and on-chip memory map of
the iCE40 NN SysArray accelerator.

## Resource budget

The iCE40UP5K provides eight `SB_MAC16` DSP blocks and four `SB_SPRAM256KA`
single-port RAMs. They are allocated as:

| Resource          | Count | Use                                            |
|:------------------|:-----:|:-----------------------------------------------|
| `SB_MAC16`        | 6     | Convolution cores (one per spatial lane)       |
| `SB_MAC16`        | 1     | Requantization multiplier (`mul64_v2`)         |
| `SB_SPRAM256KA`   | 2     | Weights / parameters (cascaded to 32K × 16)    |
| `SB_SPRAM256KA`   | 1     | Ping feature buffer                            |
| `SB_SPRAM256KA`   | 1     | Pong feature buffer                            |
| `SB_RAM40_4K`     | n     | Input ROM, bias ROMs, scale ROMs               |

## Top-level structure

`top_system` ties the blocks together:

```
        UART ──► control FSM ──► loader ──► weight SPRAM
                      │
   start trigger ─────┼──► layer sequencer ──► mem_controller ──► dsp_cluster
                      │                              │   ▲             │
                      │              ping/pong SPRAM ◄┘   └─ requantize ┘
                      │
        UART ◄── dump FSM ◄── result RAM ◄── FC head outputs
```

- **Clocking** — an internal `SB_HFOSC` produces 48 MHz, divided by two to a
  24 MHz system clock. Reset is a power-on counter (`SB_HFOSC` → `por_cnt`).
- **Control FSM** — a single monolithic FSM parses UART commands, runs the
  weight loader, and streams memory back out for verification.
- **Layer sequencer** — steps through layers 0–4, pulsing `start_layer` and
  waiting for `layer_done` from the controller between each.

## Convolution datapath

`mem_controller` is the heart of the accelerator. For the active layer it walks
an output-channel-major loop nest:

```
for Cout:
  for X (spatial position, batched 6 wide):
    for Cin:
      for K (kernel tap):
        issue feature + weight reads, accumulate in the DSP cluster
```

Each pass produces six adjacent output pixels because `dsp_cluster` holds six
MAC cores fed by a systolic shift register: core 0 sees the live input stream,
and cores 1–5 see it delayed by one to five cycles. The same weight word is
broadcast to all six cores, and the bias is preloaded into each accumulator at
the start of a dot product.

### Pooling

After the channel accumulation completes, the controller pools the six lane
results according to the layer's mode:

- **Max** (layers 0–2): pairwise maxima reduce six values to three.
- **Global average** (layer 3): values are summed across all spatial batches.
- **Bypass** (layer 4): the fully-connected head passes values straight through.

### Requantization

Pooled 32-bit accumulators are requantized by the dedicated `mul64_v2`
multiplier:

```
result = saturate_uint8( (accumulator × scale) >> shift )
```

`scale`, `bias`, and `shift` come from on-chip `SB_RAM40_4K` ROMs addressed by
output channel. Results below zero clamp to 0 and results above 255 clamp to
255, yielding `int8` activations. Two `int8` results are packed into one 16-bit
word before write-back.

For layer 4 (the classifier head) the full 64-bit products are not requantized;
they are exposed on `final_out_0/1/2` and captured for readout.

## Memory map and ping-pong

Feature maps alternate between two SPRAM banks so each layer reads its input
from one bank and writes its output to the other:

- `sel_ping` is derived from the layer index LSB.
- On even layers the controller reads Ping and writes Pong; on odd layers the
  roles swap.

This keeps every intermediate activation on-chip. The weight SPRAMs are two
`SB_SPRAM256KA` cascaded into a 32K × 16 space, chip-selected by address bit 14.

## `mul64_v2` — signed 32×32 multiply

The single requantization DSP cannot do a 32×32 multiply in one shot, so
`mul64_v2` decomposes it into four 16×16 partial products (LL, HL, LH, HH)
accumulated over successive cycles. Because the low halves are unsigned
magnitudes fed through a signed multiplier, sign-correction terms are added when
the corresponding operand's bit 15 is set. The FSM asserts `valid_out` for one
cycle when the 64-bit product is ready.

## UART loader frame

The `L` command puts the control FSM into loader mode. The host then sends:

| Field   | Bytes | Encoding                          |
|:--------|:-----:|:----------------------------------|
| Magic   | 4     | `55 AA 55 AA`                     |
| Length  | 4     | big-endian payload byte count     |
| Address | 2     | little-endian start word address  |
| Payload | N     | 16-bit words `{high, low}`        |

Each word write holds the SPRAM write-enable for several cycles for robust
capture. When `received == length`, the loader signals done and returns to idle.
