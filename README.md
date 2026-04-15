# CNN Hardware Accelerator

A parameterized RTL CNN accelerator designed in SystemVerilog. Implements a complete single-layer inference pipeline — 4×4 convolution, Leaky ReLU activation, and 2×2 average pooling — for 1024×1024 signed 8-bit input images. Synthesized using Synopsys Design Compiler against the NanGate 45nm Open Cell Library at a 24 ns clock period.

## Features

- 4×4 kernel convolution over a 1024×1024 image
- Leaky ReLU activation (negative slope = 0.25)
- 2×2 average pooling producing a 511×511 output
- Line-buffer sliding window — only 5 rows held in SRAM at a time, minimizing on-chip memory
- Multi-cycle MAC unit (4 cycles, one kernel row per cycle)
- 13-state FSM controlling DRAM read, compute, and DRAM write phases
- 8-byte burst DRAM transfers with configurable read/write latency
- Signed 8-bit I/O with 20-bit internal accumulator (overflow protection)
- Synthesis timing met: 1.90 ns positive slack at 24 ns clock

## Architecture Overview

```
DRAM (Input Image)
       │
       ▼
  ┌─────────────┐
  │ Line Buffer │  5 rows × 1024 cols × 8-bit (block RAM)
  │  (SRAM)     │
  └──────┬──────┘
         │
         ▼
  ┌─────────────┐
  │  4-cycle    │  4×4 kernel × signed 8-bit → 20-bit accumulator
  │  MAC Unit   │  (one kernel row computed per cycle)
  └──────┬──────┘
         │
         ▼
  ┌─────────────┐
  │ Leaky ReLU  │  negative → right-shift by 2 (÷4 approximation)
  └──────┬──────┘
         │
         ▼
  ┌─────────────┐
  │  2×2 Avg   │  accumulates 4 conv results, averages, saturates to int8
  │  Pooling    │
  └──────┬──────┘
         │
         ▼
DRAM (Output Feature Map)
```

## FSM States

| State | Action |
|-------|--------|
| `IDLE` | Waits for `start` signal |
| `READ_KERNEL` | Issues DRAM read for 4×4 kernel weights (16 bytes, 2 bursts) |
| `LOAD_ROWS` | Loads image rows into the line buffer |
| `READ_CMD / READ_WAIT / READ_DATA` | DRAM read handshake (5-cycle latency, 8-beat burst) |
| `READ_IDLE` | Drain after read burst |
| `COMPUTE` | MAC → ReLU → pool loop; triggers row loads when buffer runs ahead |
| `WRITE_CMD / WRITE_WAIT / WRITE_DATA` | DRAM write handshake (4-cycle latency, 8-beat burst) |
| `WRITE_IDLE` | Drain after write burst |
| `DONE` | Asserts `ready`, returns to `IDLE` |

## Memory Interface

| Signal | Direction | Description |
|--------|-----------|-------------|
| `input_CMD[1:0]` | Output | DRAM read command |
| `input_addr[31:0]` | Output | Read address |
| `input_dout[7:0]` | Input | Read data from DRAM |
| `output_CMD[1:0]` | Output | DRAM write command |
| `output_addr[31:0]` | Output | Write address |
| `output_din[7:0]` | Output | Write data to DRAM |
| `read_address / read_data` | In/Out | SRAM debug read port |
| `write_address / write_data / write_enable` | Input | SRAM write port |

## Synthesis Results

Synthesized with **Synopsys Design Compiler T-2022.03-SP4** using the **NanGate 45nm PDK**.

| Metric | Value |
|--------|-------|
| Clock period | 24.0 ns |
| Critical path delay | 21.57 ns |
| Slack | **+1.90 ns (MET)** |
| Critical path | `mac_phase_reg → mac_acc_reg[19]` |
| Total cell count | 185,670 |
| Total cell area | 368,793 µm² |

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `DRAM_ADDRESS_WIDTH` | 32 | DRAM address bus width |
| `SRAM_ADDRESS_WIDTH` | 10 | SRAM address width |
| `DRAM_DQ_WIDTH` | 8 | DRAM data width (bytes per beat) |
| `SRAM_DATA_WIDTH` | 32 | SRAM data width |
| `IMAGE_SIZE` | 1024 | Input image dimension (square) |

## Technologies

- **Language**: SystemVerilog (IEEE 1800)
- **Synthesis**: Synopsys Design Compiler T-2022.03-SP4
- **Standard Cell Library**: NanGate 45nm Open Cell Library (PDKv1.2)
- **Build System**: CMake with presets
