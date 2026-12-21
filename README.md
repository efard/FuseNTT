# FuseNTT

This repo corresponds to the manuscript titled:

**FuseNTT: A Unified Stage-Fused Mixed-Radix NTT/INTT FPGA Accelerator for NTRU+** 

FuseNTT is an FPGA accelerator for the forward and inverse number-theoretic transform (NTT / INTT) of NTRU+768 (n = 768, q = 3457). This repository holds the RTL, testbenches, test vectors, scripts, and results behind the FuseNTT paper. The pins are 64-bit ready/valid, with four signed 16-bit coefficients per beat.

## Results

Artix-7 XC7A200T-2, the device of Lee et al., all designs in the same flow:

| Design | Fmax (MHz) | LUT | FF | DSP | RAMB18 | RAMB36 | One NTT / INTT | Interval NTT / INTT | NTT/s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Lee et al. rebuild (lee_ntt_core) | 163.9 | 2,292 | 1,115 | 6 | 5 | 0 | - | - | - |
| FuseNTT_res_top, two sets | 157.5 | 4,876 | 2,401 | 4 | 5 | 0 | 1,665 / 1,666 | 1,470 / 1,471 | 107,129 |
| FuseNTT_res_top, three sets | 151.5 | 4,694 | 2,402 | 4 | 7 | 0 | 1,665 / 1,666 | 1,278 / 1,279 | 118,556 |
| FuseNTT_top, three sets | 125.0 | 6,424 | 3,393 | 4 | 7 | 0 | 1,180 / 1,181 | 793 / 794 | 157,629 |

Cycle counts come from XSim simulations of the testbenches in `tb/`, which check every output coefficient against the NTRU+ C reference. Fmax and area come from Vivado 2024.1 out-of-context place and route, at the shortest clock period tried that met setup, hold and pulse-width timing. NTT/s is Fmax divided by the cycles per NTT back-to-back. "One NTT / INTT" is a single transform at the pins, "Interval" is the spacing between transforms in a stream. Nothing was run on a board. The Lee et al. rebuild is a bare core with a 12-bit host port, so it has no pin-level cycle counts here; its 1,740 cycles per transform are in `results/lee_xsim.txt`. The XCZU4EV-1 results and every routed run are in `results/table.md`.

## Designs

Two tops share one pin list:

| Top | Build | N | Datapath |
| --- | --- | --- | --- |
| `FuseNTT_top` | performance | 768, 864, 1152 | fused trinomial + radix-3 (radix-6), R8, R4 in three passes for N = 768 |
| `FuseNTT_res_top` | resource | 768 | one fused radix-6 pass and five radix-2 passes on a 4-cycle PE, smaller and slower |

`FuseNTT_top` is the main design. `FuseNTT_res_top` is kept for the resource/performance comparison.

## Parameters

- `N`: 768, 864 or 1152 (`FuseNTT_res_top`: 768 only). Any other value stops elaboration.
- `NSETS`: 2 or 3 host memory sets. Three sets let the next job load while the current one runs.
- q is one constant in each top (`Q`). It drives the flag and the input conversion. The core itself is specific to q = 3457: twiddle ROMs, the Montgomery constant (R = 2^17, q' = 12929) and the shift-add constant multipliers built from q. A different q needs new tables, not a parameter change.

## Interface

One job is one polynomial: N/4 input beats, then N/4 output beats. Lane k is bits 16k+15:16k. Inputs are signed 16-bit in [-3457, 3457); a negative lane gets + q in the input register. Outputs are in [0, q), upper four bits of each lane zero. `i_mode_ntt` = 1 for NTT, 0 for INTT, sampled with the first beat. `i_rst` is synchronous, active high, and drops every job. A beat moves on a rising edge with the matching valid and ready both high.

`o_out_of_range_inputs` is high when `i_valid` is high and any lane is outside [-q, q). It is registered, so it comes one cycle after that beat.

## Layout

- `rtl/performance/`: the performance datapath (the `ntt_core_v3` files, unchanged) and `FuseNTT_top.sv`, the top level with the flag.
- `rtl/resource/`: radix-6 core (`r6_core.sv`, with the four-lane host port and the back-to-back sets) and `FuseNTT_res_top.sv`.
- `rtl/baseline/`: our rebuild of the Lee et al. NTRU+768 core (`lee_ntt_core`), the baseline of the comparison. Two changes from the copy in `rtl/performance/`, neither changes a result or a cycle: the three nibble tables of the constant multiplier are filled at elaboration (computed at run time, Vivado built a divider from them), and the division by three of the inverse transform is split over two consecutive pipeline stages.
- Files with the same name in `rtl/performance/` and `rtl/resource/` are identical except `intt_fast_but.sv`, which codes the Montgomery reduction as shifts and adds in the performance build and as multiplications in the resource build. Both pass the same vectors. Each folder holds every file its build needs, so a build can be staged from one folder.
- `tb/tb_release.sv`: release bench. `tb/tb_flag.sv`: flag test (N = 768, both builds). `tb/tb_lee_ntt_core.sv`: bench of the rebuild. The first two instantiate a placeholder (`ntt_core_v3`, `FuseNTT_DUT`) that `scripts/stage.sh` replaces with the top under test, so compile them through the scripts.
- `tests/`: Vectors for the three lengths, generated from the unmodified [NTRU+ C reference](https://github.com/ntruplus/reference), with the generator and checksums. `tests/lee/`: 8 NTT and 8 INTT vectors for the rebuild, from the same reference (`gen_golden.c`).
- `scripts/`: `stage.sh` (collect one build), `run_xsim.sh` (all simulation runs), `run_lee_xsim.sh` (the rebuild), `impl.tcl`, `run_impl.sh`, `impl_sweep.sh` (place and route), `table.py` (result tables). They were written for WSL with Vivado 2024.1 under `C:\Xilinx`; edit the `win` and `stage` variables for another setup.
- `results/`: simulation summaries (`xsim_summary.txt`, `lee_xsim.txt`) and the routed reports behind the tables. `impl/<part>_<design>_<period ns>/` holds one routed run: XCZU4EV-1 (`zu4`, xczu4ev-sfvc784-1-e) and Artix-7 XC7A200T-2 (`a7`, xc7a200tfbg484-2), performance build with three sets (`perf3`), resource build with two and three sets (`res2`, `res3`), and on the Artix-7 the Lee et al. rebuild (`lee`).

## Run

```text
bash scripts/run_xsim.sh                         # 8 builds, summary in results/xsim_summary.txt
bash scripts/run_xsim.sh perf_768_3              # one build: <perf|res>_<N>_<NSETS>
bash scripts/run_lee_xsim.sh                     # rebuild of Lee et al., summary in results/lee_xsim.txt
bash scripts/impl_sweep.sh xczu4ev-sfvc784-1-e zu4 perf3 3.45    # <part> <tag> <perf|res><NSETS> or lee, <first period>
python3 -I scripts/table.py                      # result tables in results/table.md
```

The bench checks every output coefficient against the C reference, a stress run with gaps, stalls, mode changes and resets, a deliberately corrupted golden word (must fail), and 128-job throughput runs. `tb_flag` checks every 16-bit value on each lane, an edge-value grid, 100,000 random beats and a three-job run with four bad lanes, and at every clock that the flag matches the inputs of the edge before.

## Limits

- Everything here is simulation (XSim 2024.1) and out-of-context place and route (Vivado 2024.1). Nothing ran on a board.
- Out-of-context runs constrain the clock only. Paths from the input pins and to the output pins are not timed.
- Routed results move by up to 0.35 ns between nearby clock targets. Fmax is the tightest clock tried that met setup, hold and pulse width.
- `lee` is our rebuild of the Lee et al. NTRU+768 core from their paper (their code is not released), routed as a bare core with its 12-bit host port. It is not their multi-scheme core.
