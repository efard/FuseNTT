`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// Radix-6 fused stage for NTRU+768 (x^768 - x^384 + 1): trinomial split + radix-3 in one pass.
// Group i (0..127) = coefficients i + 128k, k = 0..5, delivered as two halves on consecutive cycles:
//   half 0 = (i, i+128, i+256), half 1 = (i+384, i+512, i+640)   (h = 1 marks half 1).
// NTT : y_k = x_k + z1*x_{k+3}, y_{k+3} = x_k + x_{k+3} - z1*x_{k+3}            (k = 0..2)
//       radix-3 on (y0,y1,y2) with z2, z3 and on (y3,y4,y5) with z4, z5, omega = K.
// INTT: radix-3 inverse on (x0,x1,x2) with z4, z5 and on (x3,x4,x5) with z2, z3 (/3 folded into the
//       operands), then trinomial inverse on (y_k, y_{k+3}) with -rho (ROM[192]), /2 on output k.
// Every twiddle is a constant: c = ROM[k] * 2^-17 mod q, so no DSP is used (nibble-table multipliers);
// the 9 multipliers are shared by the NTT and INTT paths (constants switched by inv where they differ).
// Results r0..r5 are registered NTT_LAT (9) / INTT_LAT (10) cycles after half 1 enters; the caller
// writes half 0 that cycle and half 1 one cycle later from rb3..rb5.
// -----------------------------------------------------------------------------

// (sel ? KC1 : KC) * x mod q: cycle 1 three tables indexed by {sel, nibble}, cycle 2 sum and reduce.
// KC1 defaults to KC (one constant). Shared between NTT and INTT by driving sel = inv.
module r6_cmul #(parameter int KC = 0, parameter int KC1 = KC) (
    input  logic        clk,
    input  logic        sel,
    input  logic [11:0] x,
    output logic [11:0] y
);
    import lee_pkg::*;
    typedef logic [11:0] tab_t [96];
    function automatic tab_t mk();
        for (int s = 0; s < 2; s++)
            for (int p = 0; p < 3; p++)
                for (int d = 0; d < 16; d++)
                    mk[48 * s + 16 * p + d] = 12'((longint'(d) * (s ? KC1 : KC) * (longint'(1) << (4 * p))) % Q);
    endfunction
    localparam tab_t T = mk();
    (* rom_style = "distributed" *) logic [11:0] l0, l1, l2;   // keep the tables in LUTs, not BRAM
    wire  [6:0]  b = sel && KC1 != KC ? 7'd48 : 7'd0;
    always_ff @(posedge clk) begin
        l0 <= T[b + {3'd0, x[3:0]}];
        l1 <= T[b + 7'd16 + {3'd0, x[7:4]}];
        l2 <= T[b + 7'd32 + {3'd0, x[11:8]}];
        begin : sum
            logic [13:0] s;
            s = l0 + l1 + l2;
            if (s >= 2 * Q) s = s - 2 * Q; else if (s >= Q) s = s - Q;
            y <= 12'(s);
        end
    end
endmodule

module r6_unit (
    input  logic        clk,
    input  logic        inv,                  // constant for a whole transform
    input  logic        h,                    // 0: half 0 on x0..x2, 1: half 1
    input  logic [11:0] x0, x1, x2,
    output logic [11:0] r0, r1, r2, r3, r4, r5, // full group, NTT_LAT / INTT_LAT after half 1
    output logic [11:0] rb3, rb4, rb5           // r3..r5 one cycle later (half-1 write)
);
    import lee_pkg::*;
    `include "lee_twiddle_rom.svh"
    localparam int RINV = 3116, INV3 = 2305;            // 2^-17, 3^-1 mod q
    function automatic int cst(int k); return (int'(TW_ROM[k]) * RINV) % Q; endfunction
    localparam int C1 = cst(1), C2 = cst(2), C3 = cst(3), C4 = cst(4), C5 = cst(5), CR = cst(192);
    localparam int K3 = (K * INV3) % Q;
    localparam logic signed [15:0] QS = Q;
    function automatic logic [11:0] half(input logic signed [14:0] v);   // v / 2 mod q, v in (-q, q)
        logic signed [15:0] vv, y;
        vv = v;
        y  = (vv + (v[0] ? QS : 16'sd0)) >>> 1;
        return (y < 0) ? 12'(y + Q) : 12'(y);
    endfunction
    // lee_pkg::div3 split over two cycles (it was the core's critical path in one):
    //   div3a: a mod 3 from the 2-bit digit sum, v = a + {0, 2q, q} so that 3 | v;  div3b: v / 3 by shift-add.
    function automatic logic [13:0] div3a(input logic [11:0] a);
        logic [4:0] s; logic [1:0] r;
        s = a[1:0] + a[3:2] + a[5:4] + a[7:6] + a[9:8] + a[11:10];          // 4 = 1 mod 3
        r = s % 3;
        return (r == 0) ? 14'(a) : (r == 1) ? 14'(a + 2 * Q) : 14'(a + Q);
    endfunction
    function automatic logic [11:0] div3b(input logic [13:0] v);
        logic [31:0] t1, t2, t3, p;
        t1 = v + (32'(v) << 2);
        t2 = t1 + (t1 << 4);
        t3 = t2 + (t1 << 8);
        p  = v + (t3 << 1);
        return 12'(p >> 13);
    endfunction
    // synthesis translate_off
    initial for (int a = 0; a < Q; a++)
        if (div3b(div3a(12'(a))) !== div3(12'(a))) $fatal(1, "div3a/div3b != div3 at %0d", a);
    // synthesis translate_on

    // ---------------- group assembly: half 0 waits one cycle in lo*
    logic [11:0] lo0, lo1, lo2;
    always_ff @(posedge clk) if (!h) begin lo0 <= x0; lo1 <= x1; lo2 <= x2; end
    wire [11:0] g [6] = '{lo0, lo1, lo2, x0, x1, x2};    // valid in the cycle half 1 is presented

    // ================================================================ NTT path (9 cycles)
    logic [11:0] na [1:2][3], ns [1:2][3], nt [3], ny [6];
    logic [11:0] ny0_4, ny3_4, ny0_5, ny3_5, np [4];
    logic [11:0] nd [2], nu0 [2], nu1 [2], nu2 [2], np1_6 [2], nT [2];
    logic [11:0] no0_7 [2], nu1_7 [2], nu2_7 [2], no0_8 [2], nu1_8 [2], nu2_8 [2];
    logic [11:0] nr [6];
    always_ff @(posedge clk) begin
        for (int k = 0; k < 3; k++) begin
            na[1][k] <= g[k];          ns[1][k] <= addq(g[k], g[k + 3]);     // cycle 1
            na[2][k] <= na[1][k];      ns[2][k] <= ns[1][k];                 // cycle 2
            ny[k]     <= addq(na[2][k], nt[k]);                              // cycle 3
            ny[k + 3] <= subq(ns[2][k], nt[k]);
        end
        ny0_4 <= ny[0]; ny3_4 <= ny[3];                                      // cycle 4
        ny0_5 <= ny0_4; ny3_5 <= ny3_4;                                      // cycle 5
        for (int b = 0; b < 2; b++) begin                                    // cycle 6
            logic [11:0] A, P0, P1;
            A = b ? ny3_5 : ny0_5; P0 = np[2 * b]; P1 = np[2 * b + 1];
            nd[b] <= subq(P0, P1); nu0[b] <= addq(A, P0); nu1[b] <= subq(A, P1); nu2[b] <= subq(A, P0);
            np1_6[b] <= P1;
            no0_7[b] <= addq(nu0[b], np1_6[b]); nu1_7[b] <= nu1[b]; nu2_7[b] <= nu2[b];   // cycle 7
            no0_8[b] <= no0_7[b];  nu1_8[b] <= nu1_7[b]; nu2_8[b] <= nu2_7[b];             // cycle 8
            nr[3 * b]     <= no0_8[b];                                                      // cycle 9
            nr[3 * b + 1] <= addq(nu1_8[b], nT[b]);
            nr[3 * b + 2] <= subq(nu2_8[b], nT[b]);
        end
    end

    // ================================================================ INTT path (10 cycles)
    logic [11:0] idba [2], ica [2], icb [2], isab [2], ic [2], it [2];
    logic [11:0] iabc [2], ica3_3 [2], icb3_3 [2];
    logic [13:0] ica_v [2], icb_v [2], iabc_v [2];                          // div3a results
    logic [11:0] im0 [2], im1 [2], iabc_4 [2], iabc_5 [2], iy [6];
    logic [11:0] ie [3], is7 [3], is8 [3], is9 [3], iP [3], iP10 [3], ir [6];

    // ================================================================ 9 shared constant multipliers
    // A transform is all-NTT or all-INTT, so each multiplier serves one use per direction (sel = inv).
    //   NTT use (cycles)              INTT use (cycles)
    //   z1 * x_{k+3}      (1-2)       -rho * (y_{k+3} - y_k) (8-9)   x3, constants C1 / CR
    //   z2*y1, z3*y2, z4*y4, z5*y5    z2*m0[1], z3*m1[1], z4*m0[0], z5*m1[0]
    //                     (4-5)                           (5-6)     same constants
    //   K * (P0 - P1)     (7-8)       K/3 * (B - A)          (2-3)  x2, constants K / K3
    logic [11:0] mt [3], mz [4], mw [2];
    for (genvar k = 0; k < 3; k++) begin : g_tri
        r6_cmul #(.KC(C1), .KC1(CR)) u_tri (.clk(clk), .sel(inv), .x(inv ? ie[k] : g[k + 3]), .y(mt[k]));
        assign nt[k] = mt[k];
        assign iP[k] = mt[k];
    end
    r6_cmul #(.KC(C2)) u_z2 (.clk(clk), .sel(inv), .x(inv ? im0[1] : ny[1]), .y(mz[0]));
    r6_cmul #(.KC(C3)) u_z3 (.clk(clk), .sel(inv), .x(inv ? im1[1] : ny[2]), .y(mz[1]));
    r6_cmul #(.KC(C4)) u_z4 (.clk(clk), .sel(inv), .x(inv ? im0[0] : ny[4]), .y(mz[2]));
    r6_cmul #(.KC(C5)) u_z5 (.clk(clk), .sel(inv), .x(inv ? im1[0] : ny[5]), .y(mz[3]));
    assign np = '{mz[0], mz[1], mz[2], mz[3]};
    assign iy[4] = mz[0];
    assign iy[5] = mz[1];
    assign iy[1] = mz[2];
    assign iy[2] = mz[3];
    for (genvar b = 0; b < 2; b++) begin : g_w
        r6_cmul #(.KC(K), .KC1(K3)) u_w (.clk(clk), .sel(inv), .x(inv ? idba[b] : nd[b]), .y(mw[b]));
        assign nT[b] = mw[b];
        assign it[b] = mw[b];
    end
    logic [11:0] iy0_6, iy3_6;                                              // (A+B+C)/3 aligned to cycle 6
    always_ff @(posedge clk) begin iy0_6 <= iabc_5[0]; iy3_6 <= iabc_5[1]; end
    assign iy[0] = iy0_6;
    assign iy[3] = iy3_6;
    always_ff @(posedge clk) begin
        for (int b = 0; b < 2; b++) begin
            logic [11:0] A, B, C;
            A = g[3 * b]; B = g[3 * b + 1]; C = g[3 * b + 2];
            idba[b] <= subq(B, A); ica[b] <= subq(C, A); icb[b] <= subq(C, B);              // cycle 1
            isab[b] <= addq(A, B); ic[b] <= C;
            iabc[b] <= addq(isab[b], ic[b]); ica_v[b] <= div3a(ica[b]); icb_v[b] <= div3a(icb[b]); // cycle 2
            iabc_v[b] <= div3a(iabc[b]); ica3_3[b] <= div3b(ica_v[b]); icb3_3[b] <= div3b(icb_v[b]); // cycle 3
            im0[b] <= addq(ica3_3[b], it[b]); im1[b] <= subq(icb3_3[b], it[b]);             // cycle 4
            iabc_4[b] <= div3b(iabc_v[b]);
            iabc_5[b] <= iabc_4[b];                                                          // cycle 5
        end
        for (int k = 0; k < 3; k++) begin
            ie[k]  <= subq(iy[k + 3], iy[k]); is7[k] <= addq(iy[k], iy[k + 3]);            // cycle 7
            is8[k] <= is7[k];                                                                // cycle 8
            is9[k] <= is8[k];                                                                // cycle 9
            iP10[k] <= iP[k];                                                                // cycle 10
            ir[k]   <= half($signed({3'd0, is9[k]}) - $signed({3'd0, iP[k]}));
        end
    end

    // ---------------- outputs
    assign {r0, r1, r2} = inv ? {ir[0], ir[1], ir[2]}       : {nr[0], nr[1], nr[2]};
    assign {r3, r4, r5} = inv ? {iP10[0], iP10[1], iP10[2]} : {nr[3], nr[4], nr[5]};
    always_ff @(posedge clk) begin rb3 <= r3; rb4 <= r4; rb5 <= r5; end
endmodule
