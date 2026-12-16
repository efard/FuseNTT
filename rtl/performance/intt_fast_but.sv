`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// INTT-only PE for NTRU+768 (q = 3457). Same arithmetic and output order as lee_unified_but with
// inv = 1, scaling included (uses lee_pkg from lee_unified_but.sv).
//   mode 0 = radix-2 GS (A,B,W1) + (C,D,W2) -> (A+B)/2, P0/2, (C+D)/2, P1/2,  P = W*(B-A), W*(D-C)
//   mode 1 = radix-3                         -> (A+B+C)/3, P0/3, P1/3, 0
//                                               P0 = W1*((C-A) + K(B-A)), P1 = W2*((C-B) - K(B-A))
//   mode 2 = 2 x trinomial                   -> ((A+B)-P0)/2, P0, ((C+D)-P1)/2, P1
// Latency 4 cycles (radix-2, trinomial), 8 cycles (radix-3); vout marks a result.
// Radix-2 / trinomial: B-A enters the DSP signed (DSP58 pre-adder), so the multiply starts in cycle 1.
// Radix-3: the /3 is applied before the multiply, ((C-A)/3 + K/3*(B-A)), so no /3 stage after it.
// One DSP per Montgomery multiplier; u = t*q' and u*q are shift-add logic.
// Modes must not interleave closer than 4 cycles (the core's layer barrier guarantees it).
// -----------------------------------------------------------------------------

// a*w*2^-17 mod q for signed a in (-q, q); result signed in (-q-92, 92); valid 3 cycles later.
module intt_fast_mont (
    input  logic               clk,
    input  logic signed [12:0] a,
    input  logic [11:0]        w,
    output logic signed [12:0] p
);
    import lee_pkg::*;
    (* use_dsp = "yes" *) logic signed [25:0] t1;       // cycle 1: the only DSP
    logic signed [25:0] t2;
    (* use_dsp = "no" *) logic [16:0] u2;               // cycle 2: u = t*q' mod 2^17, shift-add
    wire [16:0] t_low = t1[16:0];
    wire [28:0] u_wide = {12'b0, u2};
    (* use_dsp = "no" *) wire [28:0] uq =
        (u_wide << 12) - (u_wide << 9) - (u_wide << 7) + u_wide;
    (* use_dsp = "no" *) logic signed [12:0] p3;        // cycle 3: (t - u*q) >> 17, shift-add
    always_ff @(posedge clk) begin
        t1 <= a * $signed({1'b0, w});
        t2 <= t1;
        // 12929 = 2^14 - 2^12 + 2^9 + 2^7 + 1 modulo 2^17.
        u2 <= (t_low << 14) - (t_low << 12) + (t_low << 9) + (t_low << 7) + t_low;
        p3 <= 13'((t2 - $signed({2'd0, uq})) >>> 17);
    end
    assign p = p3;
endmodule

// KC * x mod q, 2 cycles (nibble LUTs, then sum), as lee_constmul but with a parameter constant.
module intt_constmul #(parameter int KC = 0) (
    input  logic        clk,
    input  logic [11:0] x,
    output logic [11:0] y
);
    import lee_pkg::*;
    function automatic logic [11:0] lut(input int pos, input logic [3:0] d);
        return 12'((longint'(d) * KC * (longint'(1) << (4 * pos))) % Q);
    endfunction
    logic [11:0] l0, l1, l2;
    always_ff @(posedge clk) begin
        l0 <= lut(0, x[3:0]);
        l1 <= lut(1, x[7:4]);
        l2 <= lut(2, x[11:8]);
        begin : sum
            logic [13:0] s;
            s = l0 + l1 + l2;
            if (s >= 2*Q) s = s - 2*Q; else if (s >= Q) s = s - Q;
            y <= 12'(s);
        end
    end
endmodule

module intt_fast_but #(parameter bit EXT_MUL = 0) (
    input  logic        clk, rst_n, vin,
    input  logic [1:0]  mode,
    input  logic [11:0] A, B, C, D, W1, W2,
    output logic        vout,
    output logic [11:0] Ao, Bo, Co, Do,
    // EXT_MUL = 1: multiplier operands out (ma, mw), products in (mp) from a shared pair
    output logic signed [12:0] ma0, ma1,
    output logic [11:0]        mw0, mw1,
    input  logic signed [12:0] mp0, mp1
);
    import lee_pkg::*;
    localparam logic [1:0] R2 = 2'd0, R3 = 2'd1, TRI = 2'd2;
    localparam int K3 = (K * 2305) % Q;                 // K / 3 mod q (3 * 2305 = 2q + 1)

    // v in (-2q, 2q) -> [0, q)
    function automatic logic [11:0] modc(input logic signed [14:0] v);
        if (v < 0)       return (v + Q < 0) ? 12'(v + 2 * Q) : 12'(v + Q);
        else if (v >= Q) return 12'(v - Q);
        else             return 12'(v);
    endfunction
    // v / 2 mod q for v in (-2q, 3q) -> [0, q)
    localparam logic signed [15:0] QS = Q;
    function automatic logic [11:0] half(input logic signed [14:0] v);
        logic signed [15:0] vv, y;
        vv = v;                                          // all operands signed: >>> must be arithmetic
        y  = (vv + (v[0] ? QS : 16'sd0)) >>> 1;
        if (y < 0)       return 12'(y + Q);
        else if (y >= Q) return 12'(y - Q);
        else             return 12'(y);
    endfunction
    function automatic logic signed [14:0] s15(input logic [11:0] x);
        return $signed({3'd0, x});
    endfunction

    logic [1:0]  md [1:8];
    logic        v  [1:8];
    wire         sel_r3 = v[4] && md[4] == R3;          // radix-3 operands from cycle 4 own the multipliers

    // ---------------- multipliers: cycle 1 for radix-2 / trinomial, cycle 5 for radix-3
    logic [11:0] w1_d [1:4], w2_d [1:4], m0, m1;
    logic signed [12:0] p0, p1;
    assign ma0 = sel_r3 ? $signed({1'b0, m0}) : $signed({1'b0, B}) - $signed({1'b0, A});
    assign ma1 = sel_r3 ? $signed({1'b0, m1}) : $signed({1'b0, D}) - $signed({1'b0, C});
    assign mw0 = sel_r3 ? w1_d[4] : W1;
    assign mw1 = sel_r3 ? w2_d[4] : W2;
    if (EXT_MUL) begin : g_ext
        assign p0 = mp0;
        assign p1 = mp1;
    end else begin : g_mul
        intt_fast_mont u_mul0 (.clk(clk), .a(ma0), .w(mw0), .p(p0));
        intt_fast_mont u_mul1 (.clk(clk), .a(ma1), .w(mw1), .p(p1));
    end

    // ---------------- cycles 1-3: sums, halves, radix-3 operand prep
    logic [11:0] sab1, scd1, dba1, ca1, cb1, c1;
    logic [11:0] hab2, hcd2, sab2, scd2, abc2, ca32, cb32;
    logic [11:0] hab3, hcd3, sab3, scd3, abc33, ca33, cb33, t1k;
    logic [11:0] abc3_d [4:7];
    intt_constmul #(.KC(K3)) u_cm (.clk(clk), .x(dba1), .y(t1k));   // K/3 * (B-A), valid after cycle 3
    always_ff @(posedge clk) begin
        md[1] <= mode; v[1] <= rst_n && vin;
        for (int s = 2; s <= 8; s++) begin md[s] <= md[s-1]; v[s] <= rst_n && v[s-1]; end
        w1_d[1] <= W1; w2_d[1] <= W2;
        for (int s = 2; s <= 4; s++) begin w1_d[s] <= w1_d[s-1]; w2_d[s] <= w2_d[s-1]; end
        // cycle 1
        sab1 <= addq(A, B); scd1 <= addq(C, D);
        dba1 <= subq(B, A); ca1 <= subq(C, A); cb1 <= subq(C, B); c1 <= C;
        // cycle 2
        hab2 <= div2(sab1); hcd2 <= div2(scd1); sab2 <= sab1; scd2 <= scd1;
        abc2 <= addq(sab1, c1); ca32 <= div3(ca1); cb32 <= div3(cb1);
        // cycle 3
        hab3 <= hab2; hcd3 <= hcd2; sab3 <= sab2; scd3 <= scd2;
        abc33 <= div3(abc2); ca33 <= ca32; cb33 <= cb32;
        // cycle 4: radix-3 multiplier operands (C-A)/3 + K/3(B-A), (C-B)/3 - K/3(B-A)
        m0 <= addq(ca33, t1k);
        m1 <= subq(cb33, t1k);
        abc3_d[4] <= abc33;
        for (int s = 5; s <= 7; s++) abc3_d[s] <= abc3_d[s-1];
    end

    // ---------------- cycle 4: radix-2 / trinomial results;  cycle 8: radix-3 results
    logic [11:0] o0, o1, o2, o3, r0, r1, r2;
    always_ff @(posedge clk) begin
        logic signed [14:0] e0, e1;
        e0 = p0; e1 = p1;
        if (md[3] == TRI) begin
            o0 <= half(s15(sab3) - e0); o1 <= modc(e0);
            o2 <= half(s15(scd3) - e1); o3 <= modc(e1);
        end else begin
            o0 <= hab3; o1 <= half(e0);
            o2 <= hcd3; o3 <= half(e1);
        end
        r0 <= abc3_d[7]; r1 <= modc(e0); r2 <= modc(e1);
    end

    wire tap8 = v[8] && md[8] == R3;
    assign vout = tap8 || (v[4] && md[4] != R3);
    assign {Ao, Bo, Co, Do} = tap8 ? {r0, r1, r2, 12'd0} : {o0, o1, o2, o3};
endmodule

module wrap_intt_fast (
    input  logic        clk, rst_n, vin,
    input  logic [1:0]  mode,
    input  logic [11:0] A, B, C, D, W1, W2,
    output logic        vout,
    output logic [11:0] Ao, Bo, Co, Do
);
    logic [1:0]  m;
    logic        vi, vo;
    logic [11:0] a, b, c, d, w1, w2, o0, o1, o2, o3;
    always_ff @(posedge clk) begin
        m <= mode; vi <= vin;
        a <= A; b <= B; c <= C; d <= D; w1 <= W1; w2 <= W2;
        vout <= vo; Ao <= o0; Bo <= o1; Co <= o2; Do <= o3;
    end
    intt_fast_but u (.clk(clk), .rst_n(rst_n), .vin(vi), .mode(m), .A(a), .B(b), .C(c), .D(d), .W1(w1),
                     .W2(w2), .vout(vo), .Ao(o0), .Bo(o1), .Co(o2), .Do(o3));
endmodule
