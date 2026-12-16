`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// NTT-only PE for NTRU+768 (q = 3457). Forward NTT only; same arithmetic and output
// order as lee_unified_but with inv = 0 (uses lee_pkg and lee_constmul from lee_unified_but.sv).
//   mode 0 = radix-2 (A,B,W1) + (C,D,W2)   -> Ao..Do = A+P0, A-P0, C+P1, C-P1
//   mode 1 = radix-3 (A,B,C)               -> A+P0+P1, A-P1+T2, A-P0-T2, 0
//   mode 2 = 2 x trinomial                  -> A+P0, (A+B)-P0, C+P1, (C+D)-P1
// Latency 4 cycles (radix-2, trinomial), 7 cycles (radix-3); vout marks a result.
// Modes must not interleave closer than 3 cycles (the core's layer barrier guarantees it).
// One DSP per Montgomery multiplier (a*w); u = t*q' and u*q are shift-add logic.
// -----------------------------------------------------------------------------

// a*w*2^-17 mod q, left signed in (-q, 128); valid 3 cycles after a, w.
module ntt_fast_mont (
    input  logic               clk,
    input  logic [11:0]        a, w,
    output logic signed [12:0] p
);
    import lee_pkg::*;
    (* use_dsp = "yes" *) logic [23:0] t1;              // cycle 1: the only DSP
    logic [23:0] t2;
    (* use_dsp = "no" *) logic [16:0] u2;               // cycle 2: u = t*q' mod 2^17, shift-add
    (* use_dsp = "no" *) logic signed [12:0] p3;        // cycle 3: (t - u*q) >> 17, shift-add
    always_ff @(posedge clk) begin
        t1 <= a * w;
        t2 <= t1;
        u2 <= 17'(t1 * 17'(QP));
        p3 <= 13'(($signed({7'd0, t2}) - $signed({2'd0, 29'(u2 * 12'(Q))})) >>> 17);
    end
    assign p = p3;
endmodule

module ntt_fast_but #(parameter bit EXT_MUL = 0) (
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

    // v in (-2q, 2q) -> [0, q)
    function automatic logic [11:0] modc(input logic signed [14:0] v);
        if (v < 0)       return (v + Q < 0) ? 12'(v + 2 * Q) : 12'(v + Q);
        else if (v >= Q) return 12'(v - Q);
        else             return 12'(v);
    endfunction
    function automatic logic signed [14:0] s15(input logic [11:0] x);
        return $signed({3'd0, x});
    endfunction

    // ---------------- cycles 1-3: Montgomery x2; X0 / X1 operand select, delays
    logic signed [12:0] p0, p1;
    assign ma0 = $signed({1'b0, B});
    assign ma1 = $signed({1'b0, mode == R3 ? C : D});
    assign mw0 = W1;
    assign mw1 = W2;
    if (EXT_MUL) begin : g_ext
        assign p0 = mp0;
        assign p1 = mp1;
    end else begin : g_mul
        ntt_fast_mont u_mul0 (.clk(clk), .a(B), .w(W1), .p(p0));
        ntt_fast_mont u_mul1 (.clk(clk), .a(mode == R3 ? C : D), .w(W2), .p(p1));
    end

    logic [11:0] a_d [1:3], c_d [1:3], x0_d [1:3], x1_d [1:3];
    logic [1:0]  md [1:7];
    logic        v [1:7];
    always_ff @(posedge clk) begin
        a_d[1]  <= A;
        c_d[1]  <= C;
        x0_d[1] <= (mode == TRI) ? addq(A, B) : A;
        x1_d[1] <= (mode == TRI) ? addq(C, D) : (mode == R3) ? A : C;
        md[1]   <= mode;
        v[1]    <= rst_n && vin;
        for (int s = 2; s <= 3; s++) begin
            a_d[s] <= a_d[s-1]; c_d[s] <= c_d[s-1]; x0_d[s] <= x0_d[s-1]; x1_d[s] <= x1_d[s-1];
        end
        for (int s = 2; s <= 7; s++) begin md[s] <= md[s-1]; v[s] <= rst_n && v[s-1]; end
    end

    // ---------------- cycle 4: shared add/sub with the +-q correction; P0 - P1 for radix-3
    logic [11:0] s0, s1, s2, s3, dd;
    logic signed [12:0] p1_4;
    always_ff @(posedge clk) begin
        logic signed [14:0] e0, e1;
        e0 = p0; e1 = p1;
        s0   <= modc(s15(a_d[3])  + e0);
        s1   <= modc(s15(x0_d[3]) - e0);
        s2   <= modc(s15(c_d[3])  + e1);
        s3   <= modc(s15(x1_d[3]) - e1);
        dd   <= modc(e0 - e1);
        p1_4 <= p1;
    end

    // ---------------- cycles 5-7: radix-3 tail, T2 = K*(P0-P1)
    logic [11:0] t2;                                    // valid after cycle 6
    lee_constmul u_cm (.clk(clk), .x(dd), .y(t2));
    logic [11:0] r0_5, r0_6, r0_7, s1_5, s1_6, s3_5, s3_6, r1_7, r2_7;
    always_ff @(posedge clk) begin
        logic signed [14:0] e1;
        e1 = p1_4;
        r0_5 <= modc(s15(s0) + e1);                     // (A+P0)+P1
        s1_5 <= s1; s3_5 <= s3;
        r0_6 <= r0_5; s1_6 <= s1_5; s3_6 <= s3_5;
        r0_7 <= r0_6;
        r1_7 <= modc(s15(s3_6) + s15(t2));              // (A-P1)+T2
        r2_7 <= modc(s15(s1_6) - s15(t2));              // (A-P0)-T2
    end

    // ---------------- output tap: cycle 7 for radix-3, cycle 4 otherwise
    wire tap7 = v[7] && md[7] == R3;
    assign vout = tap7 || (v[4] && md[4] != R3);
    assign {Ao, Bo, Co, Do} = tap7 ? {r0_7, r1_7, r2_7, 12'd0} : {s0, s1, s2, s3};
endmodule

// ---------------------------------------------------------------- synthesis wrappers
// Input and output registers stand in for the core's F5 select and write-back registers,
// so every PE path is register to register (an OOC run does not time port paths).
module wrap_ntt_fast (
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
    ntt_fast_but u (.clk(clk), .rst_n(rst_n), .vin(vi), .mode(m), .A(a), .B(b), .C(c), .D(d), .W1(w1),
                    .W2(w2), .vout(vo), .Ao(o0), .Bo(o1), .Co(o2), .Do(o3));
endmodule
