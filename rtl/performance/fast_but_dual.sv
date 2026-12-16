`timescale 1ns/1ps
// NTT + INTT PE built from ntt_fast_but and intt_fast_but (same ports as lee_unified_but, plus vin/vout).
//   SHARED = 1 (unified): one pair of Montgomery multipliers, 2 DSPs, operands selected by inv.
//   SHARED = 0 (separate): each direction keeps its own pair, 4 DSPs.
// inv must stay constant while a transform runs (the core holds it for a whole NTT / INTT).
// Latency: NTT 4 / 7 cycles, INTT 4 / 8 cycles (radix-2 and trinomial / radix-3).
module fast_but_dual #(parameter bit SHARED = 1) (
    input  logic        clk, rst_n, vin, inv,
    input  logic [1:0]  mode,
    input  logic [11:0] A, B, C, D, W1, W2,
    output logic        vout,
    output logic [11:0] Ao, Bo, Co, Do
);
    logic signed [12:0] na0, na1, ia0, ia1, p0, p1;
    logic [11:0]        nw0, nw1, iw0, iw1, n0, n1, n2, n3, i0, i1, i2, i3;
    logic               nv, iv;
    ntt_fast_but #(.EXT_MUL(SHARED)) u_ntt (
        .clk(clk), .rst_n(rst_n), .vin(vin && !inv), .mode(mode), .A(A), .B(B), .C(C), .D(D), .W1(W1), .W2(W2),
        .vout(nv), .Ao(n0), .Bo(n1), .Co(n2), .Do(n3), .ma0(na0), .ma1(na1), .mw0(nw0), .mw1(nw1), .mp0(p0), .mp1(p1));
    intt_fast_but #(.EXT_MUL(SHARED)) u_intt (
        .clk(clk), .rst_n(rst_n), .vin(vin && inv), .mode(mode), .A(A), .B(B), .C(C), .D(D), .W1(W1), .W2(W2),
        .vout(iv), .Ao(i0), .Bo(i1), .Co(i2), .Do(i3), .ma0(ia0), .ma1(ia1), .mw0(iw0), .mw1(iw1), .mp0(p0), .mp1(p1));
    if (SHARED) begin : g_mul
        intt_fast_mont u_mul0 (.clk(clk), .a(inv ? ia0 : na0), .w(inv ? iw0 : nw0), .p(p0));
        intt_fast_mont u_mul1 (.clk(clk), .a(inv ? ia1 : na1), .w(inv ? iw1 : nw1), .p(p1));
    end else begin : g_nomul
        assign p0 = '0;
        assign p1 = '0;
    end
    assign vout = inv ? iv : nv;
    assign {Ao, Bo, Co, Do} = inv ? {i0, i1, i2, i3} : {n0, n1, n2, n3};
endmodule
