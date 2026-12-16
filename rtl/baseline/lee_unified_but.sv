`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// unifiedBUT of Lee et al. (TCHES 2026), NTRU+ (q = 3457) configuration.
// Reproduction from the paper text (Sec. 4, Table 2). 12-bit canonical datapath.
//   mode: 0 = radix-2 (two butterflies (A,B,W1), (C,D,W2)), 1 = radix-3 (A,B,C),
//         2 = trinomial (A,B)
//   inv : 0 = NTT (CT), 1 = INTT (GS) with /2 (radix-2, trinomial out A) and /3 (radix-3)
// Fixed latency 15 cycles = 3 pre-stage + 6 unifiedMUL + 6 post-stage.
// Only the 17-bit Montgomery path (R = 2^17) is implemented; the ML-DSA 23-bit
// path of the paper is out of scope for an NTRU+768-only reproduction.
// -----------------------------------------------------------------------------
package lee_pkg;
    localparam int Q   = 3457;
    localparam int QP  = 12929;       // q^-1 mod 2^17
    localparam int K   = 2734;        // omega (cube root of unity), standard domain
    function automatic logic [11:0] addq(input logic [11:0] a, b);
        logic [12:0] s; s = a + b; return (s >= Q) ? 12'(s - Q) : 12'(s);
    endfunction
    function automatic logic [11:0] subq(input logic [11:0] a, b);
        return (a >= b) ? 12'(a - b) : 12'(a + Q - b);
    endfunction
    function automatic logic [11:0] div2(input logic [11:0] a);   // a * 2^-1 mod q
        logic [12:0] v; v = a + (a[0] ? 13'(Q) : 13'd0); return 12'(v >> 1);
    endfunction
    // Algorithm 2 in two halves, one per pipeline stage (baseline copy): v = a + k*q with v = 0 mod 3, then v / 3
    function automatic logic [13:0] div3_pre(input logic [11:0] a);
        logic [4:0]  s; logic [1:0] r;
        s = a[1:0] + a[3:2] + a[5:4] + a[7:6] + a[9:8] + a[11:10];   // 4 = 1 mod 3
        r = s % 3;
        return (r == 0) ? 14'(a) : (r == 1) ? 14'(a + 2*Q) : 14'(a + Q);
    endfunction
    function automatic logic [11:0] div3_post(input logic [13:0] v);
        logic [31:0] t1, t2, t3, p;
        t1 = v + (32'(v) << 2);
        t2 = t1 + (t1 << 4);
        t3 = t2 + (t1 << 8);
        p  = v + (t3 << 1);
        return 12'(p >> 13);
    endfunction
endpackage

// Montgomery multiplication a*w*2^-17 mod q, 6-cycle pipeline, 2 DSP multipliers.
module lee_mont17 (
    input  logic        clk,
    input  logic [11:0] a, w,
    output logic [11:0] r
);
    import lee_pkg::*;
    (* use_dsp = "yes" *) logic [23:0] t1, t2;
    logic [23:0] t3, t4;
    (* use_dsp = "no" *) logic [16:0] u3;           // paper: u via shift-add of the set bits of q', no DSP
    (* use_dsp = "yes" *) logic [28:0] uq4;
    logic [12:0] r5;
    always_ff @(posedge clk) begin
        t1  <= a * w;                                 // stage 1: t = a*w
        t2  <= t1;                                    // stage 2: DSP output register
        t3  <= t2;
        u3  <= 17'(t2 * 17'(QP));                     // stage 3: u = t*q' mod 2^17 (shift-add)
        t4  <= t3;
        uq4 <= u3 * 12'(Q);                           // stage 4: u*q
        begin : s5                                    // stage 5/6: (t - uq)/2^17, +q if negative
            logic signed [29:0] d;
            d = $signed({6'd0, t4}) - $signed({1'b0, uq4});
            r5 <= d[29:17];
        end
        r <= (r5[12]) ? 12'(r5 + 13'(Q)) : 12'(r5);
    end
endmodule

// K * x mod q with three nibble LUTs and two conditional subtractions, 2 cycles, no DSP.
// baseline copy: the tables are filled at elaboration, so each is a 16-entry rom. Computing d * K * 16^pos % q
//   from the nibble at run time made Vivado build a divider (32 logic levels on the Artix-7).
module lee_constmul (
    input  logic        clk,
    input  logic [11:0] x,
    output logic [11:0] y
);
    import lee_pkg::*;
    typedef logic [11:0] tab_t [16];
    function automatic tab_t mk(input int pos);
        tab_t t;
        for (int d = 0; d < 16; d++) t[d] = 12'((longint'(d) * K * (longint'(1) << (4 * pos))) % Q);
        return t;
    endfunction
    localparam tab_t T0 = mk(0), T1 = mk(1), T2 = mk(2);
    logic [11:0] l0, l1, l2;
    always_ff @(posedge clk) begin
        l0 <= T0[x[3:0]];
        l1 <= T1[x[7:4]];
        l2 <= T2[x[11:8]];
        begin : sum
            logic [13:0] s;
            s = l0 + l1 + l2;
            if (s >= 2*Q) s = s - 2*Q; else if (s >= Q) s = s - Q;
            y <= 12'(s);
        end
    end
endmodule

module lee_unified_but (
    input  logic        clk,
    input  logic [1:0]  mode,
    input  logic        inv,
    input  logic [11:0] A, B, C, D, W1, W2,
    output logic [11:0] Ao, Bo, Co, Do
);
    import lee_pkg::*;
    localparam logic [1:0] R2 = 2'd0, R3 = 2'd1, TRI = 2'd2;

    // ---------------- pre-stage (3 cycles)
    logic [1:0]  md [1:15];
    logic        iv [1:15];
    logic [11:0] a_d [1:12], b_d [1:12], c_d [1:12], d_d [1:12], apb_d [1:12];
    logic [11:0] w1_d [1:3], w2_d [1:3];
    logic [11:0] d1_1, d2_1, d3_1, d1_2, d2_2, d3_2, m0, m1;
    logic [11:0] t1;                                       // K*(B-A), valid in cycle 3
    lee_constmul u_cm1 (.clk(clk), .x(subq(B, A)), .y(t1));

    always_ff @(posedge clk) begin
        md[1] <= mode; iv[1] <= inv;
        for (int s = 2; s <= 15; s++) begin md[s] <= md[s-1]; iv[s] <= iv[s-1]; end
        a_d[1] <= A; b_d[1] <= B; c_d[1] <= C; d_d[1] <= D; apb_d[1] <= addq(A, B);
        for (int s = 2; s <= 12; s++) begin
            a_d[s] <= a_d[s-1]; b_d[s] <= b_d[s-1]; c_d[s] <= c_d[s-1]; d_d[s] <= d_d[s-1]; apb_d[s] <= apb_d[s-1];
        end
        w1_d[1] <= W1; w2_d[1] <= W2;
        for (int s = 2; s <= 3; s++) begin w1_d[s] <= w1_d[s-1]; w2_d[s] <= w2_d[s-1]; end
        // P1: SUB1 = B-A, SUB2 = D-C (R2) / C-B (R3), C-A
        d1_1 <= subq(B, A);
        d2_1 <= (mode == R2) ? subq(D, C) : subq(C, B);
        d3_1 <= subq(C, A);
        // P2
        d2_2 <= d2_1; d3_2 <= d3_1;
        // P3: multiplier operands
        if (!iv[2]) begin
            m0 <= b_d[2];
            m1 <= (md[2] == R2) ? d_d[2] : c_d[2];
        end else begin
            case (md[2])
                R2:      begin m0 <= d1_2; m1 <= d2_2; end
                R3:      begin m0 <= addq(d3_2, t1); m1 <= subq(d2_2, t1); end
                default: begin m0 <= d1_2; m1 <= '0; end
            endcase
        end
        d1_2 <= d1_1;
    end

    // ---------------- unifiedMUL x2 (6 cycles each)
    logic [11:0] p0, p1;                                   // valid in cycle 10
    lee_mont17 u_mul0 (.clk(clk), .a(m0), .w(w1_d[3]), .r(p0));
    lee_mont17 u_mul1 (.clk(clk), .a(m1), .w(w2_d[3]), .r(p1));

    // ---------------- post-stage (6 cycles)
    logic [11:0] add1, add2, sub3, sub4, pp0, pp1, x2;      // Q1 regs (cycle 11)
    logic [11:0] t2;                                       // K*(P0-P1), valid in cycle 12
    lee_constmul u_cm2 (.clk(clk), .x(subq(p0, p1)), .y(t2));
    logic [11:0] add1_2, add2_2, sub3_2, sub4_2, pp0_2, pp1_2, x2_2;
    logic [11:0] o0_3, o1_3, o2_3, o3_3;                   // Q3 regs
    logic [11:0] s0_4, s1_4, s2_4, s3_4;                   // Q4 regs (scaling inputs)
    logic [13:0] v0_4, v1_4, v2_4;                         // Q4: first half of /3
    logic [11:0] o0_5, o1_5, o2_5, o3_5;
    always_ff @(posedge clk) begin
        // Q1 (cycle 10 -> reg)
        add1 <= (!iv[9]) ? addq(a_d[9], p0) : apb_d[9];
        sub4 <= subq(a_d[9], p0);
        sub3 <= (md[9] == R2) ? subq(c_d[9], p1) : subq(a_d[9], p1);   // SUB3: C-P1 (R2), A-P1 (R3)
        case (md[9])
            R2:      add2 <= (!iv[9]) ? addq(c_d[9], p1) : addq(c_d[9], d_d[9]);
            R3:      add2 <= addq(apb_d[9], c_d[9]);          // INTT: A+B+C
            default: add2 <= '0;
        endcase
        x2  <= subq(apb_d[9], p0);                           // trinomial: (A+B)-P0
        pp0 <= p0; pp1 <= p1;
        // Q2
        add1_2 <= add1; add2_2 <= add2; sub3_2 <= sub3; sub4_2 <= sub4; pp0_2 <= pp0; pp1_2 <= pp1; x2_2 <= x2;
        // Q3: per-mode result vector (radix-3 NTT needs T2 here)
        case (md[11])
            R3: if (!iv[11]) begin
                    o0_3 <= addq(add1_2, pp1_2);              // (A+P0)+P1
                    o1_3 <= addq(sub3_2, t2);                 // (A-P1)+T2
                    o2_3 <= subq(sub4_2, t2);                 // (A-P0)-T2
                    o3_3 <= '0;
                end else begin
                    o0_3 <= add2_2; o1_3 <= pp0_2; o2_3 <= pp1_2; o3_3 <= '0;   // A+B+C, P0, P1
                end
            TRI:    begin o0_3 <= iv[11] ? x2_2 : add1_2; o1_3 <= iv[11] ? pp0_2 : x2_2; o2_3 <= '0; o3_3 <= '0; end
            default: if (!iv[11]) begin
                    o0_3 <= add1_2; o1_3 <= sub4_2; o2_3 <= add2_2; o3_3 <= sub3_2;   // A+P0, A-P0, C+P1, C-P1
                end else begin
                    o0_3 <= add1_2; o1_3 <= pp0_2; o2_3 <= add2_2; o3_3 <= pp1_2;     // A+B, P0, C+D, P1
                end
        endcase
        // Q4: alignment register before scaling, plus the first half of /3 (baseline copy)
        s0_4 <= o0_3; s1_4 <= o1_3; s2_4 <= o2_3; s3_4 <= o3_3;
        v0_4 <= div3_pre(o0_3); v1_4 <= div3_pre(o1_3); v2_4 <= div3_pre(o2_3);
        // Q5: scaling
        if (!iv[13])            begin o0_5 <= s0_4; o1_5 <= s1_4; o2_5 <= s2_4; o3_5 <= s3_4; end
        else if (md[13] == R2)  begin o0_5 <= div2(s0_4); o1_5 <= div2(s1_4); o2_5 <= div2(s2_4); o3_5 <= div2(s3_4); end
        else if (md[13] == R3)  begin o0_5 <= div3_post(v0_4); o1_5 <= div3_post(v1_4); o2_5 <= div3_post(v2_4); o3_5 <= '0; end
        else                    begin o0_5 <= div2(s0_4); o1_5 <= s1_4; o2_5 <= '0; o3_5 <= '0; end   // trinomial INTT
        // Q6: output register
        Ao <= o0_5; Bo <= o1_5; Co <= o2_5; Do <= o3_5;
    end
endmodule
