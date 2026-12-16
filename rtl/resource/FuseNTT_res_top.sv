`timescale 1ns/1ps
// FuseNTT_res_top, resource build: NTRU+768 NTT / INTT at the 64-bit pin list, around the radix-6 core
//   (r6_core.sv in this folder, with the four-lane host port and the back-to-back sets).
//   N = 768 only. Same pins and flag as FuseNTT_top.
//
// One job is one polynomial: 192 beats in, then 192 beats out, 4 coefficients per beat.
//   Lane k of a beat is bits 16k+15:16k. Coefficient index = 4 * beat + k.
//   Input lanes are 16-bit two's complement in [-q, q), q = 3457. A negative lane gets + q in the input
//   register, so the core only sees [0, q). Lanes outside [-q, q) give wrong results.
//   o_out_of_range_inputs: high in a cycle where i_valid is high and any lane of i_data is outside
//   [-q, q), one cycle after that beat, from one flip-flop. It does not stop the beat.
//   Outputs are in [0, q). Bits 15:12 of each output lane are 0. o_data means nothing while o_valid is 0.
//
// Handshake: an input beat moves on a rising edge with i_valid and o_ready high, an output beat on a
//   rising edge with o_valid and i_ready high. While o_valid is high and i_ready low, o_valid and o_data
//   hold. Nothing moves on an edge with i_rst high.
// i_mode_ntt: 1 = NTT, 0 = INTT. Sampled with the first beat of each job, ignored on the others.
// i_rst: active high, synchronous. It drops every job in flight; the next beat is beat 0 of a new job.
//
// Back to back. Jobs alternate between core sets 0 and 1: a job is loaded into its set, transformed
//   with the result back in the same set, and read out of it. The next job loads into the other set.
//   NSETS = 2: the transform also uses the other set as scratch, so loading job n+1 only overlaps reading
//              out job n: 1 + 192 + 1,277 = 1,470 cycles per NTT when input and output never stall.
//   NSETS = 3: the core has a private scratch set, so job n+1 loads while job n is transformed and the
//              next transform starts in the cycle of done: 1 + 1,277 = 1,278 cycles per NTT.
//              Two more 18-Kb BRAMs.
//   The core takes 1,277 (NTT) / 1,278 (INTT) cycles: one more than without its
//   registered write-back (1,276 / 1,277).
module FuseNTT_res_top #(
    parameter int N = 768,                         // only 768 here; keeps the bench interface the same as FuseNTT_top
    parameter int NSETS = 2                        // 2 or 3
) (
    input  logic        i_clk,
    input  logic        i_rst,
    input  logic        i_mode_ntt,
    input  logic        i_valid,
    input  logic        i_ready,
    input  logic [63:0] i_data,
    output logic        o_ready,
    output logic        o_valid,
    output logic [63:0] o_data,
    output logic        o_out_of_range_inputs
);
    localparam int NB = 192;                       // beats per polynomial
    localparam logic [11:0] Q = 12'd3457;
    localparam int SLOTS = 3;                      // issue -> beat on the pins: host_re reg, BRAM, host_rdata reg

    // per set: FREE (empty or loading), FULL (loaded), RUN (in the core), RES (result, being read out)
    typedef enum logic [1:0] { FREE, FULL, RUN, RES } set_t;
    set_t       st [2];
    logic       mode_q [2];                        // 1 = NTT
    logic       wptr, cptr, rptr;                  // next set to load / to start / to read out
    logic [7:0] wbeat, rbeat;

    logic        start, busy, done;
    logic        host_we, host_re, host_wset, host_rset;
    logic [9:0]  host_waddr, host_raddr;
    logic [47:0] host_wdata, host_rdata;

    // done comes the cycle after the core's last BRAM write, so a RUN set is finished in that cycle
    function automatic logic running(input set_t s, input logic d);
        return s == RUN && !d;
    endfunction

    // load: with NSETS = 2 the other set must not be waiting for or in the core (it would use this set as scratch)
    wire load_blk = (NSETS == 2) && (st[!wptr] == FULL || running(st[!wptr], done));
    assign o_ready = st[wptr] == FREE && !load_blk;
    wire accept = i_valid && o_ready;

    // start: the job in cptr is loaded and the core is free; with NSETS = 2 its scratch set must be empty
    //   (the result before it read out). The last host write may be on the port in this cycle: the core
    //   reads its first coefficients several cycles after start.
    assign start = st[cptr] == FULL &&
                   ((NSETS == 3) ? !(running(st[0], done) || running(st[1], done)) : st[!cptr] == FREE);

    // read out: cptr has moved on, so the set in the core is !cptr. Reads may start in the cycle of done.
    logic [1:0] credits;                           // reads issued whose beat has not left on the pins
    wire take = o_valid && i_ready;
    wire res_now = st[rptr] == RES || (st[rptr] == RUN && done);
    wire issue = res_now && (credits != 2'(SLOTS) || take);

    // out-of-range flag: signed compare per lane. A lane is in range when -q <= x < q.
    localparam logic signed [16:0] QS = 17'(Q);
    logic flag_c;
    logic flag_q = 1'b0;
    always_comb begin
        flag_c = 1'b0;
        for (int k = 0; k < 4; k++)
            if ($signed({i_data[16*k + 15], i_data[16*k +: 16]}) < -QS ||
                $signed({i_data[16*k + 15], i_data[16*k +: 16]}) >= QS)
                flag_c = i_valid;
    end
    // plain delay, no reset: an edge with i_rst high is still checked
    always_ff @(posedge i_clk) flag_q <= flag_c;
    assign o_out_of_range_inputs = flag_q;

    // input register: the + q for negative lanes sits here, so it costs no cycle
    always_ff @(posedge i_clk) begin
        host_we    <= !i_rst && accept;
        host_wset  <= wptr;
        host_waddr <= {wbeat, 2'b00};
        for (int k = 0; k < 4; k++)
            host_wdata[12*k +: 12] <= i_data[16*k + 15] ? i_data[16*k +: 12] + Q : i_data[16*k +: 12];
    end

    always_ff @(posedge i_clk) begin
        if (i_rst) begin
            st[0] <= FREE; st[1] <= FREE; mode_q[0] <= 1'b1; mode_q[1] <= 1'b1;
            wptr <= 1'b0; cptr <= 1'b0; rptr <= 1'b0; wbeat <= '0; rbeat <= '0;
            host_re <= 1'b0; host_raddr <= '0; host_rset <= 1'b0; credits <= '0;
        end else begin
            // every transition below acts on a different set: wptr is FREE, cptr FULL, the core set RUN,
            // rptr RES, so the assignments never collide
            if (accept) begin
                if (wbeat == '0) mode_q[wptr] <= i_mode_ntt;
                if (wbeat == 8'(NB - 1)) begin
                    wbeat <= '0; st[wptr] <= FULL; wptr <= !wptr;
                end else wbeat <= wbeat + 8'd1;
            end
            if (start) begin
                st[cptr] <= RUN; cptr <= !cptr;
            end
            if (done) st[!cptr] <= RES;
            host_re <= issue;
            if (issue) begin
                host_raddr <= {rbeat, 2'b00};
                host_rset  <= rptr;
                if (rbeat == 8'(NB - 1)) begin
                    rbeat <= '0; st[rptr] <= FREE; rptr <= !rptr;
                end else rbeat <= rbeat + 8'd1;
            end
            case ({issue, take})
                2'b10:   credits <= credits + 2'd1;
                2'b01:   credits <= credits - 2'd1;
                default: ;
            endcase
        end
    end

    // read pipeline: host_rdata is valid two cycles after host_re. A beat the receiver does not take at
    // once goes into a 3-entry queue; o_data comes from the queue while it is not empty, so the order
    // holds and o_data stays put during a stall.
    logic [1:0]  rv;
    logic [47:0] q [SLOTS];
    logic [1:0]  q_n, q_head, q_tail;
    wire         q_any = q_n != 2'd0;
    wire         push  = rv[1] && (q_any || !i_ready);
    wire         pop   = q_any && i_ready;
    wire  [47:0] out   = q_any ? q[q_head] : host_rdata;
    assign o_valid = q_any || rv[1];
    always_comb begin
        o_data = '0;
        for (int k = 0; k < 4; k++) o_data[16*k +: 12] = out[12*k +: 12];
    end
    always_ff @(posedge i_clk) begin
        if (i_rst) begin
            rv <= '0; q_n <= '0; q_head <= '0; q_tail <= '0;
        end else begin
            rv <= {rv[0], host_re};
            if (push) begin
                q[q_tail] <= host_rdata;
                q_tail <= (q_tail == 2'(SLOTS - 1)) ? 2'd0 : q_tail + 2'd1;
            end
            if (pop) q_head <= (q_head == 2'(SLOTS - 1)) ? 2'd0 : q_head + 2'd1;
            case ({push, pop})
                2'b10:   q_n <= q_n + 2'd1;
                2'b01:   q_n <= q_n - 2'd1;
                default: ;
            endcase
        end
    end

    r6_core #(.HOST_LANES(4), .NSETS(NSETS)) u_core (
        .clk(i_clk), .rst_n(!i_rst), .start(start), .inv(!mode_q[cptr]), .iset(cptr), .busy(busy), .done(done),
        .host_we(host_we), .host_wset(host_wset), .host_waddr(host_waddr), .host_wdata(host_wdata),
        .host_re(host_re), .host_rset(host_rset), .host_raddr(host_raddr), .host_rdata(host_rdata)
    );

    // synthesis translate_off
    initial if (N != 768) $fatal(1, "FuseNTT_res_top: N must be 768");
    initial if (NSETS != 2 && NSETS != 3) $fatal(1, "FuseNTT_res_top: NSETS must be 2 or 3");
    always_ff @(posedge i_clk) if (!i_rst) begin
        if (done && st[!cptr] != RUN) $fatal(1, "FuseNTT_res_top: done without a job in the core");
        if (start && busy) $fatal(1, "FuseNTT_res_top: start while the core is busy");
        if (start && NSETS == 2 && wptr == !cptr && wbeat != '0) $fatal(1, "FuseNTT_res_top: start while its scratch set is loading");
        if (credits == 2'(SLOTS) && issue && !take) $fatal(1, "FuseNTT_res_top: read issued with no free slot");
        if (push && q_n == 2'(SLOTS) && !pop) $fatal(1, "FuseNTT_res_top: output queue overflow");
    end
    // synthesis translate_on
    wire unused_ok = &{1'b0, busy};
endmodule
