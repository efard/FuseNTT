`timescale 1ns/1ps
// FuseNTT_top, performance build: NTRU+768 NTT / INTT at the 64-bit pin list, with elaboration-time length
//   selection. The datapath files in this folder are the ntt_core_v3 files, unchanged; the top adds the
//   o_out_of_range_inputs flag.
//
// One polynomial takes N/4 accepted input beats and N/4 accepted output beats.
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
// The three-pass fused datapath writes into a different physical set from its input.
// With two sets, set 0 is always input and set 1 is always output. With three sets, input
// sets rotate 0, 1, 2; the result is in the preceding set. During job n, the free port pair
// first drains job n-1, then accepts job n+1 in that same physical set.
module FuseNTT_top #(
    parameter int NSETS = 2,                 // 2 or 3
    parameter int N = 768                   // 768, 864, or 1152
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
    localparam int NB = N / 4;
    localparam int BW = $clog2(NB), CW = BW + 2;
    localparam logic [11:0] Q = 12'd3457;
    localparam int SLOTS = 3;                      // issue -> beat on the pins: host_re reg, BRAM, host_rdata reg

    typedef enum logic [2:0] { FREE, LOAD, FULL, RUN, WORK, RES } set_t;
    set_t st [NSETS];
    logic mode_q [NSETS];
    logic [1:0] wptr, cptr, rptr, active_input;
    logic [BW-1:0] wbeat, rbeat;

    logic start, busy, done;
    logic host_we, host_re;
    logic [1:0] host_wset, host_rset;
    logic [CW-1:0] host_waddr, host_raddr;
    logic [47:0] host_wdata, host_rdata;

    function automatic logic [1:0] next_input(input logic [1:0] slot);
        return (NSETS == 2 || slot == 2'd2) ? 2'd0 : slot + 2'd1;
    endfunction

    function automatic logic [1:0] result_set(input logic [1:0] slot);
        return (NSETS == 2) ? 2'd1 : ((slot == 2'd0) ? 2'd2 : slot - 2'd1);
    endfunction

    wire [1:0] start_output = result_set(cptr);
    wire [1:0] active_output = result_set(active_input);
    wire [1:0] read_set = result_set(rptr);
    // The previous job's input may become the next job's scratch in the done cycle.
    assign start = !busy && st[cptr] == FULL &&
                   (st[start_output] == FREE || (done && start_output == active_input));
    assign o_ready = (st[wptr] == LOAD || st[wptr] == FREE ||
                      (done && wptr == active_input)) && !(start && wptr == start_output);
    wire accept = i_valid && o_ready;

    logic [1:0] credits;
    wire take = o_valid && i_ready;
    wire res_now = st[read_set] == RES || (done && read_set == active_output);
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
            for (int slot = 0; slot < NSETS; slot++) begin
                st[slot] <= FREE; mode_q[slot] <= 1'b1;
            end
            wptr <= '0; cptr <= '0; rptr <= '0; active_input <= '0; wbeat <= '0; rbeat <= '0;
            host_re <= 1'b0; host_raddr <= '0; host_rset <= '0; credits <= '0;
        end else begin
            if (done) begin
                st[active_input] <= FREE;
                st[active_output] <= RES;
            end
            if (accept) begin
                if (wbeat == '0) begin
                    mode_q[wptr] <= i_mode_ntt;
                    st[wptr] <= LOAD;
                end
                if (wbeat == BW'(NB - 1)) begin
                    wbeat <= '0; st[wptr] <= FULL; wptr <= next_input(wptr);
                end else wbeat <= wbeat + 1'b1;
            end
            if (start) begin
                st[cptr] <= RUN;
                st[start_output] <= WORK;
                active_input <= cptr;
                cptr <= next_input(cptr);
            end
            host_re <= issue;
            if (issue) begin
                host_raddr <= {rbeat, 2'b00};
                host_rset <= read_set;
                if (rbeat == BW'(NB - 1)) begin
                    rbeat <= '0;
                    st[read_set] <= FREE;
                    rptr <= next_input(rptr);
                end else rbeat <= rbeat + 1'b1;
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

    if (N == 768) begin : g_fused
        ntru768_fused_core #(.HOST_LANES(4), .NSETS(NSETS)) u_core (
            .clk(i_clk), .rst_n(!i_rst), .start(start), .inv(!mode_q[cptr]), .iset(cptr), .oset(start_output), .busy(busy), .done(done),
            .host_we(host_we), .host_wset(host_wset), .host_waddr(host_waddr), .host_wdata(host_wdata),
            .host_re(host_re), .host_rset(host_rset), .host_raddr(host_raddr), .host_rdata(host_rdata)
        );
    end else if (N == 864 || N == 1152) begin : g_scheduled
        ntruplus_scheduled_core #(.N(N), .NSETS(NSETS)) u_core (
            .clk(i_clk), .rst_n(!i_rst), .start(start), .inv(!mode_q[cptr]), .iset(cptr), .oset(start_output), .busy(busy), .done(done),
            .host_we(host_we), .host_wset(host_wset), .host_waddr(host_waddr), .host_wdata(host_wdata),
            .host_re(host_re), .host_rset(host_rset), .host_raddr(host_raddr), .host_rdata(host_rdata)
        );
    end else begin : g_invalid_length
        // An invalid configuration fails in elaboration for synthesis and simulation.
        unsupported_ntt_length u_invalid();
    end

    // synthesis translate_off
    initial if (N != 768 && N != 864 && N != 1152) $fatal(1, "FuseNTT_top: N must be 768, 864 or 1152");
    initial if (NSETS != 2 && NSETS != 3) $fatal(1, "FuseNTT_top: NSETS must be 2 or 3");
    always_ff @(posedge i_clk) if (!i_rst) begin
        if (done && (st[active_input] != RUN || st[active_output] != WORK))
            $fatal(1, "FuseNTT_top: completed sets are not owned by the core");
        if (start && busy) $fatal(1, "FuseNTT_top: start while the core is busy");
        if (accept && issue && wptr == read_set) $fatal(1, "FuseNTT_top: concurrent access to a host set");
        if (credits == 2'(SLOTS) && issue && !take) $fatal(1, "FuseNTT_top: read issued with no free slot");
        if (push && q_n == 2'(SLOTS) && !pop) $fatal(1, "FuseNTT_top: output queue overflow");
    end
    // synthesis translate_on
    wire unused_ok = &{1'b0, busy};
endmodule

