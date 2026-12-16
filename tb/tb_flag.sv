`timescale 1ns/1ps
// Directed test of o_out_of_range_inputs on FuseNTT_top / FuseNTT_res_top (N = 768).
//   The flag is registered: it must equal the model of the inputs sampled at the previous clock edge, checked at every edge.
// Part 1, reset held (nothing moves on an edge): every 16-bit value on each lane, a grid of edge values on
//   all four lanes, random beats, and i_valid low. The expected flag comes from an integer model, not from
//   the RTL expression.
// Part 2, running: job A (vector 0, in range), job B (vector 1 with four out-of-range lanes), job C
//   (vector 2, in range), sent back to back. The flag must be high on exactly B's four bad beats. A and C
//   must still match the C reference; B's output is only counted.
// Vectors: tests/vectors/768 (vectors_in.mem: 16-bit inputs, vectors_out.mem: golden outputs).
module tb_flag #(
    parameter integer NSETS = 3
);
    localparam integer N = 768, NB = N / 4;
    logic i_clk = 0, i_rst = 1, i_mode_ntt = 1, i_valid = 0, i_ready = 1;
    logic [63:0] i_data = '0, o_data;
    logic o_ready, o_valid, o_out_of_range_inputs;
    FuseNTT_DUT #(.N(N), .NSETS(NSETS)) dut (.*);
    always #5 i_clk = ~i_clk;

    logic [15:0] inputs [0:24*N-1];
    logic [11:0] golden [0:24*N-1];
    integer checks = 0, flagged = 0, errors = 0;
    integer plan [0:2] = '{0, 1, 2};
    integer result_id = 0, read_beat = 0, matched = 0, b_beats = 0, part2_flagged = 0;
    bit running = 0;
    logic [15:0] edges [10] = '{16'h8000, -16'sd3458, -16'sd3457, -16'sd1, 16'd0, 16'd1,
                                16'd3455, 16'd3456, 16'd3457, 16'h7fff};

    // integer model: lane x is in range when -3457 <= x < 3457
    function automatic bit bad(input logic [15:0] x);
        integer v;
        v = x;
        if (v >= 32768) v = v - 65536;
        return v < -3457 || v >= 3457;
    endfunction

    // want_cur is the model of the inputs now; at every edge the flag one time unit later
    // must equal it (the flop sampled the inputs of that edge). Edges with i_rst high count too.
    bit want_cur = 0;
    integer reg_checks = 0;
    always @(posedge i_clk) begin
        bit w, rdy;
        w = want_cur;
        rdy = o_ready;
        #1;
        if (o_out_of_range_inputs !== w) begin
            errors++;
            if (errors <= 10) $display("FLAG_MISMATCH registered want=%b got=%b", w, o_out_of_range_inputs);
        end
        reg_checks++;
        if (w && running && rdy) part2_flagged++;
    end

    // where: 1 lane sweep, 2 edge grid, 3 random, 4 i_valid low, 5 job A/C, 6 job B, 7 idle
    task automatic expect_flag(input integer where);
        bit want;
        want = i_valid && (bad(i_data[15:0]) || bad(i_data[31:16]) || bad(i_data[47:32]) || bad(i_data[63:48]));
        want_cur = want;
        // part 1 (reset held): one clock per vector. Part 2: send() waits for the edge itself.
        // begin/end needed: xsim 2024.1 did not wait on a bare 'if (c) @(posedge i_clk);' here
        if (!running) begin
            @(posedge i_clk);
            #2;
        end
        checks++;
        if (want) flagged++;
    endtask

    always @(posedge i_clk) if (!i_rst && o_valid && i_ready) begin
        if (result_id > 2) $fatal(1, "E_EXTRA output beat");
        if (plan[result_id] == 1) b_beats++;
        else for (int lane = 0; lane < 4; lane++) begin
            if (o_data[16*lane +: 16] !== {4'b0, golden[plan[result_id]*N + 4*read_beat + lane]})
                $fatal(1, "E_COEFF job=%0d coeff=%0d got=%h expected=%h", result_id, 4*read_beat + lane,
                       o_data[16*lane +: 16], golden[plan[result_id]*N + 4*read_beat + lane]);
            matched++;
        end
        if (read_beat == NB - 1) begin
            read_beat = 0;
            result_id = result_id + 1;
        end else read_beat = read_beat + 1;
    end

    task automatic send(input integer id, input bit poison);
        for (int b = 0; b < NB; b++) begin
            i_valid = 1;
            i_mode_ntt = 1;
            for (int lane = 0; lane < 4; lane++) i_data[16*lane +: 16] = inputs[id*N + 4*b + lane];
            if (poison) case (b)
                5:   i_data[15:0]  = 16'h7fff;
                77:  i_data[31:16] = 16'd3457;
                150: i_data[47:32] = -16'sd3458;
                191: i_data[63:48] = 16'h8000;
                default: ;
            endcase
            if (poison) expect_flag(6);
            else expect_flag(5);
            do @(posedge i_clk); while (!o_ready);
            @(negedge i_clk);
        end
    endtask

    initial begin
        logic [63:0] fill;
        integer part1;
        $readmemh("vectors_in.mem", inputs);
        $readmemh("vectors_out.mem", golden);
        // part 1: i_rst stays high, so no beat is taken
        fill = {16'h0001, -16'sd3457, 16'd3456, 16'd0};
        for (int k = 0; k < 4; k++)
            for (int v = 0; v < 65536; v++) begin
                i_valid = 1;
                i_data = fill;
                i_data[16*k +: 16] = v[15:0];
                expect_flag(1);
            end
        for (int a = 0; a < 10; a++) for (int b = 0; b < 10; b++)
            for (int c = 0; c < 10; c++) for (int d = 0; d < 10; d++) begin
                i_valid = 1;
                i_data = {edges[d], edges[c], edges[b], edges[a]};
                expect_flag(2);
            end
        repeat (100000) begin
            i_valid = 1;
            i_data = {$urandom, $urandom};
            expect_flag(3);
        end
        for (int v = 0; v < 65536; v++) begin
            i_valid = 0;
            i_data = {4{v[15:0]}};
            expect_flag(4);
        end
        part1 = checks;

        // part 2: three jobs back to back
        @(negedge i_clk);
        repeat (3) @(negedge i_clk);
        i_rst = 0;
        running = 1;
        repeat (3) @(negedge i_clk);
        send(0, 0);
        send(1, 1);
        send(2, 0);
        i_valid = 0;
        expect_flag(7);
        while (result_id < 3) @(negedge i_clk);
        repeat (10) @(negedge i_clk);

        if (errors != 0) $fatal(1, "FLAG_FAIL errors=%0d", errors);
        if (part1 != 4*65536 + 10000 + 100000 + 65536) $fatal(1, "E_COVERAGE part1=%0d", part1);
        if (reg_checks < checks) $fatal(1, "E_COVERAGE reg_checks=%0d checks=%0d", reg_checks, checks);
        if (part2_flagged != 4 || b_beats != NB || matched != 2*N)
            $fatal(1, "E_COVERAGE flagged=%0d b_beats=%0d matched=%0d", part2_flagged, b_beats, matched);
        $display("FLAG_PASS NSETS=%0d checks=%0d (reset held %0d, running %0d) flagged=%0d running_flagged=%0d matched_coefficients=%0d",
                 NSETS, checks, part1, checks - part1, flagged, part2_flagged, matched);
        $finish;
    end
    initial begin
        #50000000;
        $fatal(1, "E_TIMEOUT");
    end
endmodule
