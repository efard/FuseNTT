`timescale 1ns/1ps
// Checks lee_ntt_core against the unmodified NTRU+768 C reference (results/*.mem from
// c/gen_golden.c): NVEC NTT and NVEC INTT vectors, every coefficient compared mod q.
// Reports core latency = cycles with busy high (first issue .. last write).
// Plusargs: +VEC=<dir with *.mem> +NVEC=<n> [+INJECT_ERROR]
module tb_lee_ntt_core;
    logic clk = 0, rst_n = 0;
    always #3.5 clk = ~clk;                          // 7.0 ns (~142.9 MHz), simulation only
    logic start = 0, inv = 0, busy, done;
    logic host_we = 0, host_re = 0;
    logic [9:0] host_waddr = 0, host_raddr = 0;
    logic [11:0] host_wdata = 0, host_rdata;
    lee_ntt_core dut (.*);

    logic [11:0] vin [8*768], vout [8*768];
    string dir; int nvec, errors = 0, cyc, cyc_ntt = -1, cyc_intt = -1;
    bit inject;

    task automatic run_vec(input bit iv, input int v, output int c);
        for (int i = 0; i < 768; i++) begin
            @(negedge clk); host_we = 1; host_waddr = 10'(i); host_wdata = vin[v*768 + i];
        end
        @(negedge clk); host_we = 0; inv = iv; start = 1;
        @(negedge clk); start = 0;
        c = 1;                                       // busy is already high in the cycle after the start edge
        while (!done) begin @(posedge clk); #0.1; if (busy) c++; end
        for (int i = 0; i < 768; i++) begin
            logic [11:0] exp;
            @(negedge clk); host_re = 1; host_raddr = 10'(i);
            @(negedge clk); host_re = 0;
            @(negedge clk);
            exp = vout[v*768 + i] ^ ((inject && v == 0 && i == 5) ? 12'h001 : 12'h000);
            if (host_rdata !== exp) begin
                if (errors < 8) $display("ERROR %s vec %0d coeff %0d: got %0d exp %0d", iv ? "INTT" : "NTT", v, i, host_rdata, exp);
                errors++;
            end
        end
    endtask

    initial begin
        if (!$value$plusargs("VEC=%s", dir)) dir = ".";
        if (!$value$plusargs("NVEC=%d", nvec)) nvec = 8;
        inject = $test$plusargs("INJECT_ERROR");
        repeat (3) @(negedge clk); rst_n = 1;
        $readmemh({dir, "/ntt_in.mem"}, vin); $readmemh({dir, "/ntt_out.mem"}, vout);
        for (int v = 0; v < nvec; v++) begin
            run_vec(0, v, cyc);
            if (cyc_ntt >= 0 && cyc != cyc_ntt) begin $display("ERROR: NTT latency varies"); errors++; end
            cyc_ntt = cyc;
        end
        $readmemh({dir, "/intt_in.mem"}, vin); $readmemh({dir, "/intt_out.mem"}, vout);
        for (int v = 0; v < nvec; v++) begin
            run_vec(1, v, cyc);
            if (cyc_intt >= 0 && cyc != cyc_intt) begin $display("ERROR: INTT latency varies"); errors++; end
            cyc_intt = cyc;
        end
        $display("LEE_CORE NTT vectors=%0d core_cycles=%0d | INTT vectors=%0d core_cycles=%0d | paper NTRU+768: 1740",
                 nvec, cyc_ntt, nvec, cyc_intt);
        if (errors == 0) $display("LEE_CORE_PASS");
        else             $display("LEE_CORE_FAIL errors=%0d", errors);
        $finish;
    end
    initial begin #20_000_000; $display("LEE_CORE_FAIL timeout"); $finish; end
endmodule
