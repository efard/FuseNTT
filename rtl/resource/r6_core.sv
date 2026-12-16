`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// r6_core: NTRU+768 NTT / INTT with the trinomial and radix-3 layers fused into one radix-6 pass.
//   Layers: NTT = R6, then radix-2 d = 64..4;  INTT = radix-2 d = 4..64, then R6  (6 layers instead of 7).
//   R6 pass: 128 groups (i + 128k, k = 0..5), each read as two halves of 3 on consecutive cycles
//   (256 issue slots), computed by r6_unit (constant multipliers, no DSP) and written back as two
//   halves 9 (NTT) / 10 (INTT) cycles later. Radix-2 layers use the unified fast PE (fast_but_dual).
//   Memory controller as in the Lee et al. core (rtl/baseline/lee_ntt_core.sv): 4 TDP BRAMs (2 ping-pong sets x 2 banks). With R3 gone, every
//   layer uses the parity bank map. 6 layers: the result ends in set 0 (host unloads set 0).
// -----------------------------------------------------------------------------
// HOST_LANES: 1 = one coefficient per host access, the single-lane port.
//   4 = coefficients a..a+3 per access, a = host_waddr / host_raddr, a % 4 == 0. With the parity map,
//   x = 4m..4m+3 puts two coefficients in each set-0 bank at addresses 2m and 2m+1, so both ports of
//   both banks serve one beat per cycle: 192 cycles to load and 192 to unload instead of 768 each.
//   Lane k is bits 12k+11:12k. host_we and host_re must not be high in the same cycle on the same set when
//   HOST_LANES = 4.
// Back-to-back jobs: iset, sampled with start, names the set that holds the
//   input; layers 0, 2, 4 read it and the result ends in it again (6 layers). The other layers use a
//   scratch set: the other of sets 0 and 1 when NSETS = 2, a private set 2 when NSETS = 3.
//   host_wset / host_rset pick the set (0 or 1) the host port writes / reads. The host may use any set the
//   running job does not: none while busy when NSETS = 2, set !iset when NSETS = 3. It may write one set
//   and read the other in the same cycle. iset = host_wset = host_rset = 0 gives the single-set behaviour (the host unloads set 0).
//   The write-back crossbar is registered: each BRAM write happens one cycle after its write-back slot, which
//   takes the crossbar off the path into the BRAMs. The next layer first reads 3 cycles after that write.
//   busy stays high, and done waits, one cycle longer so that the last write is in before the host reads:
//   1,277 (NTT) / 1,278 (INTT) cycles, one more than the 1,276 / 1,277 without it.
module r6_core #(
    parameter int HOST_LANES = 1,
    parameter int NSETS = 2                        // 2 or 3
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic        inv,           // 0 = NTT, 1 = INTT
    input  logic        iset,
    output logic        busy,
    output logic        done,
    input  logic        host_we,
    input  logic        host_wset,
    input  logic [9:0]  host_waddr,
    input  logic [12*HOST_LANES-1:0] host_wdata,
    input  logic        host_re,
    input  logic        host_rset,
    input  logic [9:0]  host_raddr,
    output logic [12*HOST_LANES-1:0] host_rdata     // valid two cycles after host_re
);
    `include "lee_twiddle_rom.svh"
    localparam logic [1:0] R2 = 2'd0, R3 = 2'd1, TRI = 2'd2, R6 = 2'd3;
    localparam logic [1:0] MP = 2'd0, MF = 2'd1, MF2 = 2'd2;  // parity, x[7], x[7]^x[0]

    // ---------------------------------------------------------------- maps
    function automatic logic map_bank(input logic [1:0] m, input logic [9:0] x);
        case (m)
            MP:      return ^x;
            MF:      return x[7];
            default: return x[7] ^ x[0];
        endcase
    endfunction
    function automatic logic [8:0] map_addr(input logic [1:0] m, input logic [9:0] x);
        return (m == MP) ? x[9:1] : {x[9:8], x[6:0]};
    endfunction

    // ---------------------------------------------------------------- layer descriptor
    function automatic logic [1:0] l_mode(input logic iv, input logic [2:0] l);
        if (!iv) return (l == 0) ? R6 : R2;
        else     return (l == 5) ? R6 : R2;
    endfunction
    function automatic logic [1:0] l_rmap(input logic iv, input logic [2:0] l);
        return MP;                                      // parity map in every layer
    endfunction
    function automatic logic [1:0] l_wmap(input logic iv, input logic [2:0] l);
        return MP;
    endfunction
    function automatic logic [8:0] l_nops(input logic iv, input logic [2:0] l);
        return (l_mode(iv, l) == R6) ? 9'd256 : 9'd192;   // R6: 128 groups x 2 halves
    endfunction

    // ---------------------------------------------------------------- state
    logic       run, iv_q, fin;
    logic [2:0] layer;
    logic [8:0] j;
    wire  [1:0] cur_mode = l_mode(iv_q, layer);
    wire        issue    = run && (j < l_nops(iv_q, layer));
    wire        wb_last;
    wire        wb_valid;

    // even layers read the input set and write the scratch set, odd layers the other way round.
    // iset_q only changes on start, when the pipeline is empty.
    logic       iset_q;
    wire  [1:0] set_in  = {1'b0, iset_q};
    wire  [1:0] set_scr = (NSETS == 3) ? 2'd2 : {1'b0, !iset_q};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            run <= 1'b0; busy <= 1'b0; done <= 1'b0; layer <= '0; j <= '0; iv_q <= 1'b0; iset_q <= 1'b0; fin <= 1'b0;
        end else begin
            done <= 1'b0;
            fin  <= 1'b0;
            if (fin) begin busy <= 1'b0; done <= 1'b1; end   // last write-back register write is on the port
            if (!busy && start) begin
                run <= 1'b1; busy <= 1'b1; iv_q <= inv; iset_q <= iset; layer <= '0; j <= '0;
            end else if (run) begin
                if (issue) j <= j + 9'd1;
                if (wb_valid && wb_last) begin           // layer barrier: last write issued
                    if (layer == 3'd5) begin run <= 1'b0; fin <= 1'b1; end
                    else begin layer <= layer + 3'd1; j <= '0; end
                end
            end
        end
    end

    // ---------------------------------------------------------------- F1: descriptor / counter
    logic       f1_v, f1_last, f1_iv;
    logic [2:0] f1_l;
    logic [8:0] f1_j;
    always_ff @(posedge clk) begin
        f1_v    <= rst_n && issue;
        f1_last <= (j == l_nops(iv_q, layer) - 9'd1);
        f1_j <= j; f1_l <= layer; f1_iv <= iv_q;
    end

    // ---------------------------------------------------------------- F2: address generation
    logic       f2_v, f2_last, f2_iv;
    logic [2:0] f2_l;
    logic [1:0] f2_mode;
    logic [9:0] f2_x [4];
    logic [2:0] f2_n;                     // number of coefficients (2, 3, 4)
    logic [7:0] f2_k1, f2_k2;
    always_ff @(posedge clk) begin
        logic [1:0] md;
        logic [2:0] lg;
        logic [9:0] b0, blk, off, i, d;
        md = l_mode(f1_iv, f1_l);
        f2_v <= rst_n && f1_v; f2_last <= f1_last; f2_l <= f1_l; f2_iv <= f1_iv; f2_mode <= md;
        for (int s = 0; s < 4; s++) f2_x[s] <= '0;
        f2_k2 <= '0;
        case (md)
            R6: begin                                                   // half f1_j[0] of group f1_j[7:1]
                i = {3'd0, f1_j[7:1]} + (f1_j[0] ? 10'd384 : 10'd0);
                f2_x[0] <= i; f2_x[1] <= i + 10'd128; f2_x[2] <= i + 10'd256; f2_n <= 3'd3;
                f2_k1 <= '0;
            end
            default: begin
                lg  = f1_iv ? 3'(f1_l + 3'd2) : 3'(4'd7 - {1'b0, f1_l});    // log2(stride); NTT d=64 at l=1
                d   = 10'd1 << lg;
                b0  = {f1_j, 1'b0};
                blk = b0 >> lg;
                off = b0 & (d - 10'd1);
                i   = (blk << (lg + 3'd1)) | off;
                f2_x[0] <= i; f2_x[1] <= i + d; f2_x[2] <= i + 10'd1; f2_x[3] <= i + d + 10'd1; f2_n <= 3'd4;
                f2_k1 <= f1_iv ? 8'((10'd192 >> f1_l) - 10'd1 - blk) : 8'((10'd6 << (f1_l - 3'd1)) + blk);
                f2_k2 <= f1_iv ? 8'((10'd192 >> f1_l) - 10'd1 - blk) : 8'((10'd6 << (f1_l - 3'd1)) + blk);
            end
        endcase
    end

    // ---------------------------------------------------------------- F3: bank / port mapping
    logic       f3_v, f3_last, f3_iv;
    logic [2:0] f3_l;
    logic [1:0] f3_mode;
    logic [9:0] f3_x  [4];
    logic       f3_use[4], f3_bank[4], f3_port[4];
    logic [8:0] f3_addr[4];
    logic [7:0] f3_k1, f3_k2;
    always_ff @(posedge clk) begin
        logic [1:0] rm;
        logic [1:0] cnt [2];
        rm = l_rmap(f2_iv, f2_l);
        cnt[0] = 0; cnt[1] = 0;
        for (int s = 0; s < 4; s++) begin
            logic bk;
            bk = map_bank(rm, f2_x[s]);
            f3_use[s]  <= (s < f2_n);
            f3_bank[s] <= bk;
            f3_addr[s] <= map_addr(rm, f2_x[s]);
            f3_port[s] <= cnt[bk][0];
            if (s < f2_n) cnt[bk] = cnt[bk] + 2'd1;
        end
        f3_v <= rst_n && f2_v; f3_last <= f2_last; f3_l <= f2_l; f3_iv <= f2_iv; f3_mode <= f2_mode;
        for (int s = 0; s < 4; s++) f3_x[s] <= f2_x[s];
        f3_k1 <= f2_k1; f3_k2 <= f2_k2;
    end

    // ---------------------------------------------------------------- memories
    // ram[set][bank], ports a/b
    logic        m_we  [NSETS][2][2];
    logic [8:0]  m_addr[NSETS][2][2];
    logic [11:0] m_din [NSETS][2][2];
    logic [11:0] m_dout[NSETS][2][2];
    for (genvar st = 0; st < NSETS; st++) begin : g_set
        for (genvar bk = 0; bk < 2; bk++) begin : g_bank
            lee_tdp_bram u_ram (
                .clk(clk),
                .we_a(m_we[st][bk][0]), .addr_a(m_addr[st][bk][0]), .din_a(m_din[st][bk][0]), .dout_a(m_dout[st][bk][0]),
                .we_b(m_we[st][bk][1]), .addr_b(m_addr[st][bk][1]), .din_b(m_din[st][bk][1]), .dout_b(m_dout[st][bk][1])
            );
        end
    end

    // ---------------------------------------------------------------- F4: BRAM read, twiddle ROM
    logic       f4_v, f4_last, f4_iv;
    logic [2:0] f4_l;
    logic [1:0] f4_mode;
    logic [9:0] f4_x [4];
    logic       f4_use[4], f4_bank[4], f4_port[4];
    logic [11:0] f4_w1, f4_w2;
    always_ff @(posedge clk) begin
        f4_v <= rst_n && f3_v; f4_last <= f3_last; f4_l <= f3_l; f4_iv <= f3_iv; f4_mode <= f3_mode;
        for (int s = 0; s < 4; s++) begin
            f4_x[s] <= f3_x[s]; f4_use[s] <= f3_use[s]; f4_bank[s] <= f3_bank[s]; f4_port[s] <= f3_port[s];
        end
        f4_w1 <= TW_ROM[f3_k1];
        f4_w2 <= TW_ROM[f3_k2];
    end

    // ---------------------------------------------------------------- F5: output select -> unifiedBUT
    logic       f5_v, f5_last, f5_iv;
    logic [2:0] f5_l;
    logic [1:0] f5_mode;
    logic [9:0] f5_x [4];
    logic [11:0] f5_c [4], f5_w1, f5_w2;
    always_ff @(posedge clk) begin
        logic [1:0] rs;
        rs = f4_l[0] ? set_scr : set_in;
        f5_v <= rst_n && f4_v; f5_last <= f4_last; f5_l <= f4_l; f5_iv <= f4_iv; f5_mode <= f4_mode;
        for (int s = 0; s < 4; s++) begin
            f5_x[s] <= f4_x[s];
            f5_c[s] <= f4_use[s] ? m_dout[rs][f4_bank[s]][f4_port[s]] : 12'd0;
        end
        f5_w1 <= f4_w1; f5_w2 <= f4_w2;
    end

    logic [11:0] bo [4];
    logic bo_v;
    fast_but_dual #(.SHARED(1)) u_but (                         // radix-2 layers
        .clk(clk), .rst_n(rst_n), .vin(f5_v && f5_mode != R6), .inv(f5_iv), .mode(f5_mode),
        .A(f5_c[0]), .B(f5_c[1]), .C(f5_c[2]), .D(f5_c[3]), .W1(f5_w1), .W2(f5_w2),
        .vout(bo_v), .Ao(bo[0]), .Bo(bo[1]), .Co(bo[2]), .Do(bo[3])
    );
    logic [11:0] r6r [6], r6b [3];                              // radix-6 layer
    r6_unit u_r6 (
        .clk(clk), .inv(f5_iv), .h(f5_x[0] >= 10'd384), .x0(f5_c[0]), .x1(f5_c[1]), .x2(f5_c[2]),
        .r0(r6r[0]), .r1(r6r[1]), .r2(r6r[2]), .r3(r6r[3]), .r4(r6r[4]), .r5(r6r[5]),
        .rb3(r6b[0]), .rb4(r6b[1]), .rb5(r6b[2])
    );

    // metadata delay line: write back at tap 4 (radix-2) or, for R6, 9 (NTT) / 10 (INTT) cycles after
    // F5 (half 0 at the tap with r0..r2, half 1 one cycle later with rb3..rb5).
    // md_pipe[k-1] lines up with the PE's cycle-k register; the layer barrier keeps modes apart.
    typedef struct packed { logic v, last, iv; logic [2:0] l; logic [1:0] mode; logic [39:0] x; } meta_t;
    meta_t md_pipe [11];
    always_ff @(posedge clk) begin
        md_pipe[0] <= '{v: rst_n && f5_v, last: f5_last, iv: f5_iv, l: f5_l, mode: f5_mode,
                        x: {f5_x[3], f5_x[2], f5_x[1], f5_x[0]}};
        for (int s = 1; s < 11; s++) md_pipe[s] <= rst_n ? md_pipe[s-1] : '0;
    end
    meta_t wb;
    assign wb       = (md_pipe[10].v && md_pipe[10].mode == R6 &&  md_pipe[10].iv) ? md_pipe[10] :
                      (md_pipe[9].v && md_pipe[9].mode == R6 && !md_pipe[9].iv) ? md_pipe[9] :
                      (md_pipe[3].mode == R2)                                   ? md_pipe[3] : '0;
    wire        wb_r6 = wb.v && wb.mode == R6;
    wire        wb_h  = wb.x[9:0] >= 10'd384;
    logic [11:0] wd [4];
    always_comb begin
        if (!wb_r6)    wd = '{bo[0], bo[1], bo[2], bo[3]};
        else if (wb_h) wd = '{r6b[0], r6b[1], r6b[2], 12'd0};
        else           wd = '{r6r[0], r6r[1], r6r[2], 12'd0};
    end
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && (wb.v && !wb_r6) !== bo_v) $fatal(1, "PE valid and write-back metadata disagree");
    // synthesis translate_on
    assign wb_valid = wb.v;
    assign wb_last  = wb.v && wb.last;

    // ---------------------------------------------------------------- write-back + host + read ports
    // write-back register: crossbar result per bank and port, plus the set it goes to
    logic        w_we  [2][2];
    logic [8:0]  w_addr[2][2];
    logic [11:0] w_din [2][2];
    logic [1:0]  w_set;
    always_ff @(posedge clk) begin
        logic [1:0] wm;
        logic [1:0] cnt [2];
        logic [2:0] n;
        for (int bk = 0; bk < 2; bk++)
            for (int p = 0; p < 2; p++) w_we[bk][p] <= 1'b0;
        w_set <= wb.l[0] ? set_in : set_scr;
        if (rst_n && wb.v) begin
            wm = l_wmap(wb.iv, wb.l);
            n  = wb_r6 ? 3'd3 : 3'd4;
            cnt[0] = 0; cnt[1] = 0;
            for (int s = 0; s < 4; s++) begin
                logic [9:0] x;
                logic bk;
                x  = wb.x[10*s +: 10];
                bk = map_bank(wm, x);
                if (s < n) begin
                    w_we  [bk][cnt[bk][0]] <= 1'b1;
                    w_addr[bk][cnt[bk][0]] <= map_addr(wm, x);
                    w_din [bk][cnt[bk][0]] <= wd[s];
                    cnt[bk] = cnt[bk] + 2'd1;
                end
            end
        end
    end

    // host access to set s is allowed while the running job does not use it
    wire host_w_ok = !busy || (NSETS == 3 && host_wset != iset_q);
    wire host_r_ok = !busy || (NSETS == 3 && host_rset != iset_q);
    always_comb begin
        logic [1:0] rs;
        for (int st = 0; st < NSETS; st++)
            for (int bk = 0; bk < 2; bk++)
                for (int p = 0; p < 2; p++) begin
                    m_we[st][bk][p] = 1'b0; m_addr[st][bk][p] = '0; m_din[st][bk][p] = '0;
                end
        // reads issued in F4 from the F3 registers
        if (f3_v) begin
            rs = f3_l[0] ? set_scr : set_in;
            for (int s = 0; s < 4; s++)
                if (f3_use[s]) m_addr[rs][f3_bank[s]][f3_port[s]] = f3_addr[s];
        end
        // writes of the butterfly outputs, one cycle after write-back (w_* registers)
        for (int bk = 0; bk < 2; bk++)
            for (int p = 0; p < 2; p++)
                if (w_we[bk][p]) begin
                    m_we  [w_set][bk][p] = 1'b1;
                    m_addr[w_set][bk][p] = w_addr[bk][p];
                    m_din [w_set][bk][p] = w_din[bk][p];
                end
        // host access: load set host_wset, unload set host_rset (6 layers -> the result is back in iset)
        if (host_w_ok && HOST_LANES == 1 && host_we) begin
            m_we  [host_wset][^host_waddr][0] = 1'b1;
            m_addr[host_wset][^host_waddr][0] = host_waddr[9:1];
            m_din [host_wset][^host_waddr][0] = host_wdata[11:0];
        end
        if (host_r_ok && HOST_LANES == 1 && host_re) m_addr[host_rset][^host_raddr][1] = host_raddr[9:1];
        if (HOST_LANES == 4) begin
            // lane k: bank = parity(m) ^ (k is 1 or 2), port = k[1], address = {m, k[1]}
            for (int k = 0; k < 4; k++) begin
                logic bk, pt;
                pt = k[1];
                if (host_w_ok && host_we) begin
                    bk = (^host_waddr[9:2]) ^ (k[0] ^ k[1]);
                    m_we  [host_wset][bk][pt] = 1'b1;
                    m_addr[host_wset][bk][pt] = {host_waddr[9:2], pt};
                    m_din [host_wset][bk][pt] = host_wdata[12*k +: 12];
                end
                if (host_r_ok && host_re) begin
                    bk = (^host_raddr[9:2]) ^ (k[0] ^ k[1]);
                    m_addr[host_rset][bk][pt] = {host_raddr[9:2], pt};
                end
            end
        end
    end
    logic host_bank_q, host_rset_q;
    if (HOST_LANES == 1) begin : g_host1
        always_ff @(posedge clk) begin
            host_bank_q <= ^host_raddr;
            host_rset_q <= host_rset;
            host_rdata  <= m_dout[host_rset_q][host_bank_q][1];
        end
    end else begin : g_host4
        always_ff @(posedge clk) begin
            host_bank_q <= ^host_raddr[9:2];
            host_rset_q <= host_rset;
            for (int k = 0; k < 4; k++)
                host_rdata[12*k +: 12] <= m_dout[host_rset_q][host_bank_q ^ (k[0] ^ k[1])][k[1]];
        end
        // synthesis translate_off
        always_ff @(posedge clk) if (rst_n && host_we && host_re && host_wset == host_rset)
            $fatal(1, "HOST_LANES=4: host_we and host_re on the same set in the same cycle");
        always_ff @(posedge clk) if (rst_n && ((host_we && host_waddr[1:0] != 2'd0) || (host_re && host_raddr[1:0] != 2'd0)))
            $fatal(1, "HOST_LANES=4: host address not a multiple of 4");
        // synthesis translate_on
    end

    // synthesis translate_off
    initial if (NSETS != 2 && NSETS != 3) $fatal(1, "r6_core: NSETS must be 2 or 3");
    // a host access the core would drop: the set is in use by the running job
    always_ff @(posedge clk) if (rst_n && ((host_we && !host_w_ok) || (host_re && !host_r_ok)))
        $fatal(1, "r6_core: host %s set %0d while the running job uses it", host_we && !host_w_ok ? "writes" : "reads",
               host_we && !host_w_ok ? host_wset : host_rset);
    // a host access must never meet a write-back on the same set (done waits for the last one)
    always_ff @(posedge clk) if (rst_n && (w_we[0][0] || w_we[0][1] || w_we[1][0] || w_we[1][1]) &&
                                 ((host_we && host_w_ok && host_wset == w_set) || (host_re && host_r_ok && host_rset == w_set)))
        $fatal(1, "r6_core: host port on set %0d during a core write-back", w_set);
    always_ff @(posedge clk) if (rst_n) begin : chk
        int c [2][2];
        c = '{default: 0};
        // at most 2 accesses per BRAM per cycle is guaranteed by construction; flag overflow
        for (int st = 0; st < NSETS; st++) for (int bk = 0; bk < 2; bk++)
            if (m_we[st][bk][0] && m_we[st][bk][1] && m_addr[st][bk][0] == m_addr[st][bk][1])
                $fatal(1, "write collision set %0d bank %0d", st, bk);
    end
    // synthesis translate_on
endmodule
