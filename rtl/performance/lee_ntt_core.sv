`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// Mixed-radix NTT/INTT core of Lee et al. (TCHES 2026), reproduced for NTRU+768.
//   * coefficient memory: 4 true-dual-port BRAMs = 2 ping-pong sets x 2 banks (384 x 12).
//     Layer L reads set L%2 and writes set (L+1)%2.
//   * bank selection sigma (Sec. 5): parity(x) for radix-2 / trinomial layers,
//     x[7] (dN = 7) for radix-3 layers. The write map of a layer is the read map of
//     the next one, so no coefficient reordering is needed.
//     Deviation: the INTT radix-3 layer uses x[7]^x[0]; x[7] alone gives a 4-way write
//     conflict at the INTT radix-2 (d=64) -> radix-3 boundary (not covered by the paper).
//   * one input set per cycle: 2 radix-2 butterflies, 1 radix-3 or 1 trinomial butterfly.
//   * 5-cycle descriptor front end (counter, address gen, bank/port map, BRAM read,
//     output select) + 15-cycle unifiedBUT; the next layer starts after the last write.
//     Core latency = sum(ops) + 20 * 7 = 1,740 cycles for NTRU+768.
// Host port (idle only): load coefficients into set 0, read results from set 1.
// -----------------------------------------------------------------------------
module lee_ntt_core (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic        inv,           // 0 = NTT, 1 = INTT
    output logic        busy,
    output logic        done,
    input  logic        host_we,
    input  logic [9:0]  host_waddr,
    input  logic [11:0] host_wdata,
    input  logic        host_re,
    input  logic [9:0]  host_raddr,
    output logic [11:0] host_rdata     // valid two cycles after host_re
);
    `include "lee_twiddle_rom.svh"
    localparam logic [1:0] R2 = 2'd0, R3 = 2'd1, TRI = 2'd2;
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
        if (!iv) return (l == 0) ? TRI : (l == 1) ? R3 : R2;
        else     return (l == 6) ? TRI : (l == 5) ? R3 : R2;
    endfunction
    function automatic logic [1:0] l_rmap(input logic iv, input logic [2:0] l);
        return (l_mode(iv, l) == R3) ? (iv ? MF2 : MF) : MP;
    endfunction
    function automatic logic [1:0] l_wmap(input logic iv, input logic [2:0] l);
        return (l == 6) ? MP : l_rmap(iv, l + 3'd1);
    endfunction
    function automatic logic [8:0] l_nops(input logic iv, input logic [2:0] l);
        case (l_mode(iv, l)) TRI: return 9'd384; R3: return 9'd256; default: return 9'd192; endcase
    endfunction

    // ---------------------------------------------------------------- state
    logic       run, iv_q;
    logic [2:0] layer;
    logic [8:0] j;
    wire  [1:0] cur_mode = l_mode(iv_q, layer);
    wire        issue    = run && (j < l_nops(iv_q, layer));
    wire        wb_last;
    wire        wb_valid;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            run <= 1'b0; busy <= 1'b0; done <= 1'b0; layer <= '0; j <= '0; iv_q <= 1'b0;
        end else begin
            done <= 1'b0;
            if (!run && start) begin
                run <= 1'b1; busy <= 1'b1; iv_q <= inv; layer <= '0; j <= '0;
            end else if (run) begin
                if (issue) j <= j + 9'd1;
                if (wb_valid && wb_last) begin           // layer barrier: last write committed
                    if (layer == 3'd6) begin run <= 1'b0; busy <= 1'b0; done <= 1'b1; end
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
            TRI: begin
                f2_x[0] <= {1'b0, f1_j}; f2_x[1] <= {1'b0, f1_j} + 10'd384; f2_n <= 3'd2;
                f2_k1 <= f1_iv ? 8'd192 : 8'd1;
            end
            R3: begin
                i = (f1_j[7] ? 10'd384 : 10'd0) + {3'd0, f1_j[6:0]};
                f2_x[0] <= i; f2_x[1] <= i + 10'd128; f2_x[2] <= i + 10'd256; f2_n <= 3'd3;
                f2_k1 <= f1_iv ? (8'd4 - {6'd0, f1_j[7], 1'b0}) : (8'd2 + {6'd0, f1_j[7], 1'b0});
                f2_k2 <= f1_iv ? (8'd5 - {6'd0, f1_j[7], 1'b0}) : (8'd3 + {6'd0, f1_j[7], 1'b0});
            end
            default: begin
                lg  = f1_iv ? 3'(f1_l + 3'd2) : 3'(4'd8 - {1'b0, f1_l});    // log2(stride)
                d   = 10'd1 << lg;
                b0  = {f1_j, 1'b0};
                blk = b0 >> lg;
                off = b0 & (d - 10'd1);
                i   = (blk << (lg + 3'd1)) | off;
                f2_x[0] <= i; f2_x[1] <= i + d; f2_x[2] <= i + 10'd1; f2_x[3] <= i + d + 10'd1; f2_n <= 3'd4;
                f2_k1 <= f1_iv ? 8'((10'd192 >> f1_l) - 10'd1 - blk) : 8'((10'd6 << (f1_l - 3'd2)) + blk);
                f2_k2 <= f1_iv ? 8'((10'd192 >> f1_l) - 10'd1 - blk) : 8'((10'd6 << (f1_l - 3'd2)) + blk);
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
    logic        m_we  [2][2][2];
    logic [8:0]  m_addr[2][2][2];
    logic [11:0] m_din [2][2][2];
    logic [11:0] m_dout[2][2][2];
    for (genvar st = 0; st < 2; st++) begin : g_set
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
        logic rs;
        rs = f4_l[0];                                   // layer L reads set L % 2
        f5_v <= rst_n && f4_v; f5_last <= f4_last; f5_l <= f4_l; f5_iv <= f4_iv; f5_mode <= f4_mode;
        for (int s = 0; s < 4; s++) begin
            f5_x[s] <= f4_x[s];
            f5_c[s] <= f4_use[s] ? m_dout[rs][f4_bank[s]][f4_port[s]] : 12'd0;
        end
        f5_w1 <= f4_w1; f5_w2 <= f4_w2;
    end

    logic [11:0] bo [4];
    lee_unified_but u_but (
        .clk(clk), .mode(f5_mode), .inv(f5_iv),
        .A(f5_c[0]), .B(f5_c[1]), .C(f5_c[2]), .D(f5_c[3]), .W1(f5_w1), .W2(f5_w2),
        .Ao(bo[0]), .Bo(bo[1]), .Co(bo[2]), .Do(bo[3])
    );

    // metadata delay line alongside the 15-cycle butterfly
    typedef struct packed { logic v, last, iv; logic [2:0] l; logic [1:0] mode; logic [39:0] x; } meta_t;
    meta_t md_pipe [15];
    always_ff @(posedge clk) begin
        md_pipe[0] <= '{v: rst_n && f5_v, last: f5_last, iv: f5_iv, l: f5_l, mode: f5_mode,
                        x: {f5_x[3], f5_x[2], f5_x[1], f5_x[0]}};
        for (int s = 1; s < 15; s++) md_pipe[s] <= rst_n ? md_pipe[s-1] : '0;
    end
    meta_t wb;
    assign wb       = md_pipe[14];
    assign wb_valid = wb.v;
    assign wb_last  = wb.v && wb.last;

    // ---------------------------------------------------------------- write-back + host + read ports
    logic host_rs_q;
    always_comb begin
        logic [1:0] wm;
        logic [1:0] cnt [2];
        logic [2:0] n;
        logic       ws, rs;
        for (int st = 0; st < 2; st++)
            for (int bk = 0; bk < 2; bk++)
                for (int p = 0; p < 2; p++) begin
                    m_we[st][bk][p] = 1'b0; m_addr[st][bk][p] = '0; m_din[st][bk][p] = '0;
                end
        // reads issued in F4 from the F3 registers
        if (f3_v) begin
            rs = f3_l[0];
            for (int s = 0; s < 4; s++)
                if (f3_use[s]) m_addr[rs][f3_bank[s]][f3_port[s]] = f3_addr[s];
        end
        // writes of the butterfly outputs
        if (wb.v) begin
            wm  = l_wmap(wb.iv, wb.l);
            ws  = ~wb.l[0];
            n   = (wb.mode == TRI) ? 3'd2 : (wb.mode == R3) ? 3'd3 : 3'd4;
            cnt[0] = 0; cnt[1] = 0;
            for (int s = 0; s < 4; s++) begin
                logic [9:0] x;
                logic bk;
                x  = wb.x[10*s +: 10];
                bk = map_bank(wm, x);
                if (s < n) begin
                    m_we  [ws][bk][cnt[bk][0]] = 1'b1;
                    m_addr[ws][bk][cnt[bk][0]] = map_addr(wm, x);
                    m_din [ws][bk][cnt[bk][0]] = bo[s];
                    cnt[bk] = cnt[bk] + 2'd1;
                end
            end
        end
        // host access when idle: load set 0, unload set 1 (7 layers -> result in set 1)
        if (!busy) begin
            if (host_we) begin
                m_we  [0][^host_waddr][0] = 1'b1;
                m_addr[0][^host_waddr][0] = host_waddr[9:1];
                m_din [0][^host_waddr][0] = host_wdata;
            end
            if (host_re) m_addr[1][^host_raddr][1] = host_raddr[9:1];
        end
    end
    logic host_bank_q;
    always_ff @(posedge clk) begin
        host_bank_q <= ^host_raddr;
        host_rdata  <= m_dout[1][host_bank_q][1];
    end

    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && wb.v) begin : chk
        int c [2][2];
        c = '{default: 0};
        // at most 2 accesses per BRAM per cycle is guaranteed by construction; flag overflow
        for (int st = 0; st < 2; st++) for (int bk = 0; bk < 2; bk++)
            if (m_we[st][bk][0] && m_we[st][bk][1] && m_addr[st][bk][0] == m_addr[st][bk][1])
                $fatal(1, "write collision set %0d bank %0d", st, bk);
    end
    // synthesis translate_on
endmodule

// 384 x 12 true dual-port BRAM, registered (read-first) outputs.
module lee_tdp_bram (
    input  logic        clk,
    input  logic        we_a, we_b,
    input  logic [8:0]  addr_a, addr_b,
    input  logic [11:0] din_a, din_b,
    output logic [11:0] dout_a, dout_b
);
    (* ram_style = "block" *) logic [11:0] mem [384];
    always_ff @(posedge clk) begin
        if (we_a) mem[addr_a] <= din_a;
        dout_a <= mem[addr_a];
    end
    always_ff @(posedge clk) begin
        if (we_b) mem[addr_b] <= din_b;
        dout_b <= mem[addr_b];
    end
endmodule
