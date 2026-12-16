`timescale 1ns/1ps
// NTRU+768 fused core: radix-6, radix-8 and radix-4 passes.
// Four-lane host addresses start on a four-coefficient boundary. Lane k uses
// bits 12*k +: 12; the top level (FuseNTT_top) adds the four padding bits per pin lane.
module ntru768_fused_core #(
    parameter int HOST_LANES = 4,
    parameter int NSETS = 2,
    parameter bit FUSE_EARLY = 1,
    parameter bit FUSE_LATE = 1,
    parameter bit FUSE_MID = 1,
    parameter bit FUSE_TRIPLE = 1
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic        inv,           // 0 = NTT, 1 = INTT
    input  logic [1:0]  iset, oset,
    output logic        busy,
    output logic        done,
    input  logic        host_we,
    input  logic [1:0]  host_wset,
    input  logic [9:0]  host_waddr,
    input  logic [12*HOST_LANES-1:0] host_wdata,
    input  logic        host_re,
    input  logic [1:0]  host_rset,
    input  logic [9:0]  host_raddr,
    output logic [12*HOST_LANES-1:0] host_rdata     // valid two cycles after host_re
);
    `include "lee_twiddle_rom.svh"
    localparam logic [2:0] R2 = 3'd0, R3 = 3'd1, TRI = 3'd2, R6 = 3'd3, R4 = 3'd4, R8 = 3'd5;
    localparam bit USE_R4_PIPELINE = FUSE_LATE || FUSE_MID;
    // The triple substitutes for the stride-64 pass plus the stride-32/16 pair.
    localparam bit TRIPLE = FUSE_TRIPLE && FUSE_EARLY && FUSE_LATE && FUSE_MID;
    localparam int LAYERS = 7 - int'(FUSE_EARLY) - int'(FUSE_LATE) - int'(FUSE_MID) - int'(TRIPLE);
    localparam logic [2:0] LAST_LAYER = 3'(LAYERS - 1);
    localparam logic [2:0] FIRST_R2 = FUSE_EARLY ? 3'd1 : 3'd2;
    localparam logic [2:0] MID_FORWARD_LAYER = FIRST_R2 + 3'd1;
    localparam logic [2:0] MID_INVERSE_LAYER = FUSE_LATE ? 3'd1 : 3'd2;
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
    function automatic logic [2:0] l_mode(input logic iv, input logic [2:0] l);
        if (!iv) begin
            if (l == 0) return FUSE_EARLY ? R6 : TRI;
            if (!FUSE_EARLY && l == 1) return R3;
            if (FUSE_LATE && l == LAST_LAYER) return R4;
            if (TRIPLE && l == FIRST_R2) return R8;
            if (FUSE_MID && !TRIPLE && l == MID_FORWARD_LAYER) return R4;
        end else begin
            if (l == LAST_LAYER) return FUSE_EARLY ? R6 : TRI;
            if (!FUSE_EARLY && l == LAST_LAYER - 3'd1) return R3;
            if (FUSE_LATE && l == 0) return R4;
            if (TRIPLE && l == 3'd1) return R8;
            if (FUSE_MID && !TRIPLE && l == MID_INVERSE_LAYER) return R4;
        end
        return R2;
    endfunction
    function automatic logic [1:0] l_rmap(input logic iv, input logic [2:0] l);
        return (l_mode(iv, l) == R3) ? (iv ? MF2 : MF) : MP;
    endfunction
    function automatic logic [1:0] l_wmap(input logic iv, input logic [2:0] l);
        return (l == LAST_LAYER) ? MP : l_rmap(iv, l + 3'd1);
    endfunction
    function automatic logic [8:0] l_nops(input logic iv, input logic [2:0] l);
        case (l_mode(iv, l))
            R3, R6: return 9'd256;
            default: return 9'd192;
        endcase
    endfunction

    // ---------------------------------------------------------------- state
    logic       run, iv_q, fin;
    logic [1:0] set_in, set_out;

    logic [2:0] layer;
    logic [8:0] j;
    wire        r8_active = TRIPLE && run && (l_mode(iv_q, layer) == R8);
    logic [1:0] r8_read_phase;
    wire        issue = run && (j < l_nops(iv_q, layer)) &&
                        (!r8_active || r8_read_phase != 2);

    // Two four-coefficient reads, then one free cycle for each eight-value group.
    always_ff @(posedge clk) begin
        if (!rst_n || !r8_active || j == 9'd192) r8_read_phase <= '0;
        else r8_read_phase <= (r8_read_phase == 2) ? 2'd0 : (r8_read_phase + 2'd1);
    end
    wire        wb_last;
    wire        wb_valid;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            run <= 1'b0; busy <= 1'b0; done <= 1'b0; layer <= '0; j <= '0; iv_q <= 1'b0;
            fin <= 1'b0; set_in <= '0; set_out <= 2'd1;
        end else begin
            done <= 1'b0;
            fin <= 1'b0;
            // Hold busy until the registered final write has reached the memory.
            if (fin) begin busy <= 1'b0; done <= 1'b1; end
            if (!busy && start) begin
                run <= 1'b1; busy <= 1'b1; iv_q <= inv; layer <= '0; j <= '0;
                set_in <= iset; set_out <= oset;
            end else if (run) begin
                if (issue) j <= j + 9'd1;
                if (wb_valid && wb_last) begin           // layer barrier: last write committed
                    if (layer == LAST_LAYER) begin run <= 1'b0; fin <= 1'b1; end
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
    logic [2:0] f2_mode;
    logic [9:0] f2_x [4];
    logic [2:0] f2_n;                     // number of coefficients (2, 3, 4)
    logic [7:0] f2_k1, f2_k2, f2_k3, f2_k4;
    always_ff @(posedge clk) begin
        logic [2:0] md, lg, r2_layer;
        logic [9:0] b0, blk, off, i, d;
        logic mid_pair;
        md = l_mode(f1_iv, f1_l);
        f2_v <= rst_n && f1_v; f2_last <= f1_last; f2_l <= f1_l; f2_iv <= f1_iv; f2_mode <= md;
        for (int s = 0; s < 4; s++) f2_x[s] <= '0;
        f2_k2 <= '0; f2_k3 <= '0; f2_k4 <= '0;
        case (md)
            TRI: begin
                f2_x[0] <= {f1_j, 1'b0};         f2_x[1] <= {f1_j, 1'b0} + 10'd384;
                f2_x[2] <= {f1_j, 1'b0} + 10'd1; f2_x[3] <= {f1_j, 1'b0} + 10'd385;
                f2_n <= 3'd4;
                f2_k1 <= f1_iv ? 8'd192 : 8'd1;
                f2_k2 <= f1_iv ? 8'd192 : 8'd1;
            end
            R3: begin
                i = (f1_j[7] ? 10'd384 : 10'd0) + {3'd0, f1_j[6:0]};
                f2_x[0] <= i; f2_x[1] <= i + 10'd128; f2_x[2] <= i + 10'd256;
                f2_n <= 3'd3;
                f2_k1 <= f1_iv ? (8'd4 - {6'd0, f1_j[7], 1'b0}) : (8'd2 + {6'd0, f1_j[7], 1'b0});
                f2_k2 <= f1_iv ? (8'd5 - {6'd0, f1_j[7], 1'b0}) : (8'd3 + {6'd0, f1_j[7], 1'b0});
            end
            R4: begin
                mid_pair = FUSE_MID && !TRIPLE &&
                           (f1_iv ? f1_l == MID_INVERSE_LAYER : f1_l == MID_FORWARD_LAYER);
                // A group has two addresses in each parity bank. Both stride
                // pairs use the same lane order and butterfly pipeline.
                if (mid_pair) begin
                    blk = {5'd0, f1_j[8:4]};
                    i = {f1_j[7:4], 2'b00, f1_j[3:0]};
                    f2_x[0] <= i; f2_x[1] <= i | 10'd32;
                    f2_x[2] <= i | 10'd16; f2_x[3] <= i | 10'd48;
                    f2_k1 <= f1_iv ? (8'd47 - (8'(blk) << 1)) : (8'd12 + 8'(blk));
                    f2_k2 <= f1_iv ? (8'd46 - (8'(blk) << 1)) : (8'd12 + 8'(blk));
                    f2_k3 <= f1_iv ? (8'd23 - 8'(blk)) : (8'd24 + (8'(blk) << 1));
                    f2_k4 <= f1_iv ? (8'd23 - 8'(blk)) : (8'd25 + (8'(blk) << 1));
                end else begin
                    blk = {3'd0, f1_j[8:2]};
                    i = (blk << 4) | {8'd0, f1_j[1:0]};
                    f2_x[0] <= i; f2_x[1] <= i + 10'd8;
                    f2_x[2] <= i + 10'd4; f2_x[3] <= i + 10'd12;
                    f2_k1 <= f1_iv ? (8'd191 - (8'(blk) << 1)) : (8'd48 + 8'(blk));
                    f2_k2 <= f1_iv ? (8'd190 - (8'(blk) << 1)) : (8'd48 + 8'(blk));
                    f2_k3 <= f1_iv ? (8'd95 - 8'(blk)) : (8'd96 + (8'(blk) << 1));
                    f2_k4 <= f1_iv ? (8'd95 - 8'(blk)) : (8'd97 + (8'(blk) << 1));
                end
                f2_n <= 3'd4;
            end
            R8: begin
                // j[0] is the half; j[7:1] is the group. Each half is balanced across both banks.
                i = {f1_j[7:5], f1_j[0], 2'b00, f1_j[4:1]};
                f2_x[0] <= i; f2_x[1] <= i | 10'd16;
                f2_x[2] <= i | 10'd32; f2_x[3] <= i | 10'd48;
                f2_n <= 3'd4;
                f2_k1 <= '0;
            end
            R6: begin                                                   // half f1_j[0] of group f1_j[7:1]
                i = {3'd0, f1_j[7:1]} + (f1_j[0] ? 10'd384 : 10'd0);
                f2_x[0] <= i; f2_x[1] <= i + 10'd128; f2_x[2] <= i + 10'd256; f2_n <= 3'd3;
                f2_k1 <= '0;
            end
            default: begin
                // The twiddle schedule is indexed by the original radix-2
                // layers, so account for each earlier fused pass.
                r2_layer = f1_iv
                    ? (f1_l + 3'(FUSE_LATE) + 3'(FUSE_MID && f1_l > MID_INVERSE_LAYER))
                    : (f1_l - FIRST_R2 + 3'(FUSE_MID && f1_l > MID_FORWARD_LAYER));
                lg = f1_iv ? (3'd2 + r2_layer) : (3'd6 - r2_layer);
                d   = 10'd1 << lg;
                b0  = {f1_j, 1'b0};
                blk = b0 >> lg;
                off = b0 & (d - 10'd1);
                i   = (blk << (lg + 3'd1)) | off;
                f2_x[0] <= i; f2_x[1] <= i + d; f2_x[2] <= i + 10'd1; f2_x[3] <= i + d + 10'd1; f2_n <= 3'd4;
                f2_k1 <= f1_iv ? 8'((10'd192 >> r2_layer) - 10'd1 - blk) : 8'((10'd6 << r2_layer) + blk);
                f2_k2 <= f1_iv ? 8'((10'd192 >> r2_layer) - 10'd1 - blk) : 8'((10'd6 << r2_layer) + blk);
            end
        endcase
    end

    // ---------------------------------------------------------------- F3: bank / port mapping
    logic       f3_v, f3_last, f3_iv;
    logic [2:0] f3_l;
    logic [2:0] f3_mode;
    logic [9:0] f3_x  [4];
    logic       f3_use[4], f3_bank[4], f3_port[4];
    logic [8:0] f3_addr[4];
    logic [7:0] f3_k1, f3_k2, f3_k3, f3_k4;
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
        f3_k3 <= f2_k3; f3_k4 <= f2_k4;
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
    logic [2:0] f4_mode;
    logic [9:0] f4_x [4];
    logic       f4_use[4], f4_bank[4], f4_port[4];
    logic [11:0] f4_w1, f4_w2, f4_w3, f4_w4;
    always_ff @(posedge clk) begin
        f4_v <= rst_n && f3_v; f4_last <= f3_last; f4_l <= f3_l; f4_iv <= f3_iv; f4_mode <= f3_mode;
        for (int s = 0; s < 4; s++) begin
            f4_x[s] <= f3_x[s]; f4_use[s] <= f3_use[s]; f4_bank[s] <= f3_bank[s]; f4_port[s] <= f3_port[s];
        end
        f4_w1 <= TW_ROM[f3_k1];
        f4_w2 <= TW_ROM[f3_k2];
    end
    dec_secondary_twiddles u_secondary_twiddles (
        .clk(clk), .address0(f3_k3), .address1(f3_k4),
        .data0(f4_w3), .data1(f4_w4)
    );

    // ---------------------------------------------------------------- F5: output select -> unifiedBUT
    logic       f5_v, f5_last, f5_iv;
    logic [2:0] f5_l;
    logic [2:0] f5_mode;
    logic [9:0] f5_x [4];
    logic [11:0] f5_c [4], f5_w1, f5_w2, f5_w3, f5_w4;
    always_ff @(posedge clk) begin
        logic [1:0] rs;
        rs = f4_l[0] ? set_out : set_in;
        f5_v <= rst_n && f4_v; f5_last <= f4_last; f5_l <= f4_l; f5_iv <= f4_iv; f5_mode <= f4_mode;
        for (int s = 0; s < 4; s++) begin
            f5_x[s] <= f4_x[s];
            f5_c[s] <= f4_use[s] ? m_dout[rs][f4_bank[s]][f4_port[s]] : 12'd0;
        end
        f5_w1 <= f4_w1; f5_w2 <= f4_w2;
        f5_w3 <= f4_w3; f5_w4 <= f4_w4;
    end

    logic [11:0] bo [4];
    logic bo_v;
    logic [11:0] r4_out [4];
    logic r4_valid;
    logic r8_pe_valid, r8_write_valid, r8_write_last;
    logic [9:0] r8_write_address [4];
    logic [11:0] r8_pe_data [8], r8_pe_twiddle [4], r8_write_data [4];
    if (TRIPLE) begin : g_triple
        r8_schedule u_schedule (
            .clk(clk), .rst_n(rst_n), .active(r8_active), .inverse(iv_q),
            .load_valid(f5_v && f5_mode == R8), .load_last(f5_last),
            .load_address(f5_x[0]), .load_data(f5_c),
            .pe_valid(r8_pe_valid), .pe_data(r8_pe_data), .pe_twiddle(r8_pe_twiddle),
            .lo_valid(bo_v), .hi_valid(r4_valid), .lo_data(bo), .hi_data(r4_out),
            .write_valid(r8_write_valid), .write_last(r8_write_last),
            .write_address(r8_write_address), .write_data(r8_write_data)
        );
    end else begin : g_no_triple
        assign r8_pe_valid = 1'b0;
        assign r8_write_valid = 1'b0;
        assign r8_write_last = 1'b0;
        for (genvar lane = 0; lane < 8; lane++) assign r8_pe_data[lane] = 12'd0;
        for (genvar lane = 0; lane < 4; lane++) begin : g_no_data
            assign r8_pe_twiddle[lane] = 12'd0;
            assign r8_write_address[lane] = 10'd0;
            assign r8_write_data[lane] = 12'd0;
        end
    end
    logic pe1_r8_valid_q;
    logic [11:0] pe1_r8_coeff_q [4], pe1_r8_twiddle_q [2];
    // Both R8 arithmetic units return on the same cycle.
    always_ff @(posedge clk) begin
        pe1_r8_valid_q <= rst_n && r8_active && r8_pe_valid;
        for (int lane = 0; lane < 4; lane++) pe1_r8_coeff_q[lane] <= r8_pe_data[lane];
        for (int pair = 0; pair < 2; pair++) pe1_r8_twiddle_q[pair] <= r8_pe_twiddle[pair];
    end
    wire inv_r4 = USE_R4_PIPELINE && (f5_mode == R4) && f5_iv;
    fast_but_dual #(.SHARED(1)) u_but (
        .clk(clk), .rst_n(rst_n),
        .vin(r8_active ? pe1_r8_valid_q : (f5_v && (!FUSE_EARLY || f5_mode != R6))),
        .inv(r8_active ? iv_q : f5_iv), .mode(FUSE_EARLY ? 2'd0 : f5_mode[1:0]),
        .A(r8_active ? pe1_r8_coeff_q[0] : f5_c[0]),
        .B(r8_active ? pe1_r8_coeff_q[1] : (inv_r4 ? f5_c[2] : f5_c[1])),
        .C(r8_active ? pe1_r8_coeff_q[2] : (inv_r4 ? f5_c[1] : f5_c[2])),
        .D(r8_active ? pe1_r8_coeff_q[3] : f5_c[3]),
        .W1(r8_active ? pe1_r8_twiddle_q[0] : f5_w1), .W2(r8_active ? pe1_r8_twiddle_q[1] : f5_w2),
        .vout(bo_v), .Ao(bo[0]), .Bo(bo[1]), .Co(bo[2]), .Do(bo[3])
    );
    logic [11:0] r6r [6], r6b [3];
    if (FUSE_EARLY) begin : g_fuse_early
        r6_unit u_r6 (
            .clk(clk), .inv(f5_iv), .h(f5_x[0] >= 10'd384), .x0(f5_c[0]), .x1(f5_c[1]), .x2(f5_c[2]),
            .r0(r6r[0]), .r1(r6r[1]), .r2(r6r[2]), .r3(r6r[3]), .r4(r6r[4]), .r5(r6r[5]),
            .rb3(r6b[0]), .rb4(r6b[1]), .rb5(r6b[2])
        );
    end else begin : g_no_fuse_early
        for (genvar s = 0; s < 6; s++) assign r6r[s] = 12'd0;
        for (genvar s = 0; s < 3; s++) assign r6b[s] = 12'd0;
    end

    // Align each write with its PE latency. Cycles after F5 are 4 for R2/TRI,
    // 7/8 for R3, 9 for R4 and 10/11 for the R6 NTT/INTT half-groups.
    // Each layer drains before the next one issues.
    typedef struct packed { logic v, last, iv; logic [2:0] l; logic [2:0] mode; logic [39:0] x; } meta_t;
    meta_t md_pipe [11];
    always_ff @(posedge clk) begin
        md_pipe[0] <= '{v: rst_n && f5_v, last: f5_last, iv: f5_iv, l: f5_l, mode: f5_mode,
                        x: {f5_x[3], f5_x[2], f5_x[1], f5_x[0]}};
        for (int s = 1; s < 11; s++) md_pipe[s] <= rst_n ? md_pipe[s-1] : '0;
    end
    if (USE_R4_PIPELINE) begin : g_fuse_late
        logic [11:0] w3_delay [4], w4_delay [4];
        always_ff @(posedge clk) begin
            w3_delay[0] <= f5_w3; w4_delay[0] <= f5_w4;
            for (int s = 1; s < 4; s++) begin
                w3_delay[s] <= w3_delay[s-1]; w4_delay[s] <= w4_delay[s-1];
            end
        end

        logic pe2_valid_q;
        logic [11:0] pe2_coeff_q [4], pe2_twiddle_q [2];
        // Register after the R8/R4 operand selection. Cross the middle
        // coefficients on the R4 path so the second pass sees its two pairs.
        always_ff @(posedge clk) begin
            pe2_valid_q <= rst_n && (r8_active ? r8_pe_valid : (bo_v && md_pipe[3].mode == R4));
            pe2_coeff_q[0] <= r8_active ? r8_pe_data[4] : bo[0];
            pe2_coeff_q[1] <= r8_active ? r8_pe_data[5] : bo[2];
            pe2_coeff_q[2] <= r8_active ? r8_pe_data[6] : bo[1];
            pe2_coeff_q[3] <= r8_active ? r8_pe_data[7] : bo[3];
            pe2_twiddle_q[0] <= r8_active ? r8_pe_twiddle[2] : w3_delay[3];
            pe2_twiddle_q[1] <= r8_active ? r8_pe_twiddle[3] : w4_delay[3];
        end
        fast_but_dual #(.SHARED(1)) u_second (
            .clk(clk), .rst_n(rst_n), .vin(pe2_valid_q),
            .inv(iv_q), .mode(2'd0),
            .A(pe2_coeff_q[0]), .B(pe2_coeff_q[1]), .C(pe2_coeff_q[2]), .D(pe2_coeff_q[3]),
            .W1(pe2_twiddle_q[0]), .W2(pe2_twiddle_q[1]),
            .vout(r4_valid), .Ao(r4_out[0]), .Bo(r4_out[1]), .Co(r4_out[2]), .Do(r4_out[3])
        );
    end else begin : g_no_fuse_late
        assign r4_valid = 1'b0;
        for (genvar s = 0; s < 4; s++) assign r4_out[s] = 12'd0;
    end

    meta_t wb, wb_r8;
    assign wb_r8 = '{v:r8_write_valid, last:r8_write_last, iv:iv_q, l:layer, mode:R8,
                     x:{r8_write_address[3], r8_write_address[2], r8_write_address[1], r8_write_address[0]}};
    assign wb       = r8_active ? wb_r8 : (FUSE_EARLY && md_pipe[10].v && md_pipe[10].mode == R6 &&  md_pipe[10].iv) ? md_pipe[10] :
                      (FUSE_EARLY && md_pipe[9].v && md_pipe[9].mode == R6 && !md_pipe[9].iv) ? md_pipe[9] :
                      (USE_R4_PIPELINE && md_pipe[8].v && md_pipe[8].mode == R4) ? md_pipe[8] :
                      (!FUSE_EARLY && md_pipe[7].v && md_pipe[7].mode == R3 && md_pipe[7].iv) ? md_pipe[7] :
                      (!FUSE_EARLY && md_pipe[6].v && md_pipe[6].mode == R3 && !md_pipe[6].iv) ? md_pipe[6] :
                      (md_pipe[3].mode == R2 || md_pipe[3].mode == TRI) ? md_pipe[3] : '0;
    wire        wb_r6 = FUSE_EARLY && wb.v && wb.mode == R6;
    wire        wb_h  = wb.x[9:0] >= 10'd384;
    logic [11:0] wd [4];
    always_comb begin
        if (r8_active) wd = r8_write_data;
        else if (USE_R4_PIPELINE && wb.mode == R4) begin
            if (wb.iv) wd = '{r4_out[0], r4_out[1], r4_out[2], r4_out[3]};
            else       wd = '{r4_out[0], r4_out[2], r4_out[1], r4_out[3]};
        end
        else if (!wb_r6) wd = '{bo[0], bo[1], bo[2], bo[3]};
        else if (wb_h) wd = '{r6b[0], r6b[1], r6b[2], 12'd0};
        else           wd = '{r6r[0], r6r[1], r6r[2], 12'd0};
    end
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n) begin
        logic first_valid;
        first_valid = (md_pipe[3].v && md_pipe[3].mode != R3 && md_pipe[3].mode != R6)
                    || (!FUSE_EARLY && md_pipe[6].v && md_pipe[6].mode == R3 && !md_pipe[6].iv)
                    || (!FUSE_EARLY && md_pipe[7].v && md_pipe[7].mode == R3 && md_pipe[7].iv);
        if (!r8_active && (first_valid !== bo_v || (wb.v && wb.mode == R4) !== r4_valid))
            $fatal(1, "PE valid and write-back metadata disagree");
    end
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
        w_set <= wb.l[0] ? set_in : set_out;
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
    wire host_w_ok = !busy || (NSETS == 3 && host_wset != set_in && host_wset != set_out);
    wire host_r_ok = !busy || (NSETS == 3 && host_rset != set_in && host_rset != set_out);
    always_comb begin
        logic [1:0] rs;
        for (int st = 0; st < NSETS; st++)
            for (int bk = 0; bk < 2; bk++)
                for (int p = 0; p < 2; p++) begin
                    m_we[st][bk][p] = 1'b0; m_addr[st][bk][p] = '0; m_din[st][bk][p] = '0;
                end
        // reads issued in F4 from the F3 registers
        if (f3_v) begin
            rs = f3_l[0] ? set_out : set_in;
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
        // The host selects a physical set. The three-pass result is in set_out.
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
    logic host_bank_q;
    logic [1:0] host_rset_q;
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
    initial if (!TRIPLE) $fatal(1, "r6_core: overlap requires the three-pass schedule");
    always_ff @(posedge clk) if (rst_n && start &&
        (iset == oset || int'(iset) >= NSETS || int'(oset) >= NSETS))
        $fatal(1, "r6_core: invalid physical memory selection");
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
