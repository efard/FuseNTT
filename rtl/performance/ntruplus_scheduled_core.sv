`timescale 1ns/1ps
// Scheduled NTRU+ path for N=864 or 1152. The butterfly and twiddle arithmetic
// are shared with the 768 core. Each pass is in-place except the last pass,
// which writes the designated output set so the streaming wrapper can rotate sets.
module ntruplus_scheduled_core #(
    parameter integer N = 864,
    parameter integer NSETS = 2,
    parameter integer CW = $clog2(N)
) (
    input logic clk, rst_n, start, inv,
    input logic [1:0] iset, oset,
    output logic busy, done,
    input logic host_we,
    input logic [1:0] host_wset,
    input logic [CW-1:0] host_waddr,
    input logic [47:0] host_wdata,
    input logic host_re,
    input logic [1:0] host_rset,
    input logic [CW-1:0] host_raddr,
    output logic [47:0] host_rdata
);
    localparam integer AW = $clog2(N / 4);
    localparam integer R3_COUNT = 2;
    localparam integer TAIL = N == 864 ? 3 : 4;
    localparam integer LAST = 4 + R3_COUNT;
    localparam logic [1:0] R2 = 2'd0, R3 = 2'd1, TRI = 2'd2;
    localparam logic [11:0] TRI_INV = 12'd3330; // -rho*2^17 mod q
    `include "ntruplus_twiddles.svh"

    typedef enum logic [2:0] { IDLE, READ, CAPTURE, ISSUE, WAIT_PE, WRITE } state_t;
    state_t state;
    logic inverse;
    logic [1:0] input_set, output_set;
    logic [2:0] pass;
    logic [CW-1:0] base, offset, step, group_step;
    logic [CW-1:0] first_address, address;
    logic [8:0] zeta;
    logic [1:0] operand, read_operand_q, read_bank_q;
    logic [1:0] mode, last_operand;
    logic [11:0] coefficients [3], results [3];
    logic [11:0] w1, w2;
    logic [11:0] p0, p1, p2, unused_p3;
    logic pe_valid;
    logic pending_read;
    logic [2:0] forward_pass;
    logic [1:0] store_set;
    logic [CW:0] next_base;

    assign forward_pass = inverse ? 3'(LAST) - pass : pass;
    always_comb begin
        mode = R2;
        step = CW'(TAIL << (LAST - int'(forward_pass)));
        if (forward_pass == 0) begin
            mode = TRI; step = CW'(N/2);
        end else if (forward_pass <= 3'(R3_COUNT)) begin
            mode = R3; step = forward_pass == 1 ? CW'(N/6) : CW'(N/18);
        end
        group_step = (step << 1) + (mode == R3 ? step : '0);
        last_operand = mode == R3 ? 2'd2 : 2'd1;
    end
    assign next_base = {1'b0, base} + {1'b0, group_step};
    assign first_address = base + offset;
    always_comb
        case (operand)
            2'd1: address = first_address + step;
            2'd2: address = first_address + (step << 1);
            default: address = first_address;
        endcase
    assign w1 = mode == TRI ? (inverse ? TRI_INV : ntruplus_twiddle(N, 9'd1))
                : ntruplus_twiddle(N, (inverse && mode == R3) ? zeta - 9'd1 : zeta);
    assign w2 = mode == R3 ? ntruplus_twiddle(N, inverse ? zeta : zeta + 9'd1) : '0;
    assign store_set = pass == 3'(LAST) ? output_set : input_set;

    fast_but_dual #(.SHARED(1)) u_butterfly (
        .clk(clk), .rst_n(rst_n), .vin(state == ISSUE), .inv(inverse), .mode(mode),
        .A(coefficients[0]), .B(coefficients[1]), .C(coefficients[2]), .D(12'b0), .W1(w1), .W2(w2),
        .vout(pe_valid), .Ao(p0), .Bo(p1), .Co(p2), .Do(unused_p3)
    );

    logic [11:0] bank_data [NSETS][4];
    logic [1:0] host_set_q;
    always_ff @(posedge clk) begin
        host_set_q <= host_rset;
        for (int lane = 0; lane < 4; lane++)
            host_rdata[12*lane +: 12] <= bank_data[host_set_q][lane];
    end

    for (genvar set_id = 0; set_id < NSETS; set_id++) begin : g_set
        for (genvar bank_id = 0; bank_id < 4; bank_id++) begin : g_bank
            (* ram_style = "block" *) logic [11:0] memory [0:N/4-1];
            logic [AW-1:0] word_address;
            logic [11:0] write_data;
            logic read_enable, write_enable;
            wire core_read = state == READ && input_set == 2'(set_id) && address[1:0] == 2'(bank_id);
            wire core_write = state == WRITE && store_set == 2'(set_id) && address[1:0] == 2'(bank_id);
            wire host_read = host_re && host_rset == 2'(set_id);
            wire host_write = host_we && host_wset == 2'(set_id);
            always_comb begin
                read_enable = host_read || core_read;
                write_enable = rst_n && (host_write || core_write);
                word_address = AW'(address >> 2);
                write_data = results[operand];
                if (host_read) word_address = AW'(host_raddr >> 2);
                if (host_write) begin
                    word_address = AW'(host_waddr >> 2);
                    write_data = host_wdata[12*bank_id +: 12];
                end
            end
            always_ff @(posedge clk) begin
                if (write_enable) memory[word_address] <= write_data;
                if (read_enable) bank_data[set_id][bank_id] <= memory[word_address];
            end
            // synthesis translate_off
            always_ff @(posedge clk) if (rst_n && (host_read || host_write) && (core_read || core_write))
                $fatal(1, "Shared-memory collision at set %0d, bank %0d", set_id, bank_id);
            // synthesis translate_on
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE; busy <= 1'b0; done <= 1'b0; pending_read <= 1'b0;
            inverse <= 1'b0; input_set <= '0; output_set <= '0;
            pass <= '0; operand <= '0; base <= '0; offset <= '0; zeta <= '0;
        end else begin
            done <= 1'b0;
            pending_read <= state == READ;
            if (state == READ) begin
                read_bank_q <= address[1:0];
                read_operand_q <= operand;
            end
            if (pending_read)
                coefficients[read_operand_q] <= bank_data[input_set][read_bank_q];
            case (state)
                IDLE: if (start) begin
                    inverse <= inv; input_set <= iset; output_set <= oset;
                    pass <= '0; base <= '0; offset <= '0; operand <= '0;
                    zeta <= inv ? 9'd287 : 9'd2;
                    busy <= 1'b1; state <= READ;
                end
                READ: if (operand == last_operand) begin
                    operand <= '0; state <= CAPTURE;
                end else operand <= operand + 1'b1;
                CAPTURE: state <= ISSUE;
                ISSUE: state <= WAIT_PE;
                WAIT_PE: if (pe_valid) begin
                    results[0] <= p0; results[1] <= p1; results[2] <= p2;
                    state <= WRITE;
                end
                WRITE: if (operand != last_operand) operand <= operand + 1'b1;
                else begin
                    operand <= '0;
                    state <= READ;
                    if (offset == step - 1'b1) begin
                        offset <= '0;
                        if (mode != TRI) begin
                            if (inverse) zeta <= zeta - (mode == R3 ? 9'd2 : 9'd1);
                            else zeta <= zeta + (mode == R3 ? 9'd2 : 9'd1);
                        end
                        if (next_base == (CW+1)'(N)) begin
                            base <= '0;
                            if (pass == 3'(LAST)) begin
                                busy <= 1'b0; done <= 1'b1; state <= IDLE;
                            end else pass <= pass + 1'b1;
                        end else base <= CW'(next_base);
                    end else offset <= offset + 1'b1;
                end
                default: state <= IDLE;
            endcase
        end
    end
    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n) begin
        if (start && (busy || iset == oset || iset >= NSETS || oset >= NSETS))
            $fatal(1, "Invalid start or set ownership");
        if (host_we && host_re && host_wset == host_rset)
            $fatal(1, "Simultaneous host operations on one set");
        if (busy && ((host_we && (host_wset == input_set || host_wset == output_set)) ||
                     (host_re && (host_rset == input_set || host_rset == output_set))))
            $fatal(1, "Host access to a set owned by the transform");
    end
    // synthesis translate_on
endmodule

