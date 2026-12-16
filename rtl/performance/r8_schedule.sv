`timescale 1ns/1ps

// Schedules a triple of radix-2 levels on two existing four-lane arithmetic units.
// One group launches every three cycles. The register at each PE input adds
// a cycle. A further register after feedback reordering makes the hop seven
// cycles. The three levels still use different issue slots modulo three.
module r8_schedule (
    input  logic        clk, rst_n, active, inverse,
    input  logic        load_valid, load_last,
    input  logic [9:0]  load_address,
    input  logic [11:0] load_data [4],
    output logic        pe_valid,
    output logic [11:0] pe_data [8],
    output logic [11:0] pe_twiddle [4],
    input  logic        lo_valid, hi_valid,
    input  logic [11:0] lo_data [4], hi_data [4],
    output logic        write_valid, write_last,
    output logic [9:0]  write_address [4],
    output logic [11:0] write_data [4]
);
    `include "lee_twiddle_rom.svh"

    typedef struct packed {
        logic v, last;
        logic [1:0] level;
        logic [6:0] group_id;
    } tag_t;

    tag_t issue_tag, inflight [5], output_tag, reordered_tag, feedback_tag;
    logic [11:0] low_half [4], reordered [8], feedback [8], return_lanes [8], tail [4];
    logic [6:0] tail_group;
    logic tail_pending, tail_last;
    logic new_group, continue_group, group_complete;
    logic [1:0] input_axis, output_axis;
    logic [9:0] write_base;

    // Axis 0, 1 or 2 corresponds to stride 16, 32 or 64.
    function automatic logic [1:0] axis_for(input logic inv, input logic [1:0] level);
        return inv ? level : (2'd2 - level);
    endfunction

    function automatic logic [2:0] coefficient_at_lane(input logic [1:0] axis, input logic [2:0] lane);
        case (axis)
            2'd2: return {lane[0], lane[2:1]};
            2'd1: return {lane[2], lane[0], lane[1]};
            default: return lane;
        endcase
    endfunction

    // These three levels use reference ROM indices 6 through 47.
    function automatic logic [11:0] twiddle(
        input logic inv, input logic [1:0] axis,
        input logic [2:0] block_id, input logic [2:0] coefficient
    );
        logic [5:0] block_term, position;
        case (axis)
            2'd2: begin
                block_term = {3'd0, block_id};
                position = inv ? (6'd11 - block_term) : (6'd6 + block_term);
            end
            2'd1: begin
                block_term = {2'd0, block_id, coefficient[2]};
                position = inv ? (6'd23 - block_term) : (6'd12 + block_term);
            end
            default: begin
                block_term = {1'b0, block_id, coefficient[2:1]};
                position = inv ? (6'd47 - block_term) : (6'd24 + block_term);
            end
        endcase
        return TW_ROM[position];
    endfunction

    assign new_group = active && load_valid && load_address[6];
    assign continue_group = active && feedback_tag.v && feedback_tag.level != 2;
    assign group_complete = active && feedback_tag.v && feedback_tag.level == 2;
    assign output_tag = inflight[4];
    assign pe_valid = new_group || continue_group;
    always_comb begin
        issue_tag = '0;
        if (continue_group) begin
            issue_tag = feedback_tag;
            issue_tag.level = feedback_tag.level + 2'd1;
        end else if (new_group) begin
            issue_tag.v = 1;
            issue_tag.last = load_last;
            issue_tag.group_id = {load_address[9:7], load_address[3:0]};
        end
    end
    assign input_axis = axis_for(inverse, issue_tag.level);
    assign output_axis = axis_for(inverse, output_tag.level);

    for (genvar lane = 0; lane < 8; lane++) begin : g_data
        wire [2:0] index = coefficient_at_lane(input_axis, 3'(lane));
        assign pe_data[lane] = continue_group ? feedback[index]
                               : (index[2] ? load_data[index[1:0]] : low_half[index[1:0]]);
        if (lane < 4) assign return_lanes[lane] = lo_data[lane];
        else assign return_lanes[lane] = hi_data[lane-4];
    end
    for (genvar pair = 0; pair < 4; pair++) begin : g_twiddle
        assign pe_twiddle[pair] = twiddle(inverse, input_axis, issue_tag.group_id[6:4],
                                        coefficient_at_lane(input_axis, 3'(2*pair)));
    end

    always_ff @(posedge clk) begin
        if (!rst_n || !active) begin
            for (int tap = 0; tap < 5; tap++) inflight[tap] <= '0;
            reordered_tag <= '0;
            feedback_tag <= '0;
            tail_pending <= 1'b0;
        end else begin
            if (load_valid && !load_address[6])
                for (int lane = 0; lane < 4; lane++) low_half[lane] <= load_data[lane];

            inflight[0] <= issue_tag;
            for (int tap = 1; tap < 5; tap++) inflight[tap] <= inflight[tap-1];

            reordered_tag <= output_tag;
            feedback_tag <= reordered_tag;
            if (reordered_tag.v)
                for (int lane = 0; lane < 8; lane++) feedback[lane] <= reordered[lane];

            tail_pending <= group_complete;
            if (group_complete) begin
                tail_group <= feedback_tag.group_id;
                tail_last <= feedback_tag.last;
                for (int lane = 0; lane < 4; lane++) tail[lane] <= feedback[lane+4];
            end
        end
    end

    // Restore coefficient order with fixed wiring for each axis.
    for (genvar k = 0; k < 8; k++) begin : g_feedback
        localparam logic [2:0] INDEX = 3'(k);
        localparam int LANE_STRIDE32 = int'({INDEX[2], INDEX[0], INDEX[1]});
        localparam int LANE_STRIDE64 = int'({INDEX[1:0], INDEX[2]});
        always_ff @(posedge clk) if (active && output_tag.v) begin
            case (output_axis)
                2'd2: reordered[k] <= return_lanes[LANE_STRIDE64];
                2'd1: reordered[k] <= return_lanes[LANE_STRIDE32];
                default: reordered[k] <= return_lanes[k];
            endcase
        end
    end

    // Write a completed group as two four-coefficient beats.
    assign write_valid = active && (group_complete || tail_pending);
    assign write_last = tail_pending && tail_last;
    assign write_base = tail_pending ? {tail_group[6:4], 3'b100, tail_group[3:0]}
                                    : {feedback_tag.group_id[6:4], 3'b000, feedback_tag.group_id[3:0]};
    for (genvar lane = 0; lane < 4; lane++) begin : g_write
        assign write_address[lane] = write_base | 10'(16*lane);
        assign write_data[lane] = tail_pending ? tail[lane] : feedback[lane];
    end

    // synthesis translate_off
    always_ff @(posedge clk) if (rst_n && active) begin
        if (new_group && continue_group) $fatal(1, "Triple-fusion PE issue collision");
        if (group_complete && tail_pending) $fatal(1, "Triple-fusion writeback collision");
        if (lo_valid !== output_tag.v || hi_valid !== output_tag.v)
            $fatal(1, "Triple-fusion metadata and PE valid disagree");
    end
    // synthesis translate_on
endmodule
