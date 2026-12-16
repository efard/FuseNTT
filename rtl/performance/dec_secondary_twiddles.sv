`timescale 1ns/1ps
module dec_secondary_twiddles (
    input  logic        clk,
    input  logic [7:0]  address0,
    input  logic [7:0]  address1,
    output logic [11:0] data0,
    output logic [11:0] data1
);
    `include "lee_twiddle_rom.svh"

    (* rom_style = "distributed" *) logic [11:0] table_q [0:255];
    initial begin
        for (int k=0; k<193; k++) table_q[k] = TW_ROM[k];
        for (int k=193; k<256; k++) table_q[k] = '0;
    end
    always_ff @(posedge clk) begin
        data0 <= table_q[address0];
        data1 <= table_q[address1];
    end
endmodule

