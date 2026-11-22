// =============================================================================
// File: fft_sram_bank.v
// Module: fft_sram_bank
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: High-Speed Dual-Port SRAM Bank for FFT Stage Buffering.
//              Holds 2048 Complex Samples (32-bit Real + 32-bit Imaginary).
//              Synchronous read / write with true dual-port functionality.
// =============================================================================

`timescale 1ns / 1ps

module fft_sram_bank #(
    parameter ADDR_WIDTH = 11, // 2048 words
    parameter DATA_WIDTH = 32  // 32-bit IEEE 754 Float
)(
    input  wire                  clk,

    // Port A (Write / Read)
    input  wire                  we_a,
    input  wire [ADDR_WIDTH-1:0] addr_a,
    input  wire [DATA_WIDTH-1:0] din_real_a,
    input  wire [DATA_WIDTH-1:0] din_imag_a,
    output reg  [DATA_WIDTH-1:0] dout_real_a,
    output reg  [DATA_WIDTH-1:0] dout_imag_a,

    // Port B (Read Only)
    input  wire [ADDR_WIDTH-1:0] addr_b,
    output reg  [DATA_WIDTH-1:0] dout_real_b,
    output reg  [DATA_WIDTH-1:0] dout_imag_b
);

    // Memory Arrays: 2048 entries of 32-bit float
    reg [DATA_WIDTH-1:0] mem_real [0:(1<<ADDR_WIDTH)-1];
    reg [DATA_WIDTH-1:0] mem_imag [0:(1<<ADDR_WIDTH)-1];

    always @(posedge clk) begin
        if (we_a) begin
            mem_real[addr_a] <= din_real_a;
            mem_imag[addr_a] <= din_imag_a;
        end
        dout_real_a <= mem_real[addr_a];
        dout_imag_a <= mem_imag[addr_a];
    end

    always @(posedge clk) begin
        dout_real_b <= mem_real[addr_b];
        dout_imag_b <= mem_imag[addr_b];
    end

endmodule
