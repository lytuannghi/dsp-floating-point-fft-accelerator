// =============================================================================
// File: fp_complex_mult.v
// Module: fp_complex_mult
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Synthesizable Pipelined IEEE 754 Single-Precision Complex Multiplier.
//              Computes (Ar + j*Ai) * (Wr + j*Wi) = (Ar*Wr - Ai*Wi) + j*(Ar*Wi + Ai*Wr)
//              Latency: 6 clock cycles.
// =============================================================================

`timescale 1ns / 1ps

module fp_complex_mult (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire [31:0] a_real,
    input  wire [31:0] a_imag,
    input  wire [31:0] w_real,
    input  wire [31:0] w_imag,
    output wire        out_valid,
    output wire [31:0] y_real,
    output wire [31:0] y_imag
);

    // 4 Parallel FP Multipliers: Ar*Wr, Ai*Wi, Ar*Wi, Ai*Wr
    wire mul_valid;
    wire [31:0] p_ar_wr, p_ai_wi;
    wire [31:0] p_ar_wi, p_ai_wr;

    fp_multiplier u_mul_ar_wr (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (in_valid),
        .a         (a_real),
        .b         (w_real),
        .out_valid (mul_valid),
        .result    (p_ar_wr)
    );

    fp_multiplier u_mul_ai_wi (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (in_valid),
        .a         (a_imag),
        .b         (w_imag),
        .out_valid (),
        .result    (p_ai_wi)
    );

    fp_multiplier u_mul_ar_wi (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (in_valid),
        .a         (a_real),
        .b         (w_imag),
        .out_valid (),
        .result    (p_ar_wi)
    );

    fp_multiplier u_mul_ai_wr (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (in_valid),
        .a         (a_imag),
        .b         (w_real),
        .out_valid (),
        .result    (p_ai_wr)
    );

    // 2 FP Adders: Real Subtractor (Ar*Wr - Ai*Wi), Imag Adder (Ar*Wi + Ai*Wr)
    fp_adder u_sub_real (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (mul_valid),
        .sub_op    (1'b1), // A - B
        .a         (p_ar_wr),
        .b         (p_ai_wi),
        .out_valid (out_valid),
        .result    (y_real)
    );

    fp_adder u_add_imag (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (mul_valid),
        .sub_op    (1'b0), // A + B
        .a         (p_ar_wi),
        .b         (p_ai_wr),
        .out_valid (),
        .result    (y_imag)
    );

endmodule
