// =============================================================================
// File: fp_multiplier.v
// Module: fp_multiplier
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Synthesizable Pipelined IEEE 754 Single-Precision Floating-Point
//              Multiplier Core.
//              Format: [31] Sign, [30:23] 8-bit Exponent, [22:0] 23-bit Mantissa.
//              Latency: 3 clock cycles.
// =============================================================================

`timescale 1ns / 1ps

module fp_multiplier (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire [31:0] a,
    input  wire [31:0] b,
    output reg         out_valid,
    output reg  [31:0] result
);

    // Stage 1 Registers: Unpack & Exponent Sum
    reg        s1_valid;
    reg        s1_sign;
    reg [9:0]  s1_exp_sum;
    reg [23:0] s1_mant_a, s1_mant_b;
    reg        s1_zero;

    wire a_zero = (a[30:0] == 31'd0);
    wire b_zero = (b[30:0] == 31'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_valid   <= 1'b0;
            s1_sign    <= 1'b0;
            s1_exp_sum <= 10'd0;
            s1_mant_a  <= 24'd0;
            s1_mant_b  <= 24'd0;
            s1_zero    <= 1'b0;
        end else begin
            s1_valid   <= in_valid;
            s1_sign    <= a[31] ^ b[31];
            s1_zero    <= a_zero || b_zero;
            s1_exp_sum <= a[30:23] + b[30:23];
            s1_mant_a  <= a[30:23] == 8'd0 ? 24'd0 : {1'b1, a[22:0]};
            s1_mant_b  <= b[30:23] == 8'd0 ? 24'd0 : {1'b1, b[22:0]};
        end
    end

    // Stage 2 Registers: 24x24 Mantissa Multiplication
    reg        s2_valid;
    reg        s2_sign;
    reg [9:0]  s2_exp_sum;
    reg [47:0] s2_prod;
    reg        s2_zero;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_valid   <= 1'b0;
            s2_sign    <= 1'b0;
            s2_exp_sum <= 10'd0;
            s2_prod    <= 48'd0;
            s2_zero    <= 1'b0;
        end else begin
            s2_valid   <= s1_valid;
            s2_sign    <= s1_sign;
            s2_exp_sum <= s1_exp_sum;
            s2_zero    <= s1_zero;
            s2_prod    <= s1_mant_a * s1_mant_b;
        end
    end

    // Stage 3 Registers: Normalization, Bias Subtraction & Assembly
    reg signed [10:0] final_exp;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            result    <= 32'd0;
        end else begin
            out_valid <= s2_valid;

            if (s2_zero || s2_prod == 48'd0) begin
                result <= 32'd0;
            end else begin
                // Check if product normalized at bit 47 (1.x * 1.x in [1.0, 4.0))
                if (s2_prod[47]) begin
                    final_exp = s2_exp_sum - 10'd127 + 10'd1;
                    if (final_exp >= 11'sd255) begin
                        result <= {s2_sign, 8'hFF, 23'd0}; // Overflow to infinity
                    end else if (final_exp <= 11'sd0) begin
                        result <= 32'd0; // Underflow to zero
                    end else begin
                        result <= {s2_sign, final_exp[7:0], s2_prod[46:24]};
                    end
                end else begin
                    final_exp = s2_exp_sum - 10'd127;
                    if (final_exp >= 11'sd255) begin
                        result <= {s2_sign, 8'hFF, 23'd0};
                    end else if (final_exp <= 11'sd0) begin
                        result <= 32'd0;
                    end else begin
                        result <= {s2_sign, final_exp[7:0], s2_prod[45:23]};
                    end
                end
            end
        end
    end

endmodule
