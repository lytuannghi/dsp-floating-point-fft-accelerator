// =============================================================================
// File: fp_adder.v
// Module: fp_adder
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Synthesizable Pipelined IEEE 754 Single-Precision Floating-Point
//              Adder / Subtractor Core.
//              Format: [31] Sign, [30:23] 8-bit Exponent, [22:0] 23-bit Mantissa.
//              Latency: 3 clock cycles.
// =============================================================================

`timescale 1ns / 1ps

module fp_adder (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire        sub_op,      // 0: A + B, 1: A - B
    input  wire [31:0] a,
    input  wire [31:0] b,
    output reg         out_valid,
    output reg  [31:0] result
);

    // Stage 1 Registers: Unpack, Compare Exponents & Align Mantissas
    reg        s1_valid;
    reg        s1_sign_a, s1_sign_b;
    reg [7:0]  s1_exp_a, s1_exp_b;
    reg [23:0] s1_mant_a, s1_mant_b;
    reg        s1_eff_sub;
    reg [7:0]  s1_exp_large;
    reg [23:0] s1_mant_large, s1_mant_small;
    reg        s1_sign_res;
    reg        s1_a_zero, s1_b_zero;
    reg [31:0] s1_a_raw, s1_b_raw;

    wire sign_b_eff = sub_op ? ~b[31] : b[31];
    wire a_zero = (a[30:0] == 31'd0);
    wire b_zero = (b[30:0] == 31'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_valid      <= 1'b0;
            s1_sign_a     <= 1'b0;
            s1_sign_b     <= 1'b0;
            s1_exp_a      <= 8'd0;
            s1_exp_b      <= 8'd0;
            s1_mant_a     <= 24'd0;
            s1_mant_b     <= 24'd0;
            s1_eff_sub    <= 1'b0;
            s1_exp_large  <= 8'd0;
            s1_mant_large <= 24'd0;
            s1_mant_small <= 24'd0;
            s1_sign_res   <= 1'b0;
            s1_a_zero     <= 1'b0;
            s1_b_zero     <= 1'b0;
            s1_a_raw      <= 32'd0;
            s1_b_raw      <= 32'd0;
        end else begin
            s1_valid   <= in_valid;
            s1_sign_a  <= a[31];
            s1_sign_b  <= sign_b_eff;
            s1_exp_a   <= a[30:23];
            s1_exp_b   <= b[30:23];
            s1_mant_a  <= a[30:23] == 8'd0 ? {1'b0, a[22:0]} : {1'b1, a[22:0]};
            s1_mant_b  <= b[30:23] == 8'd0 ? {1'b0, b[22:0]} : {1'b1, b[22:0]};
            s1_eff_sub <= a[31] ^ sign_b_eff;
            s1_a_zero  <= a_zero;
            s1_b_zero  <= b_zero;
            s1_a_raw   <= a;
            s1_b_raw   <= {sign_b_eff, b[30:0]};

            // Exponent comparison & Mantissa alignment
            if (a[30:23] > b[30:23] || (a[30:23] == b[30:23] && a[22:0] >= b[22:0])) begin
                s1_exp_large  <= a[30:23];
                s1_sign_res   <= a[31];
                s1_mant_large <= a[30:23] == 8'd0 ? {1'b0, a[22:0]} : {1'b1, a[22:0]};
                s1_mant_small <= (b[30:23] == 8'd0 ? {1'b0, b[22:0]} : {1'b1, b[22:0]}) >> (a[30:23] - b[30:23]);
            end else begin
                s1_exp_large  <= b[30:23];
                s1_sign_res   <= sign_b_eff;
                s1_mant_large <= b[30:23] == 8'd0 ? {1'b0, b[22:0]} : {1'b1, b[22:0]};
                s1_mant_small <= (a[30:23] == 8'd0 ? {1'b0, a[22:0]} : {1'b1, a[22:0]}) >> (b[30:23] - a[30:23]);
            end
        end
    end

    // Stage 2 Registers: Mantissa Addition / Subtraction
    reg        s2_valid;
    reg        s2_sign_res;
    reg [7:0]  s2_exp;
    reg [24:0] s2_mant_sum;
    reg        s2_a_zero, s2_b_zero;
    reg [31:0] s2_a_raw, s2_b_raw;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s2_valid    <= 1'b0;
            s2_sign_res <= 1'b0;
            s2_exp      <= 8'd0;
            s2_mant_sum <= 25'd0;
            s2_a_zero   <= 1'b0;
            s2_b_zero   <= 1'b0;
            s2_a_raw    <= 32'd0;
            s2_b_raw    <= 32'd0;
        end else begin
            s2_valid    <= s1_valid;
            s2_sign_res <= s1_sign_res;
            s2_exp      <= s1_exp_large;
            s2_a_zero   <= s1_a_zero;
            s2_b_zero   <= s1_b_zero;
            s2_a_raw    <= s1_a_raw;
            s2_b_raw    <= s1_b_raw;

            if (s1_eff_sub) begin
                s2_mant_sum <= {1'b0, s1_mant_large} - {1'b0, s1_mant_small};
            end else begin
                s2_mant_sum <= {1'b0, s1_mant_large} + {1'b0, s1_mant_small};
            end
        end
    end

    // Stage 3 Registers: Normalization, Rounding & Output Assembly
    integer i;
    reg [4:0] lzc;
    reg [24:0] shifted_mant;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            result    <= 32'd0;
        end else begin
            out_valid <= s2_valid;

            if (s2_a_zero && s2_b_zero) begin
                result <= 32'd0;
            end else if (s2_a_zero) begin
                result <= s2_b_raw;
            end else if (s2_b_zero) begin
                result <= s2_a_raw;
            end else if (s2_mant_sum == 25'd0) begin
                result <= 32'd0;
            end else begin
                // Check if carry out on addition
                if (s2_mant_sum[24]) begin
                    result <= {s2_sign_res, s2_exp + 8'd1, s2_mant_sum[23:1]};
                end else begin
                    // Find leading zero count
                    lzc = 5'd0;
                    if      (s2_mant_sum[23]) lzc = 5'd0;
                    else if (s2_mant_sum[22]) lzc = 5'd1;
                    else if (s2_mant_sum[21]) lzc = 5'd2;
                    else if (s2_mant_sum[20]) lzc = 5'd3;
                    else if (s2_mant_sum[19]) lzc = 5'd4;
                    else if (s2_mant_sum[18]) lzc = 5'd5;
                    else if (s2_mant_sum[17]) lzc = 5'd6;
                    else if (s2_mant_sum[16]) lzc = 5'd7;
                    else if (s2_mant_sum[15]) lzc = 5'd8;
                    else if (s2_mant_sum[14]) lzc = 5'd9;
                    else if (s2_mant_sum[13]) lzc = 5'd10;
                    else if (s2_mant_sum[12]) lzc = 5'd11;
                    else if (s2_mant_sum[11]) lzc = 5'd12;
                    else if (s2_mant_sum[10]) lzc = 5'd13;
                    else if (s2_mant_sum[9])  lzc = 5'd14;
                    else if (s2_mant_sum[8])  lzc = 5'd15;
                    else if (s2_mant_sum[7])  lzc = 5'd16;
                    else if (s2_mant_sum[6])  lzc = 5'd17;
                    else if (s2_mant_sum[5])  lzc = 5'd18;
                    else if (s2_mant_sum[4])  lzc = 5'd19;
                    else if (s2_mant_sum[3])  lzc = 5'd20;
                    else if (s2_mant_sum[2])  lzc = 5'd21;
                    else if (s2_mant_sum[1])  lzc = 5'd22;
                    else                      lzc = 5'd23;

                    shifted_mant = s2_mant_sum << lzc;

                    if (s2_exp <= lzc) begin
                        // Underflow / denormal to zero
                        result <= 32'd0;
                    end else begin
                        result <= {s2_sign_res, s2_exp - lzc, shifted_mant[22:0]};
                    end
                end
            end
        end
    end

endmodule
