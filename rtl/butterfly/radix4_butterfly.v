// =============================================================================
// File: radix4_butterfly.v
// Module: radix4_butterfly
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Synthesizable Pipelined Radix-4 Butterfly Computation Unit.
//              Decimation-In-Frequency (DIF) formulation:
//              T0 = A + C,  T1 = A - C
//              T2 = B + D,  T3 = B - D
//              X0_raw = T0 + T2
//              X2_raw = T0 - T2
//              X1_raw = T1 - j*T3 (FFT) or T1 + j*T3 (IFFT)
//              X3_raw = T1 + j*T3 (FFT) or T1 - j*T3 (IFFT)
//              Final outputs:
//              Out0 = X0_raw
//              Out1 = X1_raw * W1
//              Out2 = X2_raw * W2
//              Out3 = X3_raw * W3
// =============================================================================

`timescale 1ns / 1ps

module radix4_butterfly (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        in_valid,
    input  wire        inverse_fft, // 0: FFT, 1: IFFT

    // 4 Complex Inputs (A, B, C, D)
    input  wire [31:0] a_real, a_imag,
    input  wire [31:0] b_real, b_imag,
    input  wire [31:0] c_real, c_imag,
    input  wire [31:0] d_real, d_imag,

    // 3 Complex Twiddle Factors (W1, W2, W3)
    input  wire [31:0] w1_real, w1_imag,
    input  wire [31:0] w2_real, w2_imag,
    input  wire [31:0] w3_real, w3_imag,

    // 4 Complex Outputs
    output wire        out_valid,
    output wire [31:0] out0_real, out0_imag,
    output wire [31:0] out1_real, out1_imag,
    output wire [31:0] out2_real, out2_imag,
    output wire [31:0] out3_real, out3_imag
);

    // Stage 1: Add/Sub (A +/- C) and (B +/- D) -> Latency 3 cycles
    wire stg1_valid;
    wire [31:0] t0_real, t0_imag; // A + C
    wire [31:0] t1_real, t1_imag; // A - C
    wire [31:0] t2_real, t2_imag; // B + D
    wire [31:0] t3_real, t3_imag; // B - D

    fp_adder u_add_ac_r (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b0), .a(a_real), .b(c_real), .out_valid(stg1_valid), .result(t0_real));
    fp_adder u_add_ac_i (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b0), .a(a_imag), .b(c_imag), .out_valid(),           .result(t0_imag));

    fp_adder u_sub_ac_r (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b1), .a(a_real), .b(c_real), .out_valid(),           .result(t1_real));
    fp_adder u_sub_ac_i (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b1), .a(a_imag), .b(c_imag), .out_valid(),           .result(t1_imag));

    fp_adder u_add_bd_r (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b0), .a(b_real), .b(d_real), .out_valid(),           .result(t2_real));
    fp_adder u_add_bd_i (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b0), .a(b_imag), .b(d_imag), .out_valid(),           .result(t2_imag));

    fp_adder u_sub_bd_r (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b1), .a(b_real), .b(d_real), .out_valid(),           .result(t3_real));
    fp_adder u_sub_bd_i (.clk(clk), .rst_n(rst_n), .in_valid(in_valid), .sub_op(1'b1), .a(b_imag), .b(d_imag), .out_valid(),           .result(t3_imag));

    // Pipeline delay matching for twiddle factors (3 clock cycles to match Stage 1)
    reg [31:0] w1_r_d1, w1_r_d2, w1_r_d3;
    reg [31:0] w1_i_d1, w1_i_d2, w1_i_d3;
    reg [31:0] w2_r_d1, w2_r_d2, w2_r_d3;
    reg [31:0] w2_i_d1, w2_i_d2, w2_i_d3;
    reg [31:0] w3_r_d1, w3_r_d2, w3_r_d3;
    reg [31:0] w3_i_d1, w3_i_d2, w3_i_d3;
    reg        inv_d1, inv_d2, inv_d3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w1_r_d1 <= 32'd0; w1_r_d2 <= 32'd0; w1_r_d3 <= 32'd0;
            w1_i_d1 <= 32'd0; w1_i_d2 <= 32'd0; w1_i_d3 <= 32'd0;
            w2_r_d1 <= 32'd0; w2_r_d2 <= 32'd0; w2_r_d3 <= 32'd0;
            w2_i_d1 <= 32'd0; w2_i_d2 <= 32'd0; w2_i_d3 <= 32'd0;
            w3_r_d1 <= 32'd0; w3_r_d2 <= 32'd0; w3_r_d3 <= 32'd0;
            w3_i_d1 <= 32'd0; w3_i_d2 <= 32'd0; w3_i_d3 <= 32'd0;
            inv_d1  <= 1'b0;  inv_d2  <= 1'b0;  inv_d3  <= 1'b0;
        end else begin
            w1_r_d1 <= w1_real; w1_r_d2 <= w1_r_d1; w1_r_d3 <= w1_r_d2;
            w1_i_d1 <= w1_imag; w1_i_d2 <= w1_i_d1; w1_i_d3 <= w1_i_d2;
            w2_r_d1 <= w2_real; w2_r_d2 <= w2_r_d1; w2_r_d3 <= w2_r_d2;
            w2_i_d1 <= w2_imag; w2_i_d2 <= w2_i_d1; w2_i_d3 <= w2_i_d2;
            w3_r_d1 <= w3_real; w3_r_d2 <= w3_r_d1; w3_r_d3 <= w3_r_d2;
            w3_i_d1 <= w3_imag; w3_i_d2 <= w3_i_d1; w3_i_d3 <= w3_i_d2;
            inv_d1  <= inverse_fft; inv_d2 <= inv_d1; inv_d3 <= inv_d2;
        end
    end

    // Stage 2: Second Add/Sub Level -> Latency 3 cycles
    // T3 * (-j) = (T3_imag, -T3_real)
    // T3 * (+j) = (-T3_imag, T3_real)
    wire [31:0] jt3_real = inv_d3 ? {~t3_imag[31], t3_imag[30:0]} : t3_imag;
    wire [31:0] jt3_imag = inv_d3 ? t3_real : {~t3_real[31], t3_real[30:0]};

    wire stg2_valid;
    wire [31:0] x0_raw_r, x0_raw_i; // T0 + T2
    wire [31:0] x2_raw_r, x2_raw_i; // T0 - T2
    wire [31:0] x1_raw_r, x1_raw_i; // T1 + jt3
    wire [31:0] x3_raw_r, x3_raw_i; // T1 - jt3

    fp_adder u_add_t0_t2_r (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b0), .a(t0_real), .b(t2_real), .out_valid(stg2_valid), .result(x0_raw_r));
    fp_adder u_add_t0_t2_i (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b0), .a(t0_imag), .b(t2_imag), .out_valid(),           .result(x0_raw_i));

    fp_adder u_sub_t0_t2_r (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b1), .a(t0_real), .b(t2_real), .out_valid(),           .result(x2_raw_r));
    fp_adder u_sub_t0_t2_i (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b1), .a(t0_imag), .b(t2_imag), .out_valid(),           .result(x2_raw_i));

    fp_adder u_add_t1_jt3_r (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b0), .a(t1_real), .b(jt3_real), .out_valid(),          .result(x1_raw_r));
    fp_adder u_add_t1_jt3_i (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b0), .a(t1_imag), .b(jt3_imag), .out_valid(),          .result(x1_raw_i));

    fp_adder u_sub_t1_jt3_r (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b1), .a(t1_real), .b(jt3_real), .out_valid(),          .result(x3_raw_r));
    fp_adder u_sub_t1_jt3_i (.clk(clk), .rst_n(rst_n), .in_valid(stg1_valid), .sub_op(1'b1), .a(t1_imag), .b(jt3_imag), .out_valid(),          .result(x3_raw_i));

    // Pipeline delay matching for twiddle factors (3 more cycles to match Stage 2)
    reg [31:0] w1_r_d4, w1_r_d5, w1_r_d6;
    reg [31:0] w1_i_d4, w1_i_d5, w1_i_d6;
    reg [31:0] w2_r_d4, w2_r_d5, w2_r_d6;
    reg [31:0] w2_i_d4, w2_i_d5, w2_i_d6;
    reg [31:0] w3_r_d4, w3_r_d5, w3_r_d6;
    reg [31:0] w3_i_d4, w3_i_d5, w3_i_d6;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w1_r_d4 <= 32'd0; w1_r_d5 <= 32'd0; w1_r_d6 <= 32'd0;
            w1_i_d4 <= 32'd0; w1_i_d5 <= 32'd0; w1_i_d6 <= 32'd0;
            w2_r_d4 <= 32'd0; w2_r_d5 <= 32'd0; w2_r_d6 <= 32'd0;
            w2_i_d4 <= 32'd0; w2_i_d5 <= 32'd0; w2_i_d6 <= 32'd0;
            w3_r_d4 <= 32'd0; w3_r_d5 <= 32'd0; w3_r_d6 <= 32'd0;
            w3_i_d4 <= 32'd0; w3_i_d5 <= 32'd0; w3_i_d6 <= 32'd0;
        end else begin
            w1_r_d4 <= w1_r_d3; w1_r_d5 <= w1_r_d4; w1_r_d6 <= w1_r_d5;
            w1_i_d4 <= w1_i_d3; w1_i_d5 <= w1_i_d4; w1_i_d6 <= w1_i_d5;
            w2_r_d4 <= w2_r_d3; w2_r_d5 <= w2_r_d4; w2_r_d6 <= w2_r_d5;
            w2_i_d4 <= w2_i_d3; w2_i_d5 <= w2_i_d4; w2_i_d6 <= w2_i_d5;
            w3_r_d4 <= w3_r_d3; w3_r_d5 <= w3_r_d4; w3_r_d6 <= w3_r_d5;
            w3_i_d4 <= w3_i_d3; w3_i_d5 <= w3_i_d4; w3_i_d6 <= w3_i_d5;
        end
    end

    // Stage 3: Twiddle Multiplication -> Latency 6 cycles
    wire cmul_valid;
    wire [31:0] x1_mult_r, x1_mult_i;
    wire [31:0] x2_mult_r, x2_mult_i;
    wire [31:0] x3_mult_r, x3_mult_i;

    fp_complex_mult u_cmul_1 (
        .clk     (clk),
        .rst_n   (rst_n),
        .in_valid(stg2_valid),
        .a_real  (x1_raw_r),
        .a_imag  (x1_raw_i),
        .w_real  (w1_r_d6),
        .w_imag  (w1_i_d6),
        .out_valid(cmul_valid),
        .y_real  (x1_mult_r),
        .y_imag  (x1_mult_i)
    );

    fp_complex_mult u_cmul_2 (
        .clk     (clk),
        .rst_n   (rst_n),
        .in_valid(stg2_valid),
        .a_real  (x2_raw_r),
        .a_imag  (x2_raw_i),
        .w_real  (w2_r_d6),
        .w_imag  (w2_i_d6),
        .out_valid(),
        .y_real  (x2_mult_r),
        .y_imag  (x2_mult_i)
    );

    fp_complex_mult u_cmul_3 (
        .clk     (clk),
        .rst_n   (rst_n),
        .in_valid(stg2_valid),
        .a_real  (x3_raw_r),
        .a_imag  (x3_raw_i),
        .w_real  (w3_r_d6),
        .w_imag  (w3_i_d6),
        .out_valid(),
        .y_real  (x3_mult_r),
        .y_imag  (x3_mult_i)
    );

    // Delay X0_raw by 6 cycles to align with complex multiplier latency
    reg [31:0] x0_r_pipe [0:5];
    reg [31:0] x0_i_pipe [0:5];
    integer p;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (p = 0; p < 6; p = p + 1) begin
                x0_r_pipe[p] <= 32'd0;
                x0_i_pipe[p] <= 32'd0;
            end
        end else begin
            x0_r_pipe[0] <= x0_raw_r;
            x0_i_pipe[0] <= x0_raw_i;
            for (p = 0; p < 5; p = p + 1) begin
                x0_r_pipe[p+1] <= x0_r_pipe[p];
                x0_i_pipe[p+1] <= x0_i_pipe[p];
            end
        end
    end

    assign out_valid = cmul_valid;
    assign out0_real = x0_r_pipe[5];
    assign out0_imag = x0_i_pipe[5];
    assign out1_real = x1_mult_r;
    assign out1_imag = x1_mult_i;
    assign out2_real = x2_mult_r;
    assign out2_imag = x2_mult_i;
    assign out3_real = x3_mult_r;
    assign out3_imag = x3_mult_i;

endmodule
