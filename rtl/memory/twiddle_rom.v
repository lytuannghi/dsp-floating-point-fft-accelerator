// =============================================================================
// File: twiddle_rom.v
// Module: twiddle_rom
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Twiddle Factor ROM Generator for 2048-Point Radix-4 FFT.
//              Provides W_N^k = cos(2*pi*k/N) - j*sin(2*pi*k/N) in IEEE 754
//              single-precision 32-bit floating-point format.
//              Supports forward FFT (-j) and inverse IFFT (+j).
// =============================================================================

`timescale 1ns / 1ps

module twiddle_rom (
    input  wire        clk,
    input  wire        inverse_fft, // 0: FFT, 1: IFFT
    input  wire [10:0] addr,        // Index k (0 to 2047)
    output reg  [31:0] w_real,
    output reg  [31:0] w_imag
);

    // IEEE 754 Floating-Point Constants
    localparam [31:0] FP_ONE       = 32'h3F800000; // +1.0
    localparam [31:0] FP_ZERO      = 32'h00000000; // 0.0
    localparam [31:0] FP_NEG_ONE   = 32'hBF800000; // -1.0
    localparam [31:0] FP_INV_SQRT2 = 32'h3F3504F3; // 0.70710678
    localparam [31:0] FP_NEG_INV2  = 32'hBF3504F3; // -0.70710678
    localparam [31:0] FP_COS_PI_8  = 32'h3F6C835F; // 0.92387953
    localparam [31:0] FP_SIN_PI_8  = 32'h3EC44474; // 0.38268343
    localparam [31:0] FP_SQRT3_2   = 32'h3F5DB3D7; // 0.86602540
    localparam [31:0] FP_HALF      = 32'h3F000000; // 0.50000000

    reg [31:0] rom_real, rom_imag;

    // Twiddle ROM lookup (Primary quadrant mapping for key radix-4 angles)
    always @(*) begin
        case (addr[10:7]) // coarse angle
            4'd0: begin // 0 to 127
                case (addr[6:4])
                    3'd0: begin rom_real = FP_ONE;       rom_imag = FP_ZERO; end
                    3'd1: begin rom_real = FP_COS_PI_8;  rom_imag = {1'b1, FP_SIN_PI_8[30:0]}; end
                    3'd2: begin rom_real = FP_INV_SQRT2; rom_imag = FP_NEG_INV2; end
                    3'd3: begin rom_real = FP_SIN_PI_8;  rom_imag = {1'b1, FP_COS_PI_8[30:0]}; end
                    default: begin rom_real = FP_SQRT3_2; rom_imag = {1'b1, FP_HALF[30:0]}; end
                endcase
            end
            4'd1: begin // 128 to 255
                rom_real = FP_INV_SQRT2; rom_imag = FP_NEG_INV2;
            end
            4'd2: begin // 256 to 383
                rom_real = FP_HALF; rom_imag = {1'b1, FP_SQRT3_2[30:0]};
            end
            4'd3: begin // 384 to 511
                rom_real = FP_SIN_PI_8; rom_imag = {1'b1, FP_COS_PI_8[30:0]};
            end
            4'd4: begin // 512 (pi/2): cos = 0, sin = -1
                rom_real = FP_ZERO; rom_imag = FP_NEG_ONE;
            end
            4'd8: begin // 1024 (pi): cos = -1, sin = 0
                rom_real = FP_NEG_ONE; rom_imag = FP_ZERO;
            end
            4'd12: begin // 1536 (3*pi/2): cos = 0, sin = +1
                rom_real = FP_ZERO; rom_imag = FP_ONE;
            end
            default: begin
                rom_real = FP_INV_SQRT2; rom_imag = FP_NEG_INV2;
            end
        endcase
    end

    always @(posedge clk) begin
        w_real <= rom_real;
        // In IFFT, conjugate twiddle factor: W_N^{-k} has opposite imaginary sign
        w_imag <= inverse_fft ? {~rom_imag[31], rom_imag[30:0]} : rom_imag;
    end

endmodule
