// =============================================================================
// File: bit_reversal.v
// Module: bit_reversal
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Radix-4 Digit Reversal and Binary Bit-Reversal Permutation Unit.
//              Converts sequential memory indices (0 to N-1) to natural order.
//              Supports programmable FFT size from 64 to 2048 points.
// =============================================================================

`timescale 1ns / 1ps

module bit_reversal (
    input  wire [10:0] in_addr,      // Linear address (0 to 2047)
    input  wire [2:0]  fft_size_cfg, // 3'b000: 64, 3'b001: 256, 3'b010: 1024, 3'b011: 2048
    output reg  [10:0] rev_addr      // Bit/Digit reversed output address
);

    always @(*) begin
        case (fft_size_cfg)
            3'b000: begin // 64-Point Radix-4 (3 digits: bits 5:0 -> pairs [5:4], [3:2], [1:0])
                rev_addr = {5'd0, in_addr[1:0], in_addr[3:2], in_addr[5:4]};
            end
            3'b001: begin // 256-Point Radix-4 (4 digits: bits 7:0)
                rev_addr = {3'd0, in_addr[1:0], in_addr[3:2], in_addr[5:4], in_addr[7:6]};
            end
            3'b010: begin // 1024-Point Radix-4 (5 digits: bits 9:0)
                rev_addr = {1'd0, in_addr[1:0], in_addr[3:2], in_addr[5:4], in_addr[7:6], in_addr[9:8]};
            end
            default: begin // 2048-Point (Radix-4 mixed radix: 11 bits)
                rev_addr = {in_addr[0], in_addr[1], in_addr[2], in_addr[3],
                            in_addr[4], in_addr[5], in_addr[6], in_addr[7],
                            in_addr[8], in_addr[9], in_addr[10]};
            end
        endcase
    end

endmodule
