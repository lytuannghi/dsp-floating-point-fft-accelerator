// =============================================================================
// File: fft_controller_top.v
// Module: fft_controller_top
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Full-Flow Synthesizable FFT/IFFT Controller with Ping-Pong Dual
//              SRAM Banks, Pipelined IEEE-754 Radix-4 DIF Butterfly Engine,
//              Multi-Size Control (64/256/1024 Pure Radix-4, 2048 Mixed 4+2),
//              Digit-Reversed AXI4-Stream Unload with Backpressure.
// =============================================================================

`timescale 1ns / 1ps

module fft_controller_top (
    input  wire        clk,
    input  wire        rst_n,

    // Control & Configuration
    input  wire        cfg_start,
    input  wire        cfg_inverse,
    input  wire [2:0]  cfg_size,      // 0:64, 1:256, 2:1024, 3:2048
    output reg         status_busy,
    output reg         status_done,

    // AXI4-Stream Complex Input (Real [63:32], Imag [31:0])
    input  wire        s_axis_tvalid,
    output reg         s_axis_tready,
    input  wire [63:0] s_axis_tdata,
    input  wire        s_axis_tlast,

    // AXI4-Stream Complex Output
    output reg         m_axis_tvalid,
    input  wire        m_axis_tready,
    output reg  [63:0] m_axis_tdata,
    output reg         m_axis_tlast
);

    localparam [31:0] FP_ONE  = 32'h3F800000;
    localparam [31:0] FP_ZERO = 32'h00000000;

    // FSM States
    localparam ST_IDLE         = 4'd0;
    localparam ST_LOAD         = 4'd1;
    localparam ST_RD0          = 4'd2;
    localparam ST_RD1          = 4'd3;
    localparam ST_RD2          = 4'd4;
    localparam ST_RD3          = 4'd5;
    localparam ST_WAIT_BF      = 4'd6;
    localparam ST_WR0          = 4'd7;
    localparam ST_WR1          = 4'd8;
    localparam ST_WR2          = 4'd9;
    localparam ST_WR3          = 4'd10;
    localparam ST_NEXT_BF      = 4'd11;
    localparam ST_UNLOAD_REQ   = 4'd12;
    localparam ST_UNLOAD_WAIT  = 4'd13;
    localparam ST_UNLOAD_DRIVE = 4'd14;
    localparam ST_UNLOAD_HOLD  = 4'd15;

    reg [3:0]  state;
    reg [2:0]  size_reg;
    reg        inv_reg;
    reg [11:0] fft_pts;
    reg [10:0] fft_pts_m1;
    reg [2:0]  max_stages;
    reg [2:0]  stage;
    reg        bank_sel; // 0: active data in RAM_A, 1: active data in RAM_B

    reg [11:0] load_cnt;
    reg [10:0] unload_cnt;

    reg [11:0] step;
    reg [11:0] grp_base;
    reg [10:0] j_cnt;
    reg [11:0] tw_k;
    reg [11:0] tw_mult;
    reg        is_radix2_stg;

    wire [11:0] span = is_radix2_stg ? 12'd2 : {step[9:0], 2'b00};
    wire [10:0] idx0 = grp_base[10:0] + j_cnt;
    wire [10:0] idx1 = idx0 + step[10:0];
    wire [10:0] idx2 = idx0 + {step[9:0], 1'b0};
    wire [10:0] idx3 = idx1 + {step[9:0], 1'b0};

    // Ping-Pong Dual-Port SRAM Banks A and B
    reg         ram_a_we_a, ram_b_we_a;
    reg  [10:0] ram_a_addr_a, ram_a_addr_b, ram_b_addr_a, ram_b_addr_b;
    reg  [31:0] ram_a_din_r, ram_a_din_i, ram_b_din_r, ram_b_din_i;
    wire [31:0] ram_a_dout_ra, ram_a_dout_ia, ram_a_dout_rb, ram_a_dout_ib;
    wire [31:0] ram_b_dout_ra, ram_b_dout_ia, ram_b_dout_rb, ram_b_dout_ib;

    fft_sram_bank #(
        .ADDR_WIDTH(11),
        .DATA_WIDTH(32)
    ) u_ram_a (
        .clk       (clk),
        .we_a      (ram_a_we_a),
        .addr_a    (ram_a_addr_a),
        .din_real_a(ram_a_din_r),
        .din_imag_a(ram_a_din_i),
        .dout_real_a(ram_a_dout_ra),
        .dout_imag_a(ram_a_dout_ia),
        .addr_b    (ram_a_addr_b),
        .dout_real_b(ram_a_dout_rb),
        .dout_imag_b(ram_a_dout_ib)
    );

    fft_sram_bank #(
        .ADDR_WIDTH(11),
        .DATA_WIDTH(32)
    ) u_ram_b (
        .clk       (clk),
        .we_a      (ram_b_we_a),
        .addr_a    (ram_b_addr_a),
        .din_real_a(ram_b_din_r),
        .din_imag_a(ram_b_din_i),
        .dout_real_a(ram_b_dout_ra),
        .dout_imag_a(ram_b_dout_ia),
        .addr_b    (ram_b_addr_b),
        .dout_real_b(ram_b_dout_rb),
        .dout_imag_b(ram_b_dout_ib)
    );

    // Multiplexed Source Read Data from Current Active Bank
    wire [31:0] src_dout_ra = bank_sel ? ram_b_dout_ra : ram_a_dout_ra;
    wire [31:0] src_dout_ia = bank_sel ? ram_b_dout_ia : ram_a_dout_ia;
    wire [31:0] src_dout_rb = bank_sel ? ram_b_dout_rb : ram_a_dout_rb;
    wire [31:0] src_dout_ib = bank_sel ? ram_b_dout_ib : ram_a_dout_ib;

    // 3 Parallel Twiddle ROMs for W1, W2, W3
    reg  [10:0] rom1_addr, rom2_addr, rom3_addr;
    wire [31:0] w1_r, w1_i, w2_r, w2_i, w3_r, w3_i;

    twiddle_rom u_rom1 (.clk(clk), .inverse_fft(inv_reg), .addr(rom1_addr), .w_real(w1_r), .w_imag(w1_i));
    twiddle_rom u_rom2 (.clk(clk), .inverse_fft(inv_reg), .addr(rom2_addr), .w_real(w2_r), .w_imag(w2_i));
    twiddle_rom u_rom3 (.clk(clk), .inverse_fft(inv_reg), .addr(rom3_addr), .w_real(w3_r), .w_imag(w3_i));

    // Bit/Digit-Reversal Unload Address Generator
    wire [10:0] bit_rev_addr;
    bit_reversal u_bit_rev (
        .in_addr      (unload_cnt),
        .fft_size_cfg (size_reg),
        .rev_addr     (bit_rev_addr)
    );

    // Radix-4 Pipelined Floating-Point Butterfly
    reg         bf_in_valid;
    reg  [31:0] bf_ar, bf_ai, bf_br, bf_bi, bf_cr, bf_ci, bf_dr, bf_di;
    reg  [31:0] bf_w1r, bf_w1i, bf_w2r, bf_w2i, bf_w3r, bf_w3i;
    wire        bf_out_valid;
    wire [31:0] bf_out0_r, bf_out0_i, bf_out1_r, bf_out1_i;
    wire [31:0] bf_out2_r, bf_out2_i, bf_out3_r, bf_out3_i;

    radix4_butterfly u_butterfly (
        .clk         (clk),
        .rst_n       (rst_n),
        .in_valid    (bf_in_valid),
        .inverse_fft (inv_reg),
        .a_real      (bf_ar), .a_imag(bf_ai),
        .b_real      (bf_br), .b_imag(bf_bi),
        .c_real      (bf_cr), .c_imag(bf_ci),
        .d_real      (bf_dr), .d_imag(bf_di),
        .w1_real     (bf_w1r), .w1_imag(bf_w1i),
        .w2_real     (bf_w2r), .w2_imag(bf_w2i),
        .w3_real     (bf_w3r), .w3_imag(bf_w3i),
        .out_valid   (bf_out_valid),
        .out0_real   (bf_out0_r), .out0_imag(bf_out0_i),
        .out1_real   (bf_out1_r), .out1_imag(bf_out1_i),
        .out2_real   (bf_out2_r), .out2_imag(bf_out2_i),
        .out3_real   (bf_out3_r), .out3_imag(bf_out3_i)
    );

    // Latched Butterfly Results
    reg [31:0] res0_r, res0_i, res1_r, res1_i, res2_r, res2_i, res3_r, res3_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            status_busy   <= 1'b0;
            status_done   <= 1'b0;
            s_axis_tready <= 1'b0;
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= 64'd0;
            m_axis_tlast  <= 1'b0;

            size_reg      <= 3'd0;
            inv_reg       <= 1'b0;
            fft_pts       <= 12'd64;
            fft_pts_m1    <= 11'd63;
            max_stages    <= 3'd3;
            stage         <= 3'd0;
            bank_sel      <= 1'b0;
            load_cnt      <= 12'd0;
            unload_cnt    <= 11'd0;
            step          <= 12'd16;
            grp_base      <= 12'd0;
            j_cnt         <= 11'd0;
            tw_k          <= 12'd0;
            tw_mult       <= 12'd32;
            is_radix2_stg <= 1'b0;

            ram_a_we_a    <= 1'b0; ram_b_we_a    <= 1'b0;
            ram_a_addr_a  <= 11'd0; ram_a_addr_b <= 11'd0;
            ram_b_addr_a  <= 11'd0; ram_b_addr_b <= 11'd0;
            ram_a_din_r   <= 32'd0; ram_a_din_i  <= 32'd0;
            ram_b_din_r   <= 32'd0; ram_b_din_i  <= 32'd0;
            rom1_addr     <= 11'd0; rom2_addr    <= 11'd0; rom3_addr <= 11'd0;

            bf_in_valid   <= 1'b0;
            bf_ar <= 32'd0; bf_ai <= 32'd0; bf_br <= 32'd0; bf_bi <= 32'd0;
            bf_cr <= 32'd0; bf_ci <= 32'd0; bf_dr <= 32'd0; bf_di <= 32'd0;
            bf_w1r <= FP_ONE; bf_w1i <= FP_ZERO;
            bf_w2r <= FP_ONE; bf_w2i <= FP_ZERO;
            bf_w3r <= FP_ONE; bf_w3i <= FP_ZERO;
            res0_r <= 32'd0; res0_i <= 32'd0; res1_r <= 32'd0; res1_i <= 32'd0;
            res2_r <= 32'd0; res2_i <= 32'd0; res3_r <= 32'd0; res3_i <= 32'd0;
        end else begin
            status_done <= 1'b0;
            ram_a_we_a  <= 1'b0;
            ram_b_we_a  <= 1'b0;
            bf_in_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    m_axis_tvalid <= 1'b0;
                    m_axis_tlast  <= 1'b0;
                    if (cfg_start) begin
                        status_busy   <= 1'b1;
                        size_reg      <= cfg_size;
                        inv_reg       <= cfg_inverse;
                        load_cnt      <= 12'd0;
                        unload_cnt    <= 11'd0;
                        bank_sel      <= 1'b0; // Store stream into RAM_A
                        stage         <= 3'd0;
                        grp_base      <= 12'd0;
                        j_cnt         <= 11'd0;
                        tw_k          <= 12'd0;
                        is_radix2_stg <= 1'b0;
                        s_axis_tready <= 1'b1;
                        case (cfg_size)
                            3'b000: begin fft_pts <= 12'd64;   fft_pts_m1 <= 11'd63;   max_stages <= 3'd3; step <= 12'd16;  tw_mult <= 12'd32; end
                            3'b001: begin fft_pts <= 12'd256;  fft_pts_m1 <= 11'd255;  max_stages <= 3'd4; step <= 12'd64;  tw_mult <= 12'd8;  end
                            3'b010: begin fft_pts <= 12'd1024; fft_pts_m1 <= 11'd1023; max_stages <= 3'd5; step <= 12'd256; tw_mult <= 12'd2;  end
                            default:begin fft_pts <= 12'd2048; fft_pts_m1 <= 11'd2047; max_stages <= 3'd6; step <= 12'd512; tw_mult <= 12'd1;  end
                        endcase
                        state <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    if (s_axis_tvalid && s_axis_tready) begin
                        ram_a_we_a   <= 1'b1;
                        ram_a_addr_a <= load_cnt[10:0];
                        ram_a_din_r  <= s_axis_tdata[63:32];
                        ram_a_din_i  <= s_axis_tdata[31:0];
                        if (load_cnt[10:0] == fft_pts_m1 || s_axis_tlast) begin
                            s_axis_tready <= 1'b0;
                            state         <= ST_RD0;
                        end else begin
                            load_cnt <= load_cnt + 12'd1;
                        end
                    end
                end

                ST_RD0: begin
                    if (!bank_sel) begin
                        ram_a_addr_a <= idx0;
                        ram_a_addr_b <= idx1;
                    end else begin
                        ram_b_addr_a <= idx0;
                        ram_b_addr_b <= idx1;
                    end
                    rom1_addr <= is_radix2_stg ? 11'd0 : tw_k[10:0];
                    rom2_addr <= is_radix2_stg ? 11'd0 : {tw_k[9:0], 1'b0};
                    rom3_addr <= is_radix2_stg ? 11'd0 : (tw_k[10:0] + {tw_k[9:0], 1'b0});
                    state     <= ST_RD1;
                end

                ST_RD1: begin
                    if (!bank_sel) begin
                        ram_a_addr_a <= idx2;
                        ram_a_addr_b <= idx3;
                    end else begin
                        ram_b_addr_a <= idx2;
                        ram_b_addr_b <= idx3;
                    end
                    state <= ST_RD2;
                end

                ST_RD2: begin
                    // RAM outputs idx0/idx1 & ROM outputs w1..w3 are valid here
                    bf_ar <= src_dout_ra;
                    bf_ai <= src_dout_ia;
                    if (is_radix2_stg) begin
                        bf_br <= FP_ZERO;
                        bf_bi <= FP_ZERO;
                        bf_cr <= src_dout_rb;
                        bf_ci <= src_dout_ib;
                        bf_dr <= FP_ZERO;
                        bf_di <= FP_ZERO;
                    end else begin
                        bf_br <= src_dout_rb;
                        bf_bi <= src_dout_ib;
                    end
                    bf_w1r <= w1_r; bf_w1i <= w1_i;
                    bf_w2r <= w2_r; bf_w2i <= w2_i;
                    bf_w3r <= w3_r; bf_w3i <= w3_i;
                    state  <= ST_RD3;
                end

                ST_RD3: begin
                    if (!is_radix2_stg) begin
                        bf_cr <= src_dout_ra;
                        bf_ci <= src_dout_ia;
                        bf_dr <= src_dout_rb;
                        bf_di <= src_dout_ib;
                    end
                    bf_in_valid <= 1'b1;
                    state       <= ST_WAIT_BF;
                end

                ST_WAIT_BF: begin
                    if (bf_out_valid) begin
                        res0_r <= bf_out0_r; res0_i <= bf_out0_i;
                        res1_r <= bf_out1_r; res1_i <= bf_out1_i;
                        res2_r <= bf_out2_r; res2_i <= bf_out2_i;
                        res3_r <= bf_out3_r; res3_i <= bf_out3_i;
                        state  <= ST_WR0;
                    end
                end

                ST_WR0: begin
                    if (!bank_sel) begin
                        ram_b_we_a   <= 1'b1;
                        ram_b_addr_a <= idx0;
                        ram_b_din_r  <= res0_r;
                        ram_b_din_i  <= res0_i;
                    end else begin
                        ram_a_we_a   <= 1'b1;
                        ram_a_addr_a <= idx0;
                        ram_a_din_r  <= res0_r;
                        ram_a_din_i  <= res0_i;
                    end
                    state <= ST_WR1;
                end

                ST_WR1: begin
                    if (!bank_sel) begin
                        ram_b_we_a   <= 1'b1;
                        ram_b_addr_a <= idx1;
                        ram_b_din_r  <= res1_r;
                        ram_b_din_i  <= res1_i;
                    end else begin
                        ram_a_we_a   <= 1'b1;
                        ram_a_addr_a <= idx1;
                        ram_a_din_r  <= res1_r;
                        ram_a_din_i  <= res1_i;
                    end
                    state <= is_radix2_stg ? ST_NEXT_BF : ST_WR2;
                end

                ST_WR2: begin
                    if (!bank_sel) begin
                        ram_b_we_a   <= 1'b1;
                        ram_b_addr_a <= idx2;
                        ram_b_din_r  <= res2_r;
                        ram_b_din_i  <= res2_i;
                    end else begin
                        ram_a_we_a   <= 1'b1;
                        ram_a_addr_a <= idx2;
                        ram_a_din_r  <= res2_r;
                        ram_a_din_i  <= res2_i;
                    end
                    state <= ST_WR3;
                end

                ST_WR3: begin
                    if (!bank_sel) begin
                        ram_b_we_a   <= 1'b1;
                        ram_b_addr_a <= idx3;
                        ram_b_din_r  <= res3_r;
                        ram_b_din_i  <= res3_i;
                    end else begin
                        ram_a_we_a   <= 1'b1;
                        ram_a_addr_a <= idx3;
                        ram_a_din_r  <= res3_r;
                        ram_a_din_i  <= res3_i;
                    end
                    state <= ST_NEXT_BF;
                end

                ST_NEXT_BF: begin
                    if (!is_radix2_stg && ({1'b0, j_cnt} + 12'd1 < step)) begin
                        j_cnt <= j_cnt + 11'd1;
                        tw_k  <= tw_k + tw_mult;
                        state <= ST_RD0;
                    end else begin
                        j_cnt <= 11'd0;
                        tw_k  <= 12'd0;
                        if (grp_base + span >= fft_pts) begin
                            // Current stage complete -> swap Ping-Pong bank
                            bank_sel <= ~bank_sel;
                            grp_base <= 12'd0;
                            if (stage + 3'd1 >= max_stages) begin
                                unload_cnt <= 11'd0;
                                state      <= ST_UNLOAD_REQ;
                            end else begin
                                stage   <= stage + 3'd1;
                                tw_mult <= {tw_mult[9:0], 2'b00};
                                if (size_reg == 3'b011 && stage == 3'd4) begin
                                    step          <= 12'd1;
                                    is_radix2_stg <= 1'b1;
                                end else begin
                                    step <= step >> 2;
                                end
                                state <= ST_RD0;
                            end
                        end else begin
                            grp_base <= grp_base + span;
                            state    <= ST_RD0;
                        end
                    end
                end

                ST_UNLOAD_REQ: begin
                    if (!bank_sel)
                        ram_a_addr_a <= bit_rev_addr;
                    else
                        ram_b_addr_a <= bit_rev_addr;
                    state <= ST_UNLOAD_WAIT;
                end

                ST_UNLOAD_WAIT: begin
                    state <= ST_UNLOAD_DRIVE;
                end

                ST_UNLOAD_DRIVE: begin
                    m_axis_tvalid <= 1'b1;
                    m_axis_tdata  <= {src_dout_ra, src_dout_ia};
                    m_axis_tlast  <= (unload_cnt == fft_pts_m1);
                    state         <= ST_UNLOAD_HOLD;
                end

                ST_UNLOAD_HOLD: begin
                    if (m_axis_tvalid && m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        m_axis_tlast  <= 1'b0;
                        if (unload_cnt == fft_pts_m1) begin
                            status_busy <= 1'b0;
                            status_done <= 1'b1;
                            state       <= ST_IDLE;
                        end else begin
                            unload_cnt <= unload_cnt + 11'd1;
                            state      <= ST_UNLOAD_REQ;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
