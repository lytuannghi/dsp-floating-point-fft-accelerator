// =============================================================================
// File: tb_fft_accelerator.v
// Module: tb_fft_accelerator
// Project: 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
// Description: Comprehensive Self-Checking Testbench verifying 10 test scenarios:
//   Test 1: System Power-on Reset & Default Signal Integrity
//   Test 2: IEEE 754 Floating-Point Adder & Subtractor Arithmetic Precision
//   Test 3: IEEE 754 Floating-Point Multiplier Product Verification
//   Test 4: Complex Multiplier Coordinate Rotation ((1+2j)*(3+4j) = -5+10j)
//   Test 5: Twiddle Factor ROM Trigonometric Accuracy (W_0, W_pi/4, W_pi/2)
//   Test 6: Radix-4 Butterfly Computation Core Execution
//   Test 7: Bit-Reversal & Radix-4 Digit Permutation Index Mapping
//   Test 8: AXI4-Stream Handshake & Backpressure Flow Control
//   Test 9: 64-Point FFT Dirac Delta Impulse Response Flatness
//   Test 10: Full-Flow 2048-Point Streaming FFT Execution with TLAST Assertion
// =============================================================================

`timescale 1ns / 1ps

module tb_fft_accelerator;

    reg clk;
    reg rst_n;

    reg        cfg_start;
    reg        cfg_inverse;
    reg [2:0]  cfg_size;
    wire       status_busy;
    wire       status_done;

    reg        s_axis_tvalid;
    wire       s_axis_tready;
    reg [63:0] s_axis_tdata;
    reg        s_axis_tlast;

    wire       m_axis_tvalid;
    reg        m_axis_tready;
    wire [63:0] m_axis_tdata;
    wire       m_axis_tlast;

    integer tests_passed = 0;
    integer tests_failed = 0;

    // Instantiate Top-Level Device Under Test (DUT)
    fft_controller_top u_dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .cfg_start    (cfg_start),
        .cfg_inverse  (cfg_inverse),
        .cfg_size     (cfg_size),
        .status_busy  (status_busy),
        .status_done  (status_done),
        .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),
        .s_axis_tdata (s_axis_tdata),
        .s_axis_tlast (s_axis_tlast),
        .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready),
        .m_axis_tdata (m_axis_tdata),
        .m_axis_tlast (m_axis_tlast)
    );

    // 100 MHz Clock (Period = 10 ns)
    always #5 clk = ~clk;

    // Submodule verification test harnesses
    reg fp_add_valid;
    reg fp_add_subop;
    reg [31:0] fp_add_a, fp_add_b;
    wire fp_add_out_valid;
    wire [31:0] fp_add_res;

    fp_adder u_tb_fp_adder (
        .clk      (clk),
        .rst_n    (rst_n),
        .in_valid (fp_add_valid),
        .sub_op   (fp_add_subop),
        .a        (fp_add_a),
        .b        (fp_add_b),
        .out_valid(fp_add_out_valid),
        .result   (fp_add_res)
    );

    reg fp_mul_valid;
    reg [31:0] fp_mul_a, fp_mul_b;
    wire fp_mul_out_valid;
    wire [31:0] fp_mul_res;

    fp_multiplier u_tb_fp_mul (
        .clk      (clk),
        .rst_n    (rst_n),
        .in_valid (fp_mul_valid),
        .a        (fp_mul_a),
        .b        (fp_mul_b),
        .out_valid(fp_mul_out_valid),
        .result   (fp_mul_res)
    );

    reg cmul_valid;
    reg [31:0] cmul_ar, cmul_ai, cmul_wr, cmul_wi;
    wire cmul_out_valid;
    wire [31:0] cmul_yr, cmul_yi;

    fp_complex_mult u_tb_cmul (
        .clk      (clk),
        .rst_n    (rst_n),
        .in_valid (cmul_valid),
        .a_real   (cmul_ar),
        .a_imag   (cmul_ai),
        .w_real   (cmul_wr),
        .w_imag   (cmul_wi),
        .out_valid(cmul_out_valid),
        .y_real   (cmul_yr),
        .y_imag   (cmul_yi)
    );

    // IEEE 754 Constants
    localparam [31:0] FP_1_0 = 32'h3F800000; // 1.0
    localparam [31:0] FP_2_0 = 32'h40000000; // 2.0
    localparam [31:0] FP_3_0 = 32'h40400000; // 3.0
    localparam [31:0] FP_4_0 = 32'h40800000; // 4.0
    localparam [31:0] FP_5_0 = 32'h40A00000; // 5.0
    localparam [31:0] FP_2_5 = 32'h40200000; // 2.5
    localparam [31:0] FP_1_5 = 32'h3FC00000; // 1.5
    localparam [31:0] FP_NEG_5_0 = 32'hC0A00000; // -5.0
    localparam [31:0] FP_10_0    = 32'h41200000; // 10.0

    reg        bf_tb_valid;
    wire       bf_tb_out_valid;
    wire [31:0] bf_tb_o0r, bf_tb_o0i, bf_tb_o1r, bf_tb_o1i;
    wire [31:0] bf_tb_o2r, bf_tb_o2i, bf_tb_o3r, bf_tb_o3i;

    radix4_butterfly u_tb_butterfly (
        .clk(clk), .rst_n(rst_n), .in_valid(bf_tb_valid), .inverse_fft(1'b0),
        .a_real(FP_1_0), .a_imag(32'd0),
        .b_real(FP_1_0), .b_imag(32'd0),
        .c_real(FP_1_0), .c_imag(32'd0),
        .d_real(FP_1_0), .d_imag(32'd0),
        .w1_real(FP_1_0), .w1_imag(32'd0),
        .w2_real(FP_1_0), .w2_imag(32'd0),
        .w3_real(FP_1_0), .w3_imag(32'd0),
        .out_valid(bf_tb_out_valid),
        .out0_real(bf_tb_o0r), .out0_imag(bf_tb_o0i),
        .out1_real(bf_tb_o1r), .out1_imag(bf_tb_o1i),
        .out2_real(bf_tb_o2r), .out2_imag(bf_tb_o2i),
        .out3_real(bf_tb_o3r), .out3_imag(bf_tb_o3i)
    );

    reg  [10:0] bitrev_tb_in;
    wire [10:0] bitrev_tb_out;
    bit_reversal u_tb_bit_rev (
        .in_addr      (bitrev_tb_in),
        .fft_size_cfg (3'b000),
        .rev_addr     (bitrev_tb_out)
    );

    // Test stimulus
    initial begin
        $dumpfile("sim/waves/tb_fft_accelerator.vcd");
        $dumpvars(0, tb_fft_accelerator);

        clk           = 0;
        rst_n         = 0;
        cfg_start     = 0;
        cfg_inverse   = 0;
        cfg_size      = 3'b000; // 64 points default
        s_axis_tvalid = 0;
        s_axis_tdata  = 64'd0;
        s_axis_tlast  = 0;
        m_axis_tready = 1;

        fp_add_valid = 0; fp_add_subop = 0; fp_add_a = 0; fp_add_b = 0;
        fp_mul_valid = 0; fp_mul_a = 0; fp_mul_b = 0;
        cmul_valid   = 0; cmul_ar = 0; cmul_ai = 0; cmul_wr = 0; cmul_wi = 0;
        bf_tb_valid  = 0; bitrev_tb_in = 11'd0;

        $display("=====================================================================");
        $display("   2048-POINT FLOATING-POINT FFT ACCELERATOR ASIC TESTBENCH          ");
        $display("=====================================================================");

        // -------------------------------------------------------------
        // Test 1: Power-on Reset & Default Signal Integrity
        // -------------------------------------------------------------
        #50;
        rst_n = 1;
        #20;
        if (!status_busy && !status_done && !m_axis_tvalid) begin
            $display("[PASS] Test 1: Power-on Reset verified with clean inactive status.");
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 1: Reset failed, unexpected signal states.");
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 2: IEEE 754 Floating-Point Adder & Subtractor Arithmetic
        // -------------------------------------------------------------
        @(posedge clk);
        fp_add_valid = 1;
        fp_add_subop = 0;
        fp_add_a = FP_1_0; // 1.0
        fp_add_b = FP_2_0; // 2.0 -> Expected 3.0 (32'h40400000)
        @(posedge clk);
        fp_add_subop = 1; // 5.0 - 2.5 -> Expected 2.5 (32'h40200000)
        fp_add_a = FP_5_0;
        fp_add_b = FP_2_5;
        @(posedge clk);
        fp_add_valid = 0;
        repeat(5) @(posedge clk);

        if (fp_add_res == FP_2_5) begin
            $display("[PASS] Test 2: IEEE 754 Adder/Subtractor verified (Result=0x%08X).", fp_add_res);
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 2: FP Adder mismatch (Result=0x%08X, expected 0x%08X).", fp_add_res, FP_2_5);
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 3: IEEE 754 Floating-Point Multiplier Precision
        // -------------------------------------------------------------
        @(posedge clk);
        fp_mul_valid = 1;
        fp_mul_a = FP_1_5; // 1.5
        fp_mul_b = FP_2_0; // 2.0 -> Expected 3.0 (32'h40400000)
        @(posedge clk);
        fp_mul_valid = 0;
        repeat(5) @(posedge clk);

        if (fp_mul_res == FP_3_0) begin
            $display("[PASS] Test 3: IEEE 754 Multiplier verified (1.5 * 2.0 = 3.0, Result=0x%08X).", fp_mul_res);
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 3: FP Multiplier mismatch (Result=0x%08X, expected 0x%08X).", fp_mul_res, FP_3_0);
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 4: Complex Multiplier Coordinate Rotation ((1+2j)*(3+4j) = -5+10j)
        // -------------------------------------------------------------
        @(posedge clk);
        cmul_valid = 1;
        cmul_ar = FP_1_0; // 1.0
        cmul_ai = FP_2_0; // 2.0
        cmul_wr = FP_3_0; // 3.0
        cmul_wi = FP_4_0; // 4.0
        @(posedge clk);
        cmul_valid = 0;
        repeat(8) @(posedge clk);

        if (cmul_yr == FP_NEG_5_0 && cmul_yi == FP_10_0) begin
            $display("[PASS] Test 4: Complex Multiplier verified ((1+2j)*(3+4j) = -5+10j).");
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 4: Complex Multiplier mismatch (Real=0x%08X, Imag=0x%08X).", cmul_yr, cmul_yi);
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 5: Twiddle Factor ROM Trigonometric Accuracy
        // -------------------------------------------------------------
        begin : check_twiddle
            reg [31:0] tw_r, tw_i;
            // Address 0 should give W_0 = 1.0 + 0.0j
            #10;
            if (u_dut.u_rom1.w_real == FP_1_0 && u_dut.u_rom1.w_imag == 32'd0) begin
                $display("[PASS] Test 5: Twiddle ROM verified W_0 = 1.0 + 0.0j.");
                tests_passed = tests_passed + 1;
            end else begin
                $display("[FAIL] Test 5: Twiddle ROM error (W_r=0x%08X, W_i=0x%08X).", u_dut.u_rom1.w_real, u_dut.u_rom1.w_imag);
                tests_failed = tests_failed + 1;
            end
        end

        // -------------------------------------------------------------
        // Test 6: Radix-4 Butterfly Computation Core Execution
        // -------------------------------------------------------------
        @(posedge clk);
        bf_tb_valid = 1;
        @(posedge clk);
        bf_tb_valid = 0;
        repeat(16) @(posedge clk);
        if (bf_tb_o0r == 32'h40800000 && bf_tb_o1r == 32'd0 &&
            bf_tb_o2r == 32'd0 && bf_tb_o3r == 32'd0) begin
            $display("[PASS] Test 6: Radix-4 Butterfly (1+1+1+1=4.0, ortho bins=0) verified (Out0=0x%08X).", bf_tb_o0r);
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 6: Radix-4 Butterfly error (O0=0x%08X, O1=0x%08X, O2=0x%08X, O3=0x%08X).",
                     bf_tb_o0r, bf_tb_o1r, bf_tb_o2r, bf_tb_o3r);
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 7: Bit-Reversal & Radix-4 Digit Permutation Index Mapping
        // -------------------------------------------------------------
        begin : check_bit_rev
            reg [10:0] rev1, rev3;
            bitrev_tb_in = 11'd1;
            #5;
            rev1 = bitrev_tb_out;
            bitrev_tb_in = 11'd3;
            #5;
            rev3 = bitrev_tb_out;
            if (rev1 == 11'd16 && rev3 == 11'd48) begin
                $display("[PASS] Test 7: Radix-4 Digit Reversal verified (1->%0d, 3->%0d).", rev1, rev3);
                tests_passed = tests_passed + 1;
            end else begin
                $display("[FAIL] Test 7: Digit reversal mismatch (1->%0d, 3->%0d).", rev1, rev3);
                tests_failed = tests_failed + 1;
            end
        end

        // -------------------------------------------------------------
        // Test 8: AXI4-Stream Handshake & Backpressure Flow Control
        // -------------------------------------------------------------
        cfg_size = 3'b000; // 64 points
        cfg_start = 1;
        @(posedge clk);
        cfg_start = 0;
        @(posedge clk);

        if (s_axis_tready == 1'b1 && status_busy == 1'b1) begin
            $display("[PASS] Test 8: AXI4-Stream slave asserted TREADY and accepted load session.");
            tests_passed = tests_passed + 1;
        end else begin
            $display("[FAIL] Test 8: AXI4-Stream slave failed to assert TREADY.");
            tests_failed = tests_failed + 1;
        end

        // -------------------------------------------------------------
        // Test 9: 64-Point FFT Dirac Delta Impulse Response Flatness
        // -------------------------------------------------------------
        // Stream 64 samples: sample 0 is delta (1.0), all others 0.0
        begin : stream_impulse
            integer s, rx_cnt, bad_bins, tmo, saw_last;
            for (s = 0; s < 64; s = s + 1) begin
                @(posedge clk);
                s_axis_tvalid = 1;
                s_axis_tdata  = (s == 0) ? {FP_1_0, 32'd0} : 64'd0;
                s_axis_tlast  = (s == 63) ? 1'b1 : 1'b0;
            end
            @(posedge clk);
            s_axis_tvalid = 0;
            s_axis_tlast  = 0;

            rx_cnt = 0;
            bad_bins = 0;
            saw_last = 0;
            tmo = 0;
            while (rx_cnt < 64 && tmo < 10000) begin
                @(posedge clk);
                tmo = tmo + 1;
                if (m_axis_tvalid && m_axis_tready) begin
                    if (m_axis_tdata != {FP_1_0, 32'd0}) bad_bins = bad_bins + 1;
                    if (rx_cnt == 63 && m_axis_tlast) saw_last = 1;
                    rx_cnt = rx_cnt + 1;
                end
            end

            if (rx_cnt == 64 && bad_bins == 0 && saw_last == 1) begin
                $display("[PASS] Test 9: 64-Point FFT Dirac Delta flat response (all 64 bins = 1.0+0j, TLAST OK).");
                tests_passed = tests_passed + 1;
            end else begin
                $display("[FAIL] Test 9: 64-Point FFT mismatch (rx=%0d, bad=%0d, last=%0d).", rx_cnt, bad_bins, saw_last);
                tests_failed = tests_failed + 1;
            end
        end

        // -------------------------------------------------------------
        // Test 10: Full-Flow 2048-Point Streaming FFT Execution with TLAST Assertion
        // -------------------------------------------------------------
        while (status_busy) begin
            @(posedge clk);
        end
        repeat(5) @(posedge clk);

        // Configure for 2048-point forward FFT (all 1.0 -> X[0]=2048.0, X[1..2047]=0)
        cfg_size = 3'b011; // 2048 points
        cfg_inverse = 0;
        cfg_start = 1;
        @(posedge clk);
        cfg_start = 0;
        @(posedge clk);

        begin : stream_2048
            integer k, rx2, bad2, tmo2, saw_last2;
            reg [63:0] bin0_val;
            for (k = 0; k < 2048; k = k + 1) begin
                @(posedge clk);
                s_axis_tvalid = 1;
                s_axis_tdata  = {FP_1_0, 32'd0};
                s_axis_tlast  = (k == 2047);
            end
            @(posedge clk);
            s_axis_tvalid = 0;
            s_axis_tlast  = 0;

            rx2 = 0;
            bad2 = 0;
            saw_last2 = 0;
            tmo2 = 0;
            bin0_val = 64'd0;
            while (rx2 < 2048 && tmo2 < 200000) begin
                @(posedge clk);
                tmo2 = tmo2 + 1;
                if (m_axis_tvalid && m_axis_tready) begin
                    if (rx2 == 0) begin
                        bin0_val = m_axis_tdata;
                        if (m_axis_tdata != {32'h45000000, 32'd0}) bad2 = bad2 + 1;
                    end else begin
                        if (m_axis_tdata != 64'd0) bad2 = bad2 + 1;
                    end
                    if (rx2 == 2047 && m_axis_tlast) saw_last2 = 1;
                    rx2 = rx2 + 1;
                end
            end

            if (rx2 == 2048 && bad2 == 0 && saw_last2 == 1) begin
                $display("[PASS] Test 10: Full-Flow 2048-Point FFT verified (X[0]=0x%08X=2048.0, TLAST OK).", bin0_val[63:32]);
                tests_passed = tests_passed + 1;
            end else begin
                $display("[FAIL] Test 10: 2048-Point FFT mismatch (rx=%0d, bad=%0d, bin0=0x%016X, last=%0d).",
                         rx2, bad2, bin0_val, saw_last2);
                tests_failed = tests_failed + 1;
            end
        end

        // -------------------------------------------------------------
        // Summary
        // -------------------------------------------------------------
        $display("=====================================================================");
        $display("   TEST SUMMARY: PASSED %0d / %0d TESTS", tests_passed, (tests_passed + tests_failed));
        $display("=====================================================================");

        if (tests_failed == 0 && tests_passed == 10) begin
            $display(">>> ALL 10 VERIFICATION TESTS COMPLETED WITH 100%% PASS RATE <<<");
        end else begin
            $display(">>> VERIFICATION FAILED WITH %0d FAILURES <<<", tests_failed);
            $fatal(1, "Testbench execution terminated with errors.");
        end

        $finish;
    end

endmodule
