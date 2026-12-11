`timescale 1ns / 1ps

// Comment this out if you are compiling with the real leaf modules:
// (pxpos_pyposs_vpatch_idx_calulator, xmatch_ymatch_unit, class_rule_extractor, convolution, class_sum_argmax)
`define USE_LEAF_STUBS

`ifdef USE_LEAF_STUBS
// =============================================================================
// Minimal Leaf Stubs for Datapath & Loader Verification
// =============================================================================
module pxpos_pyposs_vpatch_idx_calulator #(
    parameter IMG_WIDTH  = 32,
    parameter IMG_HEIGHT = 32,
    parameter BLOCK_ID_W = 2,
    parameter COL_ADDR_W = (IMG_WIDTH <= 1) ? 1 : $clog2(IMG_WIDTH),
    parameter XT_W       = IMG_WIDTH - 3,
    parameter YT_W       = IMG_HEIGHT - 3
)(
    input  wire [COL_ADDR_W-1:0] wc,
    input  wire [2:0]            patch_size,
    input  wire [2:0]            stride,
    input  wire [BLOCK_ID_W-1:0] block_id,
    input  wire [5:0]            img_width,
    input  wire [5:0]            img_height,
    output wire [XT_W-1:0]       xpos,
    output wire                  valid_x,
    output wire [7:0]            cu_valid,
    output wire [7:0]            cu_active,
    output wire [YT_W*8-1:0]     ypos_flat,
    output wire [55:0]           is_residue_flat,
    output wire [167:0]          row_idx_flat
);
    assign xpos            = {XT_W{1'b0}};
    assign valid_x         = (wc >= (patch_size - 1'b1)) && (wc < img_width);
    assign cu_valid        = 8'hFF;
    assign cu_active       = 8'hFF;
    assign ypos_flat       = {(YT_W*8){1'b0}};
    // Default row_idx maps row gr -> gr (0..6) from current pixel_in stream (is_residue=0)
    assign is_residue_flat = 56'd0;
    genvar gk, gr;
    generate
        for (gk = 0; gk < 8; gk = gk + 1) begin : gen_k
            for (gr = 0; gr < 7; gr = gr + 1) begin : gen_r
                wire [2:0] r_idx = gr[2:0];
                assign row_idx_flat[(((gk * 7) + gr) * 3) +: 3] = r_idx;
            end
        end
    endgenerate
endmodule

module xmatch_ymatch_unit #(
    parameter IMG_WIDTH  = 32,
    parameter IMG_HEIGHT = 32
)(
    output wire                  xmatch,
    output wire [7:0]            ymatch,
    input  wire [255:0]          clause,
    input  wire [IMG_WIDTH-1:0]  p1x1,
    input  wire [IMG_HEIGHT-1:0] p1y1, p2y1, p3y1, p4y1, p5y1, p6y1, p7y1, p8y1,
    input  wire [2:0]            patch_size,
    input  wire                  img_size32
);
    assign xmatch = 1'b1;
    assign ymatch = 8'hFF;
endmodule

module class_rule_extractor (
    input  wire [255:0] clause,
    output wire [48:0]  patch_neg_rule,
    output wire [48:0]  patch_rule,
    input  wire [2:0]   patch_size,
    input  wire         img_size32
);
    assign patch_rule     = clause[48:0];
    assign patch_neg_rule = clause[97:49];
endmodule

module convolution (
    input  wire        xpos_match,
    input  wire        ypos_match,
    output reg         clause_op,
    input  wire        clk,
    input  wire        conv_compute,
    input  wire        cu_en,
    input  wire        i_rst_n,
    input  wire [48:0] neg_rule,
    input  wire [2:0]  patch_size,
    input  wire [6:0]  pixels,
    input  wire        accel_rst,
    input  wire        img_rst,
    input  wire [48:0] rule
);
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n)                  clause_op <= 1'b0;
        else if (accel_rst || img_rst) clause_op <= 1'b0;
        else if (conv_compute && cu_en) clause_op <= (|pixels) & xpos_match & ypos_match;
        else                           clause_op <= 1'b0;
    end
endmodule

module class_sum_argmax #(
    parameter MAX_CLAUSEN = 140,
    parameter MAX_CLASSN  = 10,
    parameter WEIGHT_BITS = 9,
    parameter PIPE_LAT    = 3,
    parameter CLASS_ID_W  = (MAX_CLASSN <= 1) ? 1 : $clog2(MAX_CLASSN),
    parameter CLASS_CNT_W = $clog2(MAX_CLASSN + 1)
)(
    input  wire                          clk,
    input  wire                          i_rst_n,
    input  wire                          accel_rst,
    input  wire                          img_rst,
    input  wire                          img_scan_done,
    input  wire [CLASS_CNT_W-1:0]        active_classes,
    input  wire [MAX_CLAUSEN-1:0]        clause_op,
    input  wire [MAX_CLAUSEN*WEIGHT_BITS-1:0] weight_flat,
    output reg  [CLASS_ID_W-1:0]         weight_class_sel,
    output reg  [CLASS_ID_W-1:0]         class_op,
    output reg                           img_inference_done
);
    reg [3:0] sweep_cnt;
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            sweep_cnt          <= 4'd0;
            weight_class_sel   <= {CLASS_ID_W{1'b0}};
            class_op           <= {CLASS_ID_W{1'b0}};
            img_inference_done <= 1'b0;
        end else if (accel_rst || img_rst) begin
            sweep_cnt          <= 4'd0;
            weight_class_sel   <= {CLASS_ID_W{1'b0}};
            class_op           <= {CLASS_ID_W{1'b0}};
            img_inference_done <= 1'b0;
        end else if (img_scan_done && !img_inference_done) begin
            if (sweep_cnt < active_classes) begin
                weight_class_sel <= sweep_cnt[CLASS_ID_W-1:0];
                sweep_cnt        <= sweep_cnt + 1'b1;
            end else begin
                class_op           <= 4'd3; // Dummy winning class 3 for handshake check
                img_inference_done <= 1'b1;
            end
        end
    end
endmodule
`endif


// =============================================================================
// Main Verification Testbench
// =============================================================================
module tb_rconvcotm_loader;

    // -------------------------------------------------------------------------
    // Parameters (Scaled down MAX_CLAUSEN for fast simulation, or keep 140)
    // -------------------------------------------------------------------------
    parameter CONFIG_DATA_WIDTH = 32;
    parameter IMG_HEIGHT        = 32;
    parameter IMG_WIDTH         = 32;
    parameter MAX_CLASSN        = 10;
    parameter MAX_CLAUSEN       = 16;   // Set to 16 for fast TB elaboration; works identically for 140
    parameter CLAUSE_WIDTH      = 256;
    parameter CLASSES_PER_WORD  = 3;
    parameter WORDS_PER_CLAUSE  = CLAUSE_WIDTH / CONFIG_DATA_WIDTH; // 8 words
    parameter WEIGHT_WORDS_MAX  = (MAX_CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD; // 4 words

    // -------------------------------------------------------------------------
    // DUT Signals
    // -------------------------------------------------------------------------
    reg                          clk;
    reg                          i_rst_n;
    reg                          accel_rst;

    reg                          init_done;
    reg                          start_compute;
    reg                          result_read;
    reg                          img_rst;

    // Stream 1: Parameters
    reg                          params_valid;
    reg  [CONFIG_DATA_WIDTH-1:0] model_params;
    reg                          params_ld_done;
    wire                         params_read_rdy;

    // Stream 2: Clauses
    reg                          clause_valid;
    reg  [CONFIG_DATA_WIDTH-1:0] clause_write;
    reg                          clause_ld_done;
    wire                         clause_read_rdy;

    // Stream 3: Weights
    reg                          weight_valid;
    reg  [CONFIG_DATA_WIDTH-1:0] weight_write;
    reg                          weight_ld_done;
    wire                         weight_read_rdy;

    // Stream 4: Image
    reg                          img_data_valid;
    reg  [CONFIG_DATA_WIDTH-1:0] img_data;
    reg                          img_ld_done;
    wire                         img_data_read_rdy;

    // Status & Outputs
    wire                         params_cfg_done;
    wire                         clause_cfg_done;
    wire                         weight_cfg_done;
    wire                         img_cfg_done;
    wire                         cfg_done;
    wire                         img_scan_done;
    wire                         img_inference_done;
    wire [3:0]                   result;
    wire                         result_valid;
    wire                         clause_overflow_err;
    wire                         weight_overflow_err;
    wire                         img_overflow_err;

    // -------------------------------------------------------------------------
    // Local Golden Memories for Verification
    // -------------------------------------------------------------------------
    reg [CLAUSE_WIDTH-1:0]      golden_clauses [0:MAX_CLAUSEN-1];
    reg signed [8:0]            golden_weights [0:MAX_CLAUSEN-1][0:MAX_CLASSN-1];
    reg [CONFIG_DATA_WIDTH-1:0] golden_img     [0:IMG_HEIGHT-1];

    integer err_count = 0;

    // -------------------------------------------------------------------------
    // Clock Generation (100 MHz)
    // -------------------------------------------------------------------------
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // DUT Instantiation
    // -------------------------------------------------------------------------
    rconvcotm #(
        .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH),
        .IMG_HEIGHT        (IMG_HEIGHT),
        .IMG_WIDTH         (IMG_WIDTH),
        .MAX_CLASSN        (MAX_CLASSN),
        .MAX_CLAUSEN       (MAX_CLAUSEN),
        .CLAUSE_WIDTH      (CLAUSE_WIDTH),
        .CLASSES_PER_WORD  (CLASSES_PER_WORD)
    ) dut (
        .clk                 (clk),
        .i_rst_n             (i_rst_n),
        .accel_rst           (accel_rst),
        .init_done           (init_done),
        .start_compute       (start_compute),
        .result_read         (result_read),
        .img_rst             (img_rst),

        .params_valid        (params_valid),
        .model_params        (model_params),
        .params_ld_done      (params_ld_done),
        .params_read_rdy     (params_read_rdy),

        .clause_valid        (clause_valid),
        .clause_write        (clause_write),
        .clause_ld_done      (clause_ld_done),
        .clause_read_rdy     (clause_read_rdy),

        .weight_valid        (weight_valid),
        .weight_write        (weight_write),
        .weight_ld_done      (weight_ld_done),
        .weight_read_rdy     (weight_read_rdy),

        .img_data_valid      (img_data_valid),
        .img_data            (img_data),
        .img_ld_done         (img_ld_done),
        .img_data_read_rdy   (img_data_read_rdy),

        .params_cfg_done     (params_cfg_done),
        .clause_cfg_done     (clause_cfg_done),
        .weight_cfg_done     (weight_cfg_done),
        .img_cfg_done        (img_cfg_done),
        .cfg_done            (cfg_done),

        .img_scan_done       (img_scan_done),
        .img_inference_done  (img_inference_done),
        .result              (result),
        .result_valid        (result_valid),

        .clause_overflow_err (clause_overflow_err),
        .weight_overflow_err (weight_overflow_err),
        .img_overflow_err    (img_overflow_err)
    );

    // =========================================================================
    // TASK 1: Global Reset & Initialization
    // =========================================================================
    task automatic task_global_reset();
        begin
            $display("\n[%0t] === TASK: Global Asynchronous Reset ===", $time);
            i_rst_n        = 1'b0;
            accel_rst      = 1'b0;
            init_done      = 1'b0;
            start_compute  = 1'b0;
            result_read    = 1'b0;
            img_rst        = 1'b0;

            params_valid   = 1'b0;
            model_params   = 32'd0;
            params_ld_done = 1'b0;

            clause_valid   = 1'b0;
            clause_write   = 32'd0;
            clause_ld_done = 1'b0;

            weight_valid   = 1'b0;
            weight_write   = 32'd0;
            weight_ld_done = 1'b0;

            img_data_valid = 1'b0;
            img_data       = 32'd0;
            img_ld_done    = 1'b0;

            repeat (4) @(posedge clk);
            i_rst_n = 1'b1;
            repeat (2) @(posedge clk);
        end
    endtask

    // =========================================================================
    // TASK 2: Load & Verify Model Parameters
    // =========================================================================
    // Packs:
    //   [2:0]   = patch_size
    //   [5:3]   = stride
    //   [15:6]  = clause_limit
    //   [19:16] = classes
    //   [25:20] = img_width
    //   [31:26] = img_height
    // =========================================================================
    task automatic task_load_and_verify_params(
        input [2:0] p_patch_size,
        input [2:0] p_stride,
        input [9:0] p_clauses,
        input [3:0] p_classes,
        input [5:0] p_width,
        input [5:0] p_height
    );
        reg [31:0] packed_word;
        reg [13:0] exp_weight_limit;
        begin
            $display("\n[%0t] === TASK: Loading Model Parameters ===", $time);
            packed_word = {p_height, p_width, p_classes, p_clauses, p_stride, p_patch_size};

            // Move FSM from ST_IDLE -> ST_READ_PARAMS
            @(posedge clk);
            init_done <= 1'b1;
            @(posedge clk);
            init_done <= 1'b0;

            // Wait for ready
            while (!params_read_rdy) @(posedge clk);

            // Drive valid parameter word
            params_valid <= 1'b1;
            model_params <= packed_word;
            @(posedge clk);
            params_valid <= 1'b0;
            model_params <= 32'd0;

            // Wait 1 cycle for shadow registers in tm_datapath to latch
            @(posedge clk);

            exp_weight_limit = ((p_classes + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD) * p_clauses;

            // Verify decoded signals in datapath
            if (dut.u_tm_datapath.cfg_patch_size   !== p_patch_size ||
                dut.u_tm_datapath.cfg_stride       !== p_stride     ||
                dut.u_tm_datapath.cfg_clause_limit !== p_clauses    ||
                dut.u_tm_datapath.cfg_classes      !== p_classes    ||
                dut.u_tm_datapath.cfg_img_width    !== p_width      ||
                dut.u_tm_datapath.cfg_img_height   !== p_height     ||
                dut.u_tm_datapath.cfg_weight_limit !== exp_weight_limit ||
                params_cfg_done                    !== 1'b1) begin
                $display("  [ERROR] Parameter decoding mismatch!");
                $display("    Expected: K=%0d, S=%0d, Clauses=%0d, Classes=%0d, W=%0d, H=%0d, W_Limit=%0d",
                         p_patch_size, p_stride, p_clauses, p_classes, p_width, p_height, exp_weight_limit);
                $display("    Got     : K=%0d, S=%0d, Clauses=%0d, Classes=%0d, W=%0d, H=%0d, W_Limit=%0d",
                         dut.u_tm_datapath.cfg_patch_size, dut.u_tm_datapath.cfg_stride,
                         dut.u_tm_datapath.cfg_clause_limit, dut.u_tm_datapath.cfg_classes,
                         dut.u_tm_datapath.cfg_img_width, dut.u_tm_datapath.cfg_img_height,
                         dut.u_tm_datapath.cfg_weight_limit);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Parameters decoded accurately: K=%0d, S=%0d, Clauses=%0d, Classes=%0d, Img=%0dx%0d, WeightWords=%0d",
                         p_patch_size, p_stride, p_clauses, p_classes, p_width, p_height, exp_weight_limit);
            end
        end
    endtask

    // =========================================================================
    // TASK 3: Stream Clauses into Accelerator
    // =========================================================================
    task automatic task_load_clauses(input integer num_clauses);
        integer c, w;
        reg [31:0] word_to_send;
        begin
            $display("\n[%0t] === TASK: Streaming %0d Clauses (%0d words total) ===",
                     $time, num_clauses, num_clauses * WORDS_PER_CLAUSE);

            for (c = 0; c < num_clauses; c = c + 1) begin
                for (w = 0; w < WORDS_PER_CLAUSE; w = w + 1) begin
                    // Generate deterministic recognizable 32-bit pattern per (clause, word)
                    word_to_send = {8'hC0, c[7:0], w[7:0], (c[7:0] ^ w[7:0])};
                    golden_clauses[c][w*32 +: 32] = word_to_send;

                    while (!clause_read_rdy) @(posedge clk);
                    clause_valid <= 1'b1;
                    clause_write <= word_to_send;
                    @(posedge clk);
                end
            end
            clause_valid <= 1'b0;
            clause_write <= 32'd0;

            // Wait for controller to transition & loader pipeline to commit last word
            repeat (3) @(posedge clk);

            if (!clause_cfg_done || clause_overflow_err) begin
                $display("  [ERROR] Clause load status issue: clause_cfg_done=%b, overflow=%b",
                         clause_cfg_done, clause_overflow_err);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Controller completed clause stream (clause_cfg_done=1, overflow=0).");
            end
        end
    endtask

    // =========================================================================
    // TASK 4: Verify Clauses Stored in Distributed Columns
    // =========================================================================
    // Uses generate-block array probing to inspect each column's clause_pad
    // =========================================================================
    reg [CLAUSE_WIDTH-1:0] probed_clauses [0:MAX_CLAUSEN-1];
    genvar gc;
    generate
        for (gc = 0; gc < MAX_CLAUSEN; gc = gc + 1) begin : gen_probe_clauses
            always @(*) begin
                probed_clauses[gc] = dut.u_tm_datapath.g_col[gc].u_conv_units_column.clause_pad;
            end
        end
    endgenerate

    task automatic task_verify_clauses(input integer num_clauses);
        integer c;
        integer local_err;
        begin
            $display("\n[%0t] === TASK: Verifying Distributed Clause Storage ===", $time);
            local_err = 0;
            for (c = 0; c < num_clauses; c = c + 1) begin
                if (probed_clauses[c] !== golden_clauses[c]) begin
                    $display("  [ERROR] Clause[%0d] mismatch!\n    Expected: %h\n    Got     : %h",
                             c, golden_clauses[c], probed_clauses[c]);
                    local_err = local_err + 1;
                end
            end
            // Also check that inactive columns (>= num_clauses) remained all-zeros
            for (c = num_clauses; c < MAX_CLAUSEN; c = c + 1) begin
                if (probed_clauses[c] !== {CLAUSE_WIDTH{1'b0}}) begin
                    $display("  [ERROR] Inactive Clause[%0d] was overwritten: %h", c, probed_clauses[c]);
                    local_err = local_err + 1;
                end
            end

            if (local_err == 0)
                $display("  [PASS] All %0d active clauses and %0d inactive columns verified bit-exact!",
                         num_clauses, MAX_CLAUSEN - num_clauses);
            else
                err_count = err_count + local_err;
        end
    endtask

    // =========================================================================
    // TASK 5: Stream Packed Weights into Accelerator
    // =========================================================================
    // Packs 3 signed 9-bit weights per 32-bit word:
    //   [8:0]   = class 3w
    //   [17:9]  = class 3w + 1
    //   [26:18] = class 3w + 2
    // =========================================================================
    task automatic task_load_weights(input integer num_clauses, input integer num_classes);
        integer c, w, w_per_clause;
        integer cls0, cls1, cls2;
        reg signed [8:0] wt0, wt1, wt2;
        reg [31:0] packed_wt_word;
        begin
            w_per_clause = (num_classes + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD;
            $display("\n[%0t] === TASK: Streaming Packed Weights (%0d clauses x %0d words/clause = %0d words) ===",
                     $time, num_clauses, w_per_clause, num_clauses * w_per_clause);

            for (c = 0; c < num_clauses; c = c + 1) begin
                for (w = 0; w < w_per_clause; w = w + 1) begin
                    cls0 = 3 * w;
                    cls1 = 3 * w + 1;
                    cls2 = 3 * w + 2;

                    // Generate signed 9-bit test weights (alternating positive and negative values)
                    wt0 = (cls0 < num_classes) ? $signed((c * 13 + cls0 * 7 + 5) % 120) * ((cls0[0]) ? -1 : 1) : 9'sd0;
                    wt1 = (cls1 < num_classes) ? $signed((c * 13 + cls1 * 7 + 5) % 120) * ((cls1[0]) ? -1 : 1) : 9'sd0;
                    wt2 = (cls2 < num_classes) ? $signed((c * 13 + cls2 * 7 + 5) % 120) * ((cls2[0]) ? -1 : 1) : 9'sd0;

                    if (cls0 < num_classes) golden_weights[c][cls0] = wt0;
                    if (cls1 < num_classes) golden_weights[c][cls1] = wt1;
                    if (cls2 < num_classes) golden_weights[c][cls2] = wt2;

                    packed_wt_word = {5'd0, wt2[8:0], wt1[8:0], wt0[8:0]};

                    while (!weight_read_rdy) @(posedge clk);
                    weight_valid <= 1'b1;
                    weight_write <= packed_wt_word;
                    @(posedge clk);
                end
            end
            weight_valid <= 1'b0;
            weight_write <= 32'd0;

            repeat (3) @(posedge clk);

            if (!weight_cfg_done || weight_overflow_err) begin
                $display("  [ERROR] Weight load status issue: weight_cfg_done=%b, overflow=%b",
                         weight_cfg_done, weight_overflow_err);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Controller completed weight stream (weight_cfg_done=1, overflow=0).");
            end
        end
    endtask

    // =========================================================================
    // TASK 6: Verify Unpacked 9-bit Signed Weights Across Columns & Classes
    // =========================================================================
    task automatic task_verify_weights(input integer num_clauses, input integer num_classes);
        integer c, cls;
        integer local_err;
        reg signed [8:0] hw_wt;
        begin
            $display("\n[%0t] === TASK: Verifying Unpacked 9-bit Weights via weight_class_sel Mux ===", $time);
            local_err = 0;

            for (cls = 0; cls < num_classes; cls = cls + 1) begin
                // Force weight_class_sel in datapath to read back every class slice from col_weight_flat
                force dut.u_tm_datapath.weight_class_sel = cls[3:0];
                #1; // Allow combinational read mux to settle

                for (c = 0; c < num_clauses; c = c + 1) begin
                    hw_wt = $signed(dut.u_tm_datapath.col_weight_flat[c*9 +: 9]);
                    if (hw_wt !== golden_weights[c][cls]) begin
                        $display("  [ERROR] Weight mismatch at Clause[%0d], Class[%0d]: Expected=%0d, Got=%0d",
                                 c, cls, golden_weights[c][cls], hw_wt);
                        local_err = local_err + 1;
                    end
                end

                // Check that inactive clauses output 0 weight (col_en gating check)
                for (c = num_clauses; c < MAX_CLAUSEN; c = c + 1) begin
                    hw_wt = $signed(dut.u_tm_datapath.col_weight_flat[c*9 +: 9]);
                    if (hw_wt !== 9'sd0) begin
                        $display("  [ERROR] Inactive Clause[%0d] leaked non-zero weight=%0d", c, hw_wt);
                        local_err = local_err + 1;
                    end
                end
            end

            release dut.u_tm_datapath.weight_class_sel;
            @(posedge clk);

            if (local_err == 0)
                $display("  [PASS] All %0d x %0d unpacked 9-bit signed weights verified!", num_clauses, num_classes);
            else
                err_count = err_count + local_err;
        end
    endtask

    // =========================================================================
    // TASK 7: Stream Image Rows & Verify img_memory Storage
    // =========================================================================
    task automatic task_load_and_verify_image(input integer img_h, input integer seed);
        integer r;
        integer local_err;
        reg [31:0] row_word;
        begin
            $display("\n[%0t] === TASK: Loading Image (%0d rows, seed=%0d) ===", $time, img_h, seed);
            local_err = 0;

            for (r = 0; r < img_h; r = r + 1) begin
                // Create a distinct bit pattern per row so vertical 8-row gather is easy to verify
                row_word = (32'hA5A5_0000 + (seed << 8) + r) ^ (32'h0101_0101 * r);
                golden_img[r] = row_word;

                while (!img_data_read_rdy) @(posedge clk);
                img_data_valid <= 1'b1;
                img_data       <= row_word;
                @(posedge clk);
            end
            img_data_valid <= 1'b0;
            img_data       <= 32'd0;

            repeat (2) @(posedge clk);

            if (!img_cfg_done || !cfg_done || img_overflow_err) begin
                $display("  [ERROR] Image load status issue: img_cfg_done=%b, cfg_done=%b, overflow=%b",
                         img_cfg_done, cfg_done, img_overflow_err);
                err_count = err_count + 1;
            end

            // Check internal storage in u_img_memory
            for (r = 0; r < img_h; r = r + 1) begin
                if (dut.u_img_memory.mem[r] !== golden_img[r]) begin
                    $display("  [ERROR] img_memory[%0d] mismatch! Expected=%h, Got=%h",
                             r, golden_img[r], dut.u_img_memory.mem[r]);
                    local_err = local_err + 1;
                end
            end

            if (local_err == 0)
                $display("  [PASS] All %0d image rows stored in img_memory & cfg_done=1!", img_h);
            else
                err_count = err_count + local_err;
        end
    endtask

    // =========================================================================
    // TASK 8: Run Streaming Datapath & Verify Column Gather + Residue Buffer
    // =========================================================================
    // Monitors:
    //   1. img_memory 8-row vertical slice gather (col_data[7:0] vs golden_img)
    //   2. buffer.v residue delay line (residues[0..5] == previous block's rows 7..2)
    //   3. Full scan completion (img_scan_done & result_valid)
    // =========================================================================
    task automatic task_run_and_verify_stream_datapath();
        integer beat_count;
        integer stream_err;
        integer blk, col, bit_idx, row_addr;
        reg [7:0] exp_col_byte;
        reg [5:0] exp_residues;
        begin
            $display("\n[%0t] === TASK: Triggering start_compute & Verifying Column/Residue Stream ===", $time);
            beat_count = 0;
            stream_err = 0;

            @(posedge clk);
            start_compute <= 1'b1;
            @(posedge clk);
            start_compute <= 1'b0;

            // Monitor every valid column beat until img_scan_done asserts
            while (!img_scan_done) begin
                @(posedge clk);
                if (dut.img_col_valid) begin
                    blk = dut.img_block_id;
                    col = dut.img_wc;
                    beat_count = beat_count + 1;

                    // 1. Compute expected 8-bit vertical column from golden_img
                    for (bit_idx = 0; bit_idx < 8; bit_idx = bit_idx + 1) begin
                        row_addr = blk * 8 + bit_idx;
                        exp_col_byte[bit_idx] = (row_addr < IMG_HEIGHT) ? golden_img[row_addr][col] : 1'b0;
                    end

                    if (dut.img_col_data !== exp_col_byte) begin
                        $display("  [ERROR] Column gather mismatch at Block=%0d, Col=%0d: Exp=%b, Got=%b",
                                 blk, col, exp_col_byte, dut.img_col_data);
                        stream_err = stream_err + 1;
                    end

                    // 2. Verify residue buffer output on block >= 1
                    // Residue[0] = prev block Row 7 ... Residue[5] = prev block Row 2
                    if (blk == 0) begin
                        exp_residues = 6'd0;
                    end else begin
                        for (bit_idx = 0; bit_idx < 6; bit_idx = bit_idx + 1) begin
                            row_addr = (blk - 1) * 8 + (7 - bit_idx);
                            exp_residues[bit_idx] = golden_img[row_addr][col];
                        end
                    end

                    if (dut.u_tm_datapath.residues !== exp_residues) begin
                        $display("  [ERROR] Residue buffer mismatch at Block=%0d, Col=%0d: Exp=%b, Got=%b",
                                 blk, col, exp_residues, dut.u_tm_datapath.residues);
                        stream_err = stream_err + 1;
                    end
                end
            end

            // Wait for inference done & result_valid
            while (!result_valid) @(posedge clk);

            if (stream_err == 0 && beat_count == (IMG_WIDTH * ((IMG_HEIGHT + 7) / 8))) begin
                $display("  [PASS] Streamed %0d column beats accurately! Vertical gather & residue buffer 100%% matched.",
                         beat_count);
                $display("  [PASS] Inference completed: img_scan_done=%b, img_inference_done=%b, result_valid=%b, result=%0d",
                         img_scan_done, img_inference_done, result_valid, result);
            end else begin
                $display("  [ERROR] Stream verification failed: beats=%0d, errors=%0d", beat_count, stream_err);
                err_count = err_count + stream_err + 1;
            end
        end
    endtask

    // =========================================================================
    // TASK 9: Read Result, Trigger img_rst, and Verify Model Persistence
    // =========================================================================
    task automatic task_handshake_new_image_and_verify_retention(
        input integer num_clauses,
        input integer num_classes
    );
        begin
            $display("\n[%0t] === TASK: Testing result_read + img_rst Handshake (Multi-Image Flow) ===", $time);

            // Step 1: Host acknowledges reading result
            @(posedge clk);
            result_read <= 1'b1;
            @(posedge clk);
            result_read <= 1'b0;

            // Step 2: Host pulses img_rst to request loading a new image
            @(posedge clk);
            img_rst <= 1'b1;
            @(posedge clk);
            img_rst <= 1'b0;

            repeat (2) @(posedge clk);

            // Verify controller returned to ST_LOAD_IMG (img_data_read_rdy == 1) and cleared img_cfg_done
            if (!img_data_read_rdy || img_cfg_done) begin
                $display("  [ERROR] Controller did not re-arm for new image! img_data_read_rdy=%b, img_cfg_done=%b",
                         img_data_read_rdy, img_cfg_done);
                err_count = err_count + 1;
            end else begin
                $display("  [PASS] Controller accepted img_rst and transitioned back to ST_LOAD_IMG.");
            end

            // Verify clauses and weights were NOT wiped by img_rst
            task_verify_clauses(num_clauses);
            task_verify_weights(num_clauses, num_classes);
        end
    endtask

    // =========================================================================
    // Main Test Sequence
    // =========================================================================
    initial begin
        $dumpfile("tb_rconvcotm_loader.vcd");
        $dumpvars(0, tb_rconvcotm_loader);

        // 1. Reset system
        task_global_reset();

        // 2. Configure for a 28x28 model, Patch=5, Stride=2, 12 Clauses, 10 Classes
        task_load_and_verify_params(
            3'd5,   // patch_size = 5
            3'd2,   // stride     = 2
            10'd12, // clauses    = 12
            4'd10,  // classes    = 10
            6'd28,  // img_width  = 28
            6'd28   // img_height = 28
        );

        // 3. Load & Verify 12 Clauses (12 * 8 = 96 words)
        task_load_clauses(12);
        task_verify_clauses(12);

        // 4. Load & Verify Weights for 12 Clauses, 10 Classes (12 * ceil(10/3) = 48 words)
        task_load_weights(12, 10);
        task_verify_weights(12, 10);

        // 5. Load & Verify Image #1 (28 rows)
        task_load_and_verify_image(28, 1);

        // 6. Run Streaming & Verify Datapath (img_memory -> buffer -> remapunit)
        task_run_and_verify_stream_datapath();

        // 7. Test Multi-Image Reset (img_rst after result_read) & Verify Model Retention
        task_handshake_new_image_and_verify_retention(12, 10);

        // 8. Load & Run Image #2 (28 rows, new seed) without reloading clauses/weights
        task_load_and_verify_image(28, 2);
        task_run_and_verify_stream_datapath();

        // Final Summary
        $display("\n=================================================================");
        if (err_count == 0)
            $display("  SIMULATION PASSED: All loader, memory, and datapath checks OK!");
        else
            $display("  SIMULATION FAILED: %0d error(s) detected.", err_count);
        $display("=================================================================\n");
        $finish;
    end

endmodule
