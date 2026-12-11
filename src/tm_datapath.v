// -----------------------------------------------------------------------------
// tm_datapath
//
// Parameter decode, image-to-patch path, and the inference array.
//
//   clause / weight streams --> clause_weight_loader --> write bus (by clause ID) --> MAX_CLAUSEN x conv_units_column
//        (each column STORES its own clause and its 3-per-word packed weights: there is no clause or weight memory)
//   img_memory columns --> buffer (previous block's residues) --+--> pxpos_pyposs_vpatch_idx_calulator (positions, thermometer coded)
//                                                                +--> remapunit (8 patch columns) --> the columns
//   class_sum_argmax: serial over classes, adder tree over the columns --> class_op and img_inference_done
//
// class_op and img_inference_done are the outputs of class_sum_argmax (the section "Inference Engine & Classifier").
// -----------------------------------------------------------------------------
module tm_datapath #(
    parameter CONFIG_DATA_WIDTH = 32,
    parameter MAX_CLASSN        = 10,
    parameter MAX_CLAUSEN       = 140,
    parameter CLAUSE_WIDTH      = 256,      // the clause decoders of the columns read a 256-bit clause
    parameter CLASSES_PER_WORD  = 3,        // 9-bit signed class weights packed in one 32-bit word
    // Physical size of img_memory (the largest image). The image actually used, 28 x 28 or 32 x 32, comes from model_params.
    parameter IMG_WIDTH         = 32,
    parameter IMG_HEIGHT        = 32,

    // Derived from the parameters above (plain Verilog has no localparam in this list): do not override
    parameter NUM_BLOCKS       = (IMG_HEIGHT + 7) / 8,
    parameter BLOCK_ID_W       = (NUM_BLOCKS <= 1) ? 1 : $clog2(NUM_BLOCKS),
    parameter COL_ADDR_W       = (IMG_WIDTH  <= 1) ? 1 : $clog2(IMG_WIDTH),
    parameter XT_W             = IMG_WIDTH  - 3,     // thermometer widths of the position calculator
    parameter YT_W             = IMG_HEIGHT - 3,
    parameter CLASS_ID_W       = (MAX_CLASSN  <= 1) ? 1 : $clog2(MAX_CLASSN),
    parameter CLASS_CNT_W      = $clog2(MAX_CLASSN + 1)
)(
    input  wire                          clk,
    input  wire                          i_rst_n,
    input  wire                          accel_rst,
    input  wire                          img_rst,

    // Parameter Configuration
    input  wire [CONFIG_DATA_WIDTH-1:0]  model_params,
    input  wire                          params_we,

    // Model streams: the words the controller accepted (mem_clause_we / mem_weight_we with their data)
    input  wire                          clause_we,
    input  wire [CONFIG_DATA_WIDTH-1:0]  clause_word,
    input  wire                          weight_we,
    input  wire [CONFIG_DATA_WIDTH-1:0]  weight_word,

    // Image stream from img_memory (the column number and block number belong to the column on img_col_data)
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                          img_stream_en,
    input  wire                          img_block_done,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire                          img_scan_done,
    input  wire [7:0]                    img_col_data,
    input  wire                          img_col_valid,
    input  wire [BLOCK_ID_W-1:0]         img_block_id,
    input  wire [COL_ADDR_W-1:0]         img_wc,

    // Result & Inference Handshakes (from the class stage)
    output wire [3:0]                    class_op,             // winning class, valid while img_inference_done is 1 and after
    output wire                          img_inference_done,   // level: 1 from the end of the class sweep until img_rst / accel_rst

    // Decoded Dynamic Configurations Driven to Controller
    output wire [9:0]                    cfg_clause_limit,
    output wire [13:0]                   cfg_weight_limit,
    output wire [2:0]                    cfg_patch_size,
    output wire [2:0]                    cfg_stride,
    output wire [3:0]                    cfg_classes,
    output wire [5:0]                    cfg_img_width,
    output wire [5:0]                    cfg_img_height
);

    // =========================================================================
    // Physical limits and clamping
    // A clause or class count of 0 (parameters not loaded) or above the physical
    // maximum is treated as the maximum. This is the same rule that tm_controller
    // uses, so both always agree on the number of clauses.
    // =========================================================================
    localparam [9:0] MAX_CLAUSEN_W = MAX_CLAUSEN;
    localparam [3:0] MAX_CLASSN_W  = MAX_CLASSN;

    function automatic [9:0] clamp_clauses(input [9:0] v);
        clamp_clauses = ((v == 10'd0) || (v > MAX_CLAUSEN_W)) ? MAX_CLAUSEN_W : v;
    endfunction

    function automatic [3:0] clamp_classes(input [3:0] v);
        clamp_classes = ((v == 4'd0) || (v > MAX_CLASSN_W)) ? MAX_CLASSN_W : v;
    endfunction

    // =========================================================================
    // Model Parameter Shadow Registers & Decoding
    // =========================================================================
    reg [2:0]  r_patch_size;
    reg [2:0]  r_stride;
    reg [9:0]  r_clause_limit;
    reg [3:0]  r_classes;
    reg [13:0] r_weight_limit;
    reg [5:0]  r_img_width;
    reg [5:0]  r_img_height;

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            r_patch_size   <= 3'd0;
            r_stride       <= 3'd0;
            r_clause_limit <= 10'd0;
            r_classes      <= 4'd0;
            r_weight_limit <= 14'd0;
            r_img_width    <= 6'd0;
            r_img_height   <= 6'd0;
        end else if (accel_rst) begin
            r_patch_size   <= 3'd0;
            r_stride       <= 3'd0;
            r_clause_limit <= 10'd0;
            r_classes      <= 4'd0;
            r_weight_limit <= 14'd0;
            r_img_width    <= 6'd0;
            r_img_height   <= 6'd0;
        end else if (params_we) begin
            r_patch_size   <= model_params[2:0];
            r_stride       <= model_params[5:3];
            r_clause_limit <= model_params[15:6];
            r_classes      <= model_params[19:16];
            // Weights are packed, three 9-bit class weights per 32-bit word, so a
            // clause needs ceil(classes / 3) weight words and the model has
            // ceil(classes / 3) x clauses of them. Both counts are clamped first, so
            // this equals the number of words clause_weight_loader expects and the
            // number tm_controller waits for, also when the parameter word asks for
            // more than the model can hold or for zero.
            r_weight_limit <= ((clamp_classes(model_params[19:16]) + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD) * clamp_clauses(model_params[15:6]);
            r_img_width    <= model_params[25:20];
            r_img_height   <= model_params[31:26];
        end
    end

    assign cfg_patch_size   = r_patch_size;
    assign cfg_stride       = r_stride;
    assign cfg_clause_limit = r_clause_limit;
    assign cfg_classes      = r_classes;
    assign cfg_weight_limit = r_weight_limit;
    assign cfg_img_width    = r_img_width;
    assign cfg_img_height   = r_img_height;

    // Active counts used by the read sweeps. Clamping first also removes the
    // "limit - 1" underflow that a limit of 0 would cause.
    wire [9:0] eff_clauses = clamp_clauses(r_clause_limit);
    wire [3:0] eff_classes = clamp_classes(r_classes);

    // =========================================================================
    // Model loader: the clause and weight streams become writes addressed by clause ID
    // =========================================================================
    localparam WORDS_PER_CLAUSE = (CLAUSE_WIDTH + CONFIG_DATA_WIDTH - 1) / CONFIG_DATA_WIDTH;
    localparam WORD_IDX_W       = (WORDS_PER_CLAUSE <= 1) ? 1 : $clog2(WORDS_PER_CLAUSE);
    localparam CLAUSE_ID_W      = (MAX_CLAUSEN <= 1) ? 1 : $clog2(MAX_CLAUSEN);
    localparam WEIGHT_WORDS     = (MAX_CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD;
    localparam WWORD_IDX_W      = (WEIGHT_WORDS <= 1) ? 1 : $clog2(WEIGHT_WORDS);

    wire                           c_wr_en,  w_wr_en;
    wire [CLAUSE_ID_W-1:0]         c_wr_id,  w_wr_clause;
    wire [WORD_IDX_W-1:0]          c_wr_word;
    wire [WWORD_IDX_W-1:0]         w_wr_word;
    wire [CONFIG_DATA_WIDTH-1:0]   c_wr_data, w_wr_data;

    clause_weight_loader #(
        .MAX_CLAUSEN       (MAX_CLAUSEN),
        .MAX_CLASSN        (MAX_CLASSN),
        .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH),
        .CLAUSE_WIDTH      (CLAUSE_WIDTH),
        .LIMIT_WIDTH       (10),
        .CLASSES_PER_WORD  (CLASSES_PER_WORD)
    ) u_clause_weight_loader (
        .clk              (clk),
        .i_rst_n          (i_rst_n),
        .accel_rst        (accel_rst),
        .clause_we        (clause_we),
        .clause_word      (clause_word),
        .weight_we        (weight_we),
        .weight_word      (weight_word),
        .active_clauses   (eff_clauses),
        .active_classes   (eff_classes[CLASS_CNT_W-1:0]),
        .clause_wr_en     (c_wr_en),
        .clause_wr_id     (c_wr_id),
        .clause_wr_word   (c_wr_word),
        .clause_wr_data   (c_wr_data),
        .weight_wr_en     (w_wr_en),
        .weight_wr_clause (w_wr_clause),
        .weight_wr_word   (w_wr_word),
        .weight_wr_data   (w_wr_data)
    );

    // =========================================================================
    // Image to patches: residue buffer, position calculator, remap
    // =========================================================================
    // The buffer already outputs 0 for residues that are not valid (blocks 0), so its residues_valid flag is not needed here
    /* verilator lint_off UNUSEDSIGNAL */
    wire        res_valid;
    /* verilator lint_on UNUSEDSIGNAL */
    wire [5:0]  residues;

    buffer #(
        .BUF_HEIGHT (8),
        .IMG_WIDTH  (IMG_WIDTH),
        .BLOCK_ID_W (BLOCK_ID_W)
    ) u_buffer (
        .clk            (clk),
        .i_rst_n        (i_rst_n),
        .accel_rst      (accel_rst),
        .img_rst        (img_rst),
        .shift_enable   (img_col_valid),
        .pixel_in       (img_col_data),
        .block_id       (img_block_id),
        .residues_valid (res_valid),
        .residues       (residues)
    );

    wire                    valid_x;
    wire [XT_W-1:0]         xpos;
    wire [YT_W*8-1:0]       ypos_flat;
    wire [7:0]              cu_valid, cu_active;
    wire [55:0]             is_residue_flat;
    wire [167:0]            row_idx_flat;

    pxpos_pyposs_vpatch_idx_calulator #(
        .IMG_WIDTH  (IMG_WIDTH),
        .IMG_HEIGHT (IMG_HEIGHT),
        .BLOCK_ID_W (BLOCK_ID_W)
    ) u_pxpos_pyposs_vpatch_idx_calulator (
        .wc              (img_wc),
        .patch_size      (r_patch_size),
        .stride          (r_stride),
        .block_id        (img_block_id),
        .img_width       (r_img_width),
        .img_height      (r_img_height),
        .xpos            (xpos),
        .valid_x         (valid_x),
        .cu_valid        (cu_valid),
        .cu_active       (cu_active),
        .ypos_flat       (ypos_flat),
        .is_residue_flat (is_residue_flat),
        .row_idx_flat    (row_idx_flat)
    );

    wire [6:0] patch_0, patch_1, patch_2, patch_3, patch_4, patch_5, patch_6, patch_7;
    /* verilator lint_off UNUSEDSIGNAL */
    wire       patch_valid_0, patch_valid_1, patch_valid_2, patch_valid_3, patch_valid_4, patch_valid_5, patch_valid_6, patch_valid_7;
    /* verilator lint_on UNUSEDSIGNAL */

    remapunit u_remapunit (
        .patch_size      (r_patch_size),
        .stride          (r_stride),
        .pixel_in        (img_col_data),     // the current column goes straight to remapunit, in the same cycle as its residues
        .residues        (residues),
        .cu_valid        (cu_valid),
        .is_residue_flat (is_residue_flat),
        .row_idx_flat    (row_idx_flat),
        .patch_0 (patch_0), .patch_1 (patch_1), .patch_2 (patch_2), .patch_3 (patch_3),
        .patch_4 (patch_4), .patch_5 (patch_5), .patch_6 (patch_6), .patch_7 (patch_7),
        .patch_valid_0 (patch_valid_0), .patch_valid_1 (patch_valid_1), .patch_valid_2 (patch_valid_2), .patch_valid_3 (patch_valid_3),
        .patch_valid_4 (patch_valid_4), .patch_valid_5 (patch_valid_5), .patch_valid_6 (patch_valid_6), .patch_valid_7 (patch_valid_7)
    );

    // =========================================================================
    // The inference array: one conv_units_column per clause
    // =========================================================================
    // 28 x 28 or 32 x 32 model: the clause bit layout of the decoders depends on it (square images)
    wire img_size32 = (r_img_height == 6'd32);
    // a window completes on this column (only meaningful on a valid column)
    wire conv_enable = valid_x & img_col_valid;

    wire [MAX_CLAUSEN-1:0]        col_clause_op;
    wire [MAX_CLAUSEN*9-1:0]      col_weight_flat;
    wire [CLASS_ID_W-1:0]         weight_class_sel;

    genvar g;
    generate
        for (g = 0; g < MAX_CLAUSEN; g = g + 1) begin : g_col
            wire [8:0] weight_out;
            conv_units_column #(
                .IMG_WIDTH         (IMG_WIDTH),
                .IMG_HEIGHT        (IMG_HEIGHT),
                .CLAUSE_ID         (g),
                .MAX_CLAUSEN       (MAX_CLAUSEN),
                .MAX_CLASSN        (MAX_CLASSN),
                .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH),
                .CLAUSE_WIDTH      (CLAUSE_WIDTH),
                .LIMIT_WIDTH       (10),
                .CLASSES_PER_WORD  (CLASSES_PER_WORD)
            ) u_conv_units_column (
                .clk              (clk),
                .i_rst_n          (i_rst_n),
                .accel_rst        (accel_rst),
                .img_rst          (img_rst),
                .patch_size       (r_patch_size),
                .img_size32       (img_size32),
                //.stride           (r_stride),
                .clause_wr_en     (c_wr_en),
                .clause_wr_id     (c_wr_id),
                .clause_wr_word   (c_wr_word),
                .clause_wr_data   (c_wr_data),
                .weight_wr_en     (w_wr_en),
                .weight_wr_clause (w_wr_clause),
                .weight_wr_word   (w_wr_word),
                .weight_wr_data   (w_wr_data),
                .active_clauses   (eff_clauses),
                .weight_class_sel (weight_class_sel),
                .weight_out       (weight_out),
                .p1x1 ({{(IMG_WIDTH - XT_W){1'b0}}, xpos}),
                .p1y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[0*YT_W +: YT_W]}),
                .p2y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[1*YT_W +: YT_W]}),
                .p3y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[2*YT_W +: YT_W]}),
                .p4y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[3*YT_W +: YT_W]}),
                .p5y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[4*YT_W +: YT_W]}),
                .p6y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[5*YT_W +: YT_W]}),
                .p7y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[6*YT_W +: YT_W]}),
                .p8y1 ({{(IMG_HEIGHT - YT_W){1'b0}}, ypos_flat[7*YT_W +: YT_W]}),
                .patch_1 (patch_0), .patch_2 (patch_1), .patch_3 (patch_2), .patch_4 (patch_3),
                .patch_5 (patch_4), .patch_6 (patch_5), .patch_7 (patch_6), .patch_8 (patch_7),
                .cu_en       (cu_active),
                .conv_enable (conv_enable),
                .clause_op   (col_clause_op[g])
            );
            assign col_weight_flat[g * 9 +: 9] = weight_out;
        end
    endgenerate

    // =========================================================================
    // Inference Engine & Classifier
    // Class sums and the winning class: serial over classes, parallel over the clauses (see class_sum_argmax).
    // It starts when img_memory raises img_scan_done and raises img_inference_done when class_op is final.
    // =========================================================================
    wire [CLASS_ID_W-1:0] class_idx;

    class_sum_argmax #(
        .MAX_CLAUSEN (MAX_CLAUSEN),
        .MAX_CLASSN  (MAX_CLASSN),
        .WEIGHT_BITS (9),
        .PIPE_LAT    (3)
    ) u_class_sum_argmax (
        .clk                (clk),
        .i_rst_n            (i_rst_n),
        .accel_rst          (accel_rst),
        .img_rst            (img_rst),
        .img_scan_done      (img_scan_done),
        .active_classes     (eff_classes[CLASS_CNT_W-1:0]),
        .clause_op          (col_clause_op),
        .weight_flat        (col_weight_flat),
        .weight_class_sel   (weight_class_sel),
        .class_op           (class_idx),
        .img_inference_done (img_inference_done)
    );

    assign class_op = class_idx;

endmodule
