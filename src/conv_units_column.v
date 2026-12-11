// -----------------------------------------------------------------------------
// conv_units_column: ONE CLAUSE of the model.
//
// The column holds its own clause (CLAUSE_WIDTH bits) and its own weights (one per class). Both are written
// directly, by clause ID, from the shared write bus of clause_weight_loader, so there is no separate clause memory
// or weight memory behind it: each clause and each weight is stored exactly once, here.
//
//   * clause write : clause_wr_en with clause_wr_id == CLAUSE_ID writes clause_wr_data into word clause_wr_word
//   * weight write : weight_wr_en with weight_wr_clause == CLAUSE_ID writes weight_wr_data into weight word weight_wr_word.
//                    A word packs 3 class weights of this clause, 9-bit signed each: class 3w in [8:0], 3w+1 in [17:9],
//                    3w+2 in [26:18] (10 classes take 4 words). Only these bits are kept by synthesis: 90 flip-flops for 10 classes.
//   * weight read  : weight_out is the 9-bit signed weight of class weight_class_sel (0 for a column that is not in use)
//   * img_size32   : 0 = 28 x 28 model, 1 = 32 x 32 model (selects the clause bit layout of the decoders)
//   * columns with CLAUSE_ID >= active_clauses are not part of the model: they do not shift, evaluate or toggle
//
// While the image streams in, the column sees, in the SAME cycle as the pixel column: patch_1..patch_8 (the patch
// column of each of the 8 compute units), the position thermometer codes p1x1 / p1y1..p8y1, and the strobes
// cu_en (unit in use) and conv_enable (this column completes a window). The strobe is aligned to the completed
// window inside each convolution unit, so no alignment is needed outside. clause_op stays 1 for the rest of the image
// once any patch matched. After the last column of the image it is final 3 cycles later.
//
// Resets:
//   i_rst_n    (asynchronous) clears everything: the stored clause and weights, the windows and the results.
//   accel_rst  (synchronous)  clears the same: the loaded clause and weights, and all intermediate computations.
//   img_rst    (synchronous)  a new image: clears the windows, the registered strobes and the results. The stored
//                             clause and weights are kept.
// A column that is not in the model is held inert by active_clauses. Clause bits that no patch size reads are removed by synthesis.
// -----------------------------------------------------------------------------
module conv_units_column #(
    parameter IMG_WIDTH         = 32,
    parameter IMG_HEIGHT        = 32,
    parameter CLAUSE_ID         = 0,        // this column holds clause number CLAUSE_ID
    parameter MAX_CLAUSEN       = 140,
    parameter MAX_CLASSN        = 10,
    parameter CONFIG_DATA_WIDTH = 32,
    parameter CLAUSE_WIDTH      = 256,      // the clause decoders below read a 256-bit clause
    parameter WEIGHT_BITS       = 9,        // a weight is a 9-bit signed number
    parameter CLASSES_PER_WORD  = 3,        // class weights packed in one 32-bit word
    parameter LIMIT_WIDTH       = 10,

    // Derived from the parameters above (plain Verilog has no localparam in this list): do not override
    parameter WORDS_PER_CLAUSE = (CLAUSE_WIDTH + CONFIG_DATA_WIDTH - 1) / CONFIG_DATA_WIDTH,
    parameter PAD_WIDTH        = WORDS_PER_CLAUSE * CONFIG_DATA_WIDTH,
    parameter WORD_IDX_W       = (WORDS_PER_CLAUSE <= 1) ? 1 : $clog2(WORDS_PER_CLAUSE),
    parameter CLAUSE_ID_W      = (MAX_CLAUSEN <= 1) ? 1 : $clog2(MAX_CLAUSEN),
    parameter CLASS_ID_W       = (MAX_CLASSN  <= 1) ? 1 : $clog2(MAX_CLASSN),
    parameter WEIGHT_WORDS     = (MAX_CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD,
    parameter WWORD_IDX_W      = (WEIGHT_WORDS <= 1) ? 1 : $clog2(WEIGHT_WORDS)
)(
    input  wire                          clk,
    input  wire                          i_rst_n,          // asynchronous, active low
    input  wire                          accel_rst,        // synchronous, active high: clears the model and all computations
    input  wire                          img_rst,          // synchronous, active high: clears the computations of the image
    input  wire [2:0]                    patch_size,
    input  wire                          img_size32,       // 0: 28 x 28 model, 1: 32 x 32 model
    /* verilator lint_off UNUSEDSIGNAL */
    //input  wire [2:0]                    stride,
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- model write bus (shared by all columns, from clause_weight_loader) ----
    input  wire                          clause_wr_en,
    input  wire [CLAUSE_ID_W-1:0]        clause_wr_id,
    input  wire [WORD_IDX_W-1:0]         clause_wr_word,
    input  wire [CONFIG_DATA_WIDTH-1:0]  clause_wr_data,
    input  wire                          weight_wr_en,
    input  wire [CLAUSE_ID_W-1:0]        weight_wr_clause,
    input  wire [WWORD_IDX_W-1:0]        weight_wr_word,
    input  wire [CONFIG_DATA_WIDTH-1:0]  weight_wr_data,
    input  wire [LIMIT_WIDTH-1:0]        active_clauses,   // clamped number of clauses in the model

    // ---- weight read ----
    input  wire [CLASS_ID_W-1:0]         weight_class_sel,
    output wire [WEIGHT_BITS-1:0]        weight_out,       // two's complement

    // ---- inference ----
    input  wire [IMG_WIDTH-1:0]          p1x1,
    input  wire [IMG_HEIGHT-1:0]         p1y1, p2y1, p3y1, p4y1, p5y1, p6y1, p7y1, p8y1,
    input  wire [6:0]                    patch_1, patch_2, patch_3, patch_4, patch_5, patch_6, patch_7, patch_8,
    input  wire [7:0]                    cu_en,
    input  wire                          conv_enable,

    output reg                           clause_op
);

    // =========================================================================
    // Clause and weight storage (written by ID, no staging copy)
    // =========================================================================
    reg [PAD_WIDTH-1:0]    clause_pad;
    reg [CONFIG_DATA_WIDTH-1:0] weight_word_reg [0:WEIGHT_WORDS-1];

    wire clause_hit = clause_wr_en && (clause_wr_id == CLAUSE_ID);
    wire weight_hit = weight_wr_en && (weight_wr_clause == CLAUSE_ID);

    integer w;
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            clause_pad <= {PAD_WIDTH{1'b0}};
            for (w = 0; w < WEIGHT_WORDS; w = w + 1) weight_word_reg[w] <= {CONFIG_DATA_WIDTH{1'b0}};
        end else if (accel_rst) begin
            clause_pad <= {PAD_WIDTH{1'b0}};
            for (w = 0; w < WEIGHT_WORDS; w = w + 1) weight_word_reg[w] <= {CONFIG_DATA_WIDTH{1'b0}};
        end else begin
            if (clause_hit)
                clause_pad[clause_wr_word * CONFIG_DATA_WIDTH +: CONFIG_DATA_WIDTH] <= clause_wr_data;
            if (weight_hit)
                weight_word_reg[weight_wr_word] <= weight_wr_data;
        end
    end

    // The column takes part in the model only when its ID is below the clause count
    wire col_en = (active_clauses > CLAUSE_ID);

    // class -> (word, lane): word = class / 3, lane = class % 3, lane 0 = least significant 9 bits.
    // Each class reads its own constant slice, so exactly the bits of the real classes are used (27 bits per full word, and only
    // 9 bits of the last word for 10 classes): synthesis removes every other bit of the weight words.
    wire [WEIGHT_BITS-1:0] class_w [0:MAX_CLASSN-1];
    genvar gc;
    generate
        for (gc = 0; gc < MAX_CLASSN; gc = gc + 1) begin : g_class
            assign class_w[gc] = weight_word_reg[gc / CLASSES_PER_WORD][(gc % CLASSES_PER_WORD) * WEIGHT_BITS +: WEIGHT_BITS];
        end
    endgenerate
    assign weight_out = (col_en && (weight_class_sel < MAX_CLASSN)) ? class_w[weight_class_sel] : {WEIGHT_BITS{1'b0}};

    wire [255:0] clause = clause_pad[255:0];
    wire [7:0]   cu_en_col = cu_en & {8{col_en}};

    // =========================================================================
    // Position match, rule extraction (as before)
    // =========================================================================
    wire xmatch;
    wire [7:0] ymatch;

    xmatch_ymatch_unit #(
        .IMG_WIDTH (IMG_WIDTH),
        .IMG_HEIGHT(IMG_HEIGHT)
    )
    u_xmatch_ymatch_unit (
        .xmatch    (xmatch),
        .ymatch    (ymatch),
        .clause    (clause),
        .p1x1      (p1x1),
        .p1y1      (p1y1),
        .p2y1      (p2y1),
        .p3y1      (p3y1),
        .p4y1      (p4y1),
        .p5y1      (p5y1),
        .p6y1      (p6y1),
        .p7y1      (p7y1),
        .p8y1      (p8y1),
        .patch_size(patch_size),
        .img_size32(img_size32)
    );

    wire [48:0] patch_rule;
    wire [48:0] patch_neg_rule;

    class_rule_extractor u_class_rule_extractor (
        .clause        (clause),
        .patch_neg_rule(patch_neg_rule),
        .patch_rule    (patch_rule),
        .patch_size    (patch_size),
        .img_size32    (img_size32)
    );

    wire [7:0] patch_clause_op;

    // conv_compute is the "a window completes on this column" strobe
    wire conv_compute = conv_enable;

    convolution u_convolution_0 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[0]),
        .clause_op   (patch_clause_op[0]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[0]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_1), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_1 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[1]),
        .clause_op   (patch_clause_op[1]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[1]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_2), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_2 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[2]),
        .clause_op   (patch_clause_op[2]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[2]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_3), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_3 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[3]),
        .clause_op   (patch_clause_op[3]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[3]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_4), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_4 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[4]),
        .clause_op   (patch_clause_op[4]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[4]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_5), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_5 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[5]),
        .clause_op   (patch_clause_op[5]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[5]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_6), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_6 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[6]),
        .clause_op   (patch_clause_op[6]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[6]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_7), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    convolution u_convolution_7 (
        .xpos_match      (xmatch),
        .ypos_match      (ymatch[7]),
        .clause_op   (patch_clause_op[7]),
        .clk         (clk),
        .conv_compute(conv_compute),
        .cu_en       (cu_en_col[7]),
        .i_rst_n     (i_rst_n), //Asynchronous active-low reset
        .neg_rule    (patch_neg_rule), //Negative literal inclusion rule (7x7 flattened)
        .patch_size  (patch_size), //Supported: 3, 5, or 7
        .pixels      (patch_8), //Vertical slice of input pixels
        .accel_rst   (accel_rst), //Synchronous active-high reset
        .img_rst     (img_rst),   //Synchronous active-high new-image reset
        .rule        (patch_rule) //Positive literal inclusion rule (7x7 flattened)
    );

    always@(posedge clk or negedge i_rst_n)
    begin
        if(!i_rst_n) begin
           clause_op <= 1'b0;
        end
        else if (accel_rst || img_rst) begin
            clause_op <= 1'b0;
        end
        else begin
            clause_op <= |{clause_op, patch_clause_op};
        end
    end
endmodule
