// -----------------------------------------------------------------------------
// tm_controller
//
// Sequencing controller of the accelerator. It loads the model parameters,
// the clauses, the weights and one image through four valid/ready streams,
// then enables the image scan and reports when the result is ready.
//
// State flow:
//   IDLE -> READ_PARAMS -> LOAD_CLAUSES -> LOAD_WEIGHTS -> LOAD_IMG
//        -> CONFIG_DONE -> STREAM_PROCESS -> DONE -> LOAD_IMG (next image)
//   accel_rst or i_rst_n returns any state to IDLE.
//
// Handshake rules (all four load streams):
//   * A word is transferred in a cycle where  *_valid & *_read_rdy  (= fire).
//   * Word counters and memory write strobes use fire, never valid alone.
//   * A phase ends when the host raises *_ld_done, or when the expected word
//     count has been accepted. The matching *_cfg_done flag is set in the same
//     cycle the state machine leaves the phase.
//   * *_overflow_err is set when the host offers a word while the controller
//     is not accepting (count already reached, or *_ld_done raised).
//
// Sizes follow the parameters, so the controller always agrees with the
// memories it feeds:
//   words per clause = ceil(CLAUSE_WIDTH / CONFIG_DATA_WIDTH)
//   max weight words = ceil(CLASSN / CLASSES_PER_WORD) * CLAUSEN     (3 class weights are packed in a 32-bit word)
// -----------------------------------------------------------------------------
module tm_controller #(
    parameter CLAUSEN           = 140,
    parameter CLASSN            = 10,
    parameter CLASSES_PER_WORD  = 3,     // class weights packed in one 32-bit word (9-bit signed each)
    parameter IMG_WIDTH         = 28,
    parameter IMG_HEIGHT        = 28,
    parameter CONFIG_DATA_WIDTH = 32,
    parameter CLAUSE_WIDTH      = 256
)(
    input  wire        clk,
    input  wire        i_rst_n,
    input  wire        accel_rst,
    input  wire        init_done,
    input  wire        start_compute,

    input  wire        result_read,     // the host has read the result
    input  wire        img_rst,         // the host asks for a new image; accepted only after the result has been read

    // Handshake 1: Model Parameters
    input  wire        params_valid,
    input  wire        params_ld_done,
    output wire        params_read_rdy,

    // Handshake 2: Clauses
    input  wire        clause_valid,
    input  wire        clause_ld_done,
    output wire        clause_read_rdy,

    // Handshake 3: Weights
    input  wire        weight_valid,
    input  wire        weight_ld_done,
    output wire        weight_read_rdy,

    // Handshake 4: Image Data
    input  wire        img_data_valid,
    input  wire        img_ld_done,
    output wire        img_data_read_rdy,

    // Dynamic Limits Decoded from Datapath (model_params)
    input  wire [9:0]  r_clause_limit,
    input  wire [13:0] r_weight_limit,
    input  wire [5:0]  r_img_height,
    input  wire [5:0]  r_img_width,      

    // Status Flags
    output reg         params_cfg_done,
    output reg         clause_cfg_done,
    output reg         weight_cfg_done,
    output reg         img_cfg_done,
    output wire        cfg_done,

    // Memory Bus Controls (Controller -> Top / Memories)
    output wire        mem_params_we,
    output wire        mem_clause_we,
    output wire        mem_weight_we,
    output wire        mem_img_we,
    output wire        mem_img_stream_en,

    // Scan & Inference Handshakes
    // img_scan_done informs the controller that image scanning has finished.
    // img_inference_done informs the controller that inference is done for the loaded image
  
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire        img_scan_done,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        img_inference_done,
    output reg         result_valid,
    output wire        img_rst_accepted, // img_rst that was accepted: the clear for the image memory and the datapath

    // Bounds Error Indicators
    output reg         clause_overflow_err,
    output reg         weight_overflow_err,
    output reg         img_overflow_err
);

    // -------------------------------------------------------------------------
    // FSM State Encoding
    // -------------------------------------------------------------------------
    localparam [2:0] ST_IDLE           = 3'd0,
                     ST_READ_PARAMS    = 3'd1,
                     ST_LOAD_CLAUSES   = 3'd2,
                     ST_LOAD_WEIGHTS   = 3'd3,
                     ST_LOAD_IMG       = 3'd4,
                     ST_CONFIG_DONE    = 3'd5,
                     ST_STREAM_PROCESS = 3'd6,
                     ST_DONE           = 3'd7;

    reg [2:0]  current_state, next_state;

    // -------------------------------------------------------------------------
    // Derived sizes
    // -------------------------------------------------------------------------
    localparam WORDS_PER_CLAUSE = (CLAUSE_WIDTH + CONFIG_DATA_WIDTH - 1) / CONFIG_DATA_WIDTH;
    localparam MAX_CLAUSE_WORDS = CLAUSEN * WORDS_PER_CLAUSE;
    localparam CLAUSE_CNT_W     = $clog2(MAX_CLAUSE_WORDS + 1);

    // Sized constants for the limit guards
    localparam [9:0]  CLAUSEN_W    = CLAUSEN;
    localparam [13:0] MAX_WEIGHT_W = ((CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD) * CLAUSEN;
    localparam [5:0]  IMG_H_W      = IMG_HEIGHT;
    localparam [5:0]  IMG_W_W      = IMG_WIDTH;

    // Word counters
    reg [CLAUSE_CNT_W-1:0] clause_word_cnt;
    reg [13:0]             weight_word_cnt;
    reg [5:0]              img_row_cnt;

    reg result_read_seen;   // set in ST_DONE when result_read arrives
    // -------------------------------------------------------------------------
    // Dynamic physical capacity guards
    // A limit of 0 (parameters never loaded) or above the physical maximum
    // falls back to the maximum, the same rule for every phase. A phase is
    // therefore never silently skipped, and the clause and weight counters can
    // never run past the model. The datapath applies the same clamping to the
    // clause count, so the controller and the columns always agree on the model.
    // -------------------------------------------------------------------------
    wire [9:0] active_clauses = ((r_clause_limit == 10'd0) || (r_clause_limit > CLAUSEN_W)) ?
                                CLAUSEN_W : r_clause_limit;

    wire [CLAUSE_CNT_W-1:0] total_clause_words = active_clauses * WORDS_PER_CLAUSE;

    wire [13:0] active_weights = ((r_weight_limit == 14'd0) || (r_weight_limit > MAX_WEIGHT_W)) ?
                                 MAX_WEIGHT_W : r_weight_limit;

    wire [5:0] active_img_height = ((r_img_height == 6'd0) || (r_img_height > IMG_H_W)) ?
                                   IMG_H_W : r_img_height;

    // The image width is clamped for completeness, but no handshake depends on
    // it: an image is loaded one row (one word) per beat, so only the row count
    // matters here. The scanner in img_memory is the consumer of the width.
    /* verilator lint_off UNUSEDSIGNAL */
    wire [5:0] active_img_width  = ((r_img_width == 6'd0) || (r_img_width > IMG_W_W)) ?
                                   IMG_W_W : r_img_width;
    /* verilator lint_on UNUSEDSIGNAL */

    assign cfg_done = params_cfg_done && clause_cfg_done && weight_cfg_done && img_cfg_done;

    // -------------------------------------------------------------------------
    // Ready generation
    // -------------------------------------------------------------------------
    assign params_read_rdy   = (current_state == ST_READ_PARAMS)  && !params_ld_done;
    assign clause_read_rdy   = (current_state == ST_LOAD_CLAUSES) && !clause_ld_done &&
                               (clause_word_cnt < total_clause_words);
    assign weight_read_rdy   = (current_state == ST_LOAD_WEIGHTS) && !weight_ld_done &&
                               (weight_word_cnt < active_weights);
    assign img_data_read_rdy = (current_state == ST_LOAD_IMG)     && !img_ld_done &&
                               (img_row_cnt < active_img_height);

    wire params_fire = params_valid   && params_read_rdy;
    wire clause_fire = clause_valid   && clause_read_rdy;
    wire weight_fire = weight_valid   && weight_read_rdy;
    wire img_fire    = img_data_valid && img_data_read_rdy;

    // Write strobes are the fires: the count limit is already part of ready.
    assign mem_params_we = params_fire;
    assign mem_clause_we = clause_fire;
    assign mem_weight_we = weight_fire;
    assign mem_img_we    = img_fire;

    // -------------------------------------------------------------------------
    // Phase-complete conditions
    // One wire per phase, shared by the next-state logic and by the *_cfg_done
    // flag, so the flag is always set in the same cycle the FSM leaves the
    // phase.
    // -------------------------------------------------------------------------
    wire params_load_done = params_ld_done || params_fire;
    wire clause_load_done = clause_ld_done || (clause_word_cnt >= total_clause_words);
    wire weight_load_done = weight_ld_done || (weight_word_cnt >= active_weights);
    wire img_load_done    = img_ld_done    || (img_row_cnt    >= active_img_height);

    // -------------------------------------------------------------------------
    // Leaving ST_DONE, and when img_rst is accepted
    // The host must wait for the inference to finish (ST_DONE) and must read the
    // result (result_read) before it can ask for a new image. img_rst is accepted
    // only in ST_DONE, in the cycle of result_read or after it. At any other
    // time (loading, scanning, computing, or in ST_DONE before the result has
    // been read) it is ignored and not remembered. The accepted img_rst is the
    // clear that goes to the image memory and the datapath, and it moves the
    // controller to ST_LOAD_IMG.
    // -------------------------------------------------------------------------
    wire result_read_done = result_read || result_read_seen;   // in this cycle, or earlier
    assign img_rst_accepted = img_rst && (current_state == ST_DONE) && result_read_done;
    wire done_leave         = img_rst_accepted;

    // -------------------------------------------------------------------------
    // State register
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n)
            current_state <= ST_IDLE;
        else if (accel_rst)
            current_state <= ST_IDLE;
        else
            current_state <= next_state;
    end

    // -------------------------------------------------------------------------
    // Next-state logic
    // -------------------------------------------------------------------------
    always @(*) begin
        next_state = current_state;
        case (current_state)
            ST_IDLE: begin
                if (init_done)
                    next_state = ST_READ_PARAMS;
            end

            ST_READ_PARAMS: begin
                // If params_ld_done arrives with no params word, the limits
                // stay 0 and the guards above fall back to the maximum sizes.
                if (params_load_done)
                    next_state = ST_LOAD_CLAUSES;
            end

            ST_LOAD_CLAUSES: begin
                if (clause_load_done)
                    next_state = ST_LOAD_WEIGHTS;
            end

            ST_LOAD_WEIGHTS: begin
                if (weight_load_done)
                    next_state = ST_LOAD_IMG;
            end

            ST_LOAD_IMG: begin
                if (img_load_done)
                    next_state = ST_CONFIG_DONE;
            end

            ST_CONFIG_DONE: begin
                if (start_compute)
                    next_state = ST_STREAM_PROCESS;
            end

            ST_STREAM_PROCESS: begin
                if (img_inference_done)
                    next_state = ST_DONE;
            end

            ST_DONE: begin
                if (done_leave)
                    next_state = ST_LOAD_IMG;
            end

            default: next_state = ST_IDLE;
        endcase
    end

    // -------------------------------------------------------------------------
    // Registered stream enable
    // mem_img_stream_en feeds the flush of the image scanner and the datapath
    // counters, so it comes straight from a flop. Loading the flop from
    // (next_state == STREAM) makes it change in the same cycle as the state.
    // -------------------------------------------------------------------------
    reg stream_en_q;
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n)
            stream_en_q <= 1'b0;
        else if (accel_rst)
            stream_en_q <= 1'b0;
        else
            stream_en_q <= (next_state == ST_STREAM_PROCESS);
    end
    assign mem_img_stream_en = stream_en_q;

    // -------------------------------------------------------------------------
    // Counter and status logic
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            clause_word_cnt     <= {CLAUSE_CNT_W{1'b0}};
            weight_word_cnt     <= 14'd0;
            img_row_cnt         <= 6'd0;
            result_read_seen    <= 1'b0;
            result_valid        <= 1'b0;
            params_cfg_done     <= 1'b0;
            clause_cfg_done     <= 1'b0;
            weight_cfg_done     <= 1'b0;
            img_cfg_done        <= 1'b0;
            clause_overflow_err <= 1'b0;
            weight_overflow_err <= 1'b0;
            img_overflow_err    <= 1'b0;
        end else if (accel_rst) begin
            clause_word_cnt     <= {CLAUSE_CNT_W{1'b0}};
            weight_word_cnt     <= 14'd0;
            img_row_cnt         <= 6'd0;
            result_read_seen    <= 1'b0;
            result_valid        <= 1'b0;
            params_cfg_done     <= 1'b0;
            clause_cfg_done     <= 1'b0;
            weight_cfg_done     <= 1'b0;
            img_cfg_done        <= 1'b0;
            clause_overflow_err <= 1'b0;
            weight_overflow_err <= 1'b0;
            img_overflow_err    <= 1'b0;
        end else begin
            case (current_state)
                ST_IDLE: begin
                    clause_word_cnt     <= {CLAUSE_CNT_W{1'b0}};
                    weight_word_cnt     <= 14'd0;
                    img_row_cnt         <= 6'd0;
                    result_read_seen    <= 1'b0;
                    result_valid        <= 1'b0;
                    params_cfg_done     <= 1'b0;
                    clause_cfg_done     <= 1'b0;
                    weight_cfg_done     <= 1'b0;
                    img_cfg_done        <= 1'b0;
                    clause_overflow_err <= 1'b0;
                    weight_overflow_err <= 1'b0;
                    img_overflow_err    <= 1'b0;
                end

                ST_READ_PARAMS: begin
                    if (params_load_done)
                        params_cfg_done <= 1'b1;
                end

                ST_LOAD_CLAUSES: begin
                    // Count accepted words (fire), not offered words (valid)
                    if (clause_fire)
                        clause_word_cnt <= clause_word_cnt + 1'b1;

                    // Overflow: a word is offered while the controller is not
                    // accepting (limit reached, or clause_ld_done raised)
                    if (clause_valid && !clause_read_rdy)
                        clause_overflow_err <= 1'b1;

                    if (clause_load_done)
                        clause_cfg_done <= 1'b1;
                end

                ST_LOAD_WEIGHTS: begin
                    if (weight_fire)
                        weight_word_cnt <= weight_word_cnt + 1'b1;

                    if (weight_valid && !weight_read_rdy)
                        weight_overflow_err <= 1'b1;

                    if (weight_load_done)
                        weight_cfg_done <= 1'b1;
                end

                ST_LOAD_IMG: begin
                    if (img_fire)
                        img_row_cnt <= img_row_cnt + 1'b1;

                    if (img_data_valid && !img_data_read_rdy)
                        img_overflow_err <= 1'b1;

                    if (img_load_done)
                        img_cfg_done <= 1'b1;
                end

                ST_CONFIG_DONE: begin
                    img_row_cnt <= 6'd0;
                end

                ST_STREAM_PROCESS: begin
                    img_row_cnt <= 6'd0;
                    if (img_inference_done)
                        result_valid <= 1'b1;
                end

                ST_DONE: begin
                    if (result_read) begin
                        result_valid     <= 1'b0;
                        result_read_seen <= 1'b1;
                    end
                    // img_rst accepted (the result has been read): re-arm for the
                    // next image. img_cfg_done drops so cfg_done reflects the new
                    // image.
                    if (done_leave) begin
                        result_valid     <= 1'b0;
                        img_cfg_done     <= 1'b0;
                        result_read_seen <= 1'b0;
                    end
                end
            endcase
        end
    end

endmodule
