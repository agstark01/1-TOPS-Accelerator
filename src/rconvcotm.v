// -----------------------------------------------------------------------------
// rconvcotm (top level): controller, image memory and datapath.
//
// The model (clauses and packed weights) is stored once, in the inference columns of tm_datapath; there is no separate
// clause or weight memory.
//   * Four valid/ready input streams: the model parameter word, clause words, packed weight words, image rows.
//   * Physical image size 32 x 32; the image actually used (28 x 28 or 32 x 32) comes from the parameter word.
//   * Weights are packed, 3 per 32-bit word (9-bit signed), clause-major: the controller counts clauses x ceil(classes/3) words.
//   * The result and the inference-done handshake come from the class stage of the datapath (class_op / img_inference_done).
//
// Resets (the same three in every block):
//   i_rst_n    asynchronous, active low: clears every register.
//   accel_rst  synchronous, active high: clears everything i_rst_n clears: the controller, the loaded clauses and weights,
//              the decoded parameters, the image memory and all intermediate computations.
//   img_rst    synchronous, active high: a new image. The host asserts it only AFTER it has read the result: it is accepted in
//              the DONE state, in the cycle of result_read or later, and ignored at any other time. When accepted it clears
//              the image memory and the intermediate computations (residue buffer, compute-unit windows and results, class
//              sums). The model, the decoded parameters and the last result are kept.
//
// Direction comments: "a -> b" is the direction of a signal. top = the ports of this module, controller = u_tm_controller,
// img_memory = u_img_memory, datapath = u_tm_datapath. A port is commented with where it comes from and where it goes;
// an instance connection is commented from the side of that instance.
// -----------------------------------------------------------------------------
module rconvcotm #(
    parameter CONFIG_DATA_WIDTH = 32,
    parameter IMG_HEIGHT        = 32,     // physical size of img_memory
    parameter IMG_WIDTH         = 32,

    // Physical limits
    parameter MAX_CLASSN        = 10,
    parameter MAX_CLAUSEN       = 140,
    parameter CLAUSE_WIDTH      = 256,
    parameter CLASSES_PER_WORD  = 3,      // 9-bit signed class weights packed in one 32-bit word

    // Derived values
    parameter NUM_BLOCKS       = (IMG_HEIGHT + 7) / 8,
    parameter BLOCK_ID_W       = (NUM_BLOCKS <= 1) ? 1 : $clog2(NUM_BLOCKS),
    parameter COL_ADDR_W       = (IMG_WIDTH  <= 1) ? 1 : $clog2(IMG_WIDTH)
)(
    // Clock & Global Resets
    input  wire                          clk,                     // top -> controller, img_memory, datapath
    input  wire                          i_rst_n,                 // top -> controller, img_memory, datapath - Asynchronous active-low reset
    input  wire                          accel_rst,               // top -> controller, img_memory, datapath - Synchronous active-high reset: clears the model, the image and all computations

    // High-Level FSM Sequencing Handshakes
    input  wire                          init_done,               // top -> controller
    input  wire                          start_compute,           // top -> controller
    input  wire                          result_read,             // top -> controller
    input  wire                          img_rst,                 // top -> controller - new image: accepted only after the result has been read

    // Handshake 1: Model Parameters
    input  wire                          params_valid,            // top -> controller
    input  wire [CONFIG_DATA_WIDTH-1:0]  model_params,            // top -> datapath
    input  wire                          params_ld_done,          // top -> controller
    output wire                          params_read_rdy,         // controller -> top

    // Handshake 2: Clauses (32-bit config words)
    input  wire                          clause_valid,            // top -> controller
    input  wire [CONFIG_DATA_WIDTH-1:0]  clause_write,            // top -> datapath
    input  wire                          clause_ld_done,          // top -> controller
    output wire                          clause_read_rdy,         // controller -> top

    // Handshake 3: Weights (32-bit config words)
    input  wire                          weight_valid,            // top -> controller
    input  wire [CONFIG_DATA_WIDTH-1:0]  weight_write,            // top -> datapath
    input  wire                          weight_ld_done,          // top -> controller
    output wire                          weight_read_rdy,         // controller -> top

    // Handshake 4: Image Ingestion (32-bit words)
    input  wire                          img_data_valid,          // top -> controller
    input  wire [CONFIG_DATA_WIDTH-1:0]  img_data,                // top -> img_memory
    input  wire                          img_ld_done,             // top -> controller
    output wire                          img_data_read_rdy,       // controller -> top

    // Configuration status flags
    output wire                          params_cfg_done,         // controller -> top
    output wire                          clause_cfg_done,         // controller -> top
    output wire                          weight_cfg_done,         // controller -> top
    output wire                          img_cfg_done,            // controller -> top
    output wire                          cfg_done,                // controller -> top

    // Status & Inference Completion Flags
    output wire                          img_scan_done,           // img_memory -> top, controller, datapath
    output wire                          img_inference_done,      // datapath -> top, controller

    // Classification Result & Handshake
    output wire [3:0]                    result,                  // datapath -> top
    output wire                          result_valid,            // controller -> top

    // Bounds error indicators
    output wire                          clause_overflow_err,     // controller -> top
    output wire                          weight_overflow_err,     // controller -> top
    output wire                          img_overflow_err         // controller -> top
);

    // =========================================================================
    // Internal Interconnect Wires
    // =========================================================================
    // Write strobes and the image stream enable
    wire                      mem_params_we;          // controller -> datapath
    wire                      mem_clause_we;          // controller -> datapath
    wire                      mem_weight_we;          // controller -> datapath
    wire                      mem_img_we;             // controller -> img_memory
    wire                      mem_img_stream_en;      // controller -> img_memory, datapath

    // Dynamic parameter limits decoded by the datapath
    wire [9:0]                cfg_clause_limit;       // datapath -> controller
    wire [13:0]               cfg_weight_limit;       // datapath -> controller
    wire [5:0]                cfg_img_height;         // datapath -> controller
    wire [5:0]                cfg_img_width;          // datapath -> controller

    // Decoded by the datapath but not consumed at this level yet
    /* verilator lint_off UNUSEDSIGNAL */
    wire [2:0]                cfg_patch_size;         // datapath -> (not used at this level)
    wire [2:0]                cfg_stride;             // datapath -> (not used at this level)
    wire [3:0]                cfg_classes;            // datapath -> (not used at this level)
    /* verilator lint_on UNUSEDSIGNAL */

    wire [7:0]                img_col_data;           // img_memory -> datapath
    wire                      img_col_valid;          // img_memory -> datapath
    wire                      img_block_done;         // img_memory -> datapath

    // Block / column coordinates of the scanned column: the datapath's position calculator and residue buffer use them
    wire [BLOCK_ID_W-1:0]     img_block_id;           // img_memory -> datapath
    wire [COL_ADDR_W-1:0]     img_wc;                 // img_memory -> datapath

    // Result routing
    wire [3:0]                class_op;               // datapath -> top
    assign result = class_op;

    // img_rst of the host after the controller has accepted it (the result has been read)
    wire img_rst_accepted;                            // controller -> img_memory, datapath

    // =========================================================================
    // 1. Controller Instance (tm_controller)
    // =========================================================================
    tm_controller #(
        .CLAUSEN           (MAX_CLAUSEN),
        .CLASSN            (MAX_CLASSN),          // bounds the weight count
        .CLASSES_PER_WORD  (CLASSES_PER_WORD),    // weight words per clause = ceil(classes / 3)
        .IMG_WIDTH         (IMG_WIDTH),
        .IMG_HEIGHT        (IMG_HEIGHT),
        .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH),   // words per clause
        .CLAUSE_WIDTH      (CLAUSE_WIDTH)         // words per clause
    ) u_tm_controller (
        .clk                 (clk),                 // top -> controller
        .i_rst_n             (i_rst_n),             // top -> controller
        .accel_rst           (accel_rst),           // top -> controller

        .init_done           (init_done),           // top -> controller
        .start_compute       (start_compute),       // top -> controller
        .result_read         (result_read),         // top -> controller
        .img_rst             (img_rst),             // top -> controller
        .img_rst_accepted    (img_rst_accepted),    // controller -> img_memory, datapath

        .params_valid        (params_valid),        // top -> controller
        .params_ld_done      (params_ld_done),      // top -> controller
        .params_read_rdy     (params_read_rdy),     // controller -> top

        .clause_valid        (clause_valid),        // top -> controller
        .clause_ld_done      (clause_ld_done),      // top -> controller
        .clause_read_rdy     (clause_read_rdy),     // controller -> top

        .weight_valid        (weight_valid),        // top -> controller
        .weight_ld_done      (weight_ld_done),      // top -> controller
        .weight_read_rdy     (weight_read_rdy),     // controller -> top

        .img_data_valid      (img_data_valid),      // top -> controller
        .img_ld_done         (img_ld_done),         // top -> controller
        .img_data_read_rdy   (img_data_read_rdy),   // controller -> top

        .r_clause_limit      (cfg_clause_limit),    // datapath -> controller
        .r_weight_limit      (cfg_weight_limit),    // datapath -> controller
        .r_img_height        (cfg_img_height),      // datapath -> controller
        .r_img_width         (cfg_img_width),       // datapath -> controller

        .params_cfg_done     (params_cfg_done),     // controller -> top
        .clause_cfg_done     (clause_cfg_done),     // controller -> top
        .weight_cfg_done     (weight_cfg_done),     // controller -> top
        .img_cfg_done        (img_cfg_done),        // controller -> top
        .cfg_done            (cfg_done),            // controller -> top

        .mem_params_we       (mem_params_we),       // controller -> datapath
        .mem_clause_we       (mem_clause_we),       // controller -> datapath
        .mem_weight_we       (mem_weight_we),       // controller -> datapath
        .mem_img_we          (mem_img_we),          // controller -> img_memory
        .mem_img_stream_en   (mem_img_stream_en),   // controller -> img_memory, datapath

        .img_scan_done       (img_scan_done),       // img_memory -> controller
        .img_inference_done  (img_inference_done),  // datapath -> controller
        .result_valid        (result_valid),        // controller -> top

        .clause_overflow_err (clause_overflow_err),  // controller -> top
        .weight_overflow_err (weight_overflow_err),  // controller -> top
        .img_overflow_err    (img_overflow_err)     // controller -> top
    );

    // =========================================================================
    // 2. Image Memory Instance (img_memory)
    // =========================================================================
    img_memory #(
        .IMG_HEIGHT        (IMG_HEIGHT),
        .IMG_WIDTH         (IMG_WIDTH),
        .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH)
    ) u_img_memory (
        .clk             (clk),                     // top -> img_memory
        .i_rst_n         (i_rst_n),                 // top -> img_memory
        .accel_rst       (accel_rst),               // top -> img_memory
        // the accepted new-image clear: clears the stored image and the scan pipeline
        .img_rst         (img_rst_accepted),        // controller -> img_memory
        .wr_en           (mem_img_we),              // controller -> img_memory
        .wr_row_data     (img_data),                // top -> img_memory
        .stream_en       (mem_img_stream_en),       // controller -> img_memory
        .block_done      (img_block_done),          // img_memory -> datapath
        .image_scan_done (img_scan_done),           // img_memory -> top, controller, datapath
        .col_data        (img_col_data),            // img_memory -> datapath
        .col_data_valid  (img_col_valid),           // img_memory -> datapath
        .block_id        (img_block_id),            // img_memory -> datapath
        .wc              (img_wc)                   // img_memory -> datapath
    );

    // =========================================================================
    // 3. Datapath (tm_datapath): loader, residue buffer, position calculator, remap, inference columns, class stage
    // =========================================================================
    tm_datapath #(
        .CONFIG_DATA_WIDTH (CONFIG_DATA_WIDTH),
        .MAX_CLASSN        (MAX_CLASSN),
        .MAX_CLAUSEN       (MAX_CLAUSEN),
        .CLAUSE_WIDTH      (CLAUSE_WIDTH),
        .CLASSES_PER_WORD  (CLASSES_PER_WORD),
        .IMG_WIDTH         (IMG_WIDTH),
        .IMG_HEIGHT        (IMG_HEIGHT)
    ) u_tm_datapath (
        .clk                  (clk),                // top -> datapath
        .i_rst_n              (i_rst_n),            // top -> datapath
        .accel_rst            (accel_rst),          // top -> datapath
        .img_rst              (img_rst_accepted),   // controller -> datapath

        .model_params         (model_params),       // top -> datapath
        .params_we            (mem_params_we),      // controller -> datapath

        // the words the controller accepted: the datapath writes them into the columns by clause ID
        .clause_we            (mem_clause_we),      // controller -> datapath
        .clause_word          (clause_write),       // top -> datapath
        .weight_we            (mem_weight_we),      // controller -> datapath
        .weight_word          (weight_write),       // top -> datapath

        .img_stream_en        (mem_img_stream_en),  // controller -> datapath
        .img_scan_done        (img_scan_done),      // img_memory -> datapath
        .img_col_data         (img_col_data),       // img_memory -> datapath
        .img_col_valid        (img_col_valid),      // img_memory -> datapath
        .img_block_done       (img_block_done),     // img_memory -> datapath
        .img_block_id         (img_block_id),       // img_memory -> datapath
        .img_wc               (img_wc),             // img_memory -> datapath

        .class_op             (class_op),           // datapath -> top
        .img_inference_done   (img_inference_done),  // datapath -> top, controller

        .cfg_clause_limit     (cfg_clause_limit),   // datapath -> controller
        .cfg_weight_limit     (cfg_weight_limit),   // datapath -> controller
        .cfg_patch_size       (cfg_patch_size),     // datapath -> (not used at this level)
        .cfg_stride           (cfg_stride),         // datapath -> (not used at this level)
        .cfg_classes          (cfg_classes),        // datapath -> (not used at this level)
        .cfg_img_width        (cfg_img_width),      // datapath -> controller
        .cfg_img_height       (cfg_img_height)      // datapath -> controller
    );

endmodule
