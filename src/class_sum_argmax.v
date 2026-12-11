// -----------------------------------------------------------------------------
// class_sum_argmax: final stage of the inference. Generates class_op and img_inference_done.
//
// When the image scan is over, every column holds its final clause_op (1 = the clause matched some patch) and its weight
// for the class selected by weight_class_sel. For each class c, in turn:
//
//      class_sum[c] = sum over all columns i of ( clause_op[i] ? weight_i[c] : 0 )        (9-bit signed weights)
//
// and the class with the largest sum wins (on a tie the LOWEST class number wins). The sweep is SERIAL over classes
// (one class per clock, weight_class_sel is shared by all columns) and PARALLEL over the clauses (a balanced adder tree).
//
// Timing, with n the clock cycle in which the last column of the image is delivered (img_scan_done rises in that cycle):
//     n+PIPE_LAT          clause_op of every column is final: the sweep starts, class 0 is summed in this cycle
//     n+PIPE_LAT+C-1      class C-1 is summed (C = active_classes)
//     n+PIPE_LAT+C        the last class is compared with the best so far
//     n+PIPE_LAT+C+1      class_op holds the result and img_inference_done is 1
// PIPE_LAT = 3 matches conv_units_column (3 cycles from the last column to the final clause_op).
//
// img_inference_done is a LEVEL, not a pulse: it goes to 1 when the result is ready and stays 1 until img_rst, accel_rst
// or i_rst_n clears it. class_op is the result, not an intermediate value: img_rst does not clear it, so it keeps its value
// until the next result is produced (or accel_rst / i_rst_n), also in the cycle in which img_rst is accepted.
// The tree is combinational (about log2(columns) adder levels) and its sum is registered; pipeline it further if timing needs.
//
// active_classes must be the clamped class count of the datapath (0 or above MAX_CLASSN -> MAX_CLASSN).
// -----------------------------------------------------------------------------
module class_sum_argmax #(
    parameter MAX_CLAUSEN = 140,     // number of columns
    parameter MAX_CLASSN  = 10,
    parameter WEIGHT_BITS = 9,       // signed
    parameter PIPE_LAT    = 3,

    // Derived from the parameters above (plain Verilog has no localparam in this list): do not override
    parameter CLASS_ID_W  = (MAX_CLASSN <= 1) ? 1 : $clog2(MAX_CLASSN),
    parameter CLASS_CNT_W = $clog2(MAX_CLASSN + 1),
    parameter LEVELS      = (MAX_CLAUSEN <= 1) ? 1 : $clog2(MAX_CLAUSEN),
    parameter SUM_W       = WEIGHT_BITS + LEVELS             // 9 + 8 = 17 bits for 140 columns
)(
    input  wire                                   clk,
    input  wire                                   i_rst_n,     // asynchronous, active low
    input  wire                                   accel_rst,   // synchronous, active high
    input  wire                                   img_rst,     // synchronous, active high: next image

    input  wire                                   img_scan_done,   // img_memory: rises with the last column of the image
    input  wire [CLASS_CNT_W-1:0]                 active_classes,

    input  wire [MAX_CLAUSEN-1:0]                 clause_op,       // one bit per column
    input  wire [MAX_CLAUSEN*WEIGHT_BITS-1:0]     weight_flat,     // weight_out of every column, column i at [i*WEIGHT_BITS +: WEIGHT_BITS]

    output reg  [CLASS_ID_W-1:0]                  weight_class_sel,  // class being summed, to all columns
    output reg  [CLASS_ID_W-1:0]                  class_op,          // winning class
    output reg                                    img_inference_done
);

    // ---------------- balanced adder tree over the selected weights ----------------
    function integer nodes(input integer lv);   // number of nodes at tree level lv
        nodes = (MAX_CLAUSEN + (1 << lv) - 1) >> lv;
    endfunction

    // every tree level has its own signals (g_level[lv].g_node[j].v), so there is no loop through a shared array
    genvar lv, j;
    generate
        for (j = 0; j < MAX_CLAUSEN; j = j + 1) begin : g_leaf
            wire signed [WEIGHT_BITS-1:0] w = weight_flat[j * WEIGHT_BITS +: WEIGHT_BITS];
            wire signed [SUM_W-1:0]       v = clause_op[j] ? {{(SUM_W - WEIGHT_BITS){w[WEIGHT_BITS-1]}}, w} : {SUM_W{1'b0}};
        end
        for (lv = 1; lv <= LEVELS; lv = lv + 1) begin : g_level
            for (j = 0; j < nodes(lv); j = j + 1) begin : g_node
                wire signed [SUM_W-1:0] a, b;
                if (lv == 1) begin : g_from_leaf
                    assign a = g_leaf[2*j].v;
                    if (2*j + 1 < MAX_CLAUSEN) begin : g_pair
                        assign b = g_leaf[2*j + 1].v;
                    end else begin : g_single
                        assign b = {SUM_W{1'b0}};
                    end
                end else begin : g_from_level
                    assign a = g_level[lv-1].g_node[2*j].v;
                    if (2*j + 1 < nodes(lv - 1)) begin : g_pair
                        assign b = g_level[lv-1].g_node[2*j + 1].v;
                    end else begin : g_single
                        assign b = {SUM_W{1'b0}};
                    end
                end
                wire signed [SUM_W-1:0] v = a + b;
            end
        end
    endgenerate

    wire signed [SUM_W-1:0] tree_sum = g_level[LEVELS].g_node[0].v;

    // ---------------- sequencer: state register, next-state logic, output logic ----------------
    //   1. state register    (clocked)        current_state <= next_state; the resets send it to S_IDLE
    //   2. next-state logic  (combinational)  next_state is a function of current_state, start, wait_cnt and last_cls
    //   3. output logic      (clocked)        the counters, the registered sums, the result and the flags, decided by current_state
    // The outputs are registers, so block 3 is clocked: the timing in the header is exactly what these blocks produce.
    localparam [2:0] S_IDLE = 3'd0,    // waiting for a new image
                     S_WAIT = 3'd1,    // PIPE_LAT cycles for the last clause_op to become final
                     S_SWEEP = 3'd2,   // one class per cycle: the tree output is registered, weight_class_sel counts up
                     S_DRAIN = 3'd3,   // the last class is in sum_q: compare it and finish
                     S_FIN = 3'd4;     // result ready: hold until img_rst / accel_rst
    reg [2:0] current_state, next_state;
    reg [3:0] wait_cnt;
    reg       scan_done_q;
    wire      start = img_scan_done && !scan_done_q;          // rising edge: one inference per image

    wire [CLASS_CNT_W-1:0] n_cls = (active_classes == {CLASS_CNT_W{1'b0}}) ? {{(CLASS_CNT_W-1){1'b0}}, 1'b1} : active_classes;
    wire [CLASS_CNT_W-1:0] sel_ext = {{(CLASS_CNT_W - CLASS_ID_W){1'b0}}, weight_class_sel};
    wire last_cls = ((sel_ext + 1'b1) == n_cls);

    reg signed [SUM_W-1:0] sum_q, best_sum;                    // registered tree output, best sum so far
    reg [CLASS_ID_W-1:0]   sum_cls, best_cls;
    reg                    sum_vld, best_vld;

    wire better = !best_vld || (sum_q > best_sum);             // strictly greater: the lowest class number wins a tie

    // ---- 1. state register ----
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n)                    current_state <= S_IDLE;
        else if (accel_rst || img_rst)   current_state <= S_IDLE;
        else                             current_state <= next_state;
    end

    // ---- 2. next-state logic ----
    always @(*) begin
        next_state = current_state;                             // default: stay (also keeps S_FIN)
        case (current_state)
            S_IDLE:  if (start) next_state = (PIPE_LAT <= 1) ? S_SWEEP : S_WAIT;
            S_WAIT:  if (wait_cnt <= 4'd1) next_state = S_SWEEP;
            S_SWEEP: if (last_cls) next_state = S_DRAIN;
            S_DRAIN: next_state = S_FIN;
            default: next_state = current_state;                // S_FIN: hold until img_rst / accel_rst
        endcase
    end

    // ---- 3. output logic ----
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            wait_cnt <= 4'd0;
            scan_done_q <= 1'b0;
            weight_class_sel <= {CLASS_ID_W{1'b0}};
            sum_q <= {SUM_W{1'b0}};
            best_sum <= {SUM_W{1'b0}};
            sum_cls <= {CLASS_ID_W{1'b0}};
            best_cls <= {CLASS_ID_W{1'b0}};
            sum_vld <= 1'b0;
            best_vld <= 1'b0;
            class_op <= {CLASS_ID_W{1'b0}};
            img_inference_done <= 1'b0;
        end else begin
            scan_done_q <= img_scan_done;                       // free running: img_rst must not create a new rising edge
            if (accel_rst || img_rst) begin
                wait_cnt <= 4'd0;
                weight_class_sel <= {CLASS_ID_W{1'b0}};
                sum_vld <= 1'b0;
                best_vld <= 1'b0;
                img_inference_done <= 1'b0;
                // the intermediate sums
                sum_q <= {SUM_W{1'b0}};
                best_sum <= {SUM_W{1'b0}};
                sum_cls <= {CLASS_ID_W{1'b0}};
                best_cls <= {CLASS_ID_W{1'b0}};
                if (accel_rst) class_op <= {CLASS_ID_W{1'b0}};   // img_rst keeps the last result readable (it is the result, not an intermediate value)
            end else begin
                sum_vld <= 1'b0;
                if (sum_vld) begin                              // compare stage: the class summed in the previous cycle
                    if (better) begin
                        best_sum <= sum_q;
                        best_cls <= sum_cls;
                    end
                    best_vld <= 1'b1;
                end
                case (current_state)
                    S_IDLE: if (start) begin
                        best_vld <= 1'b0;
                        weight_class_sel <= {CLASS_ID_W{1'b0}};
                        if (PIPE_LAT > 1) wait_cnt <= PIPE_LAT - 1;
                    end
                    S_WAIT: begin
                        if (wait_cnt > 4'd1) wait_cnt <= wait_cnt - 1'b1;
                    end
                    S_SWEEP: begin
                        sum_q <= tree_sum;
                        sum_cls <= weight_class_sel;
                        sum_vld <= 1'b1;
                        if (!last_cls) weight_class_sel <= weight_class_sel + 1'b1;
                    end
                    S_DRAIN: begin                              // the last class is in sum_q: finish
                        class_op <= better ? sum_cls : best_cls;
                        img_inference_done <= 1'b1;
                    end
                    default: ;                                  // S_FIN: hold until img_rst / accel_rst
                endcase
            end
        end
    end

endmodule
