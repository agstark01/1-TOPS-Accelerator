// -----------------------------------------------------------------------------
// clause_weight_loader
//
// Turns the two host streams (clause words and weight words, as accepted by tm_controller) into WRITES THAT ARE
// ADDRESSED BY CLAUSE ID, for the conv_units_column array. It holds counters only: no clause or weight is stored here.
//
// Clause stream: WORDS_PER_CLAUSE words per clause, clause 0 first:
//     word n  ->  clause n / WORDS_PER_CLAUSE,   word index n % WORDS_PER_CLAUSE
// Weight stream (PACKED, clause-major): every 32-bit word holds CLASSES_PER_WORD (3) class weights of ONE clause,
// 9-bit signed each, class 3w in bits [8:0], class 3w+1 in [17:9], class 3w+2 in [26:18] (bits [31:27] unused).
// A clause therefore takes words_per_clause = ceil(active_classes / 3) words (4 for 10 classes), clause 0 first:
//     word n  ->  clause n / words_per_clause,   word index n % words_per_clause
//
// The write bus is registered (one cycle after the strobe) and goes to every column; a column picks the writes whose
// ID equals its own CLAUSE_ID. Words beyond what the model needs are ignored (clauses >= active_clauses).
// Reload a model after accel_rst or i_rst_n, which restart the counters.
//
// active_clauses and active_classes must be the clamped counts of the datapath (0 or above the maximum -> the maximum).
// -----------------------------------------------------------------------------
module clause_weight_loader #(
    parameter MAX_CLAUSEN       = 140,
    parameter MAX_CLASSN        = 10,
    parameter CONFIG_DATA_WIDTH = 32,
    parameter CLAUSE_WIDTH      = 256,
    parameter LIMIT_WIDTH       = 10,       // width of active_clauses (the datapath's cfg_clause_limit is 10 bits)
    parameter CLASSES_PER_WORD  = 3,        // 9-bit weights, three per 32-bit word

    // Derived from the parameters above (plain Verilog has no localparam in this list): do not override
    parameter WORDS_PER_CLAUSE = (CLAUSE_WIDTH + CONFIG_DATA_WIDTH - 1) / CONFIG_DATA_WIDTH,
    parameter WORD_IDX_W       = (WORDS_PER_CLAUSE <= 1) ? 1 : $clog2(WORDS_PER_CLAUSE),
    parameter CLAUSE_ID_W      = (MAX_CLAUSEN <= 1) ? 1 : $clog2(MAX_CLAUSEN),
    parameter CLASS_CNT_W      = $clog2(MAX_CLASSN + 1),
    parameter WEIGHT_WORDS     = (MAX_CLASSN + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD,   // weight words per clause, at most
    parameter WWORD_IDX_W      = (WEIGHT_WORDS <= 1) ? 1 : $clog2(WEIGHT_WORDS),
    parameter CLAUSE_CNT_W     = $clog2(MAX_CLAUSEN + 1)
)(
    input  wire                          clk,
    input  wire                          i_rst_n,         // asynchronous, active low
    input  wire                          accel_rst,       // synchronous, active high

    // streams, as accepted by the controller (mem_clause_we / mem_weight_we with their data)
    input  wire                          clause_we,
    input  wire [CONFIG_DATA_WIDTH-1:0]  clause_word,
    input  wire                          weight_we,
    input  wire [CONFIG_DATA_WIDTH-1:0]  weight_word,

    input  wire [LIMIT_WIDTH-1:0]        active_clauses,  // clamped number of clauses in the model
    input  wire [CLASS_CNT_W-1:0]        active_classes,  // clamped number of classes in the model

    // write bus to the columns
    output reg                           clause_wr_en,
    output reg  [CLAUSE_ID_W-1:0]        clause_wr_id,
    output reg  [WORD_IDX_W-1:0]         clause_wr_word,
    output reg  [CONFIG_DATA_WIDTH-1:0]  clause_wr_data,

    output reg                           weight_wr_en,
    output reg  [CLAUSE_ID_W-1:0]        weight_wr_clause,
    output reg  [WWORD_IDX_W-1:0]        weight_wr_word,   // which of the clause's weight words
    output reg  [CONFIG_DATA_WIDTH-1:0]  weight_wr_data
);

    // ---------------- clause side ----------------
    reg [WORD_IDX_W-1:0]   c_word;      // word within the clause being received
    reg [CLAUSE_CNT_W-1:0] c_clause;    // clause being received
    wire [LIMIT_WIDTH-1:0] c_clause_ext = {{(LIMIT_WIDTH - CLAUSE_CNT_W){1'b0}}, c_clause};
    wire c_full = (c_clause_ext >= active_clauses);
    wire c_ok   = clause_we && !c_full;
    wire c_last = (c_word == WORDS_PER_CLAUSE - 1);

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            c_word <= {WORD_IDX_W{1'b0}};
            c_clause <= {CLAUSE_CNT_W{1'b0}};
            clause_wr_en <= 1'b0;
            clause_wr_id <= {CLAUSE_ID_W{1'b0}};
            clause_wr_word <= {WORD_IDX_W{1'b0}};
            clause_wr_data <= {CONFIG_DATA_WIDTH{1'b0}};
        end else if (accel_rst) begin
            c_word <= {WORD_IDX_W{1'b0}};
            c_clause <= {CLAUSE_CNT_W{1'b0}};
            clause_wr_en <= 1'b0;
        end else begin
            clause_wr_en <= c_ok;
            if (c_ok) begin
                clause_wr_id   <= c_clause[CLAUSE_ID_W-1:0];
                clause_wr_word <= c_word;
                clause_wr_data <= clause_word;
                if (c_last) begin
                    c_word <= {WORD_IDX_W{1'b0}};
                    c_clause <= c_clause + 1'b1;
                end
                else        c_word <= c_word + 1'b1;
            end
        end
    end

    // ---------------- weight side (packed, clause-major stream) ----------------
    // words per clause = ceil(active_classes / 3)
    wire [CLASS_CNT_W-1:0] words_per_clause = (active_classes + CLASSES_PER_WORD - 1) / CLASSES_PER_WORD;
    reg [CLAUSE_CNT_W-1:0] w_clause;    // clause being received
    reg [WWORD_IDX_W:0]    w_word;      // word within the clause's weights
    wire [LIMIT_WIDTH-1:0] w_clause_ext = {{(LIMIT_WIDTH - CLAUSE_CNT_W){1'b0}}, w_clause};
    wire w_full = (w_clause_ext >= active_clauses) || (words_per_clause == {CLASS_CNT_W{1'b0}});
    wire w_ok   = weight_we && !w_full;
    // (w_word + 1) >= words_per_clause, both widened so that any MAX_CLASSN works (also 1 or 2 classes)
    localparam CMP_W = CLASS_CNT_W + WWORD_IDX_W + 1;
    wire [CMP_W-1:0] w_word_p1 = w_word + 1'b1;
    wire [CMP_W-1:0] wpc_ext   = words_per_clause;
    wire w_last = (w_word_p1 >= wpc_ext);

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            w_clause <= {CLAUSE_CNT_W{1'b0}};
            w_word <= {(WWORD_IDX_W + 1){1'b0}};
            weight_wr_en <= 1'b0;
            weight_wr_clause <= {CLAUSE_ID_W{1'b0}};
            weight_wr_word <= {WWORD_IDX_W{1'b0}};
            weight_wr_data <= {CONFIG_DATA_WIDTH{1'b0}};
        end else if (accel_rst) begin
            w_clause <= {CLAUSE_CNT_W{1'b0}};
            w_word <= {(WWORD_IDX_W + 1){1'b0}};
            weight_wr_en <= 1'b0;
        end else begin
            weight_wr_en <= w_ok;
            if (w_ok) begin
                weight_wr_clause <= w_clause[CLAUSE_ID_W-1:0];
                weight_wr_word   <= w_word[WWORD_IDX_W-1:0];
                weight_wr_data   <= weight_word;
                if (w_last) begin
                    w_word <= {(WWORD_IDX_W + 1){1'b0}};
                    w_clause <= w_clause + 1'b1;
                end
                else        w_word <= w_word + 1'b1;
            end
        end
    end

endmodule
