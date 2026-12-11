module convolution (
    input  wire        clk,
    input  wire        i_rst_n,      // Asynchronous active-low reset
    input  wire        accel_rst,    // Synchronous active-high reset: clears the window, the strobe and the result
    input  wire        img_rst,      // Synchronous active-high new-image reset: the same
    input  wire        conv_compute,
    input  wire        cu_en,
    input  wire [6:0]  pixels,       // Vertical slice of input pixels
    input  wire [2:0]  patch_size,   // Supported: 3, 5, or 7
    input  wire [48:0] rule,         // Positive literal inclusion rule (7x7 flattened)
    input  wire [48:0] neg_rule,     // Negative literal inclusion rule (7x7 flattened)
    input  wire        xpos_match,
    input  wire        ypos_match,
    output reg         clause_op
);

    // 7x7 Window buffer matrix
    reg [6:0] conv_unit [0:6];

    // Per-row clause evaluation signals
    reg [6:0] row_pos_match;
    reg [6:0] row_neg_match;
    reg       eval_match;

    // Both synchronous resets clear the same state here: the window, the registered strobe and the result are intermediate computations
    wire sync_clear = accel_rst | img_rst;

    wire match_valid;
    assign match_valid = xpos_match && ypos_match;

    // The window is complete only AFTER the clock edge that shifts the last column in. The strobe that says "the
    // column on `pixels` completes a window here" (conv_compute, with the matching positions and the unit enable)
    // therefore belongs to the NEXT cycle, when the window register holds the whole patch. It is registered once, here.
    wire fire_d = match_valid && conv_compute && cu_en;
    reg  fire_q;


    // -------------------------------------------------------------------------
    // 1. 2D Window Shift Register
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin : window_update
        integer wr;                 // loop variable local to this block
        if (!i_rst_n) begin
            for (wr = 0; wr < 7; wr = wr + 1)
                conv_unit[wr] <= 7'd0;
        end else if (sync_clear) begin
            for (wr = 0; wr < 7; wr = wr + 1)
                conv_unit[wr] <= 7'd0;
        end else if (cu_en) begin
            for (wr = 0; wr < 7; wr = wr + 1) begin
                if (wr < patch_size) begin
                    // Shift in new column at index 0, shift existing rightward
                    conv_unit[wr] <= {conv_unit[wr][5:0], pixels[wr]};
                end else begin
                    conv_unit[wr] <= 7'd0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2. Registered evaluation strobe (see above)
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n)   fire_q <= 1'b0;
        else if (sync_clear) fire_q <= 1'b0;
        else            fire_q <= fire_d;
    end

    // -------------------------------------------------------------------------
    // 3. Combinational Clause Reduction (of the window register; gated by fire_q at the output)
    // -------------------------------------------------------------------------
    always @(*) begin : evaluation
        integer r, c;               // loop variables local to this block
        row_pos_match = 7'b111_1111;
        row_neg_match = 7'b111_1111;
        eval_match    = 1'b0;

        if (!sync_clear) begin
            for (r = 0; r < 7; r = r + 1) begin
                if (r < patch_size) begin
                    for (c = 0; c < 7; c = c + 1) begin
                        if (c < patch_size) begin
                            // Literal is valid if pixel satisfies rule or ruleis don't-care (~rule = 1)
                            row_pos_match[r] = row_pos_match[r] & ( conv_unit[r][patch_size - 1 -c] | ~rule[r * 7 + c]);
                            row_neg_match[r] = row_neg_match[r] & (~conv_unit[r][patch_size - 1 -c] | ~neg_rule[r * 7 + c]);
                        end
                    end
                end
            end

            // Full patch reduction (fixed full bit-slice ranges [2:0], [4:0], [6:0])
            case (patch_size)
                3'd3: eval_match = (&row_pos_match[2:0]) & (&row_neg_match[2:0]);
                3'd5: eval_match = (&row_pos_match[4:0]) & (&row_neg_match[4:0]);
                3'd7: eval_match = (&row_pos_match[6:0]) & (&row_neg_match[6:0]);
                default: eval_match = 1'b0;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 4. Output Register
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            clause_op <= 1'b0;
        end else if (sync_clear) begin
            clause_op <= 1'b0;
        end else begin
            clause_op <= fire_q & eval_match;
        end
    end

endmodule
