module remapunit (
    input  wire [2:0]   patch_size,       // Kernel size K: 3, 5, or 7
    input  wire [2:0]   stride,           // Stride S: 1 to 7

    // Column Data Buses
    input  wire [7:0]   pixel_in,         // Current streaming column (Rows 8b .. 8b+7)
    input  wire [5:0]   residues,         // Cached residue column (Residue[0]=Row 7 ... Residue[5]=Row 2)

    // Control Inputs from xpos_ypos_generator
    input  wire [7:0]   cu_valid,         // Active channel bitmask (cu_valid[0..7])
    input  wire [55:0]  is_residue_flat,  // 1'b1 = Residue Buffer, 1'b0 = Current stream bus
    input  wire [167:0] row_idx_flat,     // Sub-index for Residue or Stream bus

    // 0-Indexed 7-bit Patch Column Outputs (Ascending Spatial Order)
    output reg  [6:0]   patch_0,
    output reg  [6:0]   patch_1,
    output reg  [6:0]   patch_2,
    output reg  [6:0]   patch_3,
    output reg  [6:0]   patch_4,
    output reg  [6:0]   patch_5,
    output reg  [6:0]   patch_6,
    output reg  [6:0]   patch_7,

    // 0-Indexed Patch Valid Flags
    output reg          patch_valid_0,
    output reg          patch_valid_1,
    output reg          patch_valid_2,
    output reg          patch_valid_3,
    output reg          patch_valid_4,
    output reg          patch_valid_5,
    output reg          patch_valid_6,
    output reg          patch_valid_7
);

    // -------------------------------------------------------------------------
    // 1. Unpack Control Vectors into 2D Internal Signals
    // -------------------------------------------------------------------------
    wire       is_residue [0:7][0:6];
    wire [2:0] row_idx    [0:7][0:6];

    genvar gk, gr;
    generate
        for (gk = 0; gk < 8; gk = gk + 1) begin : UNPACK_CHANNELS
            for (gr = 0; gr < 7; gr = gr + 1) begin : UNPACK_ROWS
                assign is_residue[gk][gr] = is_residue_flat[(gk * 7) + gr];
                assign row_idx[gk][gr]    = row_idx_flat[(((gk * 7) + gr) * 3) +: 3];
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 2. Hardware Sourcing Bank (Evaluates Channels k = 0 to 7)
    // -------------------------------------------------------------------------
    wire [6:0] patch_col [0:7];

    generate
        for (gk = 0; gk < 8; gk = gk + 1) begin : GEN_PATCH_COLUMNS
            for (gr = 0; gr < 7; gr = gr + 1) begin : GEN_PATCH_ROWS
                assign patch_col[gk][gr] = (gr < patch_size) ? 
                                           (is_residue[gk][gr] ? residues[row_idx[gk][gr]] 
                                                               : pixel_in[row_idx[gk][gr]])
                                           : 1'b0;
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 3. Monotonic Remapping (Pack into patch_0 .. patch_7)
    // -------------------------------------------------------------------------
    always @(*) begin
        // Safe default assignments
        patch_0       = 7'd0;
        patch_1       = 7'd0;
        patch_2       = 7'd0;
        patch_3       = 7'd0;
        patch_4       = 7'd0;
        patch_5       = 7'd0;
        patch_6       = 7'd0;
        patch_7       = 7'd0;

        patch_valid_0 = 1'b0;
        patch_valid_1 = 1'b0;
        patch_valid_2 = 1'b0;
        patch_valid_3 = 1'b0;
        patch_valid_4 = 1'b0;
        patch_valid_5 = 1'b0;
        patch_valid_6 = 1'b0;
        patch_valid_7 = 1'b0;

        case (stride)
            // S = 1: Up to 8 channels active concurrently (k = 0 .. 7)
            3'd1: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
                patch_2       = patch_col[2];
                patch_valid_2 = cu_valid[2];
                patch_3       = patch_col[3];
                patch_valid_3 = cu_valid[3];
                patch_4       = patch_col[4];
                patch_valid_4 = cu_valid[4];
                patch_5       = patch_col[5];
                patch_valid_5 = cu_valid[5];
                patch_6       = patch_col[6];
                patch_valid_6 = cu_valid[6];
                patch_7       = patch_col[7];
                patch_valid_7 = cu_valid[7];
            end

            // S = 2: Up to 4 channels active concurrently (k = 0 .. 3)
            3'd2: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
                patch_2       = patch_col[2];
                patch_valid_2 = cu_valid[2];
                patch_3       = patch_col[3];
                patch_valid_3 = cu_valid[3];
            end

            // S = 3: Up to 3 channels active concurrently (k = 0 .. 2)
            3'd3: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
                patch_2       = patch_col[2];
                patch_valid_2 = cu_valid[2];
            end

            // S = 4: Up to 2 channels active concurrently (k = 0 .. 1)
            3'd4: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
            end

            // S = 5: Up to 2 channels active concurrently (k = 0 .. 1)
            3'd5: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
            end

            // S = 6: Up to 2 channels active concurrently (k = 0 .. 1)  [K = 7, block 3 of a 32-row image holds two patches]
            3'd6: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
                patch_1       = patch_col[1];
                patch_valid_1 = cu_valid[1];
            end

            // S = 7: Up to 1 channel active (k = 0)
            3'd7: begin
                patch_0       = patch_col[0];
                patch_valid_0 = cu_valid[0];
            end

            default: ; // Defaults remain 7'd0 and 1'b0
        endcase
    end

endmodule
