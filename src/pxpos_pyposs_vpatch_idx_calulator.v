module pxpos_pyposs_vpatch_idx_calulator #(
    parameter IMG_WIDTH  = 32,   // physical size of img_memory (informational). The image actually used is chosen
    parameter IMG_HEIGHT = 32,   // at run time by img_width / img_height (28 x 28 or 32 x 32)
    parameter BLOCK_ID_W = 2,    // 4 blocks of 8 rows (28 or 32 rows) -> block_id is 2 bits

    // Thermometer widths: the largest position is (image size - smallest patch size 3), so 32 - 3 = 29 bits.
    // IMG_WIDTH / IMG_HEIGHT must therefore be the PHYSICAL (largest) image size.
    // Derived from the parameters above (plain Verilog has no localparam in this list): do not override
    parameter XT_W = IMG_WIDTH  - 3,
    parameter YT_W = IMG_HEIGHT - 3,
    parameter COL_ADDR_W       = (IMG_WIDTH  <= 1) ? 1 : $clog2(IMG_WIDTH)
)(
    input  wire [COL_ADDR_W-1:0]               wc,              // keeps track of columns
    input  wire [2:0]               patch_size,
    input  wire [2:0]               stride,
    input  wire [BLOCK_ID_W-1:0]    block_id,
    input  wire [5:0]               img_width,       // image size from tm_datapath (cfg_img_width / cfg_img_height)
    input  wire [5:0]               img_height,      // supported heights: 28 or 32 (any other value: no patches)

    // Positions are THERMOMETER coded: a position p is p ones in the low bits (bit i = 1 when i < p), so
    // position 0 = all zeros and the largest position (XT_W / YT_W) = all ones.
    output reg  [XT_W-1:0]          xpos,            // Top-left X coordinate of the patch window, thermometer coded (0 when valid_x = 0)
    output reg                      valid_x,         // Asserted when column window satisfies stride
    // Parallel Vertical Channels (Up to 8 concurrent CUs)
    output reg  [7:0]               cu_valid,        // Active bitmask for parallel CUs
    output reg  [7:0]               cu_active,       // Channel k is in use in this block, on EVERY column (cu_valid = cu_active & valid_x): the shift enable of a compute unit
    output reg  [8*YT_W-1:0]        ypos_flat,       // Top-left Y coordinate per channel, thermometer coded: 8 channels * YT_W bits (channel k at [k*YT_W +: YT_W]); 0 for an inactive channel

    // Flattened Sourcing Selectors & Multiplexer Addresses for Standard Verilog Ports
    // is_residue_flat bit [(k*7) + r]:
    //   1'b1 -> pixel sourced from previous block Residue Buffer
    //   1'b0 -> pixel sourced from current 8-pixel streaming bus
    output reg  [55:0]              is_residue_flat,

    // row_idx_flat bits [((k*7) + r)*3 +: 3]:
    //   If is_residue: 0=Row7, 1=Row6, 2=Row5, 3=Row4, 4=Row3, 5=Row2
    //   If stream:     0=Stream[0] .. 7=Stream[7]
    output reg  [167:0]             row_idx_flat
);

    // Internal intermediate arrays for clean 2D indexing
    reg [5:0] ypos_arr       [0:7];     // binary Ypos per channel (internal: used for the row selects)
    reg [5:0] xpos_bin;                 // binary Xpos (internal)
    reg       is_residue_arr [0:7][0:6];
    reg [2:0] row_idx_arr    [0:7][0:6];

    //--------------------------------------------------------------------------
    // 1. Horizontal Position Generation (Xpos)
    //    Implements:
    //      Condition : wc >= (K - 1)  AND  (wc - (K - 1)) mod S == 0
    //      Xpos      = wc - K + 1
    //      Discrete  : Xpos(i) = i * S,  where i in [0, floor((W - K)/S)]
    //--------------------------------------------------------------------------
    wire [5:0] col_diff = (wc >= (patch_size - 1'b1)) ? (wc - (patch_size - 1'b1)) : 6'd0;

    // Supported (patch_size K, stride S) combinations:
    //   K = 3: S = 1 .. 3     K = 5: S = 1 .. 5     K = 7: S = 1 .. 7
    // Any other combination (including stride 0, e.g. before the parameters are loaded) produces no
    // patches at all: valid_x and every cu_valid stay low.
    // Image height: the vertical table exists for 28 and for 32 rows; any other value produces no patches.
    wire sel32     = (img_height == 6'd32);
    wire height_ok = sel32 || (img_height == 6'd28);

    wire cfg_ok = ((patch_size == 3'd3) && (stride >= 3'd1) && (stride <= 3'd3)) ||
                  ((patch_size == 3'd5) && (stride >= 3'd1) && (stride <= 3'd5)) ||
                  ((patch_size == 3'd7) && (stride >= 3'd1));

    always @(*) begin
        // wc < img_width: img_memory always scans 32 columns, a 28-wide image has 4 unused columns at the end,
        // and no window may end in them.
        if (cfg_ok && height_ok && (wc < img_width) && (wc >= (patch_size - 1'b1)) && (col_diff % stride == 0)) begin
            valid_x = 1'b1;
            xpos_bin = col_diff; // xpos = wc - patch_size + 1
        end else begin
            valid_x = 1'b0;
            xpos_bin = 6'd0;
        end
    end

    //--------------------------------------------------------------------------
    // 2. Vertical Boundary Decoding Table (Combinational ROM): one table for 32 rows, plus the 14 last-block entries that differ for 28 rows
    //    Implements:
    //      j_start(b) = (b == 0) ? 0 : ceil((8b - K + 1) / S)
    //      j_end(b)   = min( floor((8b + 8 - K) / S), floor((H - K) / S) )
    //      k_max(b)   = max( 0, j_end(b) - j_start(b) + 1 )
    //--------------------------------------------------------------------------
    reg [5:0] j_start;
    // j_end documents the table (it is the last position of the block); the logic uses j_start and k_max
    /* verilator lint_off UNUSEDSIGNAL */
    reg [5:0] j_end;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [3:0] k_max;

    // Up-cast block_id safely to 3 bits for lookup
    wire [2:0] blk_sel = {{(3 > BLOCK_ID_W ? 3 - BLOCK_ID_W : 0){1'b0}}, block_id};

    always @(*) begin
        // an unsupported image height gives k_max = 0: no channel is active, every output stays 0
        {j_start, j_end, k_max} = {6'd0, 6'd0, 4'd0};
        if (height_ok) begin
        // Main table: a 32-row image. Blocks 0..2 are limited by the block boundary, so they are the same for a 28-row image.
        case ({patch_size, stride, blk_sel})
            // ===== K = 3, S = 1 (P_Y = 30 for 32 rows) =====
            {3'd3, 3'd1, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd5 , 4'd6};   // Ypos: 0, 1, 2, 3, 4, 5
            {3'd3, 3'd1, 3'd1}: {j_start, j_end, k_max} = {6'd6 , 6'd13, 4'd8};   // Ypos: 6, 7, 8, 9, 10, 11, 12, 13
            {3'd3, 3'd1, 3'd2}: {j_start, j_end, k_max} = {6'd14, 6'd21, 4'd8};   // Ypos: 14, 15, 16, 17, 18, 19, 20, 21
            {3'd3, 3'd1, 3'd3}: {j_start, j_end, k_max} = {6'd22, 6'd29, 4'd8};   // Ypos: 22, 23, 24, 25, 26, 27, 28, 29

            // ===== K = 3, S = 2 (P_Y = 15 for 32 rows) =====
            {3'd3, 3'd2, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd2 , 4'd3};   // Ypos: 0, 2, 4
            {3'd3, 3'd2, 3'd1}: {j_start, j_end, k_max} = {6'd3 , 6'd6 , 4'd4};   // Ypos: 6, 8, 10, 12
            {3'd3, 3'd2, 3'd2}: {j_start, j_end, k_max} = {6'd7 , 6'd10, 4'd4};   // Ypos: 14, 16, 18, 20
            {3'd3, 3'd2, 3'd3}: {j_start, j_end, k_max} = {6'd11, 6'd14, 4'd4};   // Ypos: 22, 24, 26, 28

            // ===== K = 3, S = 3 (P_Y = 10 for 32 rows) =====
            {3'd3, 3'd3, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd1 , 4'd2};   // Ypos: 0, 3
            {3'd3, 3'd3, 3'd1}: {j_start, j_end, k_max} = {6'd2 , 6'd4 , 4'd3};   // Ypos: 6, 9, 12
            {3'd3, 3'd3, 3'd2}: {j_start, j_end, k_max} = {6'd5 , 6'd7 , 4'd3};   // Ypos: 15, 18, 21
            {3'd3, 3'd3, 3'd3}: {j_start, j_end, k_max} = {6'd8 , 6'd9 , 4'd2};   // Ypos: 24, 27

            // ===== K = 5, S = 1 (P_Y = 28 for 32 rows) =====
            {3'd5, 3'd1, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd3 , 4'd4};   // Ypos: 0, 1, 2, 3
            {3'd5, 3'd1, 3'd1}: {j_start, j_end, k_max} = {6'd4 , 6'd11, 4'd8};   // Ypos: 4, 5, 6, 7, 8, 9, 10, 11
            {3'd5, 3'd1, 3'd2}: {j_start, j_end, k_max} = {6'd12, 6'd19, 4'd8};   // Ypos: 12, 13, 14, 15, 16, 17, 18, 19
            {3'd5, 3'd1, 3'd3}: {j_start, j_end, k_max} = {6'd20, 6'd27, 4'd8};   // Ypos: 20, 21, 22, 23, 24, 25, 26, 27

            // ===== K = 5, S = 2 (P_Y = 14 for 32 rows) =====
            {3'd5, 3'd2, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd1 , 4'd2};   // Ypos: 0, 2
            {3'd5, 3'd2, 3'd1}: {j_start, j_end, k_max} = {6'd2 , 6'd5 , 4'd4};   // Ypos: 4, 6, 8, 10
            {3'd5, 3'd2, 3'd2}: {j_start, j_end, k_max} = {6'd6 , 6'd9 , 4'd4};   // Ypos: 12, 14, 16, 18
            {3'd5, 3'd2, 3'd3}: {j_start, j_end, k_max} = {6'd10, 6'd13, 4'd4};   // Ypos: 20, 22, 24, 26

            // ===== K = 5, S = 3 (P_Y = 10 for 32 rows) =====
            {3'd5, 3'd3, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd1 , 4'd2};   // Ypos: 0, 3
            {3'd5, 3'd3, 3'd1}: {j_start, j_end, k_max} = {6'd2 , 6'd3 , 4'd2};   // Ypos: 6, 9
            {3'd5, 3'd3, 3'd2}: {j_start, j_end, k_max} = {6'd4 , 6'd6 , 4'd3};   // Ypos: 12, 15, 18
            {3'd5, 3'd3, 3'd3}: {j_start, j_end, k_max} = {6'd7 , 6'd9 , 4'd3};   // Ypos: 21, 24, 27

            // ===== K = 5, S = 4 (P_Y = 7 for 32 rows) =====
            {3'd5, 3'd4, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd5, 3'd4, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd2 , 4'd2};   // Ypos: 4, 8
            {3'd5, 3'd4, 3'd2}: {j_start, j_end, k_max} = {6'd3 , 6'd4 , 4'd2};   // Ypos: 12, 16
            {3'd5, 3'd4, 3'd3}: {j_start, j_end, k_max} = {6'd5 , 6'd6 , 4'd2};   // Ypos: 20, 24

            // ===== K = 5, S = 5 (P_Y = 6 for 32 rows) =====
            {3'd5, 3'd5, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd5, 3'd5, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd2 , 4'd2};   // Ypos: 5, 10
            {3'd5, 3'd5, 3'd2}: {j_start, j_end, k_max} = {6'd3 , 6'd3 , 4'd1};   // Ypos: 15
            {3'd5, 3'd5, 3'd3}: {j_start, j_end, k_max} = {6'd4 , 6'd5 , 4'd2};   // Ypos: 20, 25

            // ===== K = 7, S = 1 (P_Y = 26 for 32 rows) =====
            {3'd7, 3'd1, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd1 , 4'd2};   // Ypos: 0, 1
            {3'd7, 3'd1, 3'd1}: {j_start, j_end, k_max} = {6'd2 , 6'd9 , 4'd8};   // Ypos: 2, 3, 4, 5, 6, 7, 8, 9
            {3'd7, 3'd1, 3'd2}: {j_start, j_end, k_max} = {6'd10, 6'd17, 4'd8};   // Ypos: 10, 11, 12, 13, 14, 15, 16, 17
            {3'd7, 3'd1, 3'd3}: {j_start, j_end, k_max} = {6'd18, 6'd25, 4'd8};   // Ypos: 18, 19, 20, 21, 22, 23, 24, 25

            // ===== K = 7, S = 2 (P_Y = 13 for 32 rows) =====
            {3'd7, 3'd2, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd2, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd4 , 4'd4};   // Ypos: 2, 4, 6, 8
            {3'd7, 3'd2, 3'd2}: {j_start, j_end, k_max} = {6'd5 , 6'd8 , 4'd4};   // Ypos: 10, 12, 14, 16
            {3'd7, 3'd2, 3'd3}: {j_start, j_end, k_max} = {6'd9 , 6'd12, 4'd4};   // Ypos: 18, 20, 22, 24

            // ===== K = 7, S = 3 (P_Y = 9 for 32 rows) =====
            {3'd7, 3'd3, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd3, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd3 , 4'd3};   // Ypos: 3, 6, 9
            {3'd7, 3'd3, 3'd2}: {j_start, j_end, k_max} = {6'd4 , 6'd5 , 4'd2};   // Ypos: 12, 15
            {3'd7, 3'd3, 3'd3}: {j_start, j_end, k_max} = {6'd6 , 6'd8 , 4'd3};   // Ypos: 18, 21, 24

            // ===== K = 7, S = 4 (P_Y = 7 for 32 rows) =====
            {3'd7, 3'd4, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd4, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd2 , 4'd2};   // Ypos: 4, 8
            {3'd7, 3'd4, 3'd2}: {j_start, j_end, k_max} = {6'd3 , 6'd4 , 4'd2};   // Ypos: 12, 16
            {3'd7, 3'd4, 3'd3}: {j_start, j_end, k_max} = {6'd5 , 6'd6 , 4'd2};   // Ypos: 20, 24

            // ===== K = 7, S = 5 (P_Y = 6 for 32 rows) =====
            {3'd7, 3'd5, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd5, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd1 , 4'd1};   // Ypos: 5
            {3'd7, 3'd5, 3'd2}: {j_start, j_end, k_max} = {6'd2 , 6'd3 , 4'd2};   // Ypos: 10, 15
            {3'd7, 3'd5, 3'd3}: {j_start, j_end, k_max} = {6'd4 , 6'd5 , 4'd2};   // Ypos: 20, 25

            // ===== K = 7, S = 6 (P_Y = 5 for 32 rows) =====
            {3'd7, 3'd6, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd6, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd1 , 4'd1};   // Ypos: 6
            {3'd7, 3'd6, 3'd2}: {j_start, j_end, k_max} = {6'd2 , 6'd2 , 4'd1};   // Ypos: 12
            {3'd7, 3'd6, 3'd3}: {j_start, j_end, k_max} = {6'd3 , 6'd4 , 4'd2};   // Ypos: 18, 24

            // ===== K = 7, S = 7 (P_Y = 4 for 32 rows) =====
            {3'd7, 3'd7, 3'd0}: {j_start, j_end, k_max} = {6'd0 , 6'd0 , 4'd1};   // Ypos: 0
            {3'd7, 3'd7, 3'd1}: {j_start, j_end, k_max} = {6'd1 , 6'd1 , 4'd1};   // Ypos: 7
            {3'd7, 3'd7, 3'd2}: {j_start, j_end, k_max} = {6'd2 , 6'd2 , 4'd1};   // Ypos: 14
            {3'd7, 3'd7, 3'd3}: {j_start, j_end, k_max} = {6'd3 , 6'd3 , 4'd1};   // Ypos: 21

            default:            {j_start, j_end, k_max} = {6'd0,  6'd0,  4'd0};
        endcase
        // 28-row image, last block: it is limited by the bottom of the image, so j_end and k_max are smaller.
        // Only the 14 combinations that differ are listed (K = 7, S = 7 is the same for both heights).
        if (!sel32 && (blk_sel == 3'd3)) begin
            case ({patch_size, stride})
                {3'd3, 3'd1}: {j_start, j_end, k_max} = {6'd22, 6'd25, 4'd4};   // H = 28, K = 3, S = 1: Ypos: 22, 23, 24, 25  (P_Y = 26)
                {3'd3, 3'd2}: {j_start, j_end, k_max} = {6'd11, 6'd12, 4'd2};   // H = 28, K = 3, S = 2: Ypos: 22, 24  (P_Y = 13)
                {3'd3, 3'd3}: {j_start, j_end, k_max} = {6'd8 , 6'd8 , 4'd1};   // H = 28, K = 3, S = 3: Ypos: 24  (P_Y = 9)
                {3'd5, 3'd1}: {j_start, j_end, k_max} = {6'd20, 6'd23, 4'd4};   // H = 28, K = 5, S = 1: Ypos: 20, 21, 22, 23  (P_Y = 24)
                {3'd5, 3'd2}: {j_start, j_end, k_max} = {6'd10, 6'd11, 4'd2};   // H = 28, K = 5, S = 2: Ypos: 20, 22  (P_Y = 12)
                {3'd5, 3'd3}: {j_start, j_end, k_max} = {6'd7 , 6'd7 , 4'd1};   // H = 28, K = 5, S = 3: Ypos: 21  (P_Y = 8)
                {3'd5, 3'd4}: {j_start, j_end, k_max} = {6'd5 , 6'd5 , 4'd1};   // H = 28, K = 5, S = 4: Ypos: 20  (P_Y = 6)
                {3'd5, 3'd5}: {j_start, j_end, k_max} = {6'd4 , 6'd4 , 4'd1};   // H = 28, K = 5, S = 5: Ypos: 20  (P_Y = 5)
                {3'd7, 3'd1}: {j_start, j_end, k_max} = {6'd18, 6'd21, 4'd4};   // H = 28, K = 7, S = 1: Ypos: 18, 19, 20, 21  (P_Y = 22)
                {3'd7, 3'd2}: {j_start, j_end, k_max} = {6'd9 , 6'd10, 4'd2};   // H = 28, K = 7, S = 2: Ypos: 18, 20  (P_Y = 11)
                {3'd7, 3'd3}: {j_start, j_end, k_max} = {6'd6 , 6'd7 , 4'd2};   // H = 28, K = 7, S = 3: Ypos: 18, 21  (P_Y = 8)
                {3'd7, 3'd4}: {j_start, j_end, k_max} = {6'd5 , 6'd5 , 4'd1};   // H = 28, K = 7, S = 4: Ypos: 20  (P_Y = 6)
                {3'd7, 3'd5}: {j_start, j_end, k_max} = {6'd4 , 6'd4 , 4'd1};   // H = 28, K = 7, S = 5: Ypos: 20  (P_Y = 5)
                {3'd7, 3'd6}: {j_start, j_end, k_max} = {6'd3 , 6'd3 , 4'd1};   // H = 28, K = 7, S = 6: Ypos: 18  (P_Y = 4)
                default: ;
            endcase
        end
        end
    end

    //--------------------------------------------------------------------------
    // 4. Parallel Channel Output & Residue Routing
    //--------------------------------------------------------------------------
    integer k_idx, r_idx;
    reg [5:0] target_row;
    wire [5:0] block_start_row = {{(6 - BLOCK_ID_W - 3){1'b0}}, block_id, 3'b000}; // block_id * 8

    always @(*) begin
        for (k_idx = 0; k_idx < 8; k_idx = k_idx + 1) begin
            // Top-left Y coordinate generation per channel k
            if (k_idx < k_max) begin
                cu_valid[k_idx]  = valid_x;
                cu_active[k_idx] = 1'b1;
                ypos_arr[k_idx] = (j_start + k_idx) * stride; // Ypos = (j_start + k) * S
            end else begin
                cu_valid[k_idx]  = 1'b0;
                cu_active[k_idx] = 1'b0;
                ypos_arr[k_idx] = 6'd0;
            end

            // Patch row slicing and MUX address calculation
            for (r_idx = 0; r_idx < 7; r_idx = r_idx + 1) begin
                target_row = ypos_arr[k_idx] + r_idx; // Rowtarget = Ypos + r

                // The selects are driven for every column of an active channel (k < k_max), not only for the
                // column that completes the window (valid_x): a compute unit collects K consecutive columns of
                // patch_k, and needs the right pixels in each of them. valid_x / cu_valid still mark the last one.
                if ((r_idx < patch_size) && (k_idx < k_max)) begin
                    if (target_row < block_start_row) begin
                        // Previous block Residue Buffer
                        // Address = (8b - 1) - Rowtarget
                        is_residue_arr[k_idx][r_idx] = 1'b1;
                        row_idx_arr[k_idx][r_idx]    = (block_start_row - 1'b1) - target_row;
                    end else begin
                        // Current 8-row streaming bus
                        // Address = Rowtarget - 8b
                        is_residue_arr[k_idx][r_idx] = 1'b0;
                        row_idx_arr[k_idx][r_idx]    = target_row - block_start_row;
                    end
                end else begin
                    is_residue_arr[k_idx][r_idx] = 1'b0;
                    row_idx_arr[k_idx][r_idx]    = 3'd0;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // 5. Output Flattening Stage (Packs 2D Arrays into 1D Output Vectors)
    //--------------------------------------------------------------------------
    integer flat_k, flat_r;

    always @(*) begin
        // Thermometer code of the X position: bit i is 1 when i < xpos
        for (flat_r = 0; flat_r < XT_W; flat_r = flat_r + 1) begin
            xpos[flat_r] = (xpos_bin > flat_r);
        end

        // Thermometer code of the Y position of every channel: bit i is 1 when i < Ypos
        for (flat_k = 0; flat_k < 8; flat_k = flat_k + 1) begin
            for (flat_r = 0; flat_r < YT_W; flat_r = flat_r + 1) begin
                ypos_flat[(flat_k * YT_W) + flat_r] = (ypos_arr[flat_k] > flat_r);
            end
        end

        // Pack is_residue_arr and row_idx_arr
        for (flat_k = 0; flat_k < 8; flat_k = flat_k + 1) begin
            for (flat_r = 0; flat_r < 7; flat_r = flat_r + 1) begin
                // Bit index: (flat_k * 7) + flat_r
                is_residue_flat[(flat_k * 7) + flat_r] = is_residue_arr[flat_k][flat_r];

                // 3-bit slice: ((flat_k * 7) + flat_r) * 3
                row_idx_flat[(((flat_k * 7) + flat_r) * 3) +: 3] = row_idx_arr[flat_k][flat_r];
            end
        end
    end

endmodule
