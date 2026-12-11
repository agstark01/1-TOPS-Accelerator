module img_memory #(
    parameter IMG_HEIGHT        = 28,
    parameter IMG_WIDTH         = 28,
    parameter CONFIG_DATA_WIDTH = 32,

    // Derived parameters (declared here so the port list can use them)
    parameter WORDS_PER_ROW = (IMG_WIDTH + CONFIG_DATA_WIDTH - 1) / CONFIG_DATA_WIDTH,
    parameter WORD_IDX_W    = (WORDS_PER_ROW <= 1) ? 1 : $clog2(WORDS_PER_ROW),

    parameter NUM_BLOCKS    = (IMG_HEIGHT + 7) / 8,
    parameter BLOCK_ID_W    = (NUM_BLOCKS <= 1) ? 1 : $clog2(NUM_BLOCKS),
    parameter ROW_ADDR_W    = (IMG_HEIGHT <= 1) ? 1 : $clog2(IMG_HEIGHT),
    // Row write counter must be able to hold the value IMG_HEIGHT itself (the
    // "image full" state). With ROW_ADDR_W bits it cannot when IMG_HEIGHT is a
    // power of two (16, 32, ...): the counter wrapped to 0, "wr_row_cnt <
    // IMG_HEIGHT" stayed true, and extra rows overwrote row 0.
    parameter ROW_CNT_W     = $clog2(IMG_HEIGHT + 1),
    parameter COL_ADDR_W    = (IMG_WIDTH  <= 1) ? 1 : $clog2(IMG_WIDTH),
    parameter BASE_ROW_W    = BLOCK_ID_W + 3,
    parameter PAD_WIDTH     = WORDS_PER_ROW * CONFIG_DATA_WIDTH
)(
    input  wire                               clk,
    input  wire                               i_rst_n,      // Asynchronous SoC-level active-low reset
    input  wire                               accel_rst,    // Synchronous accelerator active-high reset
    input  wire                               img_rst,      // Synchronous image memory reset

    // Ingestion Port (Self-Addressing word and row pointer)
    input  wire                               wr_en,
    input  wire [CONFIG_DATA_WIDTH-1:0]       wr_row_data,

    // Scanner / Column Readout Interface
    input  wire                               stream_en,
    output reg                                block_done,
    output reg                                image_scan_done,
    output reg  [7:0]                         col_data,
    output reg                                col_data_valid,

    output reg  [BLOCK_ID_W-1:0]              block_id,
    output reg  [COL_ADDR_W-1:0]              wc
);

    // Readout pipeline flush: active on accelerator reset /image reset or when readout streaming is disabled
    wire flush = accel_rst | img_rst | ~stream_en;

    // -------------------------------------------------------------------------
    // Storage Matrix & Ingestion Pointers
    // -------------------------------------------------------------------------
    reg [PAD_WIDTH-1:0]  mem [0:IMG_HEIGHT-1];
    reg [ROW_CNT_W-1:0]  wr_row_cnt;
    reg [WORD_IDX_W-1:0] wr_word_idx;
    integer i, j;

    wire wr_ok = wr_en && (wr_row_cnt < IMG_HEIGHT);

    // Ingestion Counter Management
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            wr_word_idx <= {WORD_IDX_W{1'b0}};
            wr_row_cnt  <= {ROW_CNT_W{1'b0}};
        end else if (accel_rst || img_rst) begin
            // Reset write pointers on accelerator reset or dedicated image reset
            wr_word_idx <= {WORD_IDX_W{1'b0}};
            wr_row_cnt  <= {ROW_CNT_W{1'b0}};
        end else if (wr_ok) begin
            if (wr_word_idx == WORDS_PER_ROW - 1) begin
                wr_word_idx <= {WORD_IDX_W{1'b0}};
                wr_row_cnt  <= wr_row_cnt + 1'b1;
            end else begin
                wr_word_idx <= wr_word_idx + 1'b1;
            end
        end
    end

    // Memory Write Port & Clearing Logic
    // mem is cleared on SoC reset (i_rst_n) or dedicated image reset (img_rst)
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            for (i = 0; i < IMG_HEIGHT; i = i + 1) begin
                mem[i] <= {PAD_WIDTH{1'b0}};
            end
        end else if (img_rst || accel_rst) begin
            for (i = 0; i < IMG_HEIGHT; i = i + 1) begin
                mem[i] <= {PAD_WIDTH{1'b0}};
            end
        end else if (wr_ok) begin
            mem[wr_row_cnt[ROW_ADDR_W-1:0]][wr_word_idx * CONFIG_DATA_WIDTH +: CONFIG_DATA_WIDTH] <= wr_row_data;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 0: Column and Block Sequencer
    // -------------------------------------------------------------------------
    reg [COL_ADDR_W-1:0] wc_cnt;
    reg [BLOCK_ID_W-1:0] blk_cnt;
    reg                  seq_done;   // set once the last column of the last block
                                     // has been issued; cleared only by flush

    wire last_col = (wc_cnt  == IMG_WIDTH  - 1);
    wire last_blk = (blk_cnt == NUM_BLOCKS - 1);

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            wc_cnt   <= {COL_ADDR_W{1'b0}};
            blk_cnt  <= {BLOCK_ID_W{1'b0}};
            seq_done <= 1'b0;
        end else if (flush) begin
            wc_cnt   <= {COL_ADDR_W{1'b0}};
            blk_cnt  <= {BLOCK_ID_W{1'b0}};
            seq_done <= 1'b0;
        end else if (!seq_done) begin
            if (last_col) begin
                if (last_blk) begin
                    // One-shot: stop on the last column of the last block.
                    // Counters hold; no roll-back to the start of the image.
                    seq_done <= 1'b1;
                end else begin
                    wc_cnt   <= {COL_ADDR_W{1'b0}};
                    blk_cnt  <= blk_cnt + 1'b1;
                end
            end else begin
                wc_cnt <= wc_cnt + 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1: Pipeline Coordinates Staging
    // -------------------------------------------------------------------------
    reg [BASE_ROW_W-1:0] s1_base_row;
    reg [COL_ADDR_W-1:0] s1_col;
    reg [BLOCK_ID_W-1:0] s1_blk;
    reg                  s1_valid;
    reg                  s1_blk_done;
    reg                  s1_scan_done;

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            s1_base_row  <= {BASE_ROW_W{1'b0}};
            s1_col       <= {COL_ADDR_W{1'b0}};
            s1_blk       <= {BLOCK_ID_W{1'b0}};
            s1_valid     <= 1'b0;
            s1_blk_done  <= 1'b0;
            s1_scan_done <= 1'b0;
        end else if (flush) begin
            s1_base_row  <= {BASE_ROW_W{1'b0}};
            s1_col       <= {COL_ADDR_W{1'b0}};
            s1_blk       <= {BLOCK_ID_W{1'b0}};
            s1_valid     <= 1'b0;
            s1_blk_done  <= 1'b0;
            s1_scan_done <= 1'b0;
        end else begin
            s1_base_row  <= {blk_cnt, 3'b000};
            s1_col       <= wc_cnt;
            s1_blk       <= blk_cnt;
            s1_valid     <= ~seq_done;
            s1_blk_done  <= last_col            & ~seq_done;
            s1_scan_done <= last_col & last_blk & ~seq_done;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: 8-Row Vertical Gather & Out-of-Bounds Masking
    // -------------------------------------------------------------------------
    reg [7:0]            s2_pixels;
    reg [COL_ADDR_W-1:0] s2_col;
    reg [BLOCK_ID_W-1:0] s2_blk;
    reg                  s2_valid;
    reg                  s2_blk_done;
    reg                  s2_scan_done;

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            s2_pixels    <= 8'd0;
            s2_col       <= {COL_ADDR_W{1'b0}};
            s2_blk       <= {BLOCK_ID_W{1'b0}};
            s2_valid     <= 1'b0;
            s2_blk_done  <= 1'b0;
            s2_scan_done <= 1'b0;
        end else if (flush) begin
            s2_pixels    <= 8'd0;
            s2_col       <= {COL_ADDR_W{1'b0}};
            s2_blk       <= {BLOCK_ID_W{1'b0}};
            s2_valid     <= 1'b0;
            s2_blk_done  <= 1'b0;
            s2_scan_done <= 1'b0;
        end else begin
            for (j = 0; j < 8; j = j + 1) begin
                s2_pixels[j] <= (s1_valid && ((s1_base_row + j) < IMG_HEIGHT))
                                ? mem[s1_base_row + j][s1_col]
                                : 1'b0;
            end
            s2_col       <= s1_col;
            s2_blk       <= s1_blk;
            s2_valid     <= s1_valid;
            s2_blk_done  <= s1_blk_done;
            s2_scan_done <= s1_scan_done;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3: Synchronized Output Registration
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            col_data        <= 8'd0;
            col_data_valid  <= 1'b0;
            block_done      <= 1'b0;
            image_scan_done <= 1'b0;
            wc              <= {COL_ADDR_W{1'b0}};
            block_id        <= {BLOCK_ID_W{1'b0}};
        end else if (flush) begin
            col_data        <= 8'd0;
            col_data_valid  <= 1'b0;
            block_done      <= 1'b0;
            image_scan_done <= 1'b0;
            wc              <= {COL_ADDR_W{1'b0}};
            block_id        <= {BLOCK_ID_W{1'b0}};
        end else begin
            col_data        <= s2_pixels;
            col_data_valid  <= s2_valid;
            block_done      <= s2_blk_done;
            image_scan_done <= image_scan_done | s2_scan_done;  // held until flush
            wc              <= s2_col;
            block_id        <= s2_blk;
        end
    end

endmodule
