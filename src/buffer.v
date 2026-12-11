// -----------------------------------------------------------------------------
// buffer: residue line buffer between img_memory and remapunit.
//
// img_memory delivers the image one column per clock, 8 rows at a time (a "block"),
// block after block. A patch that starts in the previous block needs that block's
// rows 7 down to 2 of the SAME column. This module keeps one block's worth of those
// rows (IMG_WIDTH columns) in a shift register and returns the column that was
// written IMG_WIDTH valid beats earlier: the same column of the previous block.
//
// Feed it from img_memory:   shift_enable = col_data_valid
//                            pixel_in     = col_data
//                            block_id     = block_id
// Feed remapunit:            residues     -> remapunit.residues   (Residue[0]=Row7 ... [5]=Row2)
//                            col_data     -> remapunit.pixel_in   (directly)
//
// No counter or done input is needed:
//   * The shift register moves only on valid beats, so the tap is always exactly
//     IMG_WIDTH beats behind.
//   * By the time block 1 starts, every column of block 0 of the CURRENT scan has been
//     shifted in, so stale data from an earlier scan cannot reach the output.
//   * Block validity comes from block_id, which img_memory already provides.
//
// i_rst_n, accel_rst and img_rst clear the whole line, like img_memory clears the stored image,
// so img_rst really wipes the image data held here and the power-up state is defined.
//
// IMG_WIDTH must equal the IMG_WIDTH of img_memory: img_memory always scans its full width.
// -----------------------------------------------------------------------------
module buffer #(
    parameter BUF_HEIGHT = 8,      // rows per block (img_memory delivers 8 rows per column)
    parameter IMG_WIDTH  = 28,     // columns per block: the IMG_WIDTH of img_memory
    parameter BLOCK_ID_W = 2       // width of block_id from img_memory
)(
    input  wire                      clk,
    input  wire                      i_rst_n,         // asynchronous reset, active low
    input  wire                      accel_rst,       // synchronous reset, active high
    input  wire                      img_rst,         // new image: wipe the stored data
    input  wire                      shift_enable,    // img_memory col_data_valid
    input  wire [BUF_HEIGHT-1:0]     pixel_in,        // img_memory col_data
    input  wire [BLOCK_ID_W-1:0]     block_id,        // img_memory block_id

    output wire                      residues_valid,  // residues hold the previous block's rows (block 1 and later)
    output wire [BUF_HEIGHT-3:0]     residues         // [0]=Row 7 ... [BUF_HEIGHT-3]=Row 2, zero when not valid
);

    localparam RES_W = BUF_HEIGHT - 2;                // rows 7..2 -> 6 bits

    // Rows 7 down to 2 of the incoming column, in the order remapunit expects
    wire [RES_W-1:0] col_res;
    genvar i;
    generate
        for (i = 0; i < RES_W; i = i + 1) begin : g_order
            assign col_res[i] = pixel_in[BUF_HEIGHT-1-i];
        end
    endgenerate

    // Delay line: line_buf[IMG_WIDTH-1] is the column written IMG_WIDTH valid beats ago.
    reg [RES_W-1:0] line_buf [0:IMG_WIDTH-1];
    integer c;

    always @(posedge clk or negedge i_rst_n) begin
        if (!i_rst_n) begin
            for (c = 0; c < IMG_WIDTH; c = c + 1) line_buf[c] <= {RES_W{1'b0}};
        end else if (accel_rst || img_rst) begin
            for (c = 0; c < IMG_WIDTH; c = c + 1) line_buf[c] <= {RES_W{1'b0}};
        end else if (shift_enable) begin
            line_buf[0] <= col_res;
            for (c = 1; c < IMG_WIDTH; c = c + 1) line_buf[c] <= line_buf[c-1];
        end
    end

    assign residues_valid = shift_enable && (block_id != {BLOCK_ID_W{1'b0}});
    assign residues       = residues_valid ? line_buf[IMG_WIDTH-1] : {RES_W{1'b0}};

endmodule
