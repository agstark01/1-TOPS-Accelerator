// -----------------------------------------------------------------------------
// ahb_wrapper_rconvcotm: AHB-Lite slave wrapper around the rconvcotm accelerator (minimum-area register map).
//
// LOAD ORDER. The accelerator accepts its input in one fixed order, and that order is what decides where a word goes, so
// everything is written to ONE address range (DATA). The accelerator tells the wrapper which kind of word it is waiting
// for; a word is simply taken by the phase that is ready:
//     1. the model parameter word  {height[5:0], width[5:0], classes[3:0], clause limit[9:0], stride[2:0], patch size[2:0]}
//     2. the clause words          8 words per clause, clause 0 first, word 0 (bits 31:0) first
//     3. the weight words          packed, ceil(classes/3) words per clause, clause 0 first: a word holds 3 class weights of
//                                  one clause, 9-bit signed, class 3w in [8:0], 3w+1 in [17:9], 3w+2 in [26:18]
//     4. the image rows            28 or 32 rows (as set by the parameter word), row 0 first
// The model (1 to 3) is loaded once. For every further image: read RESULT, then write the next image rows (4).
// The whole sequence can be written as a single burst, or word by word, to one fixed address or to incrementing
// addresses inside DATA. The wrapper does not check the order: words written in the wrong order go where the sequence
// is, and the model is wrong (STATUS shows how far the load has got).
//
// ADDRESS MAP. The byte address is decoded with bit 7 and bits 3:2 only (bits 1:0 and all others are ignored):
//   0x00-0x7F  W   DATA      every write pushes the next 32-bit word of the load sequence; the address inside the range
//                            does not matter (an incrementing burst or repeated writes to one address both work)
//   0x80       W   CONTROL   [0] software reset (holds the accelerator in reset while 1)
//                            [1] error clear (a pulse: write 1)
//                            [2] result interrupt enable     [3] error interrupt enable
//   0x80       R   STATUS    [0] result pending   [1] error   [2] parameter word loaded   [3] clauses complete
//                            [4] weights complete   [5] image complete
//   0x84       R   RESULT    [3:0] winning class. Reading it while a result is pending releases the accelerator for the next
//                            image: the result interrupt drops, and the image memory is cleared.
//   0x88       R   ID        0x52436F6E ("RCon")
//   0x8C       -   unused, reads 0.   Reads of DATA return 0.
//
// WAIT STATES. A write to DATA waits (hreadyout low) until the accelerator can take the word: between two phases it needs a
// cycle or two. If it cannot take it within STALL_LIMIT wait states (for instance while it is computing, or while the
// software reset is set), the word is dropped, the ERROR flag is set and the bus is released.
// -----------------------------------------------------------------------------
module ahb_wrapper_rconvcotm #(
    parameter MAX_CLAUSEN = 140,      // clauses (inference columns) of the accelerator
    parameter MAX_CLASSN  = 10,
    parameter STALL_LIMIT = 8         // wait states a write may wait for the accelerator before it is dropped (it needs 2 at most)
)(
    // ---------------------------------------------------------
    // AHB-Lite Bus Interface
    // ---------------------------------------------------------
    input  wire        ahb_hclk,
    input  wire        ahb_hresetn,
    input  wire        ahb_hsel,
    input  wire [15:0] ahb_haddr16,
    input  wire [1:0]  ahb_htrans,
    input  wire        ahb_hwrite,
    input  wire [31:0] ahb_hwdata,
    input  wire        ahb_hready,
    output wire        ahb_hreadyout,
    output reg  [31:0] ahb_hrdata,
    output wire        ahb_hresp,

    // ---------------------------------------------------------
    // Interrupts
    // ---------------------------------------------------------
    output wire         irq_result,     // a result is pending (if enabled)
    output wire         irq_error,      // the error flag (if enabled)
    output wire         irq_merged      // irq_result or irq_error: the enabled interrupts combined into one request to the CPU
);

    // Standard AHB slave response
    assign ahb_hresp = 1'b0;

    localparam STALL_W = (STALL_LIMIT <= 1) ? 1 : $clog2(STALL_LIMIT + 1);

    // ---------------------------------------------------------
    // 1. AHB bus capture (address and control phase)
    // ---------------------------------------------------------
    // Only the address bits that are decoded are kept: bit 7 (registers or DATA) and bits 3:2 (which register).
    reg [2:0] ahb_haddr_r;       // {haddr[7], haddr[3:2]}
    reg       wcyc_r;            // data phase of a write
    reg       rcyc_r;            // data phase of a read

    wire       addr_regs = ahb_haddr_r[2];        // 1: the register block, 0: DATA
    wire [1:0] addr_idx  = ahb_haddr_r[1:0];      // which register

    wire addr_taken = ahb_hsel & ahb_htrans[1];

    always @(posedge ahb_hclk or negedge ahb_hresetn) begin
        if (!ahb_hresetn) begin
            ahb_haddr_r <= 3'd0;
            wcyc_r      <= 1'b0;
            rcyc_r      <= 1'b0;
        end else if (ahb_hready) begin
            if (addr_taken)
                ahb_haddr_r <= {ahb_haddr16[7], ahb_haddr16[3:2]};
            wcyc_r <= addr_taken &  ahb_hwrite;
            rcyc_r <= addr_taken & ~ahb_hwrite;
        end
    end

    // What the data phase is doing
    wire wr_data    = wcyc_r & ~addr_regs;
    wire wr_control = wcyc_r &  addr_regs & (addr_idx == 2'b00);
    wire rd_result  = rcyc_r &  addr_regs & (addr_idx == 2'b01);

    // ---------------------------------------------------------
    // 2. The accelerator and its input handshakes
    // ---------------------------------------------------------
    reg  sw_rst;                 // control[0]
    reg  irq_result_en;          // control[2]
    reg  irq_error_en;           // control[3]
    reg  error_flag;
    reg  result_pending;

    wire params_read_rdy;
    wire clause_read_rdy;
    wire weight_read_rdy;
    wire img_data_read_rdy;
    wire params_cfg_done;
    wire clause_cfg_done;
    wire weight_cfg_done;
    wire img_cfg_done;
    wire cfg_done;
    wire result_valid;
    wire [3:0] final_class;

    // The accelerator is waiting for a word, of whatever kind (only the phase it is in is ready)
    wire core_ready = params_read_rdy | clause_read_rdy | weight_read_rdy | img_data_read_rdy;

    // A write to DATA is valid for the phase that is ready. The same signal goes to all four inputs: only the ready phase
    // takes the word, and no phase sees a valid word that it cannot take (which it would report as an overflow).
    wire stream_valid = wr_data & core_ready;

    // Wait states until the accelerator can take the word; the word is dropped after STALL_LIMIT of them
    reg  [STALL_W-1:0] stall_cnt;
    wire timeout   = (stall_cnt == STALL_LIMIT);
    wire stall     = wr_data & ~core_ready & ~timeout;
    wire drop_word = wr_data & ~core_ready &  timeout;
    assign ahb_hreadyout = ~stall;

    always @(posedge ahb_hclk or negedge ahb_hresetn) begin
        if (!ahb_hresetn)
            stall_cnt <= {STALL_W{1'b0}};
        else if (stall)
            stall_cnt <= stall_cnt + 1'b1;
        else
            stall_cnt <= {STALL_W{1'b0}};
    end

    // Rising edges of the accelerator's level signals
    reg result_valid_q;
    reg cfg_done_q;

    always @(posedge ahb_hclk or negedge ahb_hresetn) begin
        if (!ahb_hresetn) begin
            result_valid_q <= 1'b0;
            cfg_done_q     <= 1'b0;
        end else begin
            result_valid_q <= result_valid;
            cfg_done_q     <= cfg_done;
        end
    end

    wire result_became_valid = result_valid & ~result_valid_q;     // the result became valid
    wire start_compute       = cfg_done & ~cfg_done_q;             // the image is complete: start by itself

    // Reading RESULT releases the accelerator for the next image: result_read, and the image memory is cleared.
    // Only when a result is pending: an early read must not wipe an image that is being loaded or computed.
    wire result_read = rd_result & result_pending;

    /* verilator lint_off PINCONNECTEMPTY */
    rconvcotm #(
        .CONFIG_DATA_WIDTH (32),
        .MAX_CLASSN        (MAX_CLASSN),
        .MAX_CLAUSEN       (MAX_CLAUSEN)
    ) u_rconvcotm (
        .clk                 (ahb_hclk),
        .i_rst_n             (ahb_hresetn),
        .accel_rst           (sw_rst),
        .init_done           (~sw_rst),               // a level: the accelerator leaves IDLE when the software reset is released
        .start_compute       (start_compute),
        .result_read         (result_read),
        .img_rst             (result_read),
        .params_valid        (stream_valid),
        .model_params        (ahb_hwdata),
        .params_ld_done      (1'b0),
        .params_read_rdy     (params_read_rdy),
        .clause_valid        (stream_valid),
        .clause_write        (ahb_hwdata),
        .clause_ld_done      (1'b0),
        .clause_read_rdy     (clause_read_rdy),
        .weight_valid        (stream_valid),
        .weight_write        (ahb_hwdata),
        .weight_ld_done      (1'b0),
        .weight_read_rdy     (weight_read_rdy),
        .img_data_valid      (stream_valid),
        .img_data            (ahb_hwdata),
        .img_ld_done         (1'b0),
        .img_data_read_rdy   (img_data_read_rdy),
        .params_cfg_done     (params_cfg_done),
        .clause_cfg_done     (clause_cfg_done),
        .weight_cfg_done     (weight_cfg_done),
        .img_cfg_done        (img_cfg_done),
        .cfg_done            (cfg_done),
        .img_scan_done       (),
        .img_inference_done  (),
        .result              (final_class),
        .result_valid        (result_valid),
        .clause_overflow_err (),                      // cannot happen: a word is only presented to the phase that can take it
        .weight_overflow_err (),
        .img_overflow_err    ()
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // ---------------------------------------------------------
    // 3. Control, error and result flags
    // ---------------------------------------------------------
    always @(posedge ahb_hclk or negedge ahb_hresetn) begin
        if (!ahb_hresetn) begin
            sw_rst         <= 1'b0;
            irq_result_en  <= 1'b0;
            irq_error_en   <= 1'b0;
            error_flag     <= 1'b0;
            result_pending <= 1'b0;
        end else begin
            if (wr_control) begin
                sw_rst        <= ahb_hwdata[0];
                irq_result_en <= ahb_hwdata[2];
                irq_error_en  <= ahb_hwdata[3];
            end

            // A word the accelerator did not take is an error; writing 1 to control[1] clears it
            if (drop_word)
                error_flag <= 1'b1;
            else if (wr_control & ahb_hwdata[1])
                error_flag <= 1'b0;

            // A result is pending from its rising edge until RESULT is read (a software reset clears it too)
            if (result_became_valid)
                result_pending <= 1'b1;
            else if (rd_result | sw_rst)
                result_pending <= 1'b0;
        end
    end

    // ---------------------------------------------------------
    // 4. Interrupts
    // ---------------------------------------------------------
    assign irq_result = result_pending & irq_result_en;
    assign irq_error  = error_flag     & irq_error_en;
    assign irq_merged = irq_result | irq_error;

    // ---------------------------------------------------------
    // 5. AHB read multiplexer (zero outside a read of the register block)
    // ---------------------------------------------------------
    always @(*) begin
        ahb_hrdata = 32'd0;
        if (rcyc_r & addr_regs) begin
            case (addr_idx)
                2'b00:   ahb_hrdata = {26'd0, img_cfg_done, weight_cfg_done, clause_cfg_done, params_cfg_done, error_flag, result_pending};
                2'b01:   ahb_hrdata = {28'd0, final_class};
                2'b10:   ahb_hrdata = 32'h52436F6E;     // "RCon"
                default: ahb_hrdata = 32'd0;
            endcase
        end
    end

    // Address bits that are not decoded
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_inputs = &{1'b0, ahb_haddr16[15:8], ahb_haddr16[6:4], ahb_haddr16[1:0], ahb_htrans[0]};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
