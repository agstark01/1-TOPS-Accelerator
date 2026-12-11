    module xmatch_ymatch_unit (patch_size, img_size32, clause, p1x1, p1y1, p2y1, p3y1, p4y1, p5y1, p6y1, p7y1, p8y1, xmatch, ymatch);
    parameter  IMG_WIDTH = 32;
    parameter  IMG_HEIGHT = 32;
    
    input [2:0] patch_size;
    input       img_size32;      // 0: 28 x 28 clause layout, 1: 32 x 32
    input [255:0] clause;
    input wire [IMG_WIDTH-1:0] p1x1;
    input wire [IMG_HEIGHT-1:0] p1y1, p2y1, p3y1, p4y1, p5y1, p6y1, p7y1, p8y1;
    output wire xmatch;
    output wire [7:0] ymatch;
    
    
   
    wire [IMG_HEIGHT-1:0] nypos [0:7];
    wire [IMG_WIDTH-1:0]  nxpos;

    assign nypos[0] = ~p1y1;
    assign nypos[1] = ~p2y1;
    assign nypos[2] = ~p3y1;
    assign nypos[3] = ~p4y1;
    assign nypos[4] = ~p5y1;
    assign nypos[5] = ~p6y1;
    assign nypos[6] = ~p7y1;
    assign nypos[7] = ~p8y1;
    assign nxpos = ~p1x1;

    // Extracting the patch's Xpos and Ypos masks from the clause.
    // The clause layout depends on the image size (img_size32 = 0: 28 x 28, 1: 32 x 32). With P = size - patch_size:
    //   Y[P] X[P] patch rule[K*K] nY[P] nX[P] patch negative rule[K*K]   (bit 0 first)
    // Bits above the position field of a mask are 0: those thermometer bits are never set, so they never matter.
    //
    // Plain Verilog: a function and continuous assignments (a continuous assignment is also evaluated at time 0, which an
    // always @(*) block is not when its inputs never change). An unsupported patch size gives all masks 0.
    localparam MW = 32;                   // width of one mask inside the function result (the longest position field is 29 bits)
    function automatic [4*MW-1:0] extract_masks;    // {nX mask, nY mask, X mask, Y mask}
        input [3:0]   sel;                // {img_size32, patch_size}
        input [255:0] cl;
        reg [MW-1:0] ym, xm, nym, nxm;
        begin
            ym  = {MW{1'b0}};
            xm  = {MW{1'b0}};
            nym = {MW{1'b0}};
            nxm = {MW{1'b0}};
            case (sel)
            {1'b0, 3'd3}: begin   // 28 x 28 image, patch 3 x 3: position fields are 25 bits
                ym[24:0]  = cl[24:0];
                xm[24:0]  = cl[49:25];
                nym[24:0] = cl[83:59];
                nxm[24:0] = cl[108:84];
            end
            {1'b0, 3'd5}: begin   // 28 x 28 image, patch 5 x 5: position fields are 23 bits
                ym[22:0]  = cl[22:0];
                xm[22:0]  = cl[45:23];
                nym[22:0] = cl[93:71];
                nxm[22:0] = cl[116:94];
            end
            {1'b0, 3'd7}: begin   // 28 x 28 image, patch 7 x 7: position fields are 21 bits
                ym[20:0]  = cl[20:0];
                xm[20:0]  = cl[41:21];
                nym[20:0] = cl[111:91];
                nxm[20:0] = cl[132:112];
            end
            {1'b1, 3'd3}: begin   // 32 x 32 image, patch 3 x 3: position fields are 29 bits
                ym[28:0]  = cl[28:0];
                xm[28:0]  = cl[57:29];
                nym[28:0] = cl[95:67];
                nxm[28:0] = cl[124:96];
            end
            {1'b1, 3'd5}: begin   // 32 x 32 image, patch 5 x 5: position fields are 27 bits
                ym[26:0]  = cl[26:0];
                xm[26:0]  = cl[53:27];
                nym[26:0] = cl[105:79];
                nxm[26:0] = cl[132:106];
            end
            {1'b1, 3'd7}: begin   // 32 x 32 image, patch 7 x 7: position fields are 25 bits
                ym[24:0]  = cl[24:0];
                xm[24:0]  = cl[49:25];
                nym[24:0] = cl[123:99];
                nxm[24:0] = cl[148:124];
            end
            default: ;
        endcase
            extract_masks = {nxm, nym, xm, ym};
        end
    endfunction

    wire [4*MW-1:0]       masks      = extract_masks({img_size32, patch_size}, clause);
    wire [IMG_HEIGHT-1:0] ypos_mask  = masks[0*MW +: MW];
    wire [IMG_WIDTH-1:0]  xpos_mask  = masks[1*MW +: MW];
    wire [IMG_HEIGHT-1:0] nypos_mask = masks[2*MW +: MW];
    wire [IMG_WIDTH-1:0]  nxpos_mask = masks[3*MW +: MW];

    assign xmatch   = &(p1x1 | ~xpos_mask) && (&(nxpos    | ~nxpos_mask));
    assign ymatch[0] = &(p1y1 | ~ypos_mask) && (&(nypos[0] | ~nypos_mask));
    assign ymatch[1] = &(p2y1 | ~ypos_mask) && (&(nypos[1] | ~nypos_mask));
    assign ymatch[2] = &(p3y1 | ~ypos_mask) && (&(nypos[2] | ~nypos_mask));
    assign ymatch[3] = &(p4y1 | ~ypos_mask) && (&(nypos[3] | ~nypos_mask));
    assign ymatch[4] = &(p5y1 | ~ypos_mask) && (&(nypos[4] | ~nypos_mask));
    assign ymatch[5] = &(p6y1 | ~ypos_mask) && (&(nypos[5] | ~nypos_mask));
    assign ymatch[6] = &(p7y1 | ~ypos_mask) && (&(nypos[6] | ~nypos_mask));
    assign ymatch[7] = &(p8y1 | ~ypos_mask) && (&(nypos[7] | ~nypos_mask));
endmodule
