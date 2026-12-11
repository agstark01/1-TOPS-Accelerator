module class_rule_extractor (patch_size, img_size32, clause, patch_rule, patch_neg_rule);
    input [2:0] patch_size;
    input       img_size32;      // 0: 28 x 28 clause layout, 1: 32 x 32
    input [255:0] clause;
    output [48:0] patch_rule;
    output [48:0] patch_neg_rule;

    // Extracting the patch rules, positive and negative, from a clause. Row r of a K x K patch is read by the
    // convolution units at bits [7*r + K-1 : 7*r]. The clause layout (see xmatch_ymatch_unit) puts the K*K rule
    // bits after the two position fields: rule at 2P, negative rule at 4P + K*K, with P = image size - K.
    //
    // Plain Verilog: a function and continuous assignments. Every bit gets a value in every case (bits a patch size
    // does not use are 0), so there is no latch, and a continuous assignment is also evaluated at time 0.
    function automatic [97:0] extract;          // {negative rule, positive rule}
        input [3:0]   sel;            // {img_size32, patch_size}
        input [255:0] cl;
        reg [48:0] rule;
        reg [48:0] neg_rule;
        begin
            rule     = 49'd0;
            neg_rule = 49'd0;
            case (sel)
            {1'b0, 3'd3}: begin   // 28 x 28 image, patch 3 x 3
                rule[2:0]     = cl[52:50];
                rule[9:7]     = cl[55:53];
                rule[16:14]     = cl[58:56];
                neg_rule[2:0] = cl[111:109];
                neg_rule[9:7] = cl[114:112];
                neg_rule[16:14] = cl[117:115];
            end
            {1'b0, 3'd5}: begin   // 28 x 28 image, patch 5 x 5
                rule[4:0]     = cl[50:46];
                rule[11:7]     = cl[55:51];
                rule[18:14]     = cl[60:56];
                rule[25:21]     = cl[65:61];
                rule[32:28]     = cl[70:66];
                neg_rule[4:0] = cl[121:117];
                neg_rule[11:7] = cl[126:122];
                neg_rule[18:14] = cl[131:127];
                neg_rule[25:21] = cl[136:132];
                neg_rule[32:28] = cl[141:137];
            end
            {1'b0, 3'd7}: begin   // 28 x 28 image, patch 7 x 7
                rule[6:0]     = cl[48:42];
                rule[13:7]     = cl[55:49];
                rule[20:14]     = cl[62:56];
                rule[27:21]     = cl[69:63];
                rule[34:28]     = cl[76:70];
                rule[41:35]     = cl[83:77];
                rule[48:42]     = cl[90:84];
                neg_rule[6:0] = cl[139:133];
                neg_rule[13:7] = cl[146:140];
                neg_rule[20:14] = cl[153:147];
                neg_rule[27:21] = cl[160:154];
                neg_rule[34:28] = cl[167:161];
                neg_rule[41:35] = cl[174:168];
                neg_rule[48:42] = cl[181:175];
            end
            {1'b1, 3'd3}: begin   // 32 x 32 image, patch 3 x 3
                rule[2:0]     = cl[60:58];
                rule[9:7]     = cl[63:61];
                rule[16:14]     = cl[66:64];
                neg_rule[2:0] = cl[127:125];
                neg_rule[9:7] = cl[130:128];
                neg_rule[16:14] = cl[133:131];
            end
            {1'b1, 3'd5}: begin   // 32 x 32 image, patch 5 x 5
                rule[4:0]     = cl[58:54];
                rule[11:7]     = cl[63:59];
                rule[18:14]     = cl[68:64];
                rule[25:21]     = cl[73:69];
                rule[32:28]     = cl[78:74];
                neg_rule[4:0] = cl[137:133];
                neg_rule[11:7] = cl[142:138];
                neg_rule[18:14] = cl[147:143];
                neg_rule[25:21] = cl[152:148];
                neg_rule[32:28] = cl[157:153];
            end
            {1'b1, 3'd7}: begin   // 32 x 32 image, patch 7 x 7
                rule[6:0]     = cl[56:50];
                rule[13:7]     = cl[63:57];
                rule[20:14]     = cl[70:64];
                rule[27:21]     = cl[77:71];
                rule[34:28]     = cl[84:78];
                rule[41:35]     = cl[91:85];
                rule[48:42]     = cl[98:92];
                neg_rule[6:0] = cl[155:149];
                neg_rule[13:7] = cl[162:156];
                neg_rule[20:14] = cl[169:163];
                neg_rule[27:21] = cl[176:170];
                neg_rule[34:28] = cl[183:177];
                neg_rule[41:35] = cl[190:184];
                neg_rule[48:42] = cl[197:191];
            end
            default: ;   // any other patch size: no rule bits (convolution never fires for it)
        endcase
            extract = {neg_rule, rule};
        end
    endfunction

    wire [97:0] extracted = extract({img_size32, patch_size}, clause);
    assign patch_rule     = extracted[48:0];
    assign patch_neg_rule = extracted[97:49];
endmodule
