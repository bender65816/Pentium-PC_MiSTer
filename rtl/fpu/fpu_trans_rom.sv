// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Reset-free synchronous M10K coefficient & constant ROM (256 x 80-bit = 2 M10Ks)
// for x87 transcendentals, 192-bit 2/pi reduction, and special/FLD constants.
// Reference: Intel Pentium Processor Family Developer's Manual (241428/243192).

module fpu_trans_rom
(
    input  logic        clk_cpu,
    input  logic [7:0]  addr,
    output logic [79:0] q
);

    (* romstyle = "M10K" *) logic [79:0] rom_q;

    always_ff @(posedge clk_cpu) begin
        case (addr)
            // SIN polynomial S1..S9 (addrs 0..8)
            8'd0:   rom_q <= 80'hBFFC_AAAAAAAAAAAAAAAB;
            8'd1:   rom_q <= 80'h3FF8_8888888888888889;
            8'd2:   rom_q <= 80'hBFF2_D00D00D00D00D00D;
            8'd3:   rom_q <= 80'h3FEC_B8EF1D2AB6399C7D;
            8'd4:   rom_q <= 80'hBFE5_D7322B3FAA271C7F;
            8'd5:   rom_q <= 80'h3FDE_B092309D43684BE5;
            8'd6:   rom_q <= 80'hBFD6_D73F9F399DC0F88F;
            8'd7:   rom_q <= 80'h3FCE_CA963B81856A5359;
            8'd8:   rom_q <= 80'hBFC6_97A4DA340A0AB926;

            // COS polynomial C1..C9 (addrs 9..17)
            8'd9:   rom_q <= 80'hBFFE_8000000000000000;
            8'd10:  rom_q <= 80'h3FFA_AAAAAAAAAAAAAAAB;
            8'd11:  rom_q <= 80'hBFF5_B60B60B60B60B60B;
            8'd12:  rom_q <= 80'h3FEF_D00D00D00D00D00D;
            8'd13:  rom_q <= 80'hBFE9_93F27DBBC4FAE397;
            8'd14:  rom_q <= 80'h3FE2_8F76C77FC6C4BDAA;
            8'd15:  rom_q <= 80'hBFDA_C9CBA54603E4E906;
            8'd16:  rom_q <= 80'h3FD2_D73F9F399DC0F88F;
            8'd17:  rom_q <= 80'hBFCA_B413C31DCBECBBDE;

            // ATAN polynomial A1..A8 (addrs 18..25)
            8'd18:  rom_q <= 80'hBFFD_AAAAAAAAAAAAAAAB;
            8'd19:  rom_q <= 80'h3FFC_CCCCCCCCCCCCCCCD;
            8'd20:  rom_q <= 80'hBFFC_9249249249249249;
            8'd21:  rom_q <= 80'h3FFB_E38E38E38E38E38E;
            8'd22:  rom_q <= 80'hBFFB_BA2E8BA2E8BA2E8C;
            8'd23:  rom_q <= 80'h3FFB_9D89D89D89D89D8A;
            8'd24:  rom_q <= 80'hBFFB_8888888888888889;
            8'd25:  rom_q <= 80'h3FFA_F0F0F0F0F0F0F0F1;

            // ATAN table atan(k/8) for k=0..8 (addrs 26..34)
            8'd26:  rom_q <= 80'h0000_0000000000000000;
            8'd27:  rom_q <= 80'h3FFB_FEADD4D5617B6E33;
            8'd28:  rom_q <= 80'h3FFC_FADBAFC96406EB15;
            8'd29:  rom_q <= 80'h3FFD_B7B0CA0F26F78474;
            8'd30:  rom_q <= 80'h3FFD_ED63382B0DDA7B45;
            8'd31:  rom_q <= 80'h3FFE_8F005D5EF7F59F9B;
            8'd32:  rom_q <= 80'h3FFE_A4BC7D1934F70924;
            8'd33:  rom_q <= 80'h3FFE_B8053E2BC2319E74;
            8'd34:  rom_q <= 80'h3FFE_C90FDAA22168C235;

            // EXP polynomial E1..E9 (addrs 35..43)
            8'd35:  rom_q <= 80'h3FFE_8000000000000000;
            8'd36:  rom_q <= 80'h3FFC_AAAAAAAAAAAAAAAB;
            8'd37:  rom_q <= 80'h3FFA_AAAAAAAAAAAAAAAB;
            8'd38:  rom_q <= 80'h3FF8_8888888888888889;
            8'd39:  rom_q <= 80'h3FF5_B60B60B60B60B60B;
            8'd40:  rom_q <= 80'h3FF2_D00D00D00D00D00D;
            8'd41:  rom_q <= 80'h3FEF_D00D00D00D00D00D;
            8'd42:  rom_q <= 80'h3FEC_B8EF1D2AB6399C7D;
            8'd43:  rom_q <= 80'h3FE9_93F27DBBC4FAE397;

            // LOG/ATANH polynomial L1..L5 (addrs 44..48)
            8'd44:  rom_q <= 80'h3FFD_AAAAAAAAAAAAAAAB;
            8'd45:  rom_q <= 80'h3FFC_CCCCCCCCCCCCCCCD;
            8'd46:  rom_q <= 80'h3FFC_9249249249249249;
            8'd47:  rom_q <= 80'h3FFB_E38E38E38E38E38E;
            8'd48:  rom_q <= 80'h3FFB_BA2E8BA2E8BA2E8C;

            // Core math constants (addrs 49..61)
            8'd49:  rom_q <= 80'h3FFF_C90FDAA22168C235; // PI/2 hi
            8'd50:  rom_q <= 80'hBFBD_ECE675D1FC8F8CBB; // PI/2 lo
            8'd51:  rom_q <= 80'h3FFE_C90FDAA22168C235; // PI/4
            8'd52:  rom_q <= 80'h4000_C90FDAA22168C235; // PI
            8'd53:  rom_q <= 80'h3FFE_B17217F7D1CF79AC; // LN2
            8'd54:  rom_q <= 80'h3FFF_B8AA3B295C17F0BC; // LOG2E
            8'd55:  rom_q <= 80'h4000_B8AA3B295C17F0BC; // 2*LOG2E
            8'd56:  rom_q <= 80'h0000_A2F9836E4E441529; // (2/pi)*2^192 [191:128]
            8'd57:  rom_q <= 80'h0000_FC2757D1F534DDC0; // (2/pi)*2^192 [127:64]
            8'd58:  rom_q <= 80'h0000_DB6295993C439042; // (2/pi)*2^192 [63:0]
            8'd59:  rom_q <= 80'hBFBC_D871319FF0342543; // LN2 lo
            8'd60:  rom_q <= 80'hBFBF_82F0025F2DC582EE; // 2*LOG2E lo
            8'd61:  rom_q <= 80'hBFFE_E99C090536ECE983; // log2(17/32)

            // POW2M1 table 2^((idx-16)/16) - 1 (addrs 64..96)
            8'd64:  rom_q <= 80'hBFFE_8000000000000000;
            8'd65:  rom_q <= 80'hBFFD_F4AA7930676F09D6;
            8'd66:  rom_q <= 80'hBFFD_E8D47C382AE85232;
            8'd67:  rom_q <= 80'hBFFD_DC785918A9DC7994;
            8'd68:  rom_q <= 80'hBFFD_CF901F5CE48EAD21;
            8'd69:  rom_q <= 80'hBFFD_C2159B3EDCBDDCA5;
            8'd70:  rom_q <= 80'hBFFD_B40252AC9D5D8E2C;
            8'd71:  rom_q <= 80'hBFFD_A54F822B7ABD6A73;
            8'd72:  rom_q <= 80'hBFFD_95F619980C4336F7;
            8'd73:  rom_q <= 80'hBFFD_85EEB8C14FE79283;
            8'd74:  rom_q <= 80'hBFFC_EA6357BAABE4948B;
            8'd75:  rom_q <= 80'hBFFC_C76DCFAB81EDFC70;
            8'd76:  rom_q <= 80'hBFFC_A2EC0CD4A58A542F;
            8'd77:  rom_q <= 80'hBFFB_F999089EAB58F778;
            8'd78:  rom_q <= 80'hBFFB_A9F9C8C116DE3689;
            8'd79:  rom_q <= 80'hBFFA_ADA82EADB7933D38;
            8'd80:  rom_q <= 80'h0000_0000000000000000;
            8'd81:  rom_q <= 80'h3FFA_B5586CF9890F6299;
            8'd82:  rom_q <= 80'h3FFB_B95C1E3EA8BD6E70;
            8'd83:  rom_q <= 80'h3FFC_8E1E9B9D588E19B0;
            8'd84:  rom_q <= 80'h3FFC_C1BF828C6DC54B7A;
            8'd85:  rom_q <= 80'h3FFC_F7A993048D088D6D;
            8'd86:  rom_q <= 80'h3FFD_97FB5AA6C544E3A8;
            8'd87:  rom_q <= 80'h3FFD_B560FBA90A852B19;
            8'd88:  rom_q <= 80'h3FFD_D413CCCFE7799211;
            8'd89:  rom_q <= 80'h3FFD_F4228E7D6030DAFB;
            8'd90:  rom_q <= 80'h3FFE_8ACE5422AA0DB5BA;
            8'd91:  rom_q <= 80'h3FFE_9C49182A3F0901C8;
            8'd92:  rom_q <= 80'h3FFE_AE89F995AD3AD5E8;
            8'd93:  rom_q <= 80'h3FFE_C199BDD85529C222;
            8'd94:  rom_q <= 80'h3FFE_D5818DCFBA48725E;
            8'd95:  rom_q <= 80'h3FFE_EA4AFA2A490D9859;
            8'd96:  rom_q <= 80'h3FFF_8000000000000000;

            // LOG2 table log2((16+idx)/16) (addrs 97..113)
            8'd97:  rom_q <= 80'h0000_0000000000000000;
            8'd98:  rom_q <= 80'h3FFB_B31FB7D64898B3E6;
            8'd99:  rom_q <= 80'h3FFC_AE00D1CFDEB43CFD;
            8'd100: rom_q <= 80'h3FFC_FDE0B5C81340511D;
            8'd101: rom_q <= 80'h3FFD_A4D3C25E68DC57F2;
            8'd102: rom_q <= 80'h3FFD_C8DDD448F8B845A6;
            8'd103: rom_q <= 80'h3FFD_EB3A9F01975077F2;
            8'd104: rom_q <= 80'h3FFE_86082806B1D532C4;
            8'd105: rom_q <= 80'h3FFE_95C01A39FBD687A0;
            8'd106: rom_q <= 80'h3FFE_A4D3C25E68DC57F2;
            8'd107: rom_q <= 80'h3FFE_B35004723C465E69;
            8'd108: rom_q <= 80'h3FFE_C1404EADF38396DF;
            8'd109: rom_q <= 80'h3FFE_CEAECFEA80859B33;
            8'd110: rom_q <= 80'h3FFE_DBA4A47AA996D25A;
            8'd111: rom_q <= 80'h3FFE_E829FB693044B399;
            8'd112: rom_q <= 80'h3FFE_F446359B13539551;
            8'd113: rom_q <= 80'h3FFF_8000000000000000;

            // LOG2_HALF table log2(k/32) for k=18..31 (addrs 114..127)
            8'd114: rom_q <= 80'hBFFE_D47FCB8C0852F0C1;
            8'd115: rom_q <= 80'hBFFE_C087D28DFB2FEBB9;
            8'd116: rom_q <= 80'hBFFE_AD961ED0CB91D407;
            8'd117: rom_q <= 80'hBFFE_9B9115DB83A3DD2D;
            8'd118: rom_q <= 80'hBFFE_8A62B07F3457C407;
            8'd119: rom_q <= 80'hBFFD_F3EFAFF29C559A78;
            8'd120: rom_q <= 80'hBFFD_D47FCB8C0852F0C1;
            8'd121: rom_q <= 80'hBFFD_B6587B432E47501B;
            8'd122: rom_q <= 80'hBFFD_995FF71B8773432D;
            8'd123: rom_q <= 80'hBFFC_FAFEC54831F1A484;
            8'd124: rom_q <= 80'hBFFC_C544C055FDE99333;
            8'd125: rom_q <= 80'hBFFC_916D6E1559A4B697;
            8'd126: rom_q <= 80'hBFFB_BEB024B67DDA633A;
            8'd127: rom_q <= 80'hBFFA_BB9CA64ECAC6AAEF;

            // Special / architectural constants (addrs 128..137)
            8'd128: rom_q <= 80'h0000_0000000000000000; // +0.0
            8'd129: rom_q <= 80'h3FFF_8000000000000000; // +1.0
            8'd130: rom_q <= 80'h3FFE_8000000000000000; // +0.5
            8'd131: rom_q <= 80'h7FFF_8000000000000000; // +INF
            8'd132: rom_q <= 80'hFFFF_C000000000000000; // QNAN_IND
            8'd133: rom_q <= 80'h4000_96CBE3F9990E91A8; // 3*PI/4
            8'd134: rom_q <= 80'h4000_8000000000000000; // +2.0
            8'd135: rom_q <= 80'h4000_D49A784BCD1B8AFE; // L2T
            8'd136: rom_q <= 80'h3FFF_B8AA3B295C17F0BC; // L2E
            8'd137: rom_q <= 80'h3FFD_9A209A84FBCFF799; // LG2

            default: rom_q <= 80'd0;
        endcase
    end

    assign q = rom_q;

endmodule
