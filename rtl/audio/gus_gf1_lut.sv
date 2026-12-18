// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// 256x16 M10K exponential mantissa LUT for ICS GF1 12-bit log volume DAC.

module gus_gf1_lut (
    input  logic        clk,
    input  logic [7:0]  addr,
    output logic [15:0] dout
);
    (* romstyle = "M10K" *) logic [15:0] rom [0:255];

    initial begin
        rom[  0]=16'h4000; rom[  1]=16'h402C; rom[  2]=16'h4059; rom[  3]=16'h4086;
        rom[  4]=16'h40B2; rom[  5]=16'h40DF; rom[  6]=16'h410C; rom[  7]=16'h4139;
        rom[  8]=16'h4167; rom[  9]=16'h4194; rom[ 10]=16'h41C2; rom[ 11]=16'h41EF;
        rom[ 12]=16'h421D; rom[ 13]=16'h424B; rom[ 14]=16'h4279; rom[ 15]=16'h42A7;
        rom[ 16]=16'h42D5; rom[ 17]=16'h4304; rom[ 18]=16'h4332; rom[ 19]=16'h4361;
        rom[ 20]=16'h4390; rom[ 21]=16'h43BF; rom[ 22]=16'h43EE; rom[ 23]=16'h441D;
        rom[ 24]=16'h444C; rom[ 25]=16'h447B; rom[ 26]=16'h44AB; rom[ 27]=16'h44DB;
        rom[ 28]=16'h450A; rom[ 29]=16'h453A; rom[ 30]=16'h456A; rom[ 31]=16'h459B;
        rom[ 32]=16'h45CB; rom[ 33]=16'h45FB; rom[ 34]=16'h462C; rom[ 35]=16'h465D;
        rom[ 36]=16'h468D; rom[ 37]=16'h46BE; rom[ 38]=16'h46F0; rom[ 39]=16'h4721;
        rom[ 40]=16'h4752; rom[ 41]=16'h4784; rom[ 42]=16'h47B5; rom[ 43]=16'h47E7;
        rom[ 44]=16'h4819; rom[ 45]=16'h484B; rom[ 46]=16'h487D; rom[ 47]=16'h48AF;
        rom[ 48]=16'h48E2; rom[ 49]=16'h4914; rom[ 50]=16'h4947; rom[ 51]=16'h497A;
        rom[ 52]=16'h49AD; rom[ 53]=16'h49E0; rom[ 54]=16'h4A13; rom[ 55]=16'h4A47;
        rom[ 56]=16'h4A7A; rom[ 57]=16'h4AAE; rom[ 58]=16'h4AE2; rom[ 59]=16'h4B16;
        rom[ 60]=16'h4B4A; rom[ 61]=16'h4B7E; rom[ 62]=16'h4BB3; rom[ 63]=16'h4BE7;
        rom[ 64]=16'h4C1C; rom[ 65]=16'h4C51; rom[ 66]=16'h4C86; rom[ 67]=16'h4CBB;
        rom[ 68]=16'h4CF0; rom[ 69]=16'h4D26; rom[ 70]=16'h4D5B; rom[ 71]=16'h4D91;
        rom[ 72]=16'h4DC7; rom[ 73]=16'h4DFD; rom[ 74]=16'h4E33; rom[ 75]=16'h4E69;
        rom[ 76]=16'h4E9F; rom[ 77]=16'h4ED6; rom[ 78]=16'h4F0D; rom[ 79]=16'h4F44;
        rom[ 80]=16'h4F7B; rom[ 81]=16'h4FB2; rom[ 82]=16'h4FE9; rom[ 83]=16'h5021;
        rom[ 84]=16'h5058; rom[ 85]=16'h5090; rom[ 86]=16'h50C8; rom[ 87]=16'h5100;
        rom[ 88]=16'h5138; rom[ 89]=16'h5171; rom[ 90]=16'h51A9; rom[ 91]=16'h51E2;
        rom[ 92]=16'h521B; rom[ 93]=16'h5254; rom[ 94]=16'h528D; rom[ 95]=16'h52C6;
        rom[ 96]=16'h52FF; rom[ 97]=16'h5339; rom[ 98]=16'h5373; rom[ 99]=16'h53AD;
        rom[100]=16'h53E7; rom[101]=16'h5421; rom[102]=16'h545B; rom[103]=16'h5496;
        rom[104]=16'h54D1; rom[105]=16'h550C; rom[106]=16'h5547; rom[107]=16'h5582;
        rom[108]=16'h55BD; rom[109]=16'h55F9; rom[110]=16'h5634; rom[111]=16'h5670;
        rom[112]=16'h56AC; rom[113]=16'h56E8; rom[114]=16'h5725; rom[115]=16'h5761;
        rom[116]=16'h579E; rom[117]=16'h57DB; rom[118]=16'h5818; rom[119]=16'h5855;
        rom[120]=16'h5892; rom[121]=16'h58CF; rom[122]=16'h590D; rom[123]=16'h594B;
        rom[124]=16'h5989; rom[125]=16'h59C7; rom[126]=16'h5A05; rom[127]=16'h5A44;
        rom[128]=16'h5A82; rom[129]=16'h5AC1; rom[130]=16'h5B00; rom[131]=16'h5B3F;
        rom[132]=16'h5B7F; rom[133]=16'h5BBE; rom[134]=16'h5BFE; rom[135]=16'h5C3E;
        rom[136]=16'h5C7E; rom[137]=16'h5CBE; rom[138]=16'h5CFE; rom[139]=16'h5D3F;
        rom[140]=16'h5D80; rom[141]=16'h5DC1; rom[142]=16'h5E02; rom[143]=16'h5E43;
        rom[144]=16'h5E84; rom[145]=16'h5EC6; rom[146]=16'h5F08; rom[147]=16'h5F4A;
        rom[148]=16'h5F8C; rom[149]=16'h5FCE; rom[150]=16'h6011; rom[151]=16'h6053;
        rom[152]=16'h6096; rom[153]=16'h60D9; rom[154]=16'h611C; rom[155]=16'h6160;
        rom[156]=16'h61A3; rom[157]=16'h61E7; rom[158]=16'h622B; rom[159]=16'h626F;
        rom[160]=16'h62B4; rom[161]=16'h62F8; rom[162]=16'h633D; rom[163]=16'h6382;
        rom[164]=16'h63C7; rom[165]=16'h640C; rom[166]=16'h6451; rom[167]=16'h6497;
        rom[168]=16'h64DD; rom[169]=16'h6523; rom[170]=16'h6569; rom[171]=16'h65AF;
        rom[172]=16'h65F6; rom[173]=16'h663D; rom[174]=16'h6684; rom[175]=16'h66CB;
        rom[176]=16'h6712; rom[177]=16'h675A; rom[178]=16'h67A2; rom[179]=16'h67E9;
        rom[180]=16'h6832; rom[181]=16'h687A; rom[182]=16'h68C2; rom[183]=16'h690B;
        rom[184]=16'h6954; rom[185]=16'h699D; rom[186]=16'h69E6; rom[187]=16'h6A30;
        rom[188]=16'h6A7A; rom[189]=16'h6AC4; rom[190]=16'h6B0E; rom[191]=16'h6B58;
        rom[192]=16'h6BA2; rom[193]=16'h6BED; rom[194]=16'h6C38; rom[195]=16'h6C83;
        rom[196]=16'h6CCF; rom[197]=16'h6D1A; rom[198]=16'h6D66; rom[199]=16'h6DB2;
        rom[200]=16'h6DFE; rom[201]=16'h6E4A; rom[202]=16'h6E97; rom[203]=16'h6EE4;
        rom[204]=16'h6F30; rom[205]=16'h6F7E; rom[206]=16'h6FCB; rom[207]=16'h7019;
        rom[208]=16'h7066; rom[209]=16'h70B4; rom[210]=16'h7103; rom[211]=16'h7151;
        rom[212]=16'h71A0; rom[213]=16'h71EF; rom[214]=16'h723E; rom[215]=16'h728D;
        rom[216]=16'h72DD; rom[217]=16'h732C; rom[218]=16'h737C; rom[219]=16'h73CC;
        rom[220]=16'h741D; rom[221]=16'h746D; rom[222]=16'h74BE; rom[223]=16'h750F;
        rom[224]=16'h7560; rom[225]=16'h75B2; rom[226]=16'h7604; rom[227]=16'h7655;
        rom[228]=16'h76A8; rom[229]=16'h76FA; rom[230]=16'h774D; rom[231]=16'h779F;
        rom[232]=16'h77F2; rom[233]=16'h7846; rom[234]=16'h7899; rom[235]=16'h78ED;
        rom[236]=16'h7941; rom[237]=16'h7995; rom[238]=16'h79E9; rom[239]=16'h7A3E;
        rom[240]=16'h7A93; rom[241]=16'h7AE8; rom[242]=16'h7B3D; rom[243]=16'h7B93;
        rom[244]=16'h7BE8; rom[245]=16'h7C3E; rom[246]=16'h7C95; rom[247]=16'h7CEB;
        rom[248]=16'h7D42; rom[249]=16'h7D99; rom[250]=16'h7DF0; rom[251]=16'h7E47;
        rom[252]=16'h7E9F; rom[253]=16'h7EF7; rom[254]=16'h7F4F; rom[255]=16'h7FA7;
    end

    always_ff @(posedge clk) begin
        dout <= rom[addr];
    end
endmodule
