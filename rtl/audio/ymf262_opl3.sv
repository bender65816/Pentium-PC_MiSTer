// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Cycle-accurate Yamaha YMF262 (OPL3) FM synthesizer.
// 18 2-operator / 6 4-operator channels + rhythm percussion, all 8 OPL3
// waveforms, M10K log-sine & exp tables, 4-channel pan, exact 49.716 kHz
// internal tick rate and 80 us / 320 us AdLib timers.

module ymf262_opl3 #(
    parameter bit USE_MLAB = 1'b0
) (
    input  logic               clk_aud,
    input  logic               rst_aud,
    input  logic               en_awe,

    // ISA register interface (clk_aud domain)
    // port_off: 0=Bank0 Addr/Status, 1=Bank0 Data, 2=Bank1 Addr, 3=Bank1 Data
    input  logic               reg_rd,
    input  logic               reg_wr,
    input  logic [1:0]         port_off,
    input  logic [7:0]         reg_wdata,
    output logic [7:0]         reg_rdata,

    // Signed 16-bit stereo FM output (routed to EMU8000 Ch 30/31 or direct mix)
    output logic signed [15:0] fm_l,
    output logic signed [15:0] fm_r
);

    // Log-sine (0..255) + Exp (256..511) M10K ROM
    (* romstyle = "M10K" *) logic [11:0] lut_rom [0:511];
    logic [8:0]  lut_addr;
    logic [11:0] lut_q;

    initial begin
        lut_rom[  0]=12'd2137; lut_rom[  1]=12'd1731; lut_rom[  2]=12'd1543; lut_rom[  3]=12'd1419;
        lut_rom[  4]=12'd1326; lut_rom[  5]=12'd1252; lut_rom[  6]=12'd1190; lut_rom[  7]=12'd1137;
        lut_rom[  8]=12'd1091; lut_rom[  9]=12'd1050; lut_rom[ 10]=12'd1013; lut_rom[ 11]=12'd 979;
        lut_rom[ 12]=12'd 949; lut_rom[ 13]=12'd 920; lut_rom[ 14]=12'd 894; lut_rom[ 15]=12'd 869;
        lut_rom[ 16]=12'd 846; lut_rom[ 17]=12'd 825; lut_rom[ 18]=12'd 804; lut_rom[ 19]=12'd 785;
        lut_rom[ 20]=12'd 767; lut_rom[ 21]=12'd 749; lut_rom[ 22]=12'd 732; lut_rom[ 23]=12'd 717;
        lut_rom[ 24]=12'd 701; lut_rom[ 25]=12'd 687; lut_rom[ 26]=12'd 672; lut_rom[ 27]=12'd 659;
        lut_rom[ 28]=12'd 646; lut_rom[ 29]=12'd 633; lut_rom[ 30]=12'd 621; lut_rom[ 31]=12'd 609;
        lut_rom[ 32]=12'd 598; lut_rom[ 33]=12'd 587; lut_rom[ 34]=12'd 576; lut_rom[ 35]=12'd 566;
        lut_rom[ 36]=12'd 556; lut_rom[ 37]=12'd 546; lut_rom[ 38]=12'd 536; lut_rom[ 39]=12'd 527;
        lut_rom[ 40]=12'd 518; lut_rom[ 41]=12'd 509; lut_rom[ 42]=12'd 501; lut_rom[ 43]=12'd 492;
        lut_rom[ 44]=12'd 484; lut_rom[ 45]=12'd 476; lut_rom[ 46]=12'd 468; lut_rom[ 47]=12'd 461;
        lut_rom[ 48]=12'd 453; lut_rom[ 49]=12'd 446; lut_rom[ 50]=12'd 439; lut_rom[ 51]=12'd 432;
        lut_rom[ 52]=12'd 425; lut_rom[ 53]=12'd 418; lut_rom[ 54]=12'd 411; lut_rom[ 55]=12'd 405;
        lut_rom[ 56]=12'd 399; lut_rom[ 57]=12'd 392; lut_rom[ 58]=12'd 386; lut_rom[ 59]=12'd 380;
        lut_rom[ 60]=12'd 375; lut_rom[ 61]=12'd 369; lut_rom[ 62]=12'd 363; lut_rom[ 63]=12'd 358;
        lut_rom[ 64]=12'd 352; lut_rom[ 65]=12'd 347; lut_rom[ 66]=12'd 341; lut_rom[ 67]=12'd 336;
        lut_rom[ 68]=12'd 331; lut_rom[ 69]=12'd 326; lut_rom[ 70]=12'd 321; lut_rom[ 71]=12'd 316;
        lut_rom[ 72]=12'd 311; lut_rom[ 73]=12'd 307; lut_rom[ 74]=12'd 302; lut_rom[ 75]=12'd 297;
        lut_rom[ 76]=12'd 293; lut_rom[ 77]=12'd 289; lut_rom[ 78]=12'd 284; lut_rom[ 79]=12'd 280;
        lut_rom[ 80]=12'd 276; lut_rom[ 81]=12'd 271; lut_rom[ 82]=12'd 267; lut_rom[ 83]=12'd 263;
        lut_rom[ 84]=12'd 259; lut_rom[ 85]=12'd 255; lut_rom[ 86]=12'd 251; lut_rom[ 87]=12'd 248;
        lut_rom[ 88]=12'd 244; lut_rom[ 89]=12'd 240; lut_rom[ 90]=12'd 236; lut_rom[ 91]=12'd 233;
        lut_rom[ 92]=12'd 229; lut_rom[ 93]=12'd 226; lut_rom[ 94]=12'd 222; lut_rom[ 95]=12'd 219;
        lut_rom[ 96]=12'd 215; lut_rom[ 97]=12'd 212; lut_rom[ 98]=12'd 209; lut_rom[ 99]=12'd 205;
        lut_rom[100]=12'd 202; lut_rom[101]=12'd 199; lut_rom[102]=12'd 196; lut_rom[103]=12'd 193;
        lut_rom[104]=12'd 190; lut_rom[105]=12'd 187; lut_rom[106]=12'd 184; lut_rom[107]=12'd 181;
        lut_rom[108]=12'd 178; lut_rom[109]=12'd 175; lut_rom[110]=12'd 172; lut_rom[111]=12'd 169;
        lut_rom[112]=12'd 167; lut_rom[113]=12'd 164; lut_rom[114]=12'd 161; lut_rom[115]=12'd 159;
        lut_rom[116]=12'd 156; lut_rom[117]=12'd 153; lut_rom[118]=12'd 151; lut_rom[119]=12'd 148;
        lut_rom[120]=12'd 146; lut_rom[121]=12'd 143; lut_rom[122]=12'd 141; lut_rom[123]=12'd 138;
        lut_rom[124]=12'd 136; lut_rom[125]=12'd 134; lut_rom[126]=12'd 131; lut_rom[127]=12'd 129;
        lut_rom[128]=12'd 127; lut_rom[129]=12'd 125; lut_rom[130]=12'd 122; lut_rom[131]=12'd 120;
        lut_rom[132]=12'd 118; lut_rom[133]=12'd 116; lut_rom[134]=12'd 114; lut_rom[135]=12'd 112;
        lut_rom[136]=12'd 110; lut_rom[137]=12'd 108; lut_rom[138]=12'd 106; lut_rom[139]=12'd 104;
        lut_rom[140]=12'd 102; lut_rom[141]=12'd 100; lut_rom[142]=12'd  98; lut_rom[143]=12'd  96;
        lut_rom[144]=12'd  94; lut_rom[145]=12'd  92; lut_rom[146]=12'd  91; lut_rom[147]=12'd  89;
        lut_rom[148]=12'd  87; lut_rom[149]=12'd  85; lut_rom[150]=12'd  83; lut_rom[151]=12'd  82;
        lut_rom[152]=12'd  80; lut_rom[153]=12'd  78; lut_rom[154]=12'd  77; lut_rom[155]=12'd  75;
        lut_rom[156]=12'd  74; lut_rom[157]=12'd  72; lut_rom[158]=12'd  70; lut_rom[159]=12'd  69;
        lut_rom[160]=12'd  67; lut_rom[161]=12'd  66; lut_rom[162]=12'd  64; lut_rom[163]=12'd  63;
        lut_rom[164]=12'd  62; lut_rom[165]=12'd  60; lut_rom[166]=12'd  59; lut_rom[167]=12'd  57;
        lut_rom[168]=12'd  56; lut_rom[169]=12'd  55; lut_rom[170]=12'd  53; lut_rom[171]=12'd  52;
        lut_rom[172]=12'd  51; lut_rom[173]=12'd  49; lut_rom[174]=12'd  48; lut_rom[175]=12'd  47;
        lut_rom[176]=12'd  46; lut_rom[177]=12'd  45; lut_rom[178]=12'd  43; lut_rom[179]=12'd  42;
        lut_rom[180]=12'd  41; lut_rom[181]=12'd  40; lut_rom[182]=12'd  39; lut_rom[183]=12'd  38;
        lut_rom[184]=12'd  37; lut_rom[185]=12'd  36; lut_rom[186]=12'd  35; lut_rom[187]=12'd  34;
        lut_rom[188]=12'd  33; lut_rom[189]=12'd  32; lut_rom[190]=12'd  31; lut_rom[191]=12'd  30;
        lut_rom[192]=12'd  29; lut_rom[193]=12'd  28; lut_rom[194]=12'd  27; lut_rom[195]=12'd  26;
        lut_rom[196]=12'd  25; lut_rom[197]=12'd  24; lut_rom[198]=12'd  23; lut_rom[199]=12'd  23;
        lut_rom[200]=12'd  22; lut_rom[201]=12'd  21; lut_rom[202]=12'd  20; lut_rom[203]=12'd  20;
        lut_rom[204]=12'd  19; lut_rom[205]=12'd  18; lut_rom[206]=12'd  17; lut_rom[207]=12'd  17;
        lut_rom[208]=12'd  16; lut_rom[209]=12'd  15; lut_rom[210]=12'd  15; lut_rom[211]=12'd  14;
        lut_rom[212]=12'd  13; lut_rom[213]=12'd  13; lut_rom[214]=12'd  12; lut_rom[215]=12'd  12;
        lut_rom[216]=12'd  11; lut_rom[217]=12'd  10; lut_rom[218]=12'd  10; lut_rom[219]=12'd   9;
        lut_rom[220]=12'd   9; lut_rom[221]=12'd   8; lut_rom[222]=12'd   8; lut_rom[223]=12'd   7;
        lut_rom[224]=12'd   7; lut_rom[225]=12'd   7; lut_rom[226]=12'd   6; lut_rom[227]=12'd   6;
        lut_rom[228]=12'd   5; lut_rom[229]=12'd   5; lut_rom[230]=12'd   5; lut_rom[231]=12'd   4;
        lut_rom[232]=12'd   4; lut_rom[233]=12'd   4; lut_rom[234]=12'd   3; lut_rom[235]=12'd   3;
        lut_rom[236]=12'd   3; lut_rom[237]=12'd   2; lut_rom[238]=12'd   2; lut_rom[239]=12'd   2;
        lut_rom[240]=12'd   2; lut_rom[241]=12'd   1; lut_rom[242]=12'd   1; lut_rom[243]=12'd   1;
        lut_rom[244]=12'd   1; lut_rom[245]=12'd   1; lut_rom[246]=12'd   1; lut_rom[247]=12'd   1;
        lut_rom[248]=12'd   0; lut_rom[249]=12'd   0; lut_rom[250]=12'd   0; lut_rom[251]=12'd   0;
        lut_rom[252]=12'd   0; lut_rom[253]=12'd   0; lut_rom[254]=12'd   0; lut_rom[255]=12'd   0;
        lut_rom[256]=12'd1018; lut_rom[257]=12'd1013; lut_rom[258]=12'd1007; lut_rom[259]=12'd1002;
        lut_rom[260]=12'd 996; lut_rom[261]=12'd 991; lut_rom[262]=12'd 986; lut_rom[263]=12'd 980;
        lut_rom[264]=12'd 975; lut_rom[265]=12'd 969; lut_rom[266]=12'd 964; lut_rom[267]=12'd 959;
        lut_rom[268]=12'd 953; lut_rom[269]=12'd 948; lut_rom[270]=12'd 942; lut_rom[271]=12'd 937;
        lut_rom[272]=12'd 932; lut_rom[273]=12'd 927; lut_rom[274]=12'd 921; lut_rom[275]=12'd 916;
        lut_rom[276]=12'd 911; lut_rom[277]=12'd 906; lut_rom[278]=12'd 900; lut_rom[279]=12'd 895;
        lut_rom[280]=12'd 890; lut_rom[281]=12'd 885; lut_rom[282]=12'd 880; lut_rom[283]=12'd 874;
        lut_rom[284]=12'd 869; lut_rom[285]=12'd 864; lut_rom[286]=12'd 859; lut_rom[287]=12'd 854;
        lut_rom[288]=12'd 849; lut_rom[289]=12'd 844; lut_rom[290]=12'd 839; lut_rom[291]=12'd 834;
        lut_rom[292]=12'd 829; lut_rom[293]=12'd 824; lut_rom[294]=12'd 819; lut_rom[295]=12'd 814;
        lut_rom[296]=12'd 809; lut_rom[297]=12'd 804; lut_rom[298]=12'd 799; lut_rom[299]=12'd 794;
        lut_rom[300]=12'd 789; lut_rom[301]=12'd 784; lut_rom[302]=12'd 779; lut_rom[303]=12'd 774;
        lut_rom[304]=12'd 770; lut_rom[305]=12'd 765; lut_rom[306]=12'd 760; lut_rom[307]=12'd 755;
        lut_rom[308]=12'd 750; lut_rom[309]=12'd 745; lut_rom[310]=12'd 741; lut_rom[311]=12'd 736;
        lut_rom[312]=12'd 731; lut_rom[313]=12'd 726; lut_rom[314]=12'd 722; lut_rom[315]=12'd 717;
        lut_rom[316]=12'd 712; lut_rom[317]=12'd 708; lut_rom[318]=12'd 703; lut_rom[319]=12'd 698;
        lut_rom[320]=12'd 693; lut_rom[321]=12'd 689; lut_rom[322]=12'd 684; lut_rom[323]=12'd 680;
        lut_rom[324]=12'd 675; lut_rom[325]=12'd 670; lut_rom[326]=12'd 666; lut_rom[327]=12'd 661;
        lut_rom[328]=12'd 657; lut_rom[329]=12'd 652; lut_rom[330]=12'd 648; lut_rom[331]=12'd 643;
        lut_rom[332]=12'd 639; lut_rom[333]=12'd 634; lut_rom[334]=12'd 630; lut_rom[335]=12'd 625;
        lut_rom[336]=12'd 621; lut_rom[337]=12'd 616; lut_rom[338]=12'd 612; lut_rom[339]=12'd 607;
        lut_rom[340]=12'd 603; lut_rom[341]=12'd 599; lut_rom[342]=12'd 594; lut_rom[343]=12'd 590;
        lut_rom[344]=12'd 585; lut_rom[345]=12'd 581; lut_rom[346]=12'd 577; lut_rom[347]=12'd 572;
        lut_rom[348]=12'd 568; lut_rom[349]=12'd 564; lut_rom[350]=12'd 560; lut_rom[351]=12'd 555;
        lut_rom[352]=12'd 551; lut_rom[353]=12'd 547; lut_rom[354]=12'd 542; lut_rom[355]=12'd 538;
        lut_rom[356]=12'd 534; lut_rom[357]=12'd 530; lut_rom[358]=12'd 526; lut_rom[359]=12'd 521;
        lut_rom[360]=12'd 517; lut_rom[361]=12'd 513; lut_rom[362]=12'd 509; lut_rom[363]=12'd 505;
        lut_rom[364]=12'd 501; lut_rom[365]=12'd 496; lut_rom[366]=12'd 492; lut_rom[367]=12'd 488;
        lut_rom[368]=12'd 484; lut_rom[369]=12'd 480; lut_rom[370]=12'd 476; lut_rom[371]=12'd 472;
        lut_rom[372]=12'd 468; lut_rom[373]=12'd 464; lut_rom[374]=12'd 460; lut_rom[375]=12'd 456;
        lut_rom[376]=12'd 452; lut_rom[377]=12'd 448; lut_rom[378]=12'd 444; lut_rom[379]=12'd 440;
        lut_rom[380]=12'd 436; lut_rom[381]=12'd 432; lut_rom[382]=12'd 428; lut_rom[383]=12'd 424;
        lut_rom[384]=12'd 420; lut_rom[385]=12'd 416; lut_rom[386]=12'd 412; lut_rom[387]=12'd 409;
        lut_rom[388]=12'd 405; lut_rom[389]=12'd 401; lut_rom[390]=12'd 397; lut_rom[391]=12'd 393;
        lut_rom[392]=12'd 389; lut_rom[393]=12'd 385; lut_rom[394]=12'd 382; lut_rom[395]=12'd 378;
        lut_rom[396]=12'd 374; lut_rom[397]=12'd 370; lut_rom[398]=12'd 367; lut_rom[399]=12'd 363;
        lut_rom[400]=12'd 359; lut_rom[401]=12'd 355; lut_rom[402]=12'd 352; lut_rom[403]=12'd 348;
        lut_rom[404]=12'd 344; lut_rom[405]=12'd 340; lut_rom[406]=12'd 337; lut_rom[407]=12'd 333;
        lut_rom[408]=12'd 329; lut_rom[409]=12'd 326; lut_rom[410]=12'd 322; lut_rom[411]=12'd 318;
        lut_rom[412]=12'd 315; lut_rom[413]=12'd 311; lut_rom[414]=12'd 308; lut_rom[415]=12'd 304;
        lut_rom[416]=12'd 300; lut_rom[417]=12'd 297; lut_rom[418]=12'd 293; lut_rom[419]=12'd 290;
        lut_rom[420]=12'd 286; lut_rom[421]=12'd 283; lut_rom[422]=12'd 279; lut_rom[423]=12'd 276;
        lut_rom[424]=12'd 272; lut_rom[425]=12'd 268; lut_rom[426]=12'd 265; lut_rom[427]=12'd 262;
        lut_rom[428]=12'd 258; lut_rom[429]=12'd 255; lut_rom[430]=12'd 251; lut_rom[431]=12'd 248;
        lut_rom[432]=12'd 244; lut_rom[433]=12'd 241; lut_rom[434]=12'd 237; lut_rom[435]=12'd 234;
        lut_rom[436]=12'd 231; lut_rom[437]=12'd 227; lut_rom[438]=12'd 224; lut_rom[439]=12'd 220;
        lut_rom[440]=12'd 217; lut_rom[441]=12'd 214; lut_rom[442]=12'd 210; lut_rom[443]=12'd 207;
        lut_rom[444]=12'd 204; lut_rom[445]=12'd 200; lut_rom[446]=12'd 197; lut_rom[447]=12'd 194;
        lut_rom[448]=12'd 190; lut_rom[449]=12'd 187; lut_rom[450]=12'd 184; lut_rom[451]=12'd 181;
        lut_rom[452]=12'd 177; lut_rom[453]=12'd 174; lut_rom[454]=12'd 171; lut_rom[455]=12'd 168;
        lut_rom[456]=12'd 164; lut_rom[457]=12'd 161; lut_rom[458]=12'd 158; lut_rom[459]=12'd 155;
        lut_rom[460]=12'd 152; lut_rom[461]=12'd 148; lut_rom[462]=12'd 145; lut_rom[463]=12'd 142;
        lut_rom[464]=12'd 139; lut_rom[465]=12'd 136; lut_rom[466]=12'd 133; lut_rom[467]=12'd 130;
        lut_rom[468]=12'd 126; lut_rom[469]=12'd 123; lut_rom[470]=12'd 120; lut_rom[471]=12'd 117;
        lut_rom[472]=12'd 114; lut_rom[473]=12'd 111; lut_rom[474]=12'd 108; lut_rom[475]=12'd 105;
        lut_rom[476]=12'd 102; lut_rom[477]=12'd  99; lut_rom[478]=12'd  96; lut_rom[479]=12'd  93;
        lut_rom[480]=12'd  90; lut_rom[481]=12'd  87; lut_rom[482]=12'd  84; lut_rom[483]=12'd  81;
        lut_rom[484]=12'd  78; lut_rom[485]=12'd  75; lut_rom[486]=12'd  72; lut_rom[487]=12'd  69;
        lut_rom[488]=12'd  66; lut_rom[489]=12'd  63; lut_rom[490]=12'd  60; lut_rom[491]=12'd  57;
        lut_rom[492]=12'd  54; lut_rom[493]=12'd  51; lut_rom[494]=12'd  48; lut_rom[495]=12'd  45;
        lut_rom[496]=12'd  42; lut_rom[497]=12'd  40; lut_rom[498]=12'd  37; lut_rom[499]=12'd  34;
        lut_rom[500]=12'd  31; lut_rom[501]=12'd  28; lut_rom[502]=12'd  25; lut_rom[503]=12'd  22;
        lut_rom[504]=12'd  20; lut_rom[505]=12'd  17; lut_rom[506]=12'd  14; lut_rom[507]=12'd  11;
        lut_rom[508]=12'd   8; lut_rom[509]=12'd   6; lut_rom[510]=12'd   3; lut_rom[511]=12'd   0;
    end

    always_ff @(posedge clk_aud) begin
        lut_q <= lut_rom[lut_addr];
    end

    // Operator state M10K: 36 ops x 4 words = 144 x 32b (1 M10K)
    // Word 0: {reg_80[7:0], reg_60[7:0], reg_40[7:0], reg_20[7:0]}
    // Word 1: {10'd0, key_prev, ws[2:0], eg_st[1:0], eg_att[8:0], 7'd0}
    // Word 2: {12'd0, phase[19:0]}
    // Word 3: {prev2[15:0], prev1[15:0]}
    // Unified Operator (0..143) + Channel (192..209: {8'd0, reg_c0, reg_b0, reg_a0}) M10K (256x32)
    (* ramstyle = "M10K" *) logic [31:0] op_ram [0:255];
    logic [7:0]  op_raddr, op_waddr;
    logic        op_we;
    logic [31:0] op_wdata, op_rdata_q;
    logic        ch_pre_byp_q;

    always_ff @(posedge clk_aud) begin
        op_rdata_q <= op_ram[op_raddr];
        if (op_we) op_ram[op_waddr] <= op_wdata;
    end

    // Global OPL3 registers & timers
    logic [7:0]  idx_bank0_q, idx_bank1_q;
    logic        sel_bank1_q;
    logic        wse_q;          // Bank 0 reg 0x01 bit 5
    logic        opl3_new_q;     // Bank 1 reg 0x05 bit 0
    logic [5:0]  conn4_q;        // Bank 1 reg 0x04 bits [5:0]
    logic [7:0]  reg_bd_q;       // Bank 0 reg 0xBD (AM/VIB depth, rhythm, perc keys)
    logic        nts_q;          // Bank 0 reg 0x08 bit 6

    // AdLib Timers 1 (80 us) & 2 (320 us)
    logic [7:0]  t1_reload_q, t2_reload_q;
    logic [7:0]  t1_cnt_q, t2_cnt_q;
    logic        t1_en_q, t2_en_q;
    logic        t1_mask_q, t2_mask_q;
    logic        t1_flag_q, t2_flag_q;
    logic [11:0] t1_presc_q;     // 80 us = 3613 clk_aud cycles
    logic [1:0]  t2_presc_q;     // 320 us = 4 x 80 us

    // Exact 49,715.90 Hz sample tick generator (45.1584 MHz * 777 / 705776)
    logic [19:0] tick_acc_q;
    logic        tick_49k7;
    logic        tick_pend_q;
    logic [13:0] eg_cnt_q;
    logic [7:0]  trem_pos_q;     // 0..209 stepped every 64 frames -> 3.70 Hz symmetric triangle
    logic [4:0]  trem_val_q;     // 0..26 attenuation steps
    logic [22:0] lfsr_q;         // 23-bit YMF262 rhythm noise LFSR (clocked per operator slot)
    logic [9:0]  rm_hh_ph_q;     // Op 13 (Hi-Hat) 10-bit phase
    logic [9:0]  rm_tc_ph_q;     // Op 17 (Top Cymbal) 10-bit phase

    // 16-entry host register write M10K FIFO (prevents drops during active 36-op pass)
    logic        hw_push_c, hw_pop_c;
    logic [16:0] hw_push_val_c;
    logic [4:0]  hw_cnt_q;
    logic        hw_empty_unused, hw_full_unused;
    logic        hw_bank_cur;
    logic [7:0]  hw_reg_cur;
    logic [7:0]  hw_data_cur;

    sio_fifo_m10k #(
        .WIDTH    (17),
        .USE_MLAB (USE_MLAB)
    ) u_hw_fifo (
        .clk         (clk_aud),
        .rst         (rst_aud),
        .clr         (1'b0),
        .single_mode (1'b0),
        .push        (hw_push_c),
        .wdata       (hw_push_val_c),
        .pop         (hw_pop_c),
        .rdata       ({hw_bank_cur, hw_reg_cur, hw_data_cur}),
        .cnt         (hw_cnt_q),
        .empty       (hw_empty_unused),
        .full        (hw_full_unused)
    );

    // Reset sweep counter for M10K initialization
    logic        rst_sweep_q;
    logic [7:0]  rst_idx_q;

    // Map ISA operator register offset (0x00..0x15) to operator index (0..35)
    function automatic logic [5:0] off_to_op(input logic bank, input logic [4:0] off);
        logic [4:0] o;
        case (off)
            5'h00: o = 5'd0;  5'h01: o = 5'd1;  5'h02: o = 5'd2;
            5'h03: o = 5'd3;  5'h04: o = 5'd4;  5'h05: o = 5'd5;
            5'h08: o = 5'd6;  5'h09: o = 5'd7;  5'h0A: o = 5'd8;
            5'h0B: o = 5'd9;  5'h0C: o = 5'd10; 5'h0D: o = 5'd11;
            5'h10: o = 5'd12; 5'h11: o = 5'd13; 5'h12: o = 5'd14;
            5'h13: o = 5'd15; 5'h14: o = 5'd16; 5'h15: o = 5'd17;
            default: o = 5'd31;
        endcase
        if (o == 5'd31) off_to_op = 6'd63;
        else            off_to_op = bank ? ({1'b0, o} + 6'd18) : {1'b0, o};
    endfunction

    // Channel (0..17) -> modulator/carrier operator indices
    function automatic logic [5:0] ch_op_idx(input logic [4:0] ch, input logic is_car);
        logic [3:0] lc;
        logic [4:0] base;
        lc = (ch >= 5'd9) ? (ch[3:0] - 4'd9) : ch[3:0];
        case (lc)
            4'd0: base = 5'd0;  4'd1: base = 5'd1;  4'd2: base = 5'd2;
            4'd3: base = 5'd6;  4'd4: base = 5'd7;  4'd5: base = 5'd8;
            4'd6: base = 5'd12; 4'd7: base = 5'd13; 4'd8: base = 5'd14;
            default: base = 5'd0;
        endcase
        ch_op_idx = ((ch >= 5'd9) ? 6'd18 : 6'd0) + {1'b0, base} + (is_car ? 6'd3 : 6'd0);
    endfunction

    // 4-op paired channel schedule: modulators always precede carriers
    function automatic logic [4:0] sched_ch(input logic [5:0] slot);
        logic [2:0] grp;
        logic       is_b;
        if (slot < 6'd24) begin
            grp  = slot[4:2];
            is_b = slot[1];
            case (grp)
                3'd0: sched_ch = is_b ? 5'd3  : 5'd0;
                3'd1: sched_ch = is_b ? 5'd4  : 5'd1;
                3'd2: sched_ch = is_b ? 5'd5  : 5'd2;
                3'd3: sched_ch = is_b ? 5'd12 : 5'd9;
                3'd4: sched_ch = is_b ? 5'd13 : 5'd10;
                3'd5: sched_ch = is_b ? 5'd14 : 5'd11;
                default: sched_ch = 5'd0;
            endcase
        end else begin
            case (slot[3:1])
                3'd4: sched_ch = 5'd6;
                3'd5: sched_ch = 5'd7;
                3'd6: sched_ch = 5'd8;
                3'd7: sched_ch = 5'd15;
                3'd0: sched_ch = 5'd16;
                3'd1: sched_ch = 5'd17;
                default: sched_ch = 5'd6;
            endcase
        end
    endfunction

    function automatic logic [6:0] ksl_base(input logic [3:0] fhi);
        case (fhi)
            4'd0:  ksl_base = 7'd0;   4'd1:  ksl_base = 7'd24;
            4'd2:  ksl_base = 7'd32;  4'd3:  ksl_base = 7'd37;
            4'd4:  ksl_base = 7'd40;  4'd5:  ksl_base = 7'd43;
            4'd6:  ksl_base = 7'd45;  4'd7:  ksl_base = 7'd47;
            4'd8:  ksl_base = 7'd48;  4'd9:  ksl_base = 7'd50;
            4'd10: ksl_base = 7'd51;  4'd11: ksl_base = 7'd52;
            4'd12: ksl_base = 7'd53;  4'd13: ksl_base = 7'd54;
            4'd14: ksl_base = 7'd55;  4'd15: ksl_base = 7'd56;
        endcase
    endfunction

    function automatic logic [4:0] mult_x2(input logic [3:0] m);
        case (m)
            4'd0:  mult_x2 = 5'd1;  4'd1:  mult_x2 = 5'd2;
            4'd2:  mult_x2 = 5'd4;  4'd3:  mult_x2 = 5'd6;
            4'd4:  mult_x2 = 5'd8;  4'd5:  mult_x2 = 5'd10;
            4'd6:  mult_x2 = 5'd12; 4'd7:  mult_x2 = 5'd14;
            4'd8:  mult_x2 = 5'd16; 4'd9:  mult_x2 = 5'd18;
            4'd10: mult_x2 = 5'd20; 4'd11: mult_x2 = 5'd20;
            4'd12: mult_x2 = 5'd24; 4'd13: mult_x2 = 5'd24;
            4'd14: mult_x2 = 5'd30; 4'd15: mult_x2 = 5'd30;
        endcase
    endfunction

    (* syn_encoding = "user" *)
    typedef enum logic [3:0] {
        OPL_IDLE    = 4'd0,
        OPL_HW_RD   = 4'd1,
        OPL_HW_WR   = 4'd2,
        OPL_RD0     = 4'd3,
        OPL_RD1     = 4'd4,
        OPL_RD2     = 4'd5,
        OPL_RD3     = 4'd6,
        OPL_EG_PH   = 4'd7,
        OPL_SIN_REQ = 4'd8,
        OPL_LOGSIN  = 4'd9,
        OPL_EXP     = 4'd10,
        OPL_ACC     = 4'd11,
        OPL_WB1     = 4'd12,
        OPL_WB2     = 4'd13,
        OPL_WB3     = 4'd14
    } opl_st_e;

    opl_st_e     st_q;
    logic        hw_return_run_q;

    always_comb begin
        hw_push_c     = 1'b0;
        hw_push_val_c = 17'd0;
        if (!rst_aud && reg_wr && port_off[0]) begin
            automatic logic       b = (port_off == 2'd3) ? (opl3_new_q || (idx_bank1_q == 8'h05)) : sel_bank1_q;
            automatic logic [7:0] r = b ? idx_bank1_q : idx_bank0_q;
            if (!((!b && ((r == 8'h01) || (r == 8'h02) || (r == 8'h03) || (r == 8'h04) || (r == 8'h08) || (r == 8'hBD))) ||
                  ( b && ((r == 8'h04) || (r == 8'h05)))) && (hw_cnt_q < 5'd16)) begin
                hw_push_c     = 1'b1;
                hw_push_val_c = {b, r, reg_wdata};
            end
        end
        hw_pop_c = !rst_aud && !rst_sweep_q && (st_q == OPL_HW_WR);
    end
    logic [5:0]  slot_q;
    logic [4:0]  cur_ch_q;
    logic [5:0]  cur_op_q;
    logic        cur_is_4op_q;
    logic [1:0]  cur_pos4_q;

    logic [31:0] w_op0_q, w_op1_q, w_op2_q, w_op3_q;
    logic [31:0] w_ch_q;
    logic [31:0] ch_a_cache_q;
    logic signed [15:0] prev_op_out_q;
    logic signed [15:0] op_out_q;
    logic [9:0]  ph10_q;
    logic        sign_q;
    logic        zero_wave_q;
    logic [13:0] total_att_q;
    logic [8:0]  new_att_q;
    logic [1:0]  new_eg_st_q;
    logic [19:0] new_phase_q;
    logic        cur_kon_q;

    logic signed [21:0] acc_l_q, acc_r_q;
    logic signed [15:0] fm_l_q, fm_r_q;

    // Host write decode helpers
    logic        hw_is_op, hw_is_ch;
    logic [5:0]  hw_op_idx;
    logic [4:0]  hw_ch_idx;
    always_comb begin
        hw_op_idx = off_to_op(hw_bank_cur, hw_reg_cur[4:0]);
        hw_is_op  = (hw_op_idx != 6'd63) &&
                    (((hw_reg_cur >= 8'h20) && (hw_reg_cur <= 8'h35)) ||
                     ((hw_reg_cur >= 8'h40) && (hw_reg_cur <= 8'h55)) ||
                     ((hw_reg_cur >= 8'h60) && (hw_reg_cur <= 8'h75)) ||
                     ((hw_reg_cur >= 8'h80) && (hw_reg_cur <= 8'h95)) ||
                     ((hw_reg_cur >= 8'hE0) && (hw_reg_cur <= 8'hF5)));
        hw_ch_idx = hw_bank_cur ? ({1'b0, hw_reg_cur[3:0]} + 5'd9) : {1'b0, hw_reg_cur[3:0]};
        hw_is_ch  = (hw_reg_cur[3:0] <= 4'd8) &&
                    (((hw_reg_cur >= 8'hA0) && (hw_reg_cur <= 8'hA8)) ||
                     ((hw_reg_cur >= 8'hB0) && (hw_reg_cur <= 8'hB8)) ||
                     ((hw_reg_cur >= 8'hC0) && (hw_reg_cur <= 8'hC8)));
    end

    assign reg_rdata = (port_off == 2'd0) ?
                       {(t1_flag_q || t2_flag_q), t1_flag_q, t2_flag_q, 5'd0} : 8'hFF;
    assign tick_49k7 = (tick_acc_q >= 20'd705776);

    // DSP-backed phase increment & exp right-shifter (2 x 18x18 -> 1 Cyclone V DSP block)
    wire [9:0]  opl_fnum_w = (cur_is_4op_q && cur_pos4_q[1]) ?
                             {ch_a_cache_q[9:8], ch_a_cache_q[7:0]} :
                             {w_ch_q[9:8], w_ch_q[7:0]};
    wire [2:0]  opl_blk_w  = (cur_is_4op_q && cur_pos4_q[1]) ?
                             ch_a_cache_q[12:10] : w_ch_q[12:10];
    wire [2:0]  vib_raw_w  = (eg_cnt_q[11:10] == 2'b00) ? 3'd0 :
                             ((opl_fnum_w[9:7] >> eg_cnt_q[10]) >> (!reg_bd_q[6]));
    wire [10:0] opl_fnum_vib_w = !w_op0_q[6] ? {1'b0, opl_fnum_w} :
                                 (eg_cnt_q[12] ? ({1'b0, opl_fnum_w} - {8'd0, vib_raw_w})
                                               : ({1'b0, opl_fnum_w} + {8'd0, vib_raw_w}));
    wire [11:0] opl_m2sh_w = {7'd0, mult_x2(w_op0_q[3:0])} << opl_blk_w;
    (* multstyle = "dsp" *) wire [22:0] opl_fmul_w = opl_fnum_vib_w * opl_m2sh_w;

    logic [12:0] exp_inv_pow2;
    always_comb begin
        case (total_att_q[11:8])
            4'd0:    exp_inv_pow2 = 13'd4096;
            4'd1:    exp_inv_pow2 = 13'd2048;
            4'd2:    exp_inv_pow2 = 13'd1024;
            4'd3:    exp_inv_pow2 = 13'd512;
            4'd4:    exp_inv_pow2 = 13'd256;
            4'd5:    exp_inv_pow2 = 13'd128;
            4'd6:    exp_inv_pow2 = 13'd64;
            4'd7:    exp_inv_pow2 = 13'd32;
            4'd8:    exp_inv_pow2 = 13'd16;
            4'd9:    exp_inv_pow2 = 13'd8;
            4'd10:   exp_inv_pow2 = 13'd4;
            4'd11:   exp_inv_pow2 = 13'd2;
            default: exp_inv_pow2 = 13'd1;
        endcase
    end
    (* multstyle = "dsp" *) wire [24:0] opl_expmul_w = {1'b1, lut_q[9:0], 1'b0} * exp_inv_pow2;

    wire [2:0]          opl_fb_w      = cur_is_4op_q ? ch_a_cache_q[19:17] : w_ch_q[19:17];
    wire signed [15:0]  opl_fb_sum_w  = $signed(op_rdata_q[15:0]) + $signed(op_rdata_q[31:16]);
    wire [6:0]          opl_fb_mult_w = (opl_fb_w == 3'd0) ? 7'd0 : (7'd1 << (opl_fb_w - 3'd1));
    (* multstyle = "dsp" *) wire signed [23:0] opl_fb_prod_w = opl_fb_sum_w * $signed({1'b0, opl_fb_mult_w});

    // M10K address & write control mux
    always_comb begin
        logic [2:0]  ws;
        logic [7:0]  qidx;
        logic [13:0] wave_att;
        logic [13:0] att_sum;
        ws       = 3'd0;
        qidx     = 8'd0;
        wave_att = 14'd0;
        att_sum  = 14'd0;
        op_raddr = 8'd0;
        op_waddr = 8'd0;
        op_we    = 1'b0;
        op_wdata = 32'd0;
        lut_addr = 9'd0;

        if (rst_sweep_q) begin
            op_we    = 1'b1;
            op_waddr = rst_idx_q;
            op_wdata = (rst_idx_q[7:6] == 2'b11) ? 32'h0030_0000 :
                       ((rst_idx_q[1:0] == 2'd1) ? 32'h0003_FF80 : 32'd0);
        end else begin
            case (st_q)
                OPL_IDLE: begin
                    op_raddr = {3'b110, sched_ch(6'd0)};
                end
                OPL_HW_RD: begin
                    op_raddr = hw_is_ch ? {3'b110, hw_ch_idx}
                                        : {hw_op_idx, (hw_reg_cur >= 8'hE0) ? 2'd1 : 2'd0};
                end
                OPL_HW_WR: begin
                    op_raddr = {3'b110, cur_ch_q};
                    if (hw_is_op) begin
                        op_we    = 1'b1;
                        op_waddr = {hw_op_idx, (hw_reg_cur >= 8'hE0) ? 2'd1 : 2'd0};
                        if (hw_reg_cur >= 8'hE0)
                            op_wdata = {op_rdata_q[31:21], hw_data_cur[2:0], op_rdata_q[17:0]};
                        else if (hw_reg_cur >= 8'h80)
                            op_wdata = {hw_data_cur, op_rdata_q[23:0]};
                        else if (hw_reg_cur >= 8'h60)
                            op_wdata = {op_rdata_q[31:24], hw_data_cur, op_rdata_q[15:0]};
                        else if (hw_reg_cur >= 8'h40)
                            op_wdata = {op_rdata_q[31:16], hw_data_cur, op_rdata_q[7:0]};
                        else
                            op_wdata = {op_rdata_q[31:8], hw_data_cur};
                    end else if (hw_is_ch) begin
                        op_we    = 1'b1;
                        op_waddr = {3'b110, hw_ch_idx};
                        if (hw_reg_cur >= 8'hC0)
                            op_wdata = {8'd0, (opl3_new_q ? hw_data_cur : (hw_data_cur | 8'h30)), op_rdata_q[15:0]};
                        else if (hw_reg_cur >= 8'hB0)
                            op_wdata = {op_rdata_q[31:16], hw_data_cur, op_rdata_q[7:0]};
                        else
                            op_wdata = {op_rdata_q[31:8], hw_data_cur};
                    end
                end
                OPL_RD0: op_raddr = {cur_op_q, 2'd0};
                OPL_RD1: op_raddr = {cur_op_q, 2'd1};
                OPL_RD2: op_raddr = {cur_op_q, 2'd2};
                OPL_RD3: op_raddr = {cur_op_q, 2'd3};
                OPL_SIN_REQ: begin
                    ws = opl3_new_q ? w_op1_q[20:18] : (wse_q ? {1'b0, w_op1_q[19:18]} : 3'd0);
                    if ((ws == 3'd4) || (ws == 3'd5)) begin
                        qidx     = ph10_q[7] ? {~ph10_q[6:0], 1'b0} : {ph10_q[6:0], 1'b0};
                        lut_addr = {1'b0, qidx};
                    end else begin
                        qidx     = ph10_q[8] ? ~ph10_q[7:0] : ph10_q[7:0];
                        lut_addr = {1'b0, qidx};
                    end
                end
                OPL_LOGSIN: begin
                    ws = opl3_new_q ? w_op1_q[20:18] : (wse_q ? {1'b0, w_op1_q[19:18]} : 3'd0);
                    if (ws == 3'd6)      wave_att = 14'd0;
                    else if (ws == 3'd7) wave_att = {2'd0, (ph10_q[9] ? ~ph10_q[8:0] : ph10_q[8:0]), 3'd0};
                    else                 wave_att = {2'd0, lut_q};
                    att_sum  = total_att_q + wave_att;
                    lut_addr = {1'b1, att_sum[7:0]};
                end
                OPL_WB1: begin
                    op_we    = 1'b1;
                    op_waddr = {cur_op_q, 2'd1};
                    op_wdata = {10'd0, cur_kon_q, w_op1_q[20:18], new_eg_st_q, new_att_q, 7'd0};
                end
                OPL_WB2: begin
                    op_we    = 1'b1;
                    op_waddr = {cur_op_q, 2'd2};
                    op_wdata = {12'd0, new_phase_q};
                end
                OPL_WB3: begin
                    op_we    = 1'b1;
                    op_waddr = {cur_op_q, 2'd3};
                    op_wdata = {w_op3_q[15:0], op_out_q};
                    op_raddr = {3'b110, sched_ch(slot_q + 6'd1)};
                end
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            rst_sweep_q     <= 1'b1;
            rst_idx_q       <= 8'd0;
            ch_pre_byp_q    <= 1'b0;
            idx_bank0_q     <= 8'h00;
            idx_bank1_q     <= 8'h00;
            sel_bank1_q     <= 1'b0;
            wse_q           <= 1'b0;
            opl3_new_q      <= 1'b0;
            conn4_q         <= 6'd0;
            reg_bd_q        <= 8'h00;
            nts_q           <= 1'b0;
            t1_reload_q     <= 8'h00;
            t2_reload_q     <= 8'h00;
            t1_cnt_q        <= 8'h00;
            t2_cnt_q        <= 8'h00;
            t1_en_q         <= 1'b0;
            t2_en_q         <= 1'b0;
            t1_mask_q       <= 1'b0;
            t2_mask_q       <= 1'b0;
            t1_flag_q       <= 1'b0;
            t2_flag_q       <= 1'b0;
            t1_presc_q      <= 12'd0;
            t2_presc_q      <= 2'd0;
            tick_acc_q      <= 20'd0;
            tick_pend_q     <= 1'b0;
            eg_cnt_q        <= 14'd0;
            trem_pos_q      <= 8'd0;
            trem_val_q      <= 5'd0;
            lfsr_q          <= 23'h000001;
            rm_hh_ph_q      <= 10'd0;
            rm_tc_ph_q      <= 10'd0;
            st_q            <= OPL_IDLE;
            hw_return_run_q <= 1'b0;
            slot_q          <= 6'd0;
            cur_ch_q        <= 5'd0;
            cur_op_q        <= 6'd0;
            cur_is_4op_q    <= 1'b0;
            cur_pos4_q      <= 2'd0;
            prev_op_out_q   <= 16'sd0;
            op_out_q        <= 16'sd0;
            acc_l_q         <= 22'sd0;
            acc_r_q         <= 22'sd0;
            fm_l_q          <= 16'sd0;
            fm_r_q          <= 16'sd0;
        end else begin

            if (rst_sweep_q) begin
                if (rst_idx_q == 8'hFF) rst_sweep_q <= 1'b0;
                else                    rst_idx_q   <= rst_idx_q + 8'd1;
            end

            // 49,715.90 Hz NCO
            if (tick_49k7) begin
                tick_acc_q  <= tick_acc_q - 20'd705776 + 20'd777;
                tick_pend_q <= 1'b1;
            end else begin
                tick_acc_q  <= tick_acc_q + 20'd777;
            end

            // AdLib Timers 1 (80 us) & 2 (320 us)
            if (t1_presc_q == 12'd3612) begin
                t1_presc_q <= 12'd0;
                if (t1_en_q) begin
                    if (t1_cnt_q == 8'hFF) begin
                        t1_cnt_q <= t1_reload_q;
                        if (!t1_mask_q) t1_flag_q <= 1'b1;
                    end else begin
                        t1_cnt_q <= t1_cnt_q + 8'd1;
                    end
                end
                t2_presc_q <= t2_presc_q + 2'd1;
                if ((t2_presc_q == 2'd3) && t2_en_q) begin
                    if (t2_cnt_q == 8'hFF) begin
                        t2_cnt_q <= t2_reload_q;
                        if (!t2_mask_q) t2_flag_q <= 1'b1;
                    end else begin
                        t2_cnt_q <= t2_cnt_q + 8'd1;
                    end
                end
            end else begin
                t1_presc_q <= t1_presc_q + 12'd1;
            end

            // Host ISA register writes
            if (reg_wr) begin
                case (port_off)
                    2'd0: begin
                        idx_bank0_q <= reg_wdata;
                        sel_bank1_q <= 1'b0;
                    end
                    2'd2: begin
                        idx_bank1_q <= reg_wdata;
                        sel_bank1_q <= opl3_new_q || (reg_wdata == 8'h05);
                        if (!opl3_new_q && (reg_wdata != 8'h05)) idx_bank0_q <= reg_wdata;
                    end
                    2'd1, 2'd3: begin
                        logic b;
                        logic [7:0] r;
                        b = (port_off == 2'd3) ? (opl3_new_q || (idx_bank1_q == 8'h05)) : sel_bank1_q;
                        r = b ? idx_bank1_q : idx_bank0_q;
                        if (!b && (r == 8'h01)) begin
                            wse_q <= reg_wdata[5];
                        end else if (!b && (r == 8'h02)) begin
                            t1_reload_q <= reg_wdata;
                        end else if (!b && (r == 8'h03)) begin
                            t2_reload_q <= reg_wdata;
                        end else if (!b && (r == 8'h04)) begin
                            if (reg_wdata[7]) begin
                                t1_flag_q <= 1'b0;
                                t2_flag_q <= 1'b0;
                            end else begin
                                t1_mask_q <= reg_wdata[6];
                                t2_mask_q <= reg_wdata[5];
                                if (reg_wdata[0] && !t1_en_q) begin
                                    t1_cnt_q   <= t1_reload_q;
                                    t1_presc_q <= 12'd0;
                                end
                                if (reg_wdata[1] && !t2_en_q) t2_cnt_q <= t2_reload_q;
                                t1_en_q   <= reg_wdata[0];
                                t2_en_q   <= reg_wdata[1];
                            end
                        end else if (!b && (r == 8'h08)) begin
                            nts_q <= reg_wdata[6];
                        end else if (!b && (r == 8'hBD)) begin
                            reg_bd_q <= reg_wdata;
                        end else if (b && (r == 8'h04)) begin
                            conn4_q <= reg_wdata[5:0];
                        end else if (b && (r == 8'h05)) begin
                            opl3_new_q <= reg_wdata[0];
                        end
                    end
                endcase
            end

            if (!rst_sweep_q) begin
                case (st_q)
                    OPL_IDLE: begin
                        if (hw_cnt_q != 5'd0) begin
                            hw_return_run_q <= 1'b0;
                            st_q            <= OPL_HW_RD;
                        end else if (tick_pend_q && en_awe) begin
                            logic [7:0] next_tpos;
                            logic [7:0] tri_raw;
                            tick_pend_q  <= 1'b0;
                            eg_cnt_q     <= eg_cnt_q + 14'd1;
                            if (eg_cnt_q[5:0] == 6'h3F) begin
                                next_tpos   = (trem_pos_q == 8'd209) ? 8'd0 : (trem_pos_q + 8'd1);
                                tri_raw     = (next_tpos < 8'd105) ? next_tpos : (8'd210 - next_tpos);
                                trem_pos_q <= next_tpos;
                                trem_val_q <= tri_raw[6:2];
                            end
                            slot_q       <= 6'd0;
                            acc_l_q      <= 22'sd0;
                            acc_r_q      <= 22'sd0;
                            cur_ch_q     <= sched_ch(6'd0);
                            cur_op_q     <= ch_op_idx(sched_ch(6'd0), 1'b0);
                            cur_is_4op_q <= opl3_new_q && conn4_q[0];
                            cur_pos4_q   <= 2'd0;
                            st_q         <= OPL_RD0;
                        end
                    end

                    OPL_HW_RD: st_q <= OPL_HW_WR;
                    OPL_HW_WR: begin
                        if (hw_cnt_q > 5'd1) begin
                            st_q <= OPL_HW_RD;
                        end else begin
                            if (hw_return_run_q && hw_is_ch && (hw_ch_idx == cur_ch_q)) begin
                                w_ch_q <= op_wdata;
                                if (cur_pos4_q == 2'd0) ch_a_cache_q <= op_wdata;
                                ch_pre_byp_q <= 1'b1;
                            end
                            st_q <= hw_return_run_q ? OPL_RD0 : OPL_IDLE;
                        end
                    end

                    OPL_RD0: begin
                        ch_pre_byp_q <= 1'b0;
                        if (!ch_pre_byp_q) begin
                            w_ch_q <= op_rdata_q;
                            if (cur_pos4_q == 2'd0) ch_a_cache_q <= op_rdata_q;
                        end
                        st_q <= OPL_RD1;
                    end
                    OPL_RD1: begin
                        w_op0_q <= op_rdata_q;
                        st_q    <= OPL_RD2;
                    end
                    OPL_RD2: begin
                        w_op1_q <= op_rdata_q;
                        st_q    <= OPL_RD3;
                    end
                    OPL_RD3: begin
                        w_op2_q <= op_rdata_q;
                        st_q    <= OPL_EG_PH;
                    end

                    OPL_EG_PH: begin
                        logic [9:0]  fnum;
                        logic [2:0]  blk;
                        logic        egt, ksr, am_en, is_rhy_ch, rm_xor;
                        logic [3:0]  ar, dr, sl, rr;
                        logic [5:0]  tl;
                        logic [1:0]  ksl;
                        logic [3:0]  ksn;
                        logic        kon;
                        logic        kon_prev;
                        logic [1:0]  eg_st;
                        logic [8:0]  eg_att;
                        logic [6:0]  rate;
                        logic [3:0]  r_nib, r_hi;
                        logic        eg_step_en;
                        logic [13:0] shift_mask;
                        logic [19:0] f_inc;
                        logic signed [15:0] mod_sig, fb_sh;
                        logic [19:0] ph_mod;
                        logic [9:0]  ph10, hh_ph, tc_ph;
                        logic [2:0]  ws;
                        logic [8:0]  sl_lvl;
                        logic        cnt0, cnt1;

                        w_op3_q   <= op_rdata_q;
                        lfsr_q    <= {lfsr_q[21:0], lfsr_q[22] ^ lfsr_q[8]};
                        is_rhy_ch  = reg_bd_q[5] && (cur_ch_q >= 5'd6) && (cur_ch_q <= 5'd8);

                        fnum     = (cur_is_4op_q && cur_pos4_q[1]) ?
                                   {ch_a_cache_q[9:8], ch_a_cache_q[7:0]} :
                                   {w_ch_q[9:8], w_ch_q[7:0]};
                        blk      = (cur_is_4op_q && cur_pos4_q[1]) ?
                                   ch_a_cache_q[12:10] : w_ch_q[12:10];
                        kon      = (cur_is_4op_q && cur_pos4_q[1]) ?
                                   ch_a_cache_q[13] : w_ch_q[13];

                        if (is_rhy_ch) begin
                            if (cur_ch_q == 5'd6)      kon = reg_bd_q[4];
                            else if (cur_ch_q == 5'd7) kon = slot_q[0] ? reg_bd_q[3] : reg_bd_q[0];
                            else                       kon = slot_q[0] ? reg_bd_q[1] : reg_bd_q[2];
                        end

                        am_en    = w_op0_q[7];
                        egt      = is_rhy_ch ? 1'b0 : w_op0_q[5];
                        ksr      = w_op0_q[4];
                        ksl      = w_op0_q[15:14];
                        tl       = w_op0_q[13:8];
                        ar       = w_op0_q[23:20];
                        dr       = w_op0_q[19:16];
                        sl       = w_op0_q[31:28];
                        rr       = w_op0_q[27:24];

                        kon_prev = w_op1_q[21];
                        eg_st    = w_op1_q[17:16];
                        eg_att   = w_op1_q[15:7];
                        sl_lvl   = (sl == 4'd15) ? 9'd496 : {1'b0, sl, 4'd0};

                        if (kon && !kon_prev) begin
                            eg_st = 2'd0;
                            if (ar == 4'd15) eg_att = 9'd0;
                        end else if (!kon && kon_prev) begin
                            eg_st = 2'd3;
                        end

                        ksn = {blk, nts_q ? fnum[8] : fnum[9]};
                        case (eg_st)
                            2'd0: r_nib = ar;
                            2'd1: r_nib = dr;
                            2'd2: r_nib = egt ? 4'd0 : rr;
                            2'd3: r_nib = rr;
                        endcase
                        rate = (r_nib == 4'd0) ? 7'd0 : ({1'b0, r_nib, 2'd0} + (ksr ? {3'd0, ksn} : {5'd0, ksn[3:2]}));
                        if (rate > 7'd63) rate = 7'd63;
                        r_hi = rate[5:2];

                        case (r_hi)
                            4'd0:    shift_mask = 14'h1FFF;
                            4'd1:    shift_mask = 14'h0FFF;
                            4'd2:    shift_mask = 14'h07FF;
                            4'd3:    shift_mask = 14'h03FF;
                            4'd4:    shift_mask = 14'h01FF;
                            4'd5:    shift_mask = 14'h00FF;
                            4'd6:    shift_mask = 14'h007F;
                            4'd7:    shift_mask = 14'h003F;
                            4'd8:    shift_mask = 14'h001F;
                            4'd9:    shift_mask = 14'h000F;
                            4'd10:   shift_mask = 14'h0007;
                            4'd11:   shift_mask = 14'h0003;
                            4'd12:   shift_mask = 14'h0001;
                            default: shift_mask = 14'h0000;
                        endcase
                        eg_step_en = (rate != 7'd0) && ((eg_cnt_q & shift_mask) == 14'd0);

                        if (eg_step_en) begin
                            logic [2:0] inc_mag;
                            inc_mag = (r_hi == 4'd15) ? 3'd4 :
                                      (r_hi == 4'd14) ? 3'd2 : 3'd1;
                            if (eg_st == 2'd0) begin
                                logic [8:0] att_d;
                                att_d = (~eg_att >> (3'd4 - ((inc_mag > 3'd3) ? 3'd3 : inc_mag))) + 9'd1;
                                if (eg_att <= att_d) begin
                                    eg_att = 9'd0;
                                    eg_st  = 2'd1;
                                end else begin
                                    eg_att = eg_att - att_d;
                                end
                            end else begin
                                if ({1'b0, eg_att} + {7'd0, inc_mag} >= 10'h1F8)
                                    eg_att = 9'h1FF;
                                else
                                    eg_att = eg_att + {6'd0, inc_mag};
                            end
                        end
                        if ((eg_st == 2'd1) && (eg_att >= sl_lvl))
                            eg_st = 2'd2;
                        if ((eg_st != 2'd0) && (eg_att >= 9'h1F8))
                            eg_att = 9'h1FF;

                        cur_kon_q   <= kon;
                        new_eg_st_q <= eg_st;
                        new_att_q   <= eg_att;

                        // DSP-backed phase increment (with pre-DSP Block*MULT-scaled vibrato)
                        f_inc       = opl_fmul_w[20:1];
                        new_phase_q <= (kon && !kon_prev) ? 20'd0 : (w_op2_q[19:0] + f_inc);

                        cnt0    = cur_is_4op_q ? ch_a_cache_q[16] : w_ch_q[16];
                        cnt1    = w_ch_q[16];
                        fb_sh   = opl_fb_prod_w[23:8];
                        mod_sig = 16'sd0;
                        if (reg_bd_q[5] && ((cur_ch_q == 5'd7) || (cur_ch_q == 5'd8))) begin
                            mod_sig = 16'sd0;
                        end else if (cur_is_4op_q) begin
                            case (cur_pos4_q)
                                2'd0: mod_sig = fb_sh;
                                2'd1: if (!cnt0)           mod_sig = prev_op_out_q;
                                2'd2: if (!cnt1 || cnt0)   mod_sig = prev_op_out_q;
                                2'd3: if (!(cnt0 && cnt1)) mod_sig = prev_op_out_q;
                            endcase
                        end else begin
                            if (!slot_q[0]) mod_sig = fb_sh;
                            else if (!cnt0) mod_sig = prev_op_out_q;
                        end

                        hh_ph  = (cur_op_q == 6'd13) ? w_op2_q[19:10] : rm_hh_ph_q;
                        tc_ph  = (cur_op_q == 6'd17) ? w_op2_q[19:10] : rm_tc_ph_q;
                        rm_xor = (hh_ph[2] ^ hh_ph[7]) | (hh_ph[3] ^ tc_ph[5]) | (tc_ph[3] ^ tc_ph[5]);
                        if (cur_op_q == 6'd13) rm_hh_ph_q <= w_op2_q[19:10];
                        if (cur_op_q == 6'd17) rm_tc_ph_q <= w_op2_q[19:10];

                        ph_mod = w_op2_q[19:0] + {mod_sig[9:0], 10'd0};
                        if (reg_bd_q[5] && (cur_ch_q == 5'd7) && !slot_q[0]) begin
                            ph10 = {rm_xor, (rm_xor ^ lfsr_q[0]) ? 9'h0D0 : 9'h034};
                        end else if (reg_bd_q[5] && (cur_ch_q == 5'd7) && slot_q[0]) begin
                            ph10 = {hh_ph[8], hh_ph[8] ^ lfsr_q[0], 8'h00};
                        end else if (reg_bd_q[5] && (cur_ch_q == 5'd8) && slot_q[0]) begin
                            ph10 = {rm_xor, 9'h080};
                        end else begin
                            ph10 = ph_mod[19:10];
                        end
                        ph10_q <= ph10;

                        ws          = opl3_new_q ? w_op1_q[20:18] : (wse_q ? {1'b0, w_op1_q[19:18]} : 3'd0);
                        sign_q      <= 1'b0;
                        zero_wave_q <= 1'b0;
                        case (ws)
                            3'd0: sign_q      <= ph10[9];
                            3'd1: zero_wave_q <= ph10[9];
                            3'd2: sign_q      <= 1'b0;
                            3'd3: zero_wave_q <= ph10[8];
                            3'd4: begin zero_wave_q <= ph10[9]; sign_q <= ph10[8]; end
                            3'd5: zero_wave_q <= ph10[9];
                            3'd6: sign_q      <= ph10[9];
                            3'd7: sign_q      <= ph10[9];
                        endcase

                        begin
                            logic [8:0]        ksl_sh;
                            logic signed [7:0] ksl_tmp;
                            logic [4:0]        am_att;
                            ksl_tmp = $signed({1'b0, ksl_base(fnum[9:6])}) - $signed({1'b0, (3'd7 - blk), 3'd0});
                            ksl_sh  = ((ksl == 2'd0) || (ksl_tmp <= 8'sd0)) ? 9'd0 :
                                      ({ksl_tmp[6:0], 2'b00} >> (2'd3 - ksl));
                            am_att  = am_en ? (reg_bd_q[7] ? trem_val_q : {2'd0, trem_val_q[4:2]}) : 5'd0;
                            total_att_q <= {2'd0, eg_att, 3'd0} + {3'd0, tl, 5'd0} +
                                           {2'd0, ksl_sh, 3'd0} + {6'd0, am_att, 3'd0};
                        end

                        st_q <= OPL_SIN_REQ;
                    end

                    OPL_SIN_REQ: st_q <= OPL_LOGSIN;

                    OPL_LOGSIN: begin
                        logic [2:0]  ws;
                        logic [13:0] wave_att;
                        ws = opl3_new_q ? w_op1_q[20:18] : (wse_q ? {1'b0, w_op1_q[19:18]} : 3'd0);
                        if (ws == 3'd6)      wave_att = 14'd0;
                        else if (ws == 3'd7) wave_att = {2'd0, (ph10_q[9] ? ~ph10_q[8:0] : ph10_q[8:0]), 3'd0};
                        else                 wave_att = {2'd0, lut_q};
                        total_att_q <= total_att_q + wave_att;
                        st_q        <= OPL_EXP;
                    end

                    OPL_EXP: begin
                        logic [12:0] lin;
                        logic signed [15:0] val;
                        if (zero_wave_q || (total_att_q[13:8] >= 6'd13)) begin
                            val = 16'sd0;
                        end else begin
                            lin = {1'b0, opl_expmul_w[23:12]};
                            val = sign_q ? -$signed({3'd0, lin}) : $signed({3'd0, lin});
                        end
                        op_out_q <= val;
                        st_q     <= OPL_ACC;
                    end

                    OPL_ACC: begin
                        logic is_carrier, is_rhy_ch;
                        logic cnt0, cnt1;
                        logic pan_l, pan_r;
                        logic [7:0] c0_eff;
                        logic signed [21:0] op_acc;
                        is_rhy_ch = reg_bd_q[5] && (cur_ch_q >= 5'd6) && (cur_ch_q <= 5'd8);
                        cnt0      = cur_is_4op_q ? ch_a_cache_q[16] : w_ch_q[16];
                        cnt1      = w_ch_q[16];
                        if (cur_is_4op_q) begin
                            case (cur_pos4_q)
                                2'd0: is_carrier = cnt0;
                                2'd1: is_carrier = !cnt0 && cnt1;
                                2'd2: is_carrier = cnt0 && cnt1;
                                2'd3: is_carrier = 1'b1;
                            endcase
                        end else begin
                            is_carrier = slot_q[0] || cnt0;
                        end
                        if (reg_bd_q[5] && (cur_ch_q == 5'd6))
                            is_carrier = slot_q[0];
                        else if (reg_bd_q[5] && ((cur_ch_q == 5'd7) || (cur_ch_q == 5'd8)))
                            is_carrier = 1'b1;

                        c0_eff = (cur_is_4op_q && cur_pos4_q[1]) ? ch_a_cache_q[23:16] : w_ch_q[23:16];
                        pan_l  = c0_eff[4] | c0_eff[6];
                        pan_r  = c0_eff[5] | c0_eff[7];
                        op_acc = is_rhy_ch ? {{5{op_out_q[15]}}, op_out_q, 1'b0}
                                           : {{6{op_out_q[15]}}, op_out_q};

                        if (is_carrier) begin
                            if (pan_l) acc_l_q <= acc_l_q + op_acc;
                            if (pan_r) acc_r_q <= acc_r_q + op_acc;
                        end
                        prev_op_out_q <= op_out_q;
                        st_q          <= OPL_WB1;
                    end

                    OPL_WB1: st_q <= OPL_WB2;
                    OPL_WB2: st_q <= OPL_WB3;
                    OPL_WB3: begin
                        if (slot_q == 6'd35) begin
                            // Scale 13-bit per-op full scale up x2 for crisp stereo headroom
                            logic signed [21:0] sl_sc, sr_sc;
                            sl_sc = acc_l_q <<< 1;
                            sr_sc = acc_r_q <<< 1;
                            if (sl_sc > 22'sd32767)       fm_l_q <= 16'sd32767;
                            else if (sl_sc < -22'sd32768) fm_l_q <= 16'sh8000;
                            else                          fm_l_q <= sl_sc[15:0];

                            if (sr_sc > 22'sd32767)       fm_r_q <= 16'sd32767;
                            else if (sr_sc < -22'sd32768) fm_r_q <= 16'sh8000;
                            else                          fm_r_q <= sr_sc[15:0];
                            st_q <= OPL_IDLE;
                        end else begin
                            logic [5:0] ns;
                            logic [4:0] nch;
                            ns           = slot_q + 6'd1;
                            nch          = sched_ch(ns);
                            slot_q       <= ns;
                            cur_ch_q     <= nch;
                            cur_op_q     <= ch_op_idx(nch, ns[0]);
                            cur_is_4op_q <= (ns < 6'd24) && opl3_new_q && conn4_q[ns[4:2]];
                            cur_pos4_q   <= ns[1:0];
                            if (hw_cnt_q != 5'd0) begin
                                hw_return_run_q <= 1'b1;
                                st_q            <= OPL_HW_RD;
                            end else begin
                                st_q <= OPL_RD0;
                            end
                        end
                    end

                    default: st_q <= OPL_IDLE;
                endcase
            end
        end
    end

    assign fm_l = en_awe ? fm_l_q : 16'sd0;
    assign fm_r = en_awe ? fm_r_q : 16'sd0;

endmodule
