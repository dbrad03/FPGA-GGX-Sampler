// Copyright 1986-2022 Xilinx, Inc. All Rights Reserved.
// Copyright 2022-2025 Advanced Micro Devices, Inc. All Rights Reserved.
// --------------------------------------------------------------------------------
// Tool Version: Vivado v.2025.1 (lin64) Build 6140274 Wed May 21 22:58:25 MDT 2025
// Date        : Thu Aug  6 02:17:41 2026
// Host        : darchb running 64-bit Arch Linux
// Command     : write_verilog -force -mode funcsim
//               /home/darchb/Projects/FPGA-GGX-Sampler/vivado/ggx_bd_2clk_btt20_b64/ggx_bd.gen/sources_1/bd/design_1/ip/design_1_ggx_0_0/design_1_ggx_0_0_sim_netlist.v
// Design      : design_1_ggx_0_0
// Purpose     : This verilog netlist is a functional simulation representation of the design and should not be modified
//               or synthesized. This netlist cannot be used for SDF annotated simulation.
// Device      : xc7z020clg400-1
// --------------------------------------------------------------------------------
`timescale 1 ps / 1 ps

(* CHECK_LICENSE_TYPE = "design_1_ggx_0_0,axis_ggx_control_dma_wrapper,{}" *) (* DowngradeIPIdentifiedWarnings = "yes" *) (* IP_DEFINITION_SOURCE = "module_ref" *) 
(* X_CORE_INFO = "axis_ggx_control_dma_wrapper,Vivado 2025.1" *) 
(* NotValidForBitStream *)
module design_1_ggx_0_0
   (aclk,
    aresetn,
    s_axis_tdata,
    s_axis_tkeep,
    s_axis_tvalid,
    s_axis_tready,
    s_axis_tlast,
    m_axis_tdata,
    m_axis_tkeep,
    m_axis_tvalid,
    m_axis_tready,
    m_axis_tlast);
  (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *) (* X_INTERFACE_MODE = "slave" *) (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME aclk, ASSOCIATED_BUSIF m_axis:s_axis, ASSOCIATED_RESET aresetn, FREQ_HZ 200000000, FREQ_TOLERANCE_HZ 0, PHASE 0.0, CLK_DOMAIN design_1_processing_system7_0_0_FCLK_CLK1, INSERT_VIP 0" *) input aclk;
  (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *) (* X_INTERFACE_MODE = "slave" *) (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME aresetn, POLARITY ACTIVE_LOW, INSERT_VIP 0" *) input aresetn;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TDATA" *) (* X_INTERFACE_MODE = "slave" *) (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME s_axis, TDATA_NUM_BYTES 8, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 1, HAS_TLAST 1, FREQ_HZ 200000000, PHASE 0.0, CLK_DOMAIN design_1_processing_system7_0_0_FCLK_CLK1, LAYERED_METADATA undef, INSERT_VIP 0" *) input [63:0]s_axis_tdata;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TKEEP" *) input [7:0]s_axis_tkeep;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TVALID" *) input s_axis_tvalid;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TREADY" *) output s_axis_tready;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TLAST" *) input s_axis_tlast;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis TDATA" *) (* X_INTERFACE_MODE = "master" *) (* X_INTERFACE_PARAMETER = "XIL_INTERFACENAME m_axis, TDATA_NUM_BYTES 8, TDEST_WIDTH 0, TID_WIDTH 0, TUSER_WIDTH 0, HAS_TREADY 1, HAS_TSTRB 0, HAS_TKEEP 1, HAS_TLAST 1, FREQ_HZ 200000000, PHASE 0.0, CLK_DOMAIN design_1_processing_system7_0_0_FCLK_CLK1, LAYERED_METADATA undef, INSERT_VIP 0" *) output [63:0]m_axis_tdata;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis TKEEP" *) output [7:0]m_axis_tkeep;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis TVALID" *) output m_axis_tvalid;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis TREADY" *) input m_axis_tready;
  (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 m_axis TLAST" *) output m_axis_tlast;

  wire \<const1> ;
  wire aclk;
  wire aresetn;
  wire inst_n_0;
  wire inst_n_1;
  wire inst_n_10;
  wire inst_n_100;
  wire inst_n_1000;
  wire inst_n_1001;
  wire inst_n_1002;
  wire inst_n_1003;
  wire inst_n_1004;
  wire inst_n_1005;
  wire inst_n_1006;
  wire inst_n_1007;
  wire inst_n_1008;
  wire inst_n_1009;
  wire inst_n_101;
  wire inst_n_1010;
  wire inst_n_1011;
  wire inst_n_1012;
  wire inst_n_1013;
  wire inst_n_1014;
  wire inst_n_1015;
  wire inst_n_1016;
  wire inst_n_1017;
  wire inst_n_1018;
  wire inst_n_1019;
  wire inst_n_102;
  wire inst_n_1020;
  wire inst_n_1021;
  wire inst_n_1022;
  wire inst_n_1023;
  wire inst_n_1024;
  wire inst_n_1025;
  wire inst_n_1026;
  wire inst_n_1027;
  wire inst_n_1028;
  wire inst_n_1029;
  wire inst_n_103;
  wire inst_n_1030;
  wire inst_n_1031;
  wire inst_n_1032;
  wire inst_n_1033;
  wire inst_n_1034;
  wire inst_n_1035;
  wire inst_n_1036;
  wire inst_n_1037;
  wire inst_n_1038;
  wire inst_n_1039;
  wire inst_n_104;
  wire inst_n_1040;
  wire inst_n_1041;
  wire inst_n_1042;
  wire inst_n_1043;
  wire inst_n_1044;
  wire inst_n_1045;
  wire inst_n_1046;
  wire inst_n_1047;
  wire inst_n_1048;
  wire inst_n_1049;
  wire inst_n_105;
  wire inst_n_1050;
  wire inst_n_1051;
  wire inst_n_1052;
  wire inst_n_1053;
  wire inst_n_1054;
  wire inst_n_1055;
  wire inst_n_1056;
  wire inst_n_1057;
  wire inst_n_1058;
  wire inst_n_1059;
  wire inst_n_106;
  wire inst_n_1060;
  wire inst_n_1061;
  wire inst_n_1062;
  wire inst_n_1063;
  wire inst_n_1064;
  wire inst_n_1065;
  wire inst_n_1066;
  wire inst_n_1067;
  wire inst_n_1068;
  wire inst_n_1069;
  wire inst_n_107;
  wire inst_n_1070;
  wire inst_n_1071;
  wire inst_n_1072;
  wire inst_n_1073;
  wire inst_n_1074;
  wire inst_n_1075;
  wire inst_n_1076;
  wire inst_n_1077;
  wire inst_n_1078;
  wire inst_n_1079;
  wire inst_n_108;
  wire inst_n_1080;
  wire inst_n_1081;
  wire inst_n_1082;
  wire inst_n_109;
  wire inst_n_11;
  wire inst_n_110;
  wire inst_n_111;
  wire inst_n_112;
  wire inst_n_113;
  wire inst_n_114;
  wire inst_n_115;
  wire inst_n_116;
  wire inst_n_117;
  wire inst_n_118;
  wire inst_n_119;
  wire inst_n_12;
  wire inst_n_120;
  wire inst_n_121;
  wire inst_n_122;
  wire inst_n_123;
  wire inst_n_124;
  wire inst_n_125;
  wire inst_n_126;
  wire inst_n_127;
  wire inst_n_128;
  wire inst_n_129;
  wire inst_n_13;
  wire inst_n_130;
  wire inst_n_131;
  wire inst_n_132;
  wire inst_n_133;
  wire inst_n_134;
  wire inst_n_135;
  wire inst_n_136;
  wire inst_n_137;
  wire inst_n_138;
  wire inst_n_139;
  wire inst_n_14;
  wire inst_n_140;
  wire inst_n_141;
  wire inst_n_142;
  wire inst_n_143;
  wire inst_n_144;
  wire inst_n_145;
  wire inst_n_146;
  wire inst_n_147;
  wire inst_n_148;
  wire inst_n_149;
  wire inst_n_15;
  wire inst_n_150;
  wire inst_n_151;
  wire inst_n_152;
  wire inst_n_153;
  wire inst_n_154;
  wire inst_n_155;
  wire inst_n_156;
  wire inst_n_157;
  wire inst_n_158;
  wire inst_n_159;
  wire inst_n_16;
  wire inst_n_160;
  wire inst_n_161;
  wire inst_n_162;
  wire inst_n_163;
  wire inst_n_164;
  wire inst_n_165;
  wire inst_n_166;
  wire inst_n_167;
  wire inst_n_168;
  wire inst_n_169;
  wire inst_n_17;
  wire inst_n_170;
  wire inst_n_171;
  wire inst_n_172;
  wire inst_n_173;
  wire inst_n_174;
  wire inst_n_175;
  wire inst_n_176;
  wire inst_n_177;
  wire inst_n_178;
  wire inst_n_179;
  wire inst_n_18;
  wire inst_n_180;
  wire inst_n_181;
  wire inst_n_182;
  wire inst_n_183;
  wire inst_n_184;
  wire inst_n_185;
  wire inst_n_186;
  wire inst_n_187;
  wire inst_n_188;
  wire inst_n_189;
  wire inst_n_19;
  wire inst_n_190;
  wire inst_n_191;
  wire inst_n_192;
  wire inst_n_193;
  wire inst_n_194;
  wire inst_n_195;
  wire inst_n_196;
  wire inst_n_197;
  wire inst_n_198;
  wire inst_n_199;
  wire inst_n_2;
  wire inst_n_20;
  wire inst_n_200;
  wire inst_n_201;
  wire inst_n_202;
  wire inst_n_203;
  wire inst_n_204;
  wire inst_n_205;
  wire inst_n_206;
  wire inst_n_207;
  wire inst_n_208;
  wire inst_n_209;
  wire inst_n_21;
  wire inst_n_210;
  wire inst_n_211;
  wire inst_n_212;
  wire inst_n_213;
  wire inst_n_214;
  wire inst_n_215;
  wire inst_n_217;
  wire inst_n_218;
  wire inst_n_219;
  wire inst_n_22;
  wire inst_n_220;
  wire inst_n_221;
  wire inst_n_222;
  wire inst_n_223;
  wire inst_n_224;
  wire inst_n_225;
  wire inst_n_226;
  wire inst_n_227;
  wire inst_n_228;
  wire inst_n_229;
  wire inst_n_23;
  wire inst_n_230;
  wire inst_n_231;
  wire inst_n_232;
  wire inst_n_233;
  wire inst_n_234;
  wire inst_n_235;
  wire inst_n_236;
  wire inst_n_237;
  wire inst_n_238;
  wire inst_n_239;
  wire inst_n_24;
  wire inst_n_240;
  wire inst_n_241;
  wire inst_n_242;
  wire inst_n_243;
  wire inst_n_244;
  wire inst_n_245;
  wire inst_n_246;
  wire inst_n_247;
  wire inst_n_248;
  wire inst_n_249;
  wire inst_n_25;
  wire inst_n_250;
  wire inst_n_251;
  wire inst_n_252;
  wire inst_n_253;
  wire inst_n_254;
  wire inst_n_255;
  wire inst_n_256;
  wire inst_n_257;
  wire inst_n_258;
  wire inst_n_259;
  wire inst_n_26;
  wire inst_n_260;
  wire inst_n_261;
  wire inst_n_262;
  wire inst_n_263;
  wire inst_n_264;
  wire inst_n_265;
  wire inst_n_266;
  wire inst_n_267;
  wire inst_n_268;
  wire inst_n_269;
  wire inst_n_27;
  wire inst_n_270;
  wire inst_n_271;
  wire inst_n_272;
  wire inst_n_273;
  wire inst_n_274;
  wire inst_n_275;
  wire inst_n_276;
  wire inst_n_277;
  wire inst_n_278;
  wire inst_n_279;
  wire inst_n_28;
  wire inst_n_280;
  wire inst_n_281;
  wire inst_n_282;
  wire inst_n_283;
  wire inst_n_284;
  wire inst_n_285;
  wire inst_n_286;
  wire inst_n_287;
  wire inst_n_288;
  wire inst_n_289;
  wire inst_n_29;
  wire inst_n_290;
  wire inst_n_291;
  wire inst_n_292;
  wire inst_n_293;
  wire inst_n_294;
  wire inst_n_295;
  wire inst_n_296;
  wire inst_n_297;
  wire inst_n_298;
  wire inst_n_3;
  wire inst_n_30;
  wire inst_n_31;
  wire inst_n_32;
  wire inst_n_33;
  wire inst_n_339;
  wire inst_n_34;
  wire inst_n_340;
  wire inst_n_341;
  wire inst_n_342;
  wire inst_n_343;
  wire inst_n_344;
  wire inst_n_345;
  wire inst_n_346;
  wire inst_n_347;
  wire inst_n_348;
  wire inst_n_349;
  wire inst_n_35;
  wire inst_n_350;
  wire inst_n_351;
  wire inst_n_352;
  wire inst_n_353;
  wire inst_n_354;
  wire inst_n_355;
  wire inst_n_356;
  wire inst_n_357;
  wire inst_n_358;
  wire inst_n_359;
  wire inst_n_36;
  wire inst_n_360;
  wire inst_n_361;
  wire inst_n_362;
  wire inst_n_363;
  wire inst_n_364;
  wire inst_n_365;
  wire inst_n_366;
  wire inst_n_367;
  wire inst_n_368;
  wire inst_n_369;
  wire inst_n_37;
  wire inst_n_370;
  wire inst_n_371;
  wire inst_n_372;
  wire inst_n_373;
  wire inst_n_374;
  wire inst_n_375;
  wire inst_n_38;
  wire inst_n_39;
  wire inst_n_4;
  wire inst_n_40;
  wire inst_n_408;
  wire inst_n_409;
  wire inst_n_41;
  wire inst_n_410;
  wire inst_n_411;
  wire inst_n_412;
  wire inst_n_413;
  wire inst_n_414;
  wire inst_n_415;
  wire inst_n_416;
  wire inst_n_417;
  wire inst_n_418;
  wire inst_n_419;
  wire inst_n_42;
  wire inst_n_420;
  wire inst_n_421;
  wire inst_n_422;
  wire inst_n_423;
  wire inst_n_424;
  wire inst_n_425;
  wire inst_n_426;
  wire inst_n_427;
  wire inst_n_428;
  wire inst_n_429;
  wire inst_n_43;
  wire inst_n_430;
  wire inst_n_431;
  wire inst_n_432;
  wire inst_n_433;
  wire inst_n_434;
  wire inst_n_435;
  wire inst_n_436;
  wire inst_n_437;
  wire inst_n_438;
  wire inst_n_439;
  wire inst_n_44;
  wire inst_n_440;
  wire inst_n_441;
  wire inst_n_442;
  wire inst_n_443;
  wire inst_n_444;
  wire inst_n_445;
  wire inst_n_446;
  wire inst_n_45;
  wire inst_n_46;
  wire inst_n_47;
  wire inst_n_48;
  wire inst_n_483;
  wire inst_n_484;
  wire inst_n_485;
  wire inst_n_486;
  wire inst_n_487;
  wire inst_n_488;
  wire inst_n_489;
  wire inst_n_49;
  wire inst_n_490;
  wire inst_n_491;
  wire inst_n_492;
  wire inst_n_493;
  wire inst_n_494;
  wire inst_n_495;
  wire inst_n_496;
  wire inst_n_497;
  wire inst_n_498;
  wire inst_n_499;
  wire inst_n_5;
  wire inst_n_50;
  wire inst_n_500;
  wire inst_n_501;
  wire inst_n_502;
  wire inst_n_503;
  wire inst_n_504;
  wire inst_n_505;
  wire inst_n_506;
  wire inst_n_507;
  wire inst_n_508;
  wire inst_n_509;
  wire inst_n_51;
  wire inst_n_510;
  wire inst_n_511;
  wire inst_n_512;
  wire inst_n_513;
  wire inst_n_514;
  wire inst_n_515;
  wire inst_n_516;
  wire inst_n_517;
  wire inst_n_518;
  wire inst_n_519;
  wire inst_n_52;
  wire inst_n_520;
  wire inst_n_521;
  wire inst_n_522;
  wire inst_n_523;
  wire inst_n_524;
  wire inst_n_525;
  wire inst_n_526;
  wire inst_n_527;
  wire inst_n_528;
  wire inst_n_529;
  wire inst_n_53;
  wire inst_n_530;
  wire inst_n_531;
  wire inst_n_532;
  wire inst_n_533;
  wire inst_n_534;
  wire inst_n_535;
  wire inst_n_536;
  wire inst_n_537;
  wire inst_n_538;
  wire inst_n_539;
  wire inst_n_54;
  wire inst_n_540;
  wire inst_n_541;
  wire inst_n_542;
  wire inst_n_543;
  wire inst_n_544;
  wire inst_n_545;
  wire inst_n_546;
  wire inst_n_547;
  wire inst_n_548;
  wire inst_n_549;
  wire inst_n_55;
  wire inst_n_550;
  wire inst_n_551;
  wire inst_n_552;
  wire inst_n_553;
  wire inst_n_554;
  wire inst_n_555;
  wire inst_n_556;
  wire inst_n_557;
  wire inst_n_558;
  wire inst_n_559;
  wire inst_n_56;
  wire inst_n_560;
  wire inst_n_561;
  wire inst_n_562;
  wire inst_n_563;
  wire inst_n_564;
  wire inst_n_565;
  wire inst_n_566;
  wire inst_n_567;
  wire inst_n_568;
  wire inst_n_569;
  wire inst_n_57;
  wire inst_n_570;
  wire inst_n_571;
  wire inst_n_572;
  wire inst_n_573;
  wire inst_n_574;
  wire inst_n_575;
  wire inst_n_576;
  wire inst_n_577;
  wire inst_n_578;
  wire inst_n_579;
  wire inst_n_58;
  wire inst_n_580;
  wire inst_n_581;
  wire inst_n_582;
  wire inst_n_583;
  wire inst_n_584;
  wire inst_n_585;
  wire inst_n_586;
  wire inst_n_587;
  wire inst_n_588;
  wire inst_n_589;
  wire inst_n_59;
  wire inst_n_590;
  wire inst_n_591;
  wire inst_n_592;
  wire inst_n_593;
  wire inst_n_594;
  wire inst_n_595;
  wire inst_n_596;
  wire inst_n_597;
  wire inst_n_598;
  wire inst_n_599;
  wire inst_n_6;
  wire inst_n_60;
  wire inst_n_600;
  wire inst_n_601;
  wire inst_n_602;
  wire inst_n_603;
  wire inst_n_604;
  wire inst_n_605;
  wire inst_n_606;
  wire inst_n_607;
  wire inst_n_608;
  wire inst_n_609;
  wire inst_n_61;
  wire inst_n_610;
  wire inst_n_611;
  wire inst_n_612;
  wire inst_n_613;
  wire inst_n_614;
  wire inst_n_615;
  wire inst_n_616;
  wire inst_n_617;
  wire inst_n_618;
  wire inst_n_619;
  wire inst_n_62;
  wire inst_n_620;
  wire inst_n_621;
  wire inst_n_622;
  wire inst_n_623;
  wire inst_n_624;
  wire inst_n_625;
  wire inst_n_626;
  wire inst_n_627;
  wire inst_n_628;
  wire inst_n_629;
  wire inst_n_63;
  wire inst_n_630;
  wire inst_n_631;
  wire inst_n_632;
  wire inst_n_633;
  wire inst_n_634;
  wire inst_n_635;
  wire inst_n_636;
  wire inst_n_637;
  wire inst_n_638;
  wire inst_n_639;
  wire inst_n_64;
  wire inst_n_640;
  wire inst_n_641;
  wire inst_n_642;
  wire inst_n_643;
  wire inst_n_644;
  wire inst_n_645;
  wire inst_n_646;
  wire inst_n_647;
  wire inst_n_648;
  wire inst_n_649;
  wire inst_n_65;
  wire inst_n_650;
  wire inst_n_651;
  wire inst_n_652;
  wire inst_n_653;
  wire inst_n_654;
  wire inst_n_655;
  wire inst_n_656;
  wire inst_n_657;
  wire inst_n_658;
  wire inst_n_659;
  wire inst_n_66;
  wire inst_n_660;
  wire inst_n_661;
  wire inst_n_662;
  wire inst_n_663;
  wire inst_n_664;
  wire inst_n_665;
  wire inst_n_666;
  wire inst_n_667;
  wire inst_n_668;
  wire inst_n_669;
  wire inst_n_67;
  wire inst_n_670;
  wire inst_n_671;
  wire inst_n_672;
  wire inst_n_673;
  wire inst_n_674;
  wire inst_n_675;
  wire inst_n_676;
  wire inst_n_677;
  wire inst_n_678;
  wire inst_n_679;
  wire inst_n_68;
  wire inst_n_680;
  wire inst_n_681;
  wire inst_n_682;
  wire inst_n_683;
  wire inst_n_684;
  wire inst_n_685;
  wire inst_n_686;
  wire inst_n_687;
  wire inst_n_688;
  wire inst_n_689;
  wire inst_n_69;
  wire inst_n_690;
  wire inst_n_691;
  wire inst_n_692;
  wire inst_n_693;
  wire inst_n_694;
  wire inst_n_695;
  wire inst_n_696;
  wire inst_n_697;
  wire inst_n_698;
  wire inst_n_699;
  wire inst_n_7;
  wire inst_n_70;
  wire inst_n_700;
  wire inst_n_701;
  wire inst_n_702;
  wire inst_n_703;
  wire inst_n_704;
  wire inst_n_705;
  wire inst_n_706;
  wire inst_n_707;
  wire inst_n_708;
  wire inst_n_709;
  wire inst_n_71;
  wire inst_n_710;
  wire inst_n_711;
  wire inst_n_712;
  wire inst_n_713;
  wire inst_n_714;
  wire inst_n_715;
  wire inst_n_716;
  wire inst_n_717;
  wire inst_n_718;
  wire inst_n_719;
  wire inst_n_72;
  wire inst_n_720;
  wire inst_n_721;
  wire inst_n_722;
  wire inst_n_723;
  wire inst_n_724;
  wire inst_n_725;
  wire inst_n_726;
  wire inst_n_727;
  wire inst_n_728;
  wire inst_n_729;
  wire inst_n_73;
  wire inst_n_730;
  wire inst_n_731;
  wire inst_n_732;
  wire inst_n_733;
  wire inst_n_734;
  wire inst_n_735;
  wire inst_n_736;
  wire inst_n_737;
  wire inst_n_738;
  wire inst_n_739;
  wire inst_n_74;
  wire inst_n_740;
  wire inst_n_741;
  wire inst_n_742;
  wire inst_n_743;
  wire inst_n_744;
  wire inst_n_745;
  wire inst_n_746;
  wire inst_n_747;
  wire inst_n_748;
  wire inst_n_749;
  wire inst_n_75;
  wire inst_n_750;
  wire inst_n_751;
  wire inst_n_752;
  wire inst_n_753;
  wire inst_n_754;
  wire inst_n_755;
  wire inst_n_756;
  wire inst_n_757;
  wire inst_n_758;
  wire inst_n_759;
  wire inst_n_76;
  wire inst_n_760;
  wire inst_n_761;
  wire inst_n_762;
  wire inst_n_763;
  wire inst_n_764;
  wire inst_n_765;
  wire inst_n_766;
  wire inst_n_767;
  wire inst_n_768;
  wire inst_n_769;
  wire inst_n_77;
  wire inst_n_770;
  wire inst_n_771;
  wire inst_n_772;
  wire inst_n_773;
  wire inst_n_774;
  wire inst_n_775;
  wire inst_n_776;
  wire inst_n_777;
  wire inst_n_778;
  wire inst_n_779;
  wire inst_n_78;
  wire inst_n_780;
  wire inst_n_781;
  wire inst_n_782;
  wire inst_n_783;
  wire inst_n_784;
  wire inst_n_785;
  wire inst_n_786;
  wire inst_n_787;
  wire inst_n_788;
  wire inst_n_789;
  wire inst_n_79;
  wire inst_n_790;
  wire inst_n_791;
  wire inst_n_792;
  wire inst_n_793;
  wire inst_n_794;
  wire inst_n_795;
  wire inst_n_796;
  wire inst_n_797;
  wire inst_n_798;
  wire inst_n_799;
  wire inst_n_8;
  wire inst_n_80;
  wire inst_n_800;
  wire inst_n_801;
  wire inst_n_802;
  wire inst_n_803;
  wire inst_n_804;
  wire inst_n_805;
  wire inst_n_806;
  wire inst_n_807;
  wire inst_n_808;
  wire inst_n_809;
  wire inst_n_81;
  wire inst_n_810;
  wire inst_n_82;
  wire inst_n_823;
  wire inst_n_824;
  wire inst_n_825;
  wire inst_n_826;
  wire inst_n_83;
  wire inst_n_84;
  wire inst_n_843;
  wire inst_n_844;
  wire inst_n_845;
  wire inst_n_846;
  wire inst_n_847;
  wire inst_n_848;
  wire inst_n_849;
  wire inst_n_85;
  wire inst_n_850;
  wire inst_n_851;
  wire inst_n_852;
  wire inst_n_853;
  wire inst_n_854;
  wire inst_n_855;
  wire inst_n_856;
  wire inst_n_857;
  wire inst_n_858;
  wire inst_n_859;
  wire inst_n_86;
  wire inst_n_860;
  wire inst_n_861;
  wire inst_n_862;
  wire inst_n_863;
  wire inst_n_864;
  wire inst_n_865;
  wire inst_n_866;
  wire inst_n_867;
  wire inst_n_868;
  wire inst_n_869;
  wire inst_n_87;
  wire inst_n_870;
  wire inst_n_871;
  wire inst_n_872;
  wire inst_n_873;
  wire inst_n_874;
  wire inst_n_875;
  wire inst_n_876;
  wire inst_n_877;
  wire inst_n_878;
  wire inst_n_879;
  wire inst_n_88;
  wire inst_n_880;
  wire inst_n_881;
  wire inst_n_882;
  wire inst_n_883;
  wire inst_n_884;
  wire inst_n_885;
  wire inst_n_886;
  wire inst_n_887;
  wire inst_n_888;
  wire inst_n_889;
  wire inst_n_89;
  wire inst_n_890;
  wire inst_n_891;
  wire inst_n_892;
  wire inst_n_893;
  wire inst_n_894;
  wire inst_n_895;
  wire inst_n_896;
  wire inst_n_897;
  wire inst_n_898;
  wire inst_n_899;
  wire inst_n_9;
  wire inst_n_90;
  wire inst_n_900;
  wire inst_n_901;
  wire inst_n_902;
  wire inst_n_903;
  wire inst_n_904;
  wire inst_n_905;
  wire inst_n_906;
  wire inst_n_907;
  wire inst_n_908;
  wire inst_n_909;
  wire inst_n_91;
  wire inst_n_910;
  wire inst_n_911;
  wire inst_n_912;
  wire inst_n_913;
  wire inst_n_914;
  wire inst_n_915;
  wire inst_n_916;
  wire inst_n_917;
  wire inst_n_918;
  wire inst_n_919;
  wire inst_n_92;
  wire inst_n_920;
  wire inst_n_921;
  wire inst_n_922;
  wire inst_n_923;
  wire inst_n_924;
  wire inst_n_925;
  wire inst_n_926;
  wire inst_n_927;
  wire inst_n_928;
  wire inst_n_929;
  wire inst_n_93;
  wire inst_n_930;
  wire inst_n_931;
  wire inst_n_932;
  wire inst_n_933;
  wire inst_n_934;
  wire inst_n_935;
  wire inst_n_936;
  wire inst_n_937;
  wire inst_n_938;
  wire inst_n_939;
  wire inst_n_94;
  wire inst_n_940;
  wire inst_n_941;
  wire inst_n_942;
  wire inst_n_943;
  wire inst_n_944;
  wire inst_n_945;
  wire inst_n_946;
  wire inst_n_95;
  wire inst_n_959;
  wire inst_n_96;
  wire inst_n_960;
  wire inst_n_961;
  wire inst_n_962;
  wire inst_n_97;
  wire inst_n_979;
  wire inst_n_98;
  wire inst_n_980;
  wire inst_n_981;
  wire inst_n_982;
  wire inst_n_983;
  wire inst_n_984;
  wire inst_n_985;
  wire inst_n_986;
  wire inst_n_987;
  wire inst_n_988;
  wire inst_n_989;
  wire inst_n_99;
  wire inst_n_990;
  wire inst_n_991;
  wire inst_n_992;
  wire inst_n_993;
  wire inst_n_994;
  wire inst_n_995;
  wire inst_n_996;
  wire inst_n_997;
  wire inst_n_998;
  wire inst_n_999;
  wire [63:0]m_axis_tdata;
  wire [7:7]\^m_axis_tkeep ;
  wire m_axis_tlast;
  wire m_axis_tready;
  wire m_axis_tvalid;
  wire [63:0]s_axis_tdata;
  wire s_axis_tlast;
  wire s_axis_tready;
  wire s_axis_tvalid;
  wire [35:0]\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in ;
  wire [35:0]\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum ;
  wire [31:0]\u_axis_ggx_control/u_basis/p_1_in ;
  wire [31:0]\u_axis_ggx_control/u_basis/rnd_shift31_q241_return ;
  wire [39:0]\u_axis_ggx_control/u_basis/round_shift_right_signed_return ;
  wire [62:23]\u_axis_ggx_control/u_basis/t1an_y ;
  wire [31:0]\u_axis_ggx_control/u_sampler/A ;
  wire [27:16]\u_axis_ggx_control/u_sampler/cmul_sum1_return ;
  wire [11:0]\u_axis_ggx_control/u_sampler/p_1_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/p_5_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/p_9_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram0/A ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return0 ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return012_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return04_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return08_out ;
  wire [15:0]\u_axis_ggx_control/u_sampler/scram0/rev_in ;
  wire [27:16]\u_axis_ggx_control/u_sampler/scram0/seed_pipeline_reg[0]_1 ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram1/A ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return0 ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return012_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return04_out ;
  wire [11:0]\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return08_out ;
  wire [15:0]\u_axis_ggx_control/u_sampler/scram1/rev_in ;
  wire [27:16]\u_axis_ggx_control/u_sampler/scram1/seed_pipeline_reg[0]_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_4 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_5 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_6 ;
  wire \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_7 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_3 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_0 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_1 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_2 ;
  wire \u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[26]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[30]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[34]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[38]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[42]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[46]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[50]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[54]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[58]_i_1_n_7 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_0 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_1 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_2 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_3 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_4 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_5 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_6 ;
  wire \u_basis/t1an_x_reg[62]_i_1_n_7 ;
  wire \u_basis/t1b_x_shift_reg[11]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[11]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[11]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[11]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[15]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[15]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[15]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[15]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[19]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[19]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[19]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[19]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[23]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[23]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[23]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[23]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[27]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[27]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[27]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[27]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[31]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[31]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[31]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[31]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[35]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[35]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[35]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[35]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[39]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[39]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[39]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[39]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[3]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[3]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[3]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[3]_i_1_n_3 ;
  wire \u_basis/t1b_x_shift_reg[7]_i_1_n_0 ;
  wire \u_basis/t1b_x_shift_reg[7]_i_1_n_1 ;
  wire \u_basis/t1b_x_shift_reg[7]_i_1_n_2 ;
  wire \u_basis/t1b_x_shift_reg[7]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[11]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[15]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[19]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[23]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[27]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[31]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[35]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[39]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[3]_i_1_n_7 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_0 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_1 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_2 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_3 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_4 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_5 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_6 ;
  wire \u_basis/t1b_y_shift_reg[7]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[11]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[11]_i_2_n_0 ;
  wire \u_basis/t2b_x_r_reg[11]_i_2_n_1 ;
  wire \u_basis/t2b_x_r_reg[11]_i_2_n_2 ;
  wire \u_basis/t2b_x_r_reg[11]_i_2_n_3 ;
  wire \u_basis/t2b_x_r_reg[11]_i_7_n_0 ;
  wire \u_basis/t2b_x_r_reg[11]_i_7_n_1 ;
  wire \u_basis/t2b_x_r_reg[11]_i_7_n_2 ;
  wire \u_basis/t2b_x_r_reg[11]_i_7_n_3 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[15]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[19]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[23]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[27]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[31]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[35]_i_1_n_7 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_0 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_1 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_2 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_3 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_4 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_5 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_6 ;
  wire \u_basis/t2b_x_r_reg[39]_i_1_n_7 ;
  wire \u_basis/t2b_x_s_reg[11]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[11]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[11]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[11]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[15]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[15]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[15]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[15]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[19]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[19]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[19]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[19]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[23]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[23]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[23]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[23]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[27]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[27]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[27]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[27]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[31]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[31]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[31]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[31]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[3]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[3]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[3]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[3]_i_1_n_3 ;
  wire \u_basis/t2b_x_s_reg[7]_i_1_n_0 ;
  wire \u_basis/t2b_x_s_reg[7]_i_1_n_1 ;
  wire \u_basis/t2b_x_s_reg[7]_i_1_n_2 ;
  wire \u_basis/t2b_x_s_reg[7]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[11]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[15]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[19]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[23]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[27]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[31]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[3]_i_1_n_7 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_0 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_1 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_2 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_3 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_4 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_5 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_6 ;
  wire \u_basis/t2b_y_s_reg[7]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[11]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[15]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[19]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[23]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[27]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[31]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[3]_i_1_n_7 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_0 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_1 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_2 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_3 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_4 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_5 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_6 ;
  wire \u_basis/t2b_z_s_reg[7]_i_1_n_7 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_2_n_0 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_2_n_1 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_2_n_2 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_2_n_3 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_3_n_0 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_3_n_1 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_3_n_2 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_3_n_3 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_4_n_0 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_4_n_1 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_4_n_2 ;
  wire \u_sampler/hash0/cmul_pp0_return0_i_4_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_4 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_5 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_6 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_7 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_3 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_0 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_1 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_2 ;
  wire \u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_7 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_0 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_1 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_2 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_3 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_4 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_5 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_6 ;
  wire \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_7 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_0 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_1 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_2 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_3 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_4 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_5 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_6 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_2_n_7 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_0 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_1 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_2 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_3 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_4 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_5 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_6 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_3_n_7 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_0 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_1 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_2 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_3 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_4 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_5 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_6 ;
  wire \u_sampler/hash1/cmul_pp8_return0_i_4_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_7 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_0 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_1 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_2 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_3 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_4 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_5 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_6 ;
  wire \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_7 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_0 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_1 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_2 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_3 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_4 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_5 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_6 ;
  wire \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_7 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_2_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_2_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_2_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_2_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_3_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_3_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_3_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_3_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_4_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_4_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_4_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0__1_i_4_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_4 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_5 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_6 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_1_n_7 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_4 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_5 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_6 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_2_n_7 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_4 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_5 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_6 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_3_n_7 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_0 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_1 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_2 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_3 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_4 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_5 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_6 ;
  wire \u_sampler/scram0/cmul_pp3_return0_i_4_n_7 ;
  wire \u_sampler/scram0/sum_1_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_1_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_1_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_1_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_1_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_1_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_1_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_1_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_1_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_1_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_1_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_1_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_2_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_2_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_2_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_2_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_2_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_2_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_2_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_2_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_2_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_2_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_2_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_2_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_3_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_3_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_3_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_3_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_3_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_3_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_3_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_3_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_3_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_3_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_3_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_3_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_4_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_4_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_4_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_4_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_4_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_4_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_4_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_4_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram0/sum_4_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram0/sum_4_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram0/sum_4_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram0/sum_4_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_2_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_2_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_2_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_2_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_3_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_3_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_3_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_3_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_4_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_4_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_4_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0__1_i_4_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_4 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_5 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_6 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_1_n_7 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_4 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_5 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_6 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_2_n_7 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_4 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_5 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_6 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_3_n_7 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_0 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_1 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_2 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_3 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_4 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_5 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_6 ;
  wire \u_sampler/scram1/cmul_pp3_return0_i_4_n_7 ;
  wire \u_sampler/scram1/sum_1_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_1_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_1_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_1_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_1_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_1_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_1_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_1_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_1_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_1_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_1_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_1_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_2_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_2_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_2_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_2_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_2_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_2_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_2_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_2_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_2_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_2_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_2_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_2_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_3_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_3_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_3_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_3_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_3_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_3_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_3_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_3_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_3_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_3_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_3_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_3_reg[27]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_4_reg[19]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_4_reg[19]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_4_reg[19]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_4_reg[19]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_4_reg[23]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_4_reg[23]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_4_reg[23]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_4_reg[23]_i_1_n_3 ;
  wire \u_sampler/scram1/sum_4_reg[27]_i_1_n_0 ;
  wire \u_sampler/scram1/sum_4_reg[27]_i_1_n_1 ;
  wire \u_sampler/scram1/sum_4_reg[27]_i_1_n_2 ;
  wire \u_sampler/scram1/sum_4_reg[27]_i_1_n_3 ;
  wire [1:0]\NLW_u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_O_UNCONNECTED ;
  wire [0:0]\NLW_u_basis/t2b_x_r_reg[11]_i_1_O_UNCONNECTED ;
  wire [3:0]\NLW_u_basis/t2b_x_r_reg[11]_i_2_O_UNCONNECTED ;
  wire [3:0]\NLW_u_basis/t2b_x_r_reg[11]_i_7_O_UNCONNECTED ;

  assign m_axis_tkeep[7] = \^m_axis_tkeep [7];
  assign m_axis_tkeep[6] = \^m_axis_tkeep [7];
  assign m_axis_tkeep[5] = \^m_axis_tkeep [7];
  assign m_axis_tkeep[4] = \^m_axis_tkeep [7];
  assign m_axis_tkeep[3] = \<const1> ;
  assign m_axis_tkeep[2] = \<const1> ;
  assign m_axis_tkeep[1] = \<const1> ;
  assign m_axis_tkeep[0] = \<const1> ;
  VCC VCC
       (.P(\<const1> ));
  design_1_ggx_0_0_axis_ggx_control_dma_wrapper inst
       (.A({\u_sampler/hash1/cmul_pp8_return0_i_2_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_6 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_7 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_6 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_7 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_6 }),
        .CO(\u_basis/t1an_x_reg[62]_i_1_n_0 ),
        .D({\u_axis_ggx_control/u_sampler/scram0/A ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_7 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_7 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_7 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_7 }),
        .DI({inst_n_519,inst_n_520,inst_n_521}),
        .O(\u_sampler/hash1/cmul_pp8_return0_i_4_n_7 ),
        .P({inst_n_0,inst_n_1,inst_n_2,inst_n_3,inst_n_4,inst_n_5,inst_n_6,inst_n_7,inst_n_8,inst_n_9,inst_n_10,inst_n_11,inst_n_12,inst_n_13,inst_n_14,inst_n_15,inst_n_16,inst_n_17,inst_n_18,inst_n_19,inst_n_20,inst_n_21,inst_n_22,inst_n_23,inst_n_24,inst_n_25,inst_n_26,inst_n_27,inst_n_28,inst_n_29,inst_n_30,inst_n_31,inst_n_32,inst_n_33,inst_n_34,inst_n_35}),
        .Q({inst_n_262,inst_n_263,inst_n_264,inst_n_265,inst_n_266,inst_n_267,inst_n_268,inst_n_269,inst_n_270,inst_n_271,inst_n_272,inst_n_273,inst_n_274,inst_n_275,inst_n_276,inst_n_277,inst_n_278,inst_n_279,inst_n_280,inst_n_281,inst_n_282,inst_n_283,inst_n_284,inst_n_285,inst_n_286,inst_n_287,inst_n_288,inst_n_289,inst_n_290,inst_n_291,inst_n_292,inst_n_293,inst_n_294,inst_n_295,inst_n_296,inst_n_297,inst_n_298}),
        .S({inst_n_36,inst_n_37,inst_n_38,inst_n_39}),
        .aclk(aclk),
        .aresetn(aresetn),
        .cmul_pp0_return0__0({inst_n_542,inst_n_543,inst_n_544}),
        .cmul_pp0_return0__0_0({inst_n_545,inst_n_546,inst_n_547,inst_n_548}),
        .cmul_pp0_return0__0_1({inst_n_549,inst_n_550,inst_n_551,inst_n_552}),
        .cmul_pp0_return0__0_2({inst_n_553,inst_n_554,inst_n_555,inst_n_556}),
        .cmul_pp0_return0__0_3({inst_n_557,inst_n_558,inst_n_559,inst_n_560}),
        .cmul_pp0_return0__0_4({inst_n_561,inst_n_562,inst_n_563,inst_n_564}),
        .cmul_pp0_return0__0_5(\u_sampler/hash0/cmul_pp0_return0_i_2_n_0 ),
        .cmul_pp0_return0__1({\u_axis_ggx_control/u_sampler/A [31],\u_axis_ggx_control/u_sampler/A [10:0]}),
        .cmul_pp10_return0__0({inst_n_788,inst_n_789,inst_n_790}),
        .cmul_pp10_return0__0_0({inst_n_791,inst_n_792,inst_n_793,inst_n_794}),
        .cmul_pp10_return0__0_1({inst_n_795,inst_n_796,inst_n_797,inst_n_798}),
        .cmul_pp10_return0__0_2({inst_n_799,inst_n_800,inst_n_801,inst_n_802}),
        .cmul_pp10_return0__0_3({inst_n_803,inst_n_804,inst_n_805,inst_n_806}),
        .cmul_pp10_return0__0_4({inst_n_807,inst_n_808,inst_n_809,inst_n_810}),
        .cmul_pp1_return0__0({inst_n_619,inst_n_620,inst_n_621}),
        .cmul_pp1_return0__0_0({inst_n_622,inst_n_623,inst_n_624,inst_n_625}),
        .cmul_pp1_return0__0_1({inst_n_626,inst_n_627,inst_n_628,inst_n_629}),
        .cmul_pp1_return0__0_2({inst_n_630,inst_n_631,inst_n_632,inst_n_633}),
        .cmul_pp1_return0__0_3({inst_n_634,inst_n_635,inst_n_636,inst_n_637}),
        .cmul_pp1_return0__0_4({inst_n_638,inst_n_639,inst_n_640,inst_n_641}),
        .cmul_pp2_return0__0({inst_n_642,inst_n_643,inst_n_644}),
        .cmul_pp2_return0__0_0({inst_n_645,inst_n_646,inst_n_647,inst_n_648}),
        .cmul_pp2_return0__0_1({inst_n_649,inst_n_650,inst_n_651,inst_n_652}),
        .cmul_pp2_return0__0_2({inst_n_653,inst_n_654,inst_n_655,inst_n_656}),
        .cmul_pp2_return0__0_3({inst_n_657,inst_n_658,inst_n_659,inst_n_660}),
        .cmul_pp2_return0__0_4({inst_n_661,inst_n_662,inst_n_663,inst_n_664}),
        .cmul_pp3_return0__0({inst_n_855,inst_n_856,inst_n_857}),
        .cmul_pp3_return0__0_0({inst_n_858,inst_n_859,inst_n_860,inst_n_861}),
        .cmul_pp3_return0__0_1({inst_n_862,inst_n_863,inst_n_864,inst_n_865}),
        .cmul_pp3_return0__0_10({inst_n_1010,inst_n_1011,inst_n_1012,inst_n_1013}),
        .cmul_pp3_return0__0_2({inst_n_866,inst_n_867,inst_n_868,inst_n_869}),
        .cmul_pp3_return0__0_3({inst_n_870,inst_n_871,inst_n_872,inst_n_873}),
        .cmul_pp3_return0__0_4({inst_n_874,inst_n_875,inst_n_876,inst_n_877}),
        .cmul_pp3_return0__0_5({inst_n_991,inst_n_992,inst_n_993}),
        .cmul_pp3_return0__0_6({inst_n_994,inst_n_995,inst_n_996,inst_n_997}),
        .cmul_pp3_return0__0_7({inst_n_998,inst_n_999,inst_n_1000,inst_n_1001}),
        .cmul_pp3_return0__0_8({inst_n_1002,inst_n_1003,inst_n_1004,inst_n_1005}),
        .cmul_pp3_return0__0_9({inst_n_1006,inst_n_1007,inst_n_1008,inst_n_1009}),
        .cmul_pp3_return0__1({\u_axis_ggx_control/u_sampler/scram1/A ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_7 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_7 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_7 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_7 }),
        .cmul_pp3_return0__1_0(\u_sampler/scram0/cmul_pp3_return0__1_i_2_n_0 ),
        .cmul_pp3_return0__1_1(\u_sampler/scram1/cmul_pp3_return0__1_i_2_n_0 ),
        .cmul_pp4_return0__0({inst_n_878,inst_n_879,inst_n_880}),
        .cmul_pp4_return0__0_0({inst_n_881,inst_n_882,inst_n_883,inst_n_884}),
        .cmul_pp4_return0__0_1({inst_n_885,inst_n_886,inst_n_887,inst_n_888}),
        .cmul_pp4_return0__0_10({inst_n_1033,inst_n_1034,inst_n_1035,inst_n_1036}),
        .cmul_pp4_return0__0_2({inst_n_889,inst_n_890,inst_n_891,inst_n_892}),
        .cmul_pp4_return0__0_3({inst_n_893,inst_n_894,inst_n_895,inst_n_896}),
        .cmul_pp4_return0__0_4({inst_n_897,inst_n_898,inst_n_899,inst_n_900}),
        .cmul_pp4_return0__0_5({inst_n_1014,inst_n_1015,inst_n_1016}),
        .cmul_pp4_return0__0_6({inst_n_1017,inst_n_1018,inst_n_1019,inst_n_1020}),
        .cmul_pp4_return0__0_7({inst_n_1021,inst_n_1022,inst_n_1023,inst_n_1024}),
        .cmul_pp4_return0__0_8({inst_n_1025,inst_n_1026,inst_n_1027,inst_n_1028}),
        .cmul_pp4_return0__0_9({inst_n_1029,inst_n_1030,inst_n_1031,inst_n_1032}),
        .cmul_pp5_return0__0({inst_n_901,inst_n_902,inst_n_903}),
        .cmul_pp5_return0__0_0({inst_n_904,inst_n_905,inst_n_906,inst_n_907}),
        .cmul_pp5_return0__0_1({inst_n_908,inst_n_909,inst_n_910,inst_n_911}),
        .cmul_pp5_return0__0_10({inst_n_1056,inst_n_1057,inst_n_1058,inst_n_1059}),
        .cmul_pp5_return0__0_2({inst_n_912,inst_n_913,inst_n_914,inst_n_915}),
        .cmul_pp5_return0__0_3({inst_n_916,inst_n_917,inst_n_918,inst_n_919}),
        .cmul_pp5_return0__0_4({inst_n_920,inst_n_921,inst_n_922,inst_n_923}),
        .cmul_pp5_return0__0_5({inst_n_1037,inst_n_1038,inst_n_1039}),
        .cmul_pp5_return0__0_6({inst_n_1040,inst_n_1041,inst_n_1042,inst_n_1043}),
        .cmul_pp5_return0__0_7({inst_n_1044,inst_n_1045,inst_n_1046,inst_n_1047}),
        .cmul_pp5_return0__0_8({inst_n_1048,inst_n_1049,inst_n_1050,inst_n_1051}),
        .cmul_pp5_return0__0_9({inst_n_1052,inst_n_1053,inst_n_1054,inst_n_1055}),
        .cmul_pp6_return0__0({inst_n_924,inst_n_925,inst_n_926}),
        .cmul_pp6_return0__0_0({inst_n_927,inst_n_928,inst_n_929,inst_n_930}),
        .cmul_pp6_return0__0_1({inst_n_931,inst_n_932,inst_n_933,inst_n_934}),
        .cmul_pp6_return0__0_10({inst_n_1079,inst_n_1080,inst_n_1081,inst_n_1082}),
        .cmul_pp6_return0__0_2({inst_n_935,inst_n_936,inst_n_937,inst_n_938}),
        .cmul_pp6_return0__0_3({inst_n_939,inst_n_940,inst_n_941,inst_n_942}),
        .cmul_pp6_return0__0_4({inst_n_943,inst_n_944,inst_n_945,inst_n_946}),
        .cmul_pp6_return0__0_5({inst_n_1060,inst_n_1061,inst_n_1062}),
        .cmul_pp6_return0__0_6({inst_n_1063,inst_n_1064,inst_n_1065,inst_n_1066}),
        .cmul_pp6_return0__0_7({inst_n_1067,inst_n_1068,inst_n_1069,inst_n_1070}),
        .cmul_pp6_return0__0_8({inst_n_1071,inst_n_1072,inst_n_1073,inst_n_1074}),
        .cmul_pp6_return0__0_9({inst_n_1075,inst_n_1076,inst_n_1077,inst_n_1078}),
        .cmul_pp7_return0__0({inst_n_665,inst_n_666,inst_n_667}),
        .cmul_pp7_return0__0_0({inst_n_668,inst_n_669,inst_n_670,inst_n_671}),
        .cmul_pp7_return0__0_1({inst_n_672,inst_n_673,inst_n_674,inst_n_675}),
        .cmul_pp7_return0__0_2({inst_n_676,inst_n_677,inst_n_678,inst_n_679}),
        .cmul_pp7_return0__0_3({inst_n_680,inst_n_681,inst_n_682,inst_n_683}),
        .cmul_pp7_return0__0_4({inst_n_684,inst_n_685,inst_n_686,inst_n_687}),
        .cmul_pp8_return0__0({inst_n_688,inst_n_689,inst_n_690}),
        .cmul_pp8_return0__0_0({inst_n_691,inst_n_692,inst_n_693,inst_n_694}),
        .cmul_pp8_return0__0_1({inst_n_695,inst_n_696,inst_n_697,inst_n_698}),
        .cmul_pp8_return0__0_2({inst_n_699,inst_n_700,inst_n_701,inst_n_702}),
        .cmul_pp8_return0__0_3({inst_n_703,inst_n_704,inst_n_705,inst_n_706}),
        .cmul_pp8_return0__0_4({inst_n_707,inst_n_708,inst_n_709,inst_n_710}),
        .cmul_pp8_return0__0_5(\u_sampler/hash1/cmul_pp8_return0_i_2_n_0 ),
        .cmul_pp9_return0__0({inst_n_765,inst_n_766,inst_n_767}),
        .cmul_pp9_return0__0_0({inst_n_768,inst_n_769,inst_n_770,inst_n_771}),
        .cmul_pp9_return0__0_1({inst_n_772,inst_n_773,inst_n_774,inst_n_775}),
        .cmul_pp9_return0__0_2({inst_n_776,inst_n_777,inst_n_778,inst_n_779}),
        .cmul_pp9_return0__0_3({inst_n_780,inst_n_781,inst_n_782,inst_n_783}),
        .cmul_pp9_return0__0_4({inst_n_784,inst_n_785,inst_n_786,inst_n_787}),
        .cmul_pp_return0__0({inst_n_522,inst_n_523,inst_n_524,inst_n_525}),
        .cmul_pp_return0__0_0({inst_n_526,inst_n_527,inst_n_528,inst_n_529}),
        .cmul_pp_return0__0_1({inst_n_530,inst_n_531,inst_n_532,inst_n_533}),
        .cmul_pp_return0__0_2({inst_n_534,inst_n_535,inst_n_536,inst_n_537}),
        .cmul_pp_return0__0_3({inst_n_538,inst_n_539,inst_n_540,inst_n_541}),
        .\final_mix_pipe_reg[0][11] ({inst_n_140,inst_n_141,inst_n_142,inst_n_143}),
        .\final_mix_pipe_reg[0][11]_0 ({inst_n_196,inst_n_197,inst_n_198,inst_n_199}),
        .\final_mix_pipe_reg[0][11]_1 ({inst_n_599,inst_n_600,inst_n_601,inst_n_602}),
        .\final_mix_pipe_reg[0][11]_2 ({inst_n_745,inst_n_746,inst_n_747,inst_n_748}),
        .\final_mix_pipe_reg[0][14] ({inst_n_603,inst_n_604,inst_n_605,inst_n_606}),
        .\final_mix_pipe_reg[0][14]_0 ({inst_n_749,inst_n_750,inst_n_751,inst_n_752}),
        .\final_mix_pipe_reg[0][16] ({inst_n_144,inst_n_145,inst_n_146,inst_n_147}),
        .\final_mix_pipe_reg[0][16]_0 ({inst_n_200,inst_n_201,inst_n_202,inst_n_203}),
        .\final_mix_pipe_reg[0][18] ({inst_n_148,inst_n_149,inst_n_150,inst_n_151}),
        .\final_mix_pipe_reg[0][18]_0 ({inst_n_204,inst_n_205,inst_n_206,inst_n_207}),
        .\final_mix_pipe_reg[0][20] ({inst_n_607,inst_n_608,inst_n_609,inst_n_610}),
        .\final_mix_pipe_reg[0][20]_0 ({inst_n_753,inst_n_754,inst_n_755,inst_n_756}),
        .\final_mix_pipe_reg[0][23] ({inst_n_152,inst_n_153,inst_n_154,inst_n_155}),
        .\final_mix_pipe_reg[0][23]_0 ({inst_n_208,inst_n_209,inst_n_210,inst_n_211}),
        .\final_mix_pipe_reg[0][23]_1 ({inst_n_611,inst_n_612,inst_n_613,inst_n_614}),
        .\final_mix_pipe_reg[0][23]_2 ({inst_n_757,inst_n_758,inst_n_759,inst_n_760}),
        .\final_mix_pipe_reg[0][27] ({inst_n_156,inst_n_157,inst_n_158,inst_n_159}),
        .\final_mix_pipe_reg[0][27]_0 ({inst_n_212,inst_n_213,inst_n_214,inst_n_215}),
        .\final_mix_pipe_reg[0][27]_1 ({inst_n_615,inst_n_616,inst_n_617,inst_n_618}),
        .\final_mix_pipe_reg[0][27]_2 ({inst_n_761,inst_n_762,inst_n_763,inst_n_764}),
        .\final_mix_pipe_reg[0][3] ({inst_n_132,inst_n_133,inst_n_134,inst_n_135}),
        .\final_mix_pipe_reg[0][3]_0 ({inst_n_188,inst_n_189,inst_n_190,inst_n_191}),
        .\final_mix_pipe_reg[0][3]_1 ({inst_n_592,inst_n_593,inst_n_594}),
        .\final_mix_pipe_reg[0][3]_2 ({inst_n_738,inst_n_739,inst_n_740}),
        .\final_mix_pipe_reg[0][6] ({inst_n_136,inst_n_137,inst_n_138,inst_n_139}),
        .\final_mix_pipe_reg[0][6]_0 ({inst_n_192,inst_n_193,inst_n_194,inst_n_195}),
        .\final_mix_pipe_reg[0][8] ({inst_n_595,inst_n_596,inst_n_597,inst_n_598}),
        .\final_mix_pipe_reg[0][8]_0 ({inst_n_741,inst_n_742,inst_n_743,inst_n_744}),
        .\final_mix_pipe_reg[1][29] ({\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_7 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_7 }),
        .\final_mix_pipe_reg[1][29]_0 ({\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_7 }),
        .\final_mix_pipe_reg[1][31] (\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_0 ),
        .\final_mix_pipe_reg[1][31]_0 (\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_0 ),
        .\final_mix_pipe_reg[2][27] (\u_axis_ggx_control/u_sampler/p_5_out ),
        .\final_mix_pipe_reg[2][27]_0 ({\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_7 }),
        .\final_mix_pipe_reg[2][31] (\u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_0 ),
        .\final_mix_pipe_reg[2][31]_0 (\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_0 ),
        .\final_mix_pipe_reg[3][27] (\u_axis_ggx_control/u_sampler/p_1_out ),
        .\final_mix_pipe_reg[3][27]_0 ({\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_7 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_7 }),
        .\final_mix_pipe_reg[3][31] (\u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_0 ),
        .\final_mix_pipe_reg[3][31]_0 (\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_0 ),
        .\first_mix_pipe_reg[2][27] (\u_axis_ggx_control/u_sampler/cmul_sum1_return ),
        .\first_mix_pipe_reg[2][27]_0 (\u_axis_ggx_control/u_sampler/p_9_out ),
        .\first_mix_pipe_reg[2][31] (\u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_0 ),
        .\first_mix_pipe_reg[2][31]_0 (\u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_0 ),
        .\first_mix_pipe_reg[3][11] ({inst_n_112,inst_n_113,inst_n_114,inst_n_115}),
        .\first_mix_pipe_reg[3][11]_0 ({inst_n_168,inst_n_169,inst_n_170,inst_n_171}),
        .\first_mix_pipe_reg[3][11]_1 ({inst_n_572,inst_n_573,inst_n_574,inst_n_575}),
        .\first_mix_pipe_reg[3][11]_2 ({inst_n_718,inst_n_719,inst_n_720,inst_n_721}),
        .\first_mix_pipe_reg[3][14] ({inst_n_576,inst_n_577,inst_n_578,inst_n_579}),
        .\first_mix_pipe_reg[3][14]_0 ({inst_n_722,inst_n_723,inst_n_724,inst_n_725}),
        .\first_mix_pipe_reg[3][16] ({inst_n_116,inst_n_117,inst_n_118,inst_n_119}),
        .\first_mix_pipe_reg[3][16]_0 ({inst_n_172,inst_n_173,inst_n_174,inst_n_175}),
        .\first_mix_pipe_reg[3][18] ({inst_n_120,inst_n_121,inst_n_122,inst_n_123}),
        .\first_mix_pipe_reg[3][18]_0 ({inst_n_176,inst_n_177,inst_n_178,inst_n_179}),
        .\first_mix_pipe_reg[3][20] ({inst_n_580,inst_n_581,inst_n_582,inst_n_583}),
        .\first_mix_pipe_reg[3][20]_0 ({inst_n_726,inst_n_727,inst_n_728,inst_n_729}),
        .\first_mix_pipe_reg[3][23] ({inst_n_124,inst_n_125,inst_n_126,inst_n_127}),
        .\first_mix_pipe_reg[3][23]_0 ({inst_n_180,inst_n_181,inst_n_182,inst_n_183}),
        .\first_mix_pipe_reg[3][23]_1 ({inst_n_584,inst_n_585,inst_n_586,inst_n_587}),
        .\first_mix_pipe_reg[3][23]_2 ({inst_n_730,inst_n_731,inst_n_732,inst_n_733}),
        .\first_mix_pipe_reg[3][27] ({inst_n_128,inst_n_129,inst_n_130,inst_n_131}),
        .\first_mix_pipe_reg[3][27]_0 ({inst_n_184,inst_n_185,inst_n_186,inst_n_187}),
        .\first_mix_pipe_reg[3][27]_1 ({inst_n_588,inst_n_589,inst_n_590,inst_n_591}),
        .\first_mix_pipe_reg[3][27]_2 ({inst_n_734,inst_n_735,inst_n_736,inst_n_737}),
        .\first_mix_pipe_reg[3][3] ({inst_n_104,inst_n_105,inst_n_106,inst_n_107}),
        .\first_mix_pipe_reg[3][3]_0 ({inst_n_160,inst_n_161,inst_n_162,inst_n_163}),
        .\first_mix_pipe_reg[3][3]_1 ({inst_n_565,inst_n_566,inst_n_567}),
        .\first_mix_pipe_reg[3][3]_2 ({inst_n_711,inst_n_712,inst_n_713}),
        .\first_mix_pipe_reg[3][6] ({inst_n_108,inst_n_109,inst_n_110,inst_n_111}),
        .\first_mix_pipe_reg[3][6]_0 ({inst_n_164,inst_n_165,inst_n_166,inst_n_167}),
        .\first_mix_pipe_reg[3][8] ({inst_n_568,inst_n_569,inst_n_570,inst_n_571}),
        .\first_mix_pipe_reg[3][8]_0 ({inst_n_714,inst_n_715,inst_n_716,inst_n_717}),
        .\first_mix_pipe_reg[4][29] ({\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_7 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_7 }),
        .\first_mix_pipe_reg[4][29]_0 ({\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_7 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_7 }),
        .\first_mix_pipe_reg[4][31] (\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_0 ),
        .\first_mix_pipe_reg[4][31]_0 (\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_0 ),
        .\lensq_q4_34_reg[35] ({\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_7 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_5 }),
        .\lensq_q4_34_reg[37] (\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_0 ),
        .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(\^m_axis_tkeep ),
        .m_axis_tlast(m_axis_tlast),
        .m_axis_tready(m_axis_tready),
        .m_axis_tvalid(m_axis_tvalid),
        .mul_pre_q131_q725_to_q8560_return0(inst_n_217),
        .mul_pre_q131_q725_to_q8560_return0_0({inst_n_218,inst_n_219,inst_n_220,inst_n_221}),
        .mul_pre_q131_q725_to_q8560_return0_1({inst_n_222,inst_n_223,inst_n_224,inst_n_225}),
        .mul_pre_q131_q725_to_q8560_return0_2({inst_n_226,inst_n_227,inst_n_228,inst_n_229}),
        .mul_pre_q131_q725_to_q8560_return0_3({inst_n_230,inst_n_231,inst_n_232,inst_n_233}),
        .mul_pre_q131_q725_to_q8560_return0_4({inst_n_234,inst_n_235,inst_n_236,inst_n_237}),
        .mul_pre_q131_q725_to_q8560_return0_5({inst_n_238,inst_n_239,inst_n_240,inst_n_241}),
        .mul_pre_q131_q725_to_q8560_return0_6({inst_n_242,inst_n_243,inst_n_244,inst_n_245}),
        .mul_pre_q131_q725_to_q8560_return0_7({inst_n_246,inst_n_247,inst_n_248,inst_n_249}),
        .mul_pre_q131_q725_to_q8560_return0_8({inst_n_250,inst_n_251,inst_n_252,inst_n_253}),
        .mul_pre_q131_q725_to_q8560_return0_9({inst_n_254,inst_n_255,inst_n_256,inst_n_257}),
        .\rev_in_reg[11] ({inst_n_847,inst_n_848,inst_n_849,inst_n_850}),
        .\rev_in_reg[11]_0 ({inst_n_983,inst_n_984,inst_n_985,inst_n_986}),
        .\rev_in_reg[15] (\u_axis_ggx_control/u_sampler/scram0/rev_in ),
        .\rev_in_reg[15]_0 ({inst_n_851,inst_n_852,inst_n_853,inst_n_854}),
        .\rev_in_reg[15]_1 (\u_axis_ggx_control/u_sampler/scram1/rev_in ),
        .\rev_in_reg[15]_2 ({inst_n_987,inst_n_988,inst_n_989,inst_n_990}),
        .\rev_in_reg[3] ({inst_n_823,inst_n_824,inst_n_825,inst_n_826}),
        .\rev_in_reg[3]_0 ({inst_n_959,inst_n_960,inst_n_961,inst_n_962}),
        .\rev_in_reg[7] ({inst_n_843,inst_n_844,inst_n_845,inst_n_846}),
        .\rev_in_reg[7]_0 ({inst_n_979,inst_n_980,inst_n_981,inst_n_982}),
        .s_axis_tdata(s_axis_tdata),
        .s_axis_tlast(s_axis_tlast),
        .s_axis_tready(s_axis_tready),
        .s_axis_tvalid(s_axis_tvalid),
        .\seed_pipeline_reg[0][27] (\u_axis_ggx_control/u_sampler/scram0/seed_pipeline_reg[0]_1 ),
        .\seed_pipeline_reg[0][27]_0 (\u_axis_ggx_control/u_sampler/scram1/seed_pipeline_reg[0]_0 ),
        .\sum_1_reg[27] (\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return012_out ),
        .\sum_1_reg[27]_0 (\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return012_out ),
        .\sum_1_reg[31] (\u_sampler/scram0/sum_1_reg[27]_i_1_n_0 ),
        .\sum_1_reg[31]_0 (\u_sampler/scram1/sum_1_reg[27]_i_1_n_0 ),
        .\sum_2_reg[27] (\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return08_out ),
        .\sum_2_reg[27]_0 (\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return08_out ),
        .\sum_2_reg[31] (\u_sampler/scram0/sum_2_reg[27]_i_1_n_0 ),
        .\sum_2_reg[31]_0 (\u_sampler/scram1/sum_2_reg[27]_i_1_n_0 ),
        .\sum_3_reg[27] (\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return04_out ),
        .\sum_3_reg[27]_0 (\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return04_out ),
        .\sum_3_reg[31] (\u_sampler/scram0/sum_3_reg[27]_i_1_n_0 ),
        .\sum_3_reg[31]_0 (\u_sampler/scram1/sum_3_reg[27]_i_1_n_0 ),
        .\sum_4_reg[27] (\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return0 ),
        .\sum_4_reg[27]_0 (\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return0 ),
        .\sum_4_reg[31] (\u_sampler/scram0/sum_4_reg[27]_i_1_n_0 ),
        .\sum_4_reg[31]_0 (\u_sampler/scram1/sum_4_reg[27]_i_1_n_0 ),
        .\t1an_x_reg[26] ({inst_n_258,inst_n_259,inst_n_260,inst_n_261}),
        .\t1an_x_reg[62] ({\u_basis/t1an_x_reg[62]_i_1_n_4 ,\u_basis/t1an_x_reg[62]_i_1_n_5 ,\u_basis/t1an_x_reg[62]_i_1_n_6 ,\u_basis/t1an_x_reg[62]_i_1_n_7 ,\u_basis/t1an_x_reg[58]_i_1_n_4 ,\u_basis/t1an_x_reg[58]_i_1_n_5 ,\u_basis/t1an_x_reg[58]_i_1_n_6 ,\u_basis/t1an_x_reg[58]_i_1_n_7 ,\u_basis/t1an_x_reg[54]_i_1_n_4 ,\u_basis/t1an_x_reg[54]_i_1_n_5 ,\u_basis/t1an_x_reg[54]_i_1_n_6 ,\u_basis/t1an_x_reg[54]_i_1_n_7 ,\u_basis/t1an_x_reg[50]_i_1_n_4 ,\u_basis/t1an_x_reg[50]_i_1_n_5 ,\u_basis/t1an_x_reg[50]_i_1_n_6 ,\u_basis/t1an_x_reg[50]_i_1_n_7 ,\u_basis/t1an_x_reg[46]_i_1_n_4 ,\u_basis/t1an_x_reg[46]_i_1_n_5 ,\u_basis/t1an_x_reg[46]_i_1_n_6 ,\u_basis/t1an_x_reg[46]_i_1_n_7 ,\u_basis/t1an_x_reg[42]_i_1_n_4 ,\u_basis/t1an_x_reg[42]_i_1_n_5 ,\u_basis/t1an_x_reg[42]_i_1_n_6 ,\u_basis/t1an_x_reg[42]_i_1_n_7 ,\u_basis/t1an_x_reg[38]_i_1_n_4 ,\u_basis/t1an_x_reg[38]_i_1_n_5 ,\u_basis/t1an_x_reg[38]_i_1_n_6 ,\u_basis/t1an_x_reg[38]_i_1_n_7 ,\u_basis/t1an_x_reg[34]_i_1_n_4 ,\u_basis/t1an_x_reg[34]_i_1_n_5 ,\u_basis/t1an_x_reg[34]_i_1_n_6 ,\u_basis/t1an_x_reg[34]_i_1_n_7 ,\u_basis/t1an_x_reg[30]_i_1_n_4 ,\u_basis/t1an_x_reg[30]_i_1_n_5 ,\u_basis/t1an_x_reg[30]_i_1_n_6 ,\u_basis/t1an_x_reg[30]_i_1_n_7 ,\u_basis/t1an_x_reg[26]_i_1_n_4 ,\u_basis/t1an_x_reg[26]_i_1_n_5 ,\u_basis/t1an_x_reg[26]_i_1_n_6 ,\u_basis/t1an_x_reg[26]_i_1_n_7 }),
        .\t1an_y_reg[23] (inst_n_339),
        .\t1an_y_reg[62] (\u_axis_ggx_control/u_basis/t1an_y ),
        .\t1b_x_shift_reg[39] (\u_axis_ggx_control/u_basis/round_shift_right_signed_return ),
        .\t1b_x_shift_reg[63] (\u_basis/t1b_x_shift_reg[39]_i_1_n_0 ),
        .\t1b_y_shift_reg[39] ({\u_basis/t1b_y_shift_reg[39]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_7 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_7 }),
        .\t1b_y_shift_reg[63] (\u_basis/t1b_y_shift_reg[39]_i_1_n_0 ),
        .t2a_x_reg({inst_n_340,inst_n_341,inst_n_342,inst_n_343}),
        .t2a_x_reg_0({inst_n_344,inst_n_345,inst_n_346,inst_n_347}),
        .t2a_x_reg_1({inst_n_348,inst_n_349,inst_n_350,inst_n_351}),
        .t2a_x_reg_2({inst_n_352,inst_n_353,inst_n_354,inst_n_355}),
        .t2a_x_reg_3({inst_n_356,inst_n_357,inst_n_358,inst_n_359}),
        .t2a_x_reg_4({inst_n_360,inst_n_361,inst_n_362,inst_n_363}),
        .t2a_x_reg_5({inst_n_364,inst_n_365,inst_n_366,inst_n_367}),
        .t2a_x_reg_6({inst_n_368,inst_n_369,inst_n_370,inst_n_371}),
        .t2a_x_reg_7({inst_n_372,inst_n_373,inst_n_374,inst_n_375}),
        .\t2b_x_r_reg[10] (inst_n_408),
        .\t2b_x_r_reg[39] ({\u_basis/t2b_x_r_reg[39]_i_1_n_4 ,\u_basis/t2b_x_r_reg[39]_i_1_n_5 ,\u_basis/t2b_x_r_reg[39]_i_1_n_6 ,\u_basis/t2b_x_r_reg[39]_i_1_n_7 ,\u_basis/t2b_x_r_reg[35]_i_1_n_4 ,\u_basis/t2b_x_r_reg[35]_i_1_n_5 ,\u_basis/t2b_x_r_reg[35]_i_1_n_6 ,\u_basis/t2b_x_r_reg[35]_i_1_n_7 ,\u_basis/t2b_x_r_reg[31]_i_1_n_4 ,\u_basis/t2b_x_r_reg[31]_i_1_n_5 ,\u_basis/t2b_x_r_reg[31]_i_1_n_6 ,\u_basis/t2b_x_r_reg[31]_i_1_n_7 ,\u_basis/t2b_x_r_reg[27]_i_1_n_4 ,\u_basis/t2b_x_r_reg[27]_i_1_n_5 ,\u_basis/t2b_x_r_reg[27]_i_1_n_6 ,\u_basis/t2b_x_r_reg[27]_i_1_n_7 ,\u_basis/t2b_x_r_reg[23]_i_1_n_4 ,\u_basis/t2b_x_r_reg[23]_i_1_n_5 ,\u_basis/t2b_x_r_reg[23]_i_1_n_6 ,\u_basis/t2b_x_r_reg[23]_i_1_n_7 ,\u_basis/t2b_x_r_reg[19]_i_1_n_4 ,\u_basis/t2b_x_r_reg[19]_i_1_n_5 ,\u_basis/t2b_x_r_reg[19]_i_1_n_6 ,\u_basis/t2b_x_r_reg[19]_i_1_n_7 ,\u_basis/t2b_x_r_reg[15]_i_1_n_4 ,\u_basis/t2b_x_r_reg[15]_i_1_n_5 ,\u_basis/t2b_x_r_reg[15]_i_1_n_6 ,\u_basis/t2b_x_r_reg[15]_i_1_n_7 ,\u_basis/t2b_x_r_reg[11]_i_1_n_4 ,\u_basis/t2b_x_r_reg[11]_i_1_n_5 ,\u_basis/t2b_x_r_reg[11]_i_1_n_6 }),
        .\t2b_x_r_reg[41] (\u_axis_ggx_control/u_basis/p_1_in ),
        .\t2b_x_r_reg[43] (\u_basis/t2b_x_r_reg[39]_i_1_n_0 ),
        .\t2b_x_s_reg[31] (\u_axis_ggx_control/u_basis/rnd_shift31_q241_return ),
        .\t2b_x_s_reg[33] (\u_basis/t2b_x_s_reg[31]_i_1_n_0 ),
        .t2b_y_r_reg({inst_n_40,inst_n_41,inst_n_42,inst_n_43,inst_n_44,inst_n_45,inst_n_46,inst_n_47,inst_n_48,inst_n_49,inst_n_50,inst_n_51,inst_n_52,inst_n_53,inst_n_54,inst_n_55,inst_n_56,inst_n_57,inst_n_58,inst_n_59,inst_n_60,inst_n_61,inst_n_62,inst_n_63,inst_n_64,inst_n_65,inst_n_66,inst_n_67,inst_n_68,inst_n_69,inst_n_70,inst_n_71}),
        .t2b_y_r_reg_0(inst_n_409),
        .\t2b_y_s_reg[31] ({\u_basis/t2b_y_s_reg[31]_i_1_n_4 ,\u_basis/t2b_y_s_reg[31]_i_1_n_5 ,\u_basis/t2b_y_s_reg[31]_i_1_n_6 ,\u_basis/t2b_y_s_reg[31]_i_1_n_7 ,\u_basis/t2b_y_s_reg[27]_i_1_n_4 ,\u_basis/t2b_y_s_reg[27]_i_1_n_5 ,\u_basis/t2b_y_s_reg[27]_i_1_n_6 ,\u_basis/t2b_y_s_reg[27]_i_1_n_7 ,\u_basis/t2b_y_s_reg[23]_i_1_n_4 ,\u_basis/t2b_y_s_reg[23]_i_1_n_5 ,\u_basis/t2b_y_s_reg[23]_i_1_n_6 ,\u_basis/t2b_y_s_reg[23]_i_1_n_7 ,\u_basis/t2b_y_s_reg[19]_i_1_n_4 ,\u_basis/t2b_y_s_reg[19]_i_1_n_5 ,\u_basis/t2b_y_s_reg[19]_i_1_n_6 ,\u_basis/t2b_y_s_reg[19]_i_1_n_7 ,\u_basis/t2b_y_s_reg[15]_i_1_n_4 ,\u_basis/t2b_y_s_reg[15]_i_1_n_5 ,\u_basis/t2b_y_s_reg[15]_i_1_n_6 ,\u_basis/t2b_y_s_reg[15]_i_1_n_7 ,\u_basis/t2b_y_s_reg[11]_i_1_n_4 ,\u_basis/t2b_y_s_reg[11]_i_1_n_5 ,\u_basis/t2b_y_s_reg[11]_i_1_n_6 ,\u_basis/t2b_y_s_reg[11]_i_1_n_7 ,\u_basis/t2b_y_s_reg[7]_i_1_n_4 ,\u_basis/t2b_y_s_reg[7]_i_1_n_5 ,\u_basis/t2b_y_s_reg[7]_i_1_n_6 ,\u_basis/t2b_y_s_reg[7]_i_1_n_7 ,\u_basis/t2b_y_s_reg[3]_i_1_n_4 ,\u_basis/t2b_y_s_reg[3]_i_1_n_5 ,\u_basis/t2b_y_s_reg[3]_i_1_n_6 ,\u_basis/t2b_y_s_reg[3]_i_1_n_7 }),
        .\t2b_y_s_reg[33] (\u_basis/t2b_y_s_reg[31]_i_1_n_0 ),
        .t2b_z_r_reg({inst_n_72,inst_n_73,inst_n_74,inst_n_75,inst_n_76,inst_n_77,inst_n_78,inst_n_79,inst_n_80,inst_n_81,inst_n_82,inst_n_83,inst_n_84,inst_n_85,inst_n_86,inst_n_87,inst_n_88,inst_n_89,inst_n_90,inst_n_91,inst_n_92,inst_n_93,inst_n_94,inst_n_95,inst_n_96,inst_n_97,inst_n_98,inst_n_99,inst_n_100,inst_n_101,inst_n_102,inst_n_103}),
        .t2b_z_r_reg_0(inst_n_410),
        .\t2b_z_s_reg[31] ({\u_basis/t2b_z_s_reg[31]_i_1_n_4 ,\u_basis/t2b_z_s_reg[31]_i_1_n_5 ,\u_basis/t2b_z_s_reg[31]_i_1_n_6 ,\u_basis/t2b_z_s_reg[31]_i_1_n_7 ,\u_basis/t2b_z_s_reg[27]_i_1_n_4 ,\u_basis/t2b_z_s_reg[27]_i_1_n_5 ,\u_basis/t2b_z_s_reg[27]_i_1_n_6 ,\u_basis/t2b_z_s_reg[27]_i_1_n_7 ,\u_basis/t2b_z_s_reg[23]_i_1_n_4 ,\u_basis/t2b_z_s_reg[23]_i_1_n_5 ,\u_basis/t2b_z_s_reg[23]_i_1_n_6 ,\u_basis/t2b_z_s_reg[23]_i_1_n_7 ,\u_basis/t2b_z_s_reg[19]_i_1_n_4 ,\u_basis/t2b_z_s_reg[19]_i_1_n_5 ,\u_basis/t2b_z_s_reg[19]_i_1_n_6 ,\u_basis/t2b_z_s_reg[19]_i_1_n_7 ,\u_basis/t2b_z_s_reg[15]_i_1_n_4 ,\u_basis/t2b_z_s_reg[15]_i_1_n_5 ,\u_basis/t2b_z_s_reg[15]_i_1_n_6 ,\u_basis/t2b_z_s_reg[15]_i_1_n_7 ,\u_basis/t2b_z_s_reg[11]_i_1_n_4 ,\u_basis/t2b_z_s_reg[11]_i_1_n_5 ,\u_basis/t2b_z_s_reg[11]_i_1_n_6 ,\u_basis/t2b_z_s_reg[11]_i_1_n_7 ,\u_basis/t2b_z_s_reg[7]_i_1_n_4 ,\u_basis/t2b_z_s_reg[7]_i_1_n_5 ,\u_basis/t2b_z_s_reg[7]_i_1_n_6 ,\u_basis/t2b_z_s_reg[7]_i_1_n_7 ,\u_basis/t2b_z_s_reg[3]_i_1_n_4 ,\u_basis/t2b_z_s_reg[3]_i_1_n_5 ,\u_basis/t2b_z_s_reg[3]_i_1_n_6 ,\u_basis/t2b_z_s_reg[3]_i_1_n_7 }),
        .\t2b_z_s_reg[33] (\u_basis/t2b_z_s_reg[31]_i_1_n_0 ),
        .x2_reg({inst_n_411,inst_n_412,inst_n_413,inst_n_414}),
        .x2_reg_0({inst_n_415,inst_n_416,inst_n_417,inst_n_418}),
        .x2_reg_1({inst_n_419,inst_n_420,inst_n_421,inst_n_422}),
        .x2_reg_2({inst_n_423,inst_n_424,inst_n_425,inst_n_426}),
        .x2_reg_3({inst_n_427,inst_n_428,inst_n_429,inst_n_430}),
        .x2_reg_4({inst_n_431,inst_n_432,inst_n_433,inst_n_434}),
        .x2_reg_5({inst_n_435,inst_n_436,inst_n_437,inst_n_438}),
        .x2_reg_6({inst_n_439,inst_n_440,inst_n_441,inst_n_442}),
        .x2_reg_7({inst_n_443,inst_n_444,inst_n_445,inst_n_446}),
        .\xy2_sum_reg[11] ({inst_n_491,inst_n_492,inst_n_493,inst_n_494}),
        .\xy2_sum_reg[15] ({inst_n_495,inst_n_496,inst_n_497,inst_n_498}),
        .\xy2_sum_reg[19] ({inst_n_499,inst_n_500,inst_n_501,inst_n_502}),
        .\xy2_sum_reg[23] ({inst_n_503,inst_n_504,inst_n_505,inst_n_506}),
        .\xy2_sum_reg[27] ({inst_n_507,inst_n_508,inst_n_509,inst_n_510}),
        .\xy2_sum_reg[31] ({inst_n_511,inst_n_512,inst_n_513,inst_n_514}),
        .\xy2_sum_reg[35] (\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum ),
        .\xy2_sum_reg[35]_0 ({inst_n_515,inst_n_516,inst_n_517,inst_n_518}),
        .\xy2_sum_reg[35]_1 (\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in ),
        .\xy2_sum_reg[36] (\u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_0 ),
        .\xy2_sum_reg[3] ({inst_n_483,inst_n_484,inst_n_485,inst_n_486}),
        .\xy2_sum_reg[7] ({inst_n_487,inst_n_488,inst_n_489,inst_n_490}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [11:8]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_7 }),
        .S({inst_n_491,inst_n_492,inst_n_493,inst_n_494}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[11]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [15:12]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_7 }),
        .S({inst_n_495,inst_n_496,inst_n_497,inst_n_498}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[15]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [19:16]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_7 }),
        .S({inst_n_499,inst_n_500,inst_n_501,inst_n_502}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[19]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [23:20]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_7 }),
        .S({inst_n_503,inst_n_504,inst_n_505,inst_n_506}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[23]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [27:24]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_7 }),
        .S({inst_n_507,inst_n_508,inst_n_509,inst_n_510}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[27]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [31:28]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_7 }),
        .S({inst_n_511,inst_n_512,inst_n_513,inst_n_514}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[31]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [35:32]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[35]_i_1_n_7 }),
        .S({inst_n_515,inst_n_516,inst_n_517,inst_n_518}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [3:0]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_5 ,\NLW_u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_O_UNCONNECTED [1:0]}),
        .S({inst_n_483,inst_n_484,inst_n_485,inst_n_486}));
  CARRY4 \u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1 
       (.CI(\u_basis/normalize_warped_view/lensq_q4_34_reg[3]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_0 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_1 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_2 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_basis/normalize_warped_view/xy2_sum [7:4]),
        .O({\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_4 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_5 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_6 ,\u_basis/normalize_warped_view/lensq_q4_34_reg[7]_i_1_n_7 }),
        .S({inst_n_487,inst_n_488,inst_n_489,inst_n_490}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_24,inst_n_25,inst_n_26,inst_n_27}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [11:8]),
        .S({inst_n_419,inst_n_420,inst_n_421,inst_n_422}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[11]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_20,inst_n_21,inst_n_22,inst_n_23}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [15:12]),
        .S({inst_n_423,inst_n_424,inst_n_425,inst_n_426}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[15]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_16,inst_n_17,inst_n_18,inst_n_19}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [19:16]),
        .S({inst_n_427,inst_n_428,inst_n_429,inst_n_430}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[19]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_12,inst_n_13,inst_n_14,inst_n_15}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [23:20]),
        .S({inst_n_431,inst_n_432,inst_n_433,inst_n_434}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[23]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_8,inst_n_9,inst_n_10,inst_n_11}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [27:24]),
        .S({inst_n_435,inst_n_436,inst_n_437,inst_n_438}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[27]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_4,inst_n_5,inst_n_6,inst_n_7}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [31:28]),
        .S({inst_n_439,inst_n_440,inst_n_441,inst_n_442}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[31]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[35]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_0,inst_n_1,inst_n_2,inst_n_3}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [35:32]),
        .S({inst_n_443,inst_n_444,inst_n_445,inst_n_446}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_32,inst_n_33,inst_n_34,inst_n_35}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [3:0]),
        .S({inst_n_411,inst_n_412,inst_n_413,inst_n_414}));
  CARRY4 \u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1 
       (.CI(\u_basis/normalize_warped_view/xy2_sum_reg[3]_i_1_n_0 ),
        .CO({\u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_0 ,\u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_1 ,\u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_2 ,\u_basis/normalize_warped_view/xy2_sum_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_28,inst_n_29,inst_n_30,inst_n_31}),
        .O(\u_axis_ggx_control/u_basis/normalize_warped_view/p_1_in [7:4]),
        .S({inst_n_415,inst_n_416,inst_n_417,inst_n_418}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[26]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t1an_x_reg[26]_i_1_n_0 ,\u_basis/t1an_x_reg[26]_i_1_n_1 ,\u_basis/t1an_x_reg[26]_i_1_n_2 ,\u_basis/t1an_x_reg[26]_i_1_n_3 }),
        .CYINIT(inst_n_217),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[26]_i_1_n_4 ,\u_basis/t1an_x_reg[26]_i_1_n_5 ,\u_basis/t1an_x_reg[26]_i_1_n_6 ,\u_basis/t1an_x_reg[26]_i_1_n_7 }),
        .S({inst_n_218,inst_n_219,inst_n_220,inst_n_221}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[30]_i_1 
       (.CI(\u_basis/t1an_x_reg[26]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[30]_i_1_n_0 ,\u_basis/t1an_x_reg[30]_i_1_n_1 ,\u_basis/t1an_x_reg[30]_i_1_n_2 ,\u_basis/t1an_x_reg[30]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[30]_i_1_n_4 ,\u_basis/t1an_x_reg[30]_i_1_n_5 ,\u_basis/t1an_x_reg[30]_i_1_n_6 ,\u_basis/t1an_x_reg[30]_i_1_n_7 }),
        .S({inst_n_222,inst_n_223,inst_n_224,inst_n_225}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[34]_i_1 
       (.CI(\u_basis/t1an_x_reg[30]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[34]_i_1_n_0 ,\u_basis/t1an_x_reg[34]_i_1_n_1 ,\u_basis/t1an_x_reg[34]_i_1_n_2 ,\u_basis/t1an_x_reg[34]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[34]_i_1_n_4 ,\u_basis/t1an_x_reg[34]_i_1_n_5 ,\u_basis/t1an_x_reg[34]_i_1_n_6 ,\u_basis/t1an_x_reg[34]_i_1_n_7 }),
        .S({inst_n_226,inst_n_227,inst_n_228,inst_n_229}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[38]_i_1 
       (.CI(\u_basis/t1an_x_reg[34]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[38]_i_1_n_0 ,\u_basis/t1an_x_reg[38]_i_1_n_1 ,\u_basis/t1an_x_reg[38]_i_1_n_2 ,\u_basis/t1an_x_reg[38]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[38]_i_1_n_4 ,\u_basis/t1an_x_reg[38]_i_1_n_5 ,\u_basis/t1an_x_reg[38]_i_1_n_6 ,\u_basis/t1an_x_reg[38]_i_1_n_7 }),
        .S({inst_n_230,inst_n_231,inst_n_232,inst_n_233}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[42]_i_1 
       (.CI(\u_basis/t1an_x_reg[38]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[42]_i_1_n_0 ,\u_basis/t1an_x_reg[42]_i_1_n_1 ,\u_basis/t1an_x_reg[42]_i_1_n_2 ,\u_basis/t1an_x_reg[42]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[42]_i_1_n_4 ,\u_basis/t1an_x_reg[42]_i_1_n_5 ,\u_basis/t1an_x_reg[42]_i_1_n_6 ,\u_basis/t1an_x_reg[42]_i_1_n_7 }),
        .S({inst_n_234,inst_n_235,inst_n_236,inst_n_237}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[46]_i_1 
       (.CI(\u_basis/t1an_x_reg[42]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[46]_i_1_n_0 ,\u_basis/t1an_x_reg[46]_i_1_n_1 ,\u_basis/t1an_x_reg[46]_i_1_n_2 ,\u_basis/t1an_x_reg[46]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[46]_i_1_n_4 ,\u_basis/t1an_x_reg[46]_i_1_n_5 ,\u_basis/t1an_x_reg[46]_i_1_n_6 ,\u_basis/t1an_x_reg[46]_i_1_n_7 }),
        .S({inst_n_238,inst_n_239,inst_n_240,inst_n_241}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[50]_i_1 
       (.CI(\u_basis/t1an_x_reg[46]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[50]_i_1_n_0 ,\u_basis/t1an_x_reg[50]_i_1_n_1 ,\u_basis/t1an_x_reg[50]_i_1_n_2 ,\u_basis/t1an_x_reg[50]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[50]_i_1_n_4 ,\u_basis/t1an_x_reg[50]_i_1_n_5 ,\u_basis/t1an_x_reg[50]_i_1_n_6 ,\u_basis/t1an_x_reg[50]_i_1_n_7 }),
        .S({inst_n_242,inst_n_243,inst_n_244,inst_n_245}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[54]_i_1 
       (.CI(\u_basis/t1an_x_reg[50]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[54]_i_1_n_0 ,\u_basis/t1an_x_reg[54]_i_1_n_1 ,\u_basis/t1an_x_reg[54]_i_1_n_2 ,\u_basis/t1an_x_reg[54]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[54]_i_1_n_4 ,\u_basis/t1an_x_reg[54]_i_1_n_5 ,\u_basis/t1an_x_reg[54]_i_1_n_6 ,\u_basis/t1an_x_reg[54]_i_1_n_7 }),
        .S({inst_n_246,inst_n_247,inst_n_248,inst_n_249}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[58]_i_1 
       (.CI(\u_basis/t1an_x_reg[54]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[58]_i_1_n_0 ,\u_basis/t1an_x_reg[58]_i_1_n_1 ,\u_basis/t1an_x_reg[58]_i_1_n_2 ,\u_basis/t1an_x_reg[58]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[58]_i_1_n_4 ,\u_basis/t1an_x_reg[58]_i_1_n_5 ,\u_basis/t1an_x_reg[58]_i_1_n_6 ,\u_basis/t1an_x_reg[58]_i_1_n_7 }),
        .S({inst_n_250,inst_n_251,inst_n_252,inst_n_253}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t1an_x_reg[62]_i_1 
       (.CI(\u_basis/t1an_x_reg[58]_i_1_n_0 ),
        .CO({\u_basis/t1an_x_reg[62]_i_1_n_0 ,\u_basis/t1an_x_reg[62]_i_1_n_1 ,\u_basis/t1an_x_reg[62]_i_1_n_2 ,\u_basis/t1an_x_reg[62]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1an_x_reg[62]_i_1_n_4 ,\u_basis/t1an_x_reg[62]_i_1_n_5 ,\u_basis/t1an_x_reg[62]_i_1_n_6 ,\u_basis/t1an_x_reg[62]_i_1_n_7 }),
        .S({inst_n_254,inst_n_255,inst_n_256,inst_n_257}));
  CARRY4 \u_basis/t1b_x_shift_reg[11]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[7]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[11]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[11]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[11]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [11:8]),
        .S({inst_n_290,inst_n_291,inst_n_292,inst_n_293}));
  CARRY4 \u_basis/t1b_x_shift_reg[15]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[15]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[15]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[15]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [15:12]),
        .S({inst_n_286,inst_n_287,inst_n_288,inst_n_289}));
  CARRY4 \u_basis/t1b_x_shift_reg[19]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[19]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[19]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[19]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [19:16]),
        .S({inst_n_282,inst_n_283,inst_n_284,inst_n_285}));
  CARRY4 \u_basis/t1b_x_shift_reg[23]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[23]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[23]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[23]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [23:20]),
        .S({inst_n_278,inst_n_279,inst_n_280,inst_n_281}));
  CARRY4 \u_basis/t1b_x_shift_reg[27]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[27]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[27]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[27]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [27:24]),
        .S({inst_n_274,inst_n_275,inst_n_276,inst_n_277}));
  CARRY4 \u_basis/t1b_x_shift_reg[31]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[31]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[31]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[31]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [31:28]),
        .S({inst_n_270,inst_n_271,inst_n_272,inst_n_273}));
  CARRY4 \u_basis/t1b_x_shift_reg[35]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[31]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[35]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[35]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[35]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[35]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [35:32]),
        .S({inst_n_266,inst_n_267,inst_n_268,inst_n_269}));
  CARRY4 \u_basis/t1b_x_shift_reg[39]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[35]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[39]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[39]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[39]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[39]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [39:36]),
        .S({inst_n_262,inst_n_263,inst_n_264,inst_n_265}));
  CARRY4 \u_basis/t1b_x_shift_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t1b_x_shift_reg[3]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[3]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[3]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,inst_n_298}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [3:0]),
        .S({inst_n_258,inst_n_259,inst_n_260,inst_n_261}));
  CARRY4 \u_basis/t1b_x_shift_reg[7]_i_1 
       (.CI(\u_basis/t1b_x_shift_reg[3]_i_1_n_0 ),
        .CO({\u_basis/t1b_x_shift_reg[7]_i_1_n_0 ,\u_basis/t1b_x_shift_reg[7]_i_1_n_1 ,\u_basis/t1b_x_shift_reg[7]_i_1_n_2 ,\u_basis/t1b_x_shift_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/round_shift_right_signed_return [7:4]),
        .S({inst_n_294,inst_n_295,inst_n_296,inst_n_297}));
  CARRY4 \u_basis/t1b_y_shift_reg[11]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[7]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[11]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[11]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[11]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [34:31]));
  CARRY4 \u_basis/t1b_y_shift_reg[15]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[15]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[15]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[15]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [38:35]));
  CARRY4 \u_basis/t1b_y_shift_reg[19]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[19]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[19]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[19]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [42:39]));
  CARRY4 \u_basis/t1b_y_shift_reg[23]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[23]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[23]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[23]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [46:43]));
  CARRY4 \u_basis/t1b_y_shift_reg[27]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[27]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[27]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[27]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [50:47]));
  CARRY4 \u_basis/t1b_y_shift_reg[31]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[31]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[31]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[31]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [54:51]));
  CARRY4 \u_basis/t1b_y_shift_reg[35]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[31]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[35]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[35]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[35]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [58:55]));
  CARRY4 \u_basis/t1b_y_shift_reg[39]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[35]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[39]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[39]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[39]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [62:59]));
  CARRY4 \u_basis/t1b_y_shift_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t1b_y_shift_reg[3]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,\u_axis_ggx_control/u_basis/t1an_y [23]}),
        .O({\u_basis/t1b_y_shift_reg[3]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[3]_i_1_n_7 }),
        .S({\u_axis_ggx_control/u_basis/t1an_y [26:24],inst_n_339}));
  CARRY4 \u_basis/t1b_y_shift_reg[7]_i_1 
       (.CI(\u_basis/t1b_y_shift_reg[3]_i_1_n_0 ),
        .CO({\u_basis/t1b_y_shift_reg[7]_i_1_n_0 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_1 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_2 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t1b_y_shift_reg[7]_i_1_n_4 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_5 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_6 ,\u_basis/t1b_y_shift_reg[7]_i_1_n_7 }),
        .S(\u_axis_ggx_control/u_basis/t1an_y [30:27]));
  CARRY4 \u_basis/t2b_x_r_reg[11]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[11]_i_2_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[11]_i_1_n_0 ,\u_basis/t2b_x_r_reg[11]_i_1_n_1 ,\u_basis/t2b_x_r_reg[11]_i_1_n_2 ,\u_basis/t2b_x_r_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[11]_i_1_n_4 ,\u_basis/t2b_x_r_reg[11]_i_1_n_5 ,\u_basis/t2b_x_r_reg[11]_i_1_n_6 ,\NLW_u_basis/t2b_x_r_reg[11]_i_1_O_UNCONNECTED [0]}),
        .S({inst_n_344,inst_n_345,inst_n_346,inst_n_347}));
  CARRY4 \u_basis/t2b_x_r_reg[11]_i_2 
       (.CI(\u_basis/t2b_x_r_reg[11]_i_7_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[11]_i_2_n_0 ,\u_basis/t2b_x_r_reg[11]_i_2_n_1 ,\u_basis/t2b_x_r_reg[11]_i_2_n_2 ,\u_basis/t2b_x_r_reg[11]_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\NLW_u_basis/t2b_x_r_reg[11]_i_2_O_UNCONNECTED [3:0]),
        .S({inst_n_340,inst_n_341,inst_n_342,inst_n_343}));
  CARRY4 \u_basis/t2b_x_r_reg[11]_i_7 
       (.CI(1'b0),
        .CO({\u_basis/t2b_x_r_reg[11]_i_7_n_0 ,\u_basis/t2b_x_r_reg[11]_i_7_n_1 ,\u_basis/t2b_x_r_reg[11]_i_7_n_2 ,\u_basis/t2b_x_r_reg[11]_i_7_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b1}),
        .O(\NLW_u_basis/t2b_x_r_reg[11]_i_7_O_UNCONNECTED [3:0]),
        .S({inst_n_36,inst_n_37,inst_n_38,inst_n_39}));
  CARRY4 \u_basis/t2b_x_r_reg[15]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[15]_i_1_n_0 ,\u_basis/t2b_x_r_reg[15]_i_1_n_1 ,\u_basis/t2b_x_r_reg[15]_i_1_n_2 ,\u_basis/t2b_x_r_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[15]_i_1_n_4 ,\u_basis/t2b_x_r_reg[15]_i_1_n_5 ,\u_basis/t2b_x_r_reg[15]_i_1_n_6 ,\u_basis/t2b_x_r_reg[15]_i_1_n_7 }),
        .S({inst_n_348,inst_n_349,inst_n_350,inst_n_351}));
  CARRY4 \u_basis/t2b_x_r_reg[19]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[19]_i_1_n_0 ,\u_basis/t2b_x_r_reg[19]_i_1_n_1 ,\u_basis/t2b_x_r_reg[19]_i_1_n_2 ,\u_basis/t2b_x_r_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[19]_i_1_n_4 ,\u_basis/t2b_x_r_reg[19]_i_1_n_5 ,\u_basis/t2b_x_r_reg[19]_i_1_n_6 ,\u_basis/t2b_x_r_reg[19]_i_1_n_7 }),
        .S({inst_n_352,inst_n_353,inst_n_354,inst_n_355}));
  CARRY4 \u_basis/t2b_x_r_reg[23]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[23]_i_1_n_0 ,\u_basis/t2b_x_r_reg[23]_i_1_n_1 ,\u_basis/t2b_x_r_reg[23]_i_1_n_2 ,\u_basis/t2b_x_r_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[23]_i_1_n_4 ,\u_basis/t2b_x_r_reg[23]_i_1_n_5 ,\u_basis/t2b_x_r_reg[23]_i_1_n_6 ,\u_basis/t2b_x_r_reg[23]_i_1_n_7 }),
        .S({inst_n_356,inst_n_357,inst_n_358,inst_n_359}));
  CARRY4 \u_basis/t2b_x_r_reg[27]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[27]_i_1_n_0 ,\u_basis/t2b_x_r_reg[27]_i_1_n_1 ,\u_basis/t2b_x_r_reg[27]_i_1_n_2 ,\u_basis/t2b_x_r_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[27]_i_1_n_4 ,\u_basis/t2b_x_r_reg[27]_i_1_n_5 ,\u_basis/t2b_x_r_reg[27]_i_1_n_6 ,\u_basis/t2b_x_r_reg[27]_i_1_n_7 }),
        .S({inst_n_360,inst_n_361,inst_n_362,inst_n_363}));
  CARRY4 \u_basis/t2b_x_r_reg[31]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[31]_i_1_n_0 ,\u_basis/t2b_x_r_reg[31]_i_1_n_1 ,\u_basis/t2b_x_r_reg[31]_i_1_n_2 ,\u_basis/t2b_x_r_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[31]_i_1_n_4 ,\u_basis/t2b_x_r_reg[31]_i_1_n_5 ,\u_basis/t2b_x_r_reg[31]_i_1_n_6 ,\u_basis/t2b_x_r_reg[31]_i_1_n_7 }),
        .S({inst_n_364,inst_n_365,inst_n_366,inst_n_367}));
  CARRY4 \u_basis/t2b_x_r_reg[35]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[31]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[35]_i_1_n_0 ,\u_basis/t2b_x_r_reg[35]_i_1_n_1 ,\u_basis/t2b_x_r_reg[35]_i_1_n_2 ,\u_basis/t2b_x_r_reg[35]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[35]_i_1_n_4 ,\u_basis/t2b_x_r_reg[35]_i_1_n_5 ,\u_basis/t2b_x_r_reg[35]_i_1_n_6 ,\u_basis/t2b_x_r_reg[35]_i_1_n_7 }),
        .S({inst_n_368,inst_n_369,inst_n_370,inst_n_371}));
  CARRY4 \u_basis/t2b_x_r_reg[39]_i_1 
       (.CI(\u_basis/t2b_x_r_reg[35]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_r_reg[39]_i_1_n_0 ,\u_basis/t2b_x_r_reg[39]_i_1_n_1 ,\u_basis/t2b_x_r_reg[39]_i_1_n_2 ,\u_basis/t2b_x_r_reg[39]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_x_r_reg[39]_i_1_n_4 ,\u_basis/t2b_x_r_reg[39]_i_1_n_5 ,\u_basis/t2b_x_r_reg[39]_i_1_n_6 ,\u_basis/t2b_x_r_reg[39]_i_1_n_7 }),
        .S({inst_n_372,inst_n_373,inst_n_374,inst_n_375}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[11]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[7]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[11]_i_1_n_0 ,\u_basis/t2b_x_s_reg[11]_i_1_n_1 ,\u_basis/t2b_x_s_reg[11]_i_1_n_2 ,\u_basis/t2b_x_s_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [11:8]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [11:8]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[15]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[15]_i_1_n_0 ,\u_basis/t2b_x_s_reg[15]_i_1_n_1 ,\u_basis/t2b_x_s_reg[15]_i_1_n_2 ,\u_basis/t2b_x_s_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [15:12]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [15:12]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[19]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[19]_i_1_n_0 ,\u_basis/t2b_x_s_reg[19]_i_1_n_1 ,\u_basis/t2b_x_s_reg[19]_i_1_n_2 ,\u_basis/t2b_x_s_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [19:16]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [19:16]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[23]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[23]_i_1_n_0 ,\u_basis/t2b_x_s_reg[23]_i_1_n_1 ,\u_basis/t2b_x_s_reg[23]_i_1_n_2 ,\u_basis/t2b_x_s_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [23:20]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [23:20]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[27]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[27]_i_1_n_0 ,\u_basis/t2b_x_s_reg[27]_i_1_n_1 ,\u_basis/t2b_x_s_reg[27]_i_1_n_2 ,\u_basis/t2b_x_s_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [27:24]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [27:24]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[31]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[31]_i_1_n_0 ,\u_basis/t2b_x_s_reg[31]_i_1_n_1 ,\u_basis/t2b_x_s_reg[31]_i_1_n_2 ,\u_basis/t2b_x_s_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [31:28]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [31:28]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t2b_x_s_reg[3]_i_1_n_0 ,\u_basis/t2b_x_s_reg[3]_i_1_n_1 ,\u_basis/t2b_x_s_reg[3]_i_1_n_2 ,\u_basis/t2b_x_s_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,\u_axis_ggx_control/u_basis/p_1_in [0]}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [3:0]),
        .S({\u_axis_ggx_control/u_basis/p_1_in [3:1],inst_n_408}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_x_s_reg[7]_i_1 
       (.CI(\u_basis/t2b_x_s_reg[3]_i_1_n_0 ),
        .CO({\u_basis/t2b_x_s_reg[7]_i_1_n_0 ,\u_basis/t2b_x_s_reg[7]_i_1_n_1 ,\u_basis/t2b_x_s_reg[7]_i_1_n_2 ,\u_basis/t2b_x_s_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_basis/rnd_shift31_q241_return [7:4]),
        .S(\u_axis_ggx_control/u_basis/p_1_in [7:4]));
  CARRY4 \u_basis/t2b_y_s_reg[11]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[7]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[11]_i_1_n_0 ,\u_basis/t2b_y_s_reg[11]_i_1_n_1 ,\u_basis/t2b_y_s_reg[11]_i_1_n_2 ,\u_basis/t2b_y_s_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[11]_i_1_n_4 ,\u_basis/t2b_y_s_reg[11]_i_1_n_5 ,\u_basis/t2b_y_s_reg[11]_i_1_n_6 ,\u_basis/t2b_y_s_reg[11]_i_1_n_7 }),
        .S({inst_n_60,inst_n_61,inst_n_62,inst_n_63}));
  CARRY4 \u_basis/t2b_y_s_reg[15]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[15]_i_1_n_0 ,\u_basis/t2b_y_s_reg[15]_i_1_n_1 ,\u_basis/t2b_y_s_reg[15]_i_1_n_2 ,\u_basis/t2b_y_s_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[15]_i_1_n_4 ,\u_basis/t2b_y_s_reg[15]_i_1_n_5 ,\u_basis/t2b_y_s_reg[15]_i_1_n_6 ,\u_basis/t2b_y_s_reg[15]_i_1_n_7 }),
        .S({inst_n_56,inst_n_57,inst_n_58,inst_n_59}));
  CARRY4 \u_basis/t2b_y_s_reg[19]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[19]_i_1_n_0 ,\u_basis/t2b_y_s_reg[19]_i_1_n_1 ,\u_basis/t2b_y_s_reg[19]_i_1_n_2 ,\u_basis/t2b_y_s_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[19]_i_1_n_4 ,\u_basis/t2b_y_s_reg[19]_i_1_n_5 ,\u_basis/t2b_y_s_reg[19]_i_1_n_6 ,\u_basis/t2b_y_s_reg[19]_i_1_n_7 }),
        .S({inst_n_52,inst_n_53,inst_n_54,inst_n_55}));
  CARRY4 \u_basis/t2b_y_s_reg[23]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[23]_i_1_n_0 ,\u_basis/t2b_y_s_reg[23]_i_1_n_1 ,\u_basis/t2b_y_s_reg[23]_i_1_n_2 ,\u_basis/t2b_y_s_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[23]_i_1_n_4 ,\u_basis/t2b_y_s_reg[23]_i_1_n_5 ,\u_basis/t2b_y_s_reg[23]_i_1_n_6 ,\u_basis/t2b_y_s_reg[23]_i_1_n_7 }),
        .S({inst_n_48,inst_n_49,inst_n_50,inst_n_51}));
  CARRY4 \u_basis/t2b_y_s_reg[27]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[27]_i_1_n_0 ,\u_basis/t2b_y_s_reg[27]_i_1_n_1 ,\u_basis/t2b_y_s_reg[27]_i_1_n_2 ,\u_basis/t2b_y_s_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[27]_i_1_n_4 ,\u_basis/t2b_y_s_reg[27]_i_1_n_5 ,\u_basis/t2b_y_s_reg[27]_i_1_n_6 ,\u_basis/t2b_y_s_reg[27]_i_1_n_7 }),
        .S({inst_n_44,inst_n_45,inst_n_46,inst_n_47}));
  CARRY4 \u_basis/t2b_y_s_reg[31]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[31]_i_1_n_0 ,\u_basis/t2b_y_s_reg[31]_i_1_n_1 ,\u_basis/t2b_y_s_reg[31]_i_1_n_2 ,\u_basis/t2b_y_s_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[31]_i_1_n_4 ,\u_basis/t2b_y_s_reg[31]_i_1_n_5 ,\u_basis/t2b_y_s_reg[31]_i_1_n_6 ,\u_basis/t2b_y_s_reg[31]_i_1_n_7 }),
        .S({inst_n_40,inst_n_41,inst_n_42,inst_n_43}));
  CARRY4 \u_basis/t2b_y_s_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t2b_y_s_reg[3]_i_1_n_0 ,\u_basis/t2b_y_s_reg[3]_i_1_n_1 ,\u_basis/t2b_y_s_reg[3]_i_1_n_2 ,\u_basis/t2b_y_s_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,inst_n_71}),
        .O({\u_basis/t2b_y_s_reg[3]_i_1_n_4 ,\u_basis/t2b_y_s_reg[3]_i_1_n_5 ,\u_basis/t2b_y_s_reg[3]_i_1_n_6 ,\u_basis/t2b_y_s_reg[3]_i_1_n_7 }),
        .S({inst_n_68,inst_n_69,inst_n_70,inst_n_409}));
  CARRY4 \u_basis/t2b_y_s_reg[7]_i_1 
       (.CI(\u_basis/t2b_y_s_reg[3]_i_1_n_0 ),
        .CO({\u_basis/t2b_y_s_reg[7]_i_1_n_0 ,\u_basis/t2b_y_s_reg[7]_i_1_n_1 ,\u_basis/t2b_y_s_reg[7]_i_1_n_2 ,\u_basis/t2b_y_s_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_y_s_reg[7]_i_1_n_4 ,\u_basis/t2b_y_s_reg[7]_i_1_n_5 ,\u_basis/t2b_y_s_reg[7]_i_1_n_6 ,\u_basis/t2b_y_s_reg[7]_i_1_n_7 }),
        .S({inst_n_64,inst_n_65,inst_n_66,inst_n_67}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[11]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[7]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[11]_i_1_n_0 ,\u_basis/t2b_z_s_reg[11]_i_1_n_1 ,\u_basis/t2b_z_s_reg[11]_i_1_n_2 ,\u_basis/t2b_z_s_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[11]_i_1_n_4 ,\u_basis/t2b_z_s_reg[11]_i_1_n_5 ,\u_basis/t2b_z_s_reg[11]_i_1_n_6 ,\u_basis/t2b_z_s_reg[11]_i_1_n_7 }),
        .S({inst_n_92,inst_n_93,inst_n_94,inst_n_95}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[15]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[11]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[15]_i_1_n_0 ,\u_basis/t2b_z_s_reg[15]_i_1_n_1 ,\u_basis/t2b_z_s_reg[15]_i_1_n_2 ,\u_basis/t2b_z_s_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[15]_i_1_n_4 ,\u_basis/t2b_z_s_reg[15]_i_1_n_5 ,\u_basis/t2b_z_s_reg[15]_i_1_n_6 ,\u_basis/t2b_z_s_reg[15]_i_1_n_7 }),
        .S({inst_n_88,inst_n_89,inst_n_90,inst_n_91}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[19]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[15]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[19]_i_1_n_0 ,\u_basis/t2b_z_s_reg[19]_i_1_n_1 ,\u_basis/t2b_z_s_reg[19]_i_1_n_2 ,\u_basis/t2b_z_s_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[19]_i_1_n_4 ,\u_basis/t2b_z_s_reg[19]_i_1_n_5 ,\u_basis/t2b_z_s_reg[19]_i_1_n_6 ,\u_basis/t2b_z_s_reg[19]_i_1_n_7 }),
        .S({inst_n_84,inst_n_85,inst_n_86,inst_n_87}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[23]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[19]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[23]_i_1_n_0 ,\u_basis/t2b_z_s_reg[23]_i_1_n_1 ,\u_basis/t2b_z_s_reg[23]_i_1_n_2 ,\u_basis/t2b_z_s_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[23]_i_1_n_4 ,\u_basis/t2b_z_s_reg[23]_i_1_n_5 ,\u_basis/t2b_z_s_reg[23]_i_1_n_6 ,\u_basis/t2b_z_s_reg[23]_i_1_n_7 }),
        .S({inst_n_80,inst_n_81,inst_n_82,inst_n_83}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[27]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[23]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[27]_i_1_n_0 ,\u_basis/t2b_z_s_reg[27]_i_1_n_1 ,\u_basis/t2b_z_s_reg[27]_i_1_n_2 ,\u_basis/t2b_z_s_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[27]_i_1_n_4 ,\u_basis/t2b_z_s_reg[27]_i_1_n_5 ,\u_basis/t2b_z_s_reg[27]_i_1_n_6 ,\u_basis/t2b_z_s_reg[27]_i_1_n_7 }),
        .S({inst_n_76,inst_n_77,inst_n_78,inst_n_79}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[31]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[27]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[31]_i_1_n_0 ,\u_basis/t2b_z_s_reg[31]_i_1_n_1 ,\u_basis/t2b_z_s_reg[31]_i_1_n_2 ,\u_basis/t2b_z_s_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[31]_i_1_n_4 ,\u_basis/t2b_z_s_reg[31]_i_1_n_5 ,\u_basis/t2b_z_s_reg[31]_i_1_n_6 ,\u_basis/t2b_z_s_reg[31]_i_1_n_7 }),
        .S({inst_n_72,inst_n_73,inst_n_74,inst_n_75}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\u_basis/t2b_z_s_reg[3]_i_1_n_0 ,\u_basis/t2b_z_s_reg[3]_i_1_n_1 ,\u_basis/t2b_z_s_reg[3]_i_1_n_2 ,\u_basis/t2b_z_s_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,inst_n_103}),
        .O({\u_basis/t2b_z_s_reg[3]_i_1_n_4 ,\u_basis/t2b_z_s_reg[3]_i_1_n_5 ,\u_basis/t2b_z_s_reg[3]_i_1_n_6 ,\u_basis/t2b_z_s_reg[3]_i_1_n_7 }),
        .S({inst_n_100,inst_n_101,inst_n_102,inst_n_410}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_basis/t2b_z_s_reg[7]_i_1 
       (.CI(\u_basis/t2b_z_s_reg[3]_i_1_n_0 ),
        .CO({\u_basis/t2b_z_s_reg[7]_i_1_n_0 ,\u_basis/t2b_z_s_reg[7]_i_1_n_1 ,\u_basis/t2b_z_s_reg[7]_i_1_n_2 ,\u_basis/t2b_z_s_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\u_basis/t2b_z_s_reg[7]_i_1_n_4 ,\u_basis/t2b_z_s_reg[7]_i_1_n_5 ,\u_basis/t2b_z_s_reg[7]_i_1_n_6 ,\u_basis/t2b_z_s_reg[7]_i_1_n_7 }),
        .S({inst_n_96,inst_n_97,inst_n_98,inst_n_99}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/cmul_pp0_return0_i_2 
       (.CI(\u_sampler/hash0/cmul_pp0_return0_i_3_n_0 ),
        .CO({\u_sampler/hash0/cmul_pp0_return0_i_2_n_0 ,\u_sampler/hash0/cmul_pp0_return0_i_2_n_1 ,\u_sampler/hash0/cmul_pp0_return0_i_2_n_2 ,\u_sampler/hash0/cmul_pp0_return0_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_534,inst_n_535,inst_n_536,inst_n_537}),
        .O(\u_axis_ggx_control/u_sampler/A [10:7]),
        .S({inst_n_538,inst_n_539,inst_n_540,inst_n_541}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/cmul_pp0_return0_i_3 
       (.CI(\u_sampler/hash0/cmul_pp0_return0_i_4_n_0 ),
        .CO({\u_sampler/hash0/cmul_pp0_return0_i_3_n_0 ,\u_sampler/hash0/cmul_pp0_return0_i_3_n_1 ,\u_sampler/hash0/cmul_pp0_return0_i_3_n_2 ,\u_sampler/hash0/cmul_pp0_return0_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_526,inst_n_527,inst_n_528,inst_n_529}),
        .O(\u_axis_ggx_control/u_sampler/A [6:3]),
        .S({inst_n_530,inst_n_531,inst_n_532,inst_n_533}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/cmul_pp0_return0_i_4 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/cmul_pp0_return0_i_4_n_0 ,\u_sampler/hash0/cmul_pp0_return0_i_4_n_1 ,\u_sampler/hash0/cmul_pp0_return0_i_4_n_2 ,\u_sampler/hash0/cmul_pp0_return0_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_519,inst_n_520,inst_n_521,1'b0}),
        .O({\u_axis_ggx_control/u_sampler/A [2:0],\u_axis_ggx_control/u_sampler/A [31]}),
        .S({inst_n_522,inst_n_523,inst_n_524,inst_n_525}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_599,inst_n_600,inst_n_601,inst_n_602}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_7 }),
        .S({inst_n_140,inst_n_141,inst_n_142,inst_n_143}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][13]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_603,inst_n_604,inst_n_605,inst_n_606}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_7 }),
        .S({inst_n_144,inst_n_145,inst_n_146,inst_n_147}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][17]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_607,inst_n_608,inst_n_609,inst_n_610}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_7 }),
        .S({inst_n_148,inst_n_149,inst_n_150,inst_n_151}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][21]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_611,inst_n_612,inst_n_613,inst_n_614}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_7 }),
        .S({inst_n_152,inst_n_153,inst_n_154,inst_n_155}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][25]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_615,inst_n_616,inst_n_617,inst_n_618}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][29]_i_1_n_7 }),
        .S({inst_n_156,inst_n_157,inst_n_158,inst_n_159}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_592,inst_n_593,inst_n_594,1'b0}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_7 }),
        .S({inst_n_132,inst_n_133,inst_n_134,inst_n_135}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[1][5]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_595,inst_n_596,inst_n_597,inst_n_598}),
        .O({\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_4 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_5 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_6 ,\u_sampler/hash0/final_mix_pipe_reg[1][9]_i_1_n_7 }),
        .S({inst_n_136,inst_n_137,inst_n_138,inst_n_139}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_619,inst_n_620,inst_n_621,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/p_5_out [3:0]),
        .S({inst_n_622,inst_n_623,inst_n_624,inst_n_625}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[2][19]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_626,inst_n_627,inst_n_628,inst_n_629}),
        .O(\u_axis_ggx_control/u_sampler/p_5_out [7:4]),
        .S({inst_n_630,inst_n_631,inst_n_632,inst_n_633}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[2][23]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[2][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_634,inst_n_635,inst_n_636,inst_n_637}),
        .O(\u_axis_ggx_control/u_sampler/p_5_out [11:8]),
        .S({inst_n_638,inst_n_639,inst_n_640,inst_n_641}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_642,inst_n_643,inst_n_644,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/p_1_out [3:0]),
        .S({inst_n_645,inst_n_646,inst_n_647,inst_n_648}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[3][19]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_649,inst_n_650,inst_n_651,inst_n_652}),
        .O(\u_axis_ggx_control/u_sampler/p_1_out [7:4]),
        .S({inst_n_653,inst_n_654,inst_n_655,inst_n_656}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1 
       (.CI(\u_sampler/hash0/final_mix_pipe_reg[3][23]_i_1_n_0 ),
        .CO({\u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_0 ,\u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_1 ,\u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_2 ,\u_sampler/hash0/final_mix_pipe_reg[3][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_657,inst_n_658,inst_n_659,inst_n_660}),
        .O(\u_axis_ggx_control/u_sampler/p_1_out [11:8]),
        .S({inst_n_661,inst_n_662,inst_n_663,inst_n_664}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_542,inst_n_543,inst_n_544,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/p_9_out [3:0]),
        .S({inst_n_545,inst_n_546,inst_n_547,inst_n_548}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[2][19]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_549,inst_n_550,inst_n_551,inst_n_552}),
        .O(\u_axis_ggx_control/u_sampler/p_9_out [7:4]),
        .S({inst_n_553,inst_n_554,inst_n_555,inst_n_556}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[2][23]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[2][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_557,inst_n_558,inst_n_559,inst_n_560}),
        .O(\u_axis_ggx_control/u_sampler/p_9_out [11:8]),
        .S({inst_n_561,inst_n_562,inst_n_563,inst_n_564}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_572,inst_n_573,inst_n_574,inst_n_575}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_7 }),
        .S({inst_n_112,inst_n_113,inst_n_114,inst_n_115}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][13]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_576,inst_n_577,inst_n_578,inst_n_579}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_7 }),
        .S({inst_n_116,inst_n_117,inst_n_118,inst_n_119}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][17]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_580,inst_n_581,inst_n_582,inst_n_583}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_7 }),
        .S({inst_n_120,inst_n_121,inst_n_122,inst_n_123}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][21]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_584,inst_n_585,inst_n_586,inst_n_587}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_7 }),
        .S({inst_n_124,inst_n_125,inst_n_126,inst_n_127}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][25]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_588,inst_n_589,inst_n_590,inst_n_591}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][29]_i_1_n_7 }),
        .S({inst_n_128,inst_n_129,inst_n_130,inst_n_131}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_565,inst_n_566,inst_n_567,1'b0}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_7 }),
        .S({inst_n_104,inst_n_105,inst_n_106,inst_n_107}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1 
       (.CI(\u_sampler/hash0/first_mix_pipe_reg[4][5]_i_1_n_0 ),
        .CO({\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_0 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_1 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_2 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_568,inst_n_569,inst_n_570,inst_n_571}),
        .O({\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_4 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_5 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_6 ,\u_sampler/hash0/first_mix_pipe_reg[4][9]_i_1_n_7 }),
        .S({inst_n_108,inst_n_109,inst_n_110,inst_n_111}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/cmul_pp8_return0_i_2 
       (.CI(\u_sampler/hash1/cmul_pp8_return0_i_3_n_0 ),
        .CO({\u_sampler/hash1/cmul_pp8_return0_i_2_n_0 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_1 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_2 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_680,inst_n_681,inst_n_682,inst_n_683}),
        .O({\u_sampler/hash1/cmul_pp8_return0_i_2_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_6 ,\u_sampler/hash1/cmul_pp8_return0_i_2_n_7 }),
        .S({inst_n_684,inst_n_685,inst_n_686,inst_n_687}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/cmul_pp8_return0_i_3 
       (.CI(\u_sampler/hash1/cmul_pp8_return0_i_4_n_0 ),
        .CO({\u_sampler/hash1/cmul_pp8_return0_i_3_n_0 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_1 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_2 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_672,inst_n_673,inst_n_674,inst_n_675}),
        .O({\u_sampler/hash1/cmul_pp8_return0_i_3_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_6 ,\u_sampler/hash1/cmul_pp8_return0_i_3_n_7 }),
        .S({inst_n_676,inst_n_677,inst_n_678,inst_n_679}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/cmul_pp8_return0_i_4 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/cmul_pp8_return0_i_4_n_0 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_1 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_2 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_665,inst_n_666,inst_n_667,1'b0}),
        .O({\u_sampler/hash1/cmul_pp8_return0_i_4_n_4 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_5 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_6 ,\u_sampler/hash1/cmul_pp8_return0_i_4_n_7 }),
        .S({inst_n_668,inst_n_669,inst_n_670,inst_n_671}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_745,inst_n_746,inst_n_747,inst_n_748}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_7 }),
        .S({inst_n_196,inst_n_197,inst_n_198,inst_n_199}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][13]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_749,inst_n_750,inst_n_751,inst_n_752}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_7 }),
        .S({inst_n_200,inst_n_201,inst_n_202,inst_n_203}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][17]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_753,inst_n_754,inst_n_755,inst_n_756}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_7 }),
        .S({inst_n_204,inst_n_205,inst_n_206,inst_n_207}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][21]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_757,inst_n_758,inst_n_759,inst_n_760}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_7 }),
        .S({inst_n_208,inst_n_209,inst_n_210,inst_n_211}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][25]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_761,inst_n_762,inst_n_763,inst_n_764}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][29]_i_1_n_7 }),
        .S({inst_n_212,inst_n_213,inst_n_214,inst_n_215}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_738,inst_n_739,inst_n_740,1'b0}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_7 }),
        .S({inst_n_188,inst_n_189,inst_n_190,inst_n_191}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[1][5]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_741,inst_n_742,inst_n_743,inst_n_744}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[1][9]_i_1_n_7 }),
        .S({inst_n_192,inst_n_193,inst_n_194,inst_n_195}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_765,inst_n_766,inst_n_767,1'b0}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_7 }),
        .S({inst_n_768,inst_n_769,inst_n_770,inst_n_771}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[2][19]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_772,inst_n_773,inst_n_774,inst_n_775}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_7 }),
        .S({inst_n_776,inst_n_777,inst_n_778,inst_n_779}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[2][23]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_780,inst_n_781,inst_n_782,inst_n_783}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[2][27]_i_1_n_7 }),
        .S({inst_n_784,inst_n_785,inst_n_786,inst_n_787}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_788,inst_n_789,inst_n_790,1'b0}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_7 }),
        .S({inst_n_791,inst_n_792,inst_n_793,inst_n_794}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[3][19]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_795,inst_n_796,inst_n_797,inst_n_798}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_7 }),
        .S({inst_n_799,inst_n_800,inst_n_801,inst_n_802}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1 
       (.CI(\u_sampler/hash1/final_mix_pipe_reg[3][23]_i_1_n_0 ),
        .CO({\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_0 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_1 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_2 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_803,inst_n_804,inst_n_805,inst_n_806}),
        .O({\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_4 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_5 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_6 ,\u_sampler/hash1/final_mix_pipe_reg[3][27]_i_1_n_7 }),
        .S({inst_n_807,inst_n_808,inst_n_809,inst_n_810}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_688,inst_n_689,inst_n_690,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/cmul_sum1_return [19:16]),
        .S({inst_n_691,inst_n_692,inst_n_693,inst_n_694}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[2][19]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_695,inst_n_696,inst_n_697,inst_n_698}),
        .O(\u_axis_ggx_control/u_sampler/cmul_sum1_return [23:20]),
        .S({inst_n_699,inst_n_700,inst_n_701,inst_n_702}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[2][23]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[2][27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_703,inst_n_704,inst_n_705,inst_n_706}),
        .O(\u_axis_ggx_control/u_sampler/cmul_sum1_return [27:24]),
        .S({inst_n_707,inst_n_708,inst_n_709,inst_n_710}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_718,inst_n_719,inst_n_720,inst_n_721}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_7 }),
        .S({inst_n_168,inst_n_169,inst_n_170,inst_n_171}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][13]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_722,inst_n_723,inst_n_724,inst_n_725}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_7 }),
        .S({inst_n_172,inst_n_173,inst_n_174,inst_n_175}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][17]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_726,inst_n_727,inst_n_728,inst_n_729}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_7 }),
        .S({inst_n_176,inst_n_177,inst_n_178,inst_n_179}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][21]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_730,inst_n_731,inst_n_732,inst_n_733}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_7 }),
        .S({inst_n_180,inst_n_181,inst_n_182,inst_n_183}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][25]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_734,inst_n_735,inst_n_736,inst_n_737}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][29]_i_1_n_7 }),
        .S({inst_n_184,inst_n_185,inst_n_186,inst_n_187}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_711,inst_n_712,inst_n_713,1'b0}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_7 }),
        .S({inst_n_160,inst_n_161,inst_n_162,inst_n_163}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1 
       (.CI(\u_sampler/hash1/first_mix_pipe_reg[4][5]_i_1_n_0 ),
        .CO({\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_0 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_1 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_2 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_714,inst_n_715,inst_n_716,inst_n_717}),
        .O({\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_4 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_5 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_6 ,\u_sampler/hash1/first_mix_pipe_reg[4][9]_i_1_n_7 }),
        .S({inst_n_164,inst_n_165,inst_n_166,inst_n_167}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0__1_i_2 
       (.CI(\u_sampler/scram0/cmul_pp3_return0__1_i_3_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0__1_i_2_n_0 ,\u_sampler/scram0/cmul_pp3_return0__1_i_2_n_1 ,\u_sampler/scram0/cmul_pp3_return0__1_i_2_n_2 ,\u_sampler/scram0/cmul_pp3_return0__1_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/A [11:8]),
        .S(\u_axis_ggx_control/u_sampler/scram0/seed_pipeline_reg[0]_1 [27:24]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0__1_i_3 
       (.CI(\u_sampler/scram0/cmul_pp3_return0__1_i_4_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0__1_i_3_n_0 ,\u_sampler/scram0/cmul_pp3_return0__1_i_3_n_1 ,\u_sampler/scram0/cmul_pp3_return0__1_i_3_n_2 ,\u_sampler/scram0/cmul_pp3_return0__1_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/A [7:4]),
        .S(\u_axis_ggx_control/u_sampler/scram0/seed_pipeline_reg[0]_1 [23:20]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0__1_i_4 
       (.CI(\u_sampler/scram0/cmul_pp3_return0_i_1_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0__1_i_4_n_0 ,\u_sampler/scram0/cmul_pp3_return0__1_i_4_n_1 ,\u_sampler/scram0/cmul_pp3_return0__1_i_4_n_2 ,\u_sampler/scram0/cmul_pp3_return0__1_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/A [3:0]),
        .S(\u_axis_ggx_control/u_sampler/scram0/seed_pipeline_reg[0]_1 [19:16]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0_i_1 
       (.CI(\u_sampler/scram0/cmul_pp3_return0_i_2_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0_i_1_n_0 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_1 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_2 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram0/rev_in [15:12]),
        .O({\u_sampler/scram0/cmul_pp3_return0_i_1_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_1_n_7 }),
        .S({inst_n_851,inst_n_852,inst_n_853,inst_n_854}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0_i_2 
       (.CI(\u_sampler/scram0/cmul_pp3_return0_i_3_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0_i_2_n_0 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_1 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_2 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram0/rev_in [11:8]),
        .O({\u_sampler/scram0/cmul_pp3_return0_i_2_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_2_n_7 }),
        .S({inst_n_847,inst_n_848,inst_n_849,inst_n_850}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0_i_3 
       (.CI(\u_sampler/scram0/cmul_pp3_return0_i_4_n_0 ),
        .CO({\u_sampler/scram0/cmul_pp3_return0_i_3_n_0 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_1 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_2 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram0/rev_in [7:4]),
        .O({\u_sampler/scram0/cmul_pp3_return0_i_3_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_3_n_7 }),
        .S({inst_n_843,inst_n_844,inst_n_845,inst_n_846}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/cmul_pp3_return0_i_4 
       (.CI(1'b0),
        .CO({\u_sampler/scram0/cmul_pp3_return0_i_4_n_0 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_1 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_2 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram0/rev_in [3:0]),
        .O({\u_sampler/scram0/cmul_pp3_return0_i_4_n_4 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_5 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_6 ,\u_sampler/scram0/cmul_pp3_return0_i_4_n_7 }),
        .S({inst_n_823,inst_n_824,inst_n_825,inst_n_826}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_1_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram0/sum_1_reg[19]_i_1_n_0 ,\u_sampler/scram0/sum_1_reg[19]_i_1_n_1 ,\u_sampler/scram0/sum_1_reg[19]_i_1_n_2 ,\u_sampler/scram0/sum_1_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_855,inst_n_856,inst_n_857,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return012_out [3:0]),
        .S({inst_n_858,inst_n_859,inst_n_860,inst_n_861}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_1_reg[23]_i_1 
       (.CI(\u_sampler/scram0/sum_1_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_1_reg[23]_i_1_n_0 ,\u_sampler/scram0/sum_1_reg[23]_i_1_n_1 ,\u_sampler/scram0/sum_1_reg[23]_i_1_n_2 ,\u_sampler/scram0/sum_1_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_862,inst_n_863,inst_n_864,inst_n_865}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return012_out [7:4]),
        .S({inst_n_866,inst_n_867,inst_n_868,inst_n_869}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_1_reg[27]_i_1 
       (.CI(\u_sampler/scram0/sum_1_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_1_reg[27]_i_1_n_0 ,\u_sampler/scram0/sum_1_reg[27]_i_1_n_1 ,\u_sampler/scram0/sum_1_reg[27]_i_1_n_2 ,\u_sampler/scram0/sum_1_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_870,inst_n_871,inst_n_872,inst_n_873}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return012_out [11:8]),
        .S({inst_n_874,inst_n_875,inst_n_876,inst_n_877}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_2_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram0/sum_2_reg[19]_i_1_n_0 ,\u_sampler/scram0/sum_2_reg[19]_i_1_n_1 ,\u_sampler/scram0/sum_2_reg[19]_i_1_n_2 ,\u_sampler/scram0/sum_2_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_878,inst_n_879,inst_n_880,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return08_out [3:0]),
        .S({inst_n_881,inst_n_882,inst_n_883,inst_n_884}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_2_reg[23]_i_1 
       (.CI(\u_sampler/scram0/sum_2_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_2_reg[23]_i_1_n_0 ,\u_sampler/scram0/sum_2_reg[23]_i_1_n_1 ,\u_sampler/scram0/sum_2_reg[23]_i_1_n_2 ,\u_sampler/scram0/sum_2_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_885,inst_n_886,inst_n_887,inst_n_888}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return08_out [7:4]),
        .S({inst_n_889,inst_n_890,inst_n_891,inst_n_892}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_2_reg[27]_i_1 
       (.CI(\u_sampler/scram0/sum_2_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_2_reg[27]_i_1_n_0 ,\u_sampler/scram0/sum_2_reg[27]_i_1_n_1 ,\u_sampler/scram0/sum_2_reg[27]_i_1_n_2 ,\u_sampler/scram0/sum_2_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_893,inst_n_894,inst_n_895,inst_n_896}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return08_out [11:8]),
        .S({inst_n_897,inst_n_898,inst_n_899,inst_n_900}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_3_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram0/sum_3_reg[19]_i_1_n_0 ,\u_sampler/scram0/sum_3_reg[19]_i_1_n_1 ,\u_sampler/scram0/sum_3_reg[19]_i_1_n_2 ,\u_sampler/scram0/sum_3_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_901,inst_n_902,inst_n_903,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return04_out [3:0]),
        .S({inst_n_904,inst_n_905,inst_n_906,inst_n_907}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_3_reg[23]_i_1 
       (.CI(\u_sampler/scram0/sum_3_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_3_reg[23]_i_1_n_0 ,\u_sampler/scram0/sum_3_reg[23]_i_1_n_1 ,\u_sampler/scram0/sum_3_reg[23]_i_1_n_2 ,\u_sampler/scram0/sum_3_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_908,inst_n_909,inst_n_910,inst_n_911}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return04_out [7:4]),
        .S({inst_n_912,inst_n_913,inst_n_914,inst_n_915}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_3_reg[27]_i_1 
       (.CI(\u_sampler/scram0/sum_3_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_3_reg[27]_i_1_n_0 ,\u_sampler/scram0/sum_3_reg[27]_i_1_n_1 ,\u_sampler/scram0/sum_3_reg[27]_i_1_n_2 ,\u_sampler/scram0/sum_3_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_916,inst_n_917,inst_n_918,inst_n_919}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return04_out [11:8]),
        .S({inst_n_920,inst_n_921,inst_n_922,inst_n_923}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_4_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram0/sum_4_reg[19]_i_1_n_0 ,\u_sampler/scram0/sum_4_reg[19]_i_1_n_1 ,\u_sampler/scram0/sum_4_reg[19]_i_1_n_2 ,\u_sampler/scram0/sum_4_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_924,inst_n_925,inst_n_926,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return0 [3:0]),
        .S({inst_n_927,inst_n_928,inst_n_929,inst_n_930}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_4_reg[23]_i_1 
       (.CI(\u_sampler/scram0/sum_4_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_4_reg[23]_i_1_n_0 ,\u_sampler/scram0/sum_4_reg[23]_i_1_n_1 ,\u_sampler/scram0/sum_4_reg[23]_i_1_n_2 ,\u_sampler/scram0/sum_4_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_931,inst_n_932,inst_n_933,inst_n_934}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return0 [7:4]),
        .S({inst_n_935,inst_n_936,inst_n_937,inst_n_938}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram0/sum_4_reg[27]_i_1 
       (.CI(\u_sampler/scram0/sum_4_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram0/sum_4_reg[27]_i_1_n_0 ,\u_sampler/scram0/sum_4_reg[27]_i_1_n_1 ,\u_sampler/scram0/sum_4_reg[27]_i_1_n_2 ,\u_sampler/scram0/sum_4_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_939,inst_n_940,inst_n_941,inst_n_942}),
        .O(\u_axis_ggx_control/u_sampler/scram0/cmul_sum0_return0 [11:8]),
        .S({inst_n_943,inst_n_944,inst_n_945,inst_n_946}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0__1_i_2 
       (.CI(\u_sampler/scram1/cmul_pp3_return0__1_i_3_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0__1_i_2_n_0 ,\u_sampler/scram1/cmul_pp3_return0__1_i_2_n_1 ,\u_sampler/scram1/cmul_pp3_return0__1_i_2_n_2 ,\u_sampler/scram1/cmul_pp3_return0__1_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/A [11:8]),
        .S(\u_axis_ggx_control/u_sampler/scram1/seed_pipeline_reg[0]_0 [27:24]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0__1_i_3 
       (.CI(\u_sampler/scram1/cmul_pp3_return0__1_i_4_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0__1_i_3_n_0 ,\u_sampler/scram1/cmul_pp3_return0__1_i_3_n_1 ,\u_sampler/scram1/cmul_pp3_return0__1_i_3_n_2 ,\u_sampler/scram1/cmul_pp3_return0__1_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/A [7:4]),
        .S(\u_axis_ggx_control/u_sampler/scram1/seed_pipeline_reg[0]_0 [23:20]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0__1_i_4 
       (.CI(\u_sampler/scram1/cmul_pp3_return0_i_1_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0__1_i_4_n_0 ,\u_sampler/scram1/cmul_pp3_return0__1_i_4_n_1 ,\u_sampler/scram1/cmul_pp3_return0__1_i_4_n_2 ,\u_sampler/scram1/cmul_pp3_return0__1_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/A [3:0]),
        .S(\u_axis_ggx_control/u_sampler/scram1/seed_pipeline_reg[0]_0 [19:16]));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0_i_1 
       (.CI(\u_sampler/scram1/cmul_pp3_return0_i_2_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0_i_1_n_0 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_1 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_2 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram1/rev_in [15:12]),
        .O({\u_sampler/scram1/cmul_pp3_return0_i_1_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_1_n_7 }),
        .S({inst_n_987,inst_n_988,inst_n_989,inst_n_990}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0_i_2 
       (.CI(\u_sampler/scram1/cmul_pp3_return0_i_3_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0_i_2_n_0 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_1 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_2 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram1/rev_in [11:8]),
        .O({\u_sampler/scram1/cmul_pp3_return0_i_2_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_2_n_7 }),
        .S({inst_n_983,inst_n_984,inst_n_985,inst_n_986}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0_i_3 
       (.CI(\u_sampler/scram1/cmul_pp3_return0_i_4_n_0 ),
        .CO({\u_sampler/scram1/cmul_pp3_return0_i_3_n_0 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_1 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_2 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram1/rev_in [7:4]),
        .O({\u_sampler/scram1/cmul_pp3_return0_i_3_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_3_n_7 }),
        .S({inst_n_979,inst_n_980,inst_n_981,inst_n_982}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/cmul_pp3_return0_i_4 
       (.CI(1'b0),
        .CO({\u_sampler/scram1/cmul_pp3_return0_i_4_n_0 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_1 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_2 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_3 }),
        .CYINIT(1'b0),
        .DI(\u_axis_ggx_control/u_sampler/scram1/rev_in [3:0]),
        .O({\u_sampler/scram1/cmul_pp3_return0_i_4_n_4 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_5 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_6 ,\u_sampler/scram1/cmul_pp3_return0_i_4_n_7 }),
        .S({inst_n_959,inst_n_960,inst_n_961,inst_n_962}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_1_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram1/sum_1_reg[19]_i_1_n_0 ,\u_sampler/scram1/sum_1_reg[19]_i_1_n_1 ,\u_sampler/scram1/sum_1_reg[19]_i_1_n_2 ,\u_sampler/scram1/sum_1_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_991,inst_n_992,inst_n_993,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return012_out [3:0]),
        .S({inst_n_994,inst_n_995,inst_n_996,inst_n_997}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_1_reg[23]_i_1 
       (.CI(\u_sampler/scram1/sum_1_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_1_reg[23]_i_1_n_0 ,\u_sampler/scram1/sum_1_reg[23]_i_1_n_1 ,\u_sampler/scram1/sum_1_reg[23]_i_1_n_2 ,\u_sampler/scram1/sum_1_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_998,inst_n_999,inst_n_1000,inst_n_1001}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return012_out [7:4]),
        .S({inst_n_1002,inst_n_1003,inst_n_1004,inst_n_1005}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_1_reg[27]_i_1 
       (.CI(\u_sampler/scram1/sum_1_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_1_reg[27]_i_1_n_0 ,\u_sampler/scram1/sum_1_reg[27]_i_1_n_1 ,\u_sampler/scram1/sum_1_reg[27]_i_1_n_2 ,\u_sampler/scram1/sum_1_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1006,inst_n_1007,inst_n_1008,inst_n_1009}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return012_out [11:8]),
        .S({inst_n_1010,inst_n_1011,inst_n_1012,inst_n_1013}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_2_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram1/sum_2_reg[19]_i_1_n_0 ,\u_sampler/scram1/sum_2_reg[19]_i_1_n_1 ,\u_sampler/scram1/sum_2_reg[19]_i_1_n_2 ,\u_sampler/scram1/sum_2_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1014,inst_n_1015,inst_n_1016,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return08_out [3:0]),
        .S({inst_n_1017,inst_n_1018,inst_n_1019,inst_n_1020}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_2_reg[23]_i_1 
       (.CI(\u_sampler/scram1/sum_2_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_2_reg[23]_i_1_n_0 ,\u_sampler/scram1/sum_2_reg[23]_i_1_n_1 ,\u_sampler/scram1/sum_2_reg[23]_i_1_n_2 ,\u_sampler/scram1/sum_2_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1021,inst_n_1022,inst_n_1023,inst_n_1024}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return08_out [7:4]),
        .S({inst_n_1025,inst_n_1026,inst_n_1027,inst_n_1028}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_2_reg[27]_i_1 
       (.CI(\u_sampler/scram1/sum_2_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_2_reg[27]_i_1_n_0 ,\u_sampler/scram1/sum_2_reg[27]_i_1_n_1 ,\u_sampler/scram1/sum_2_reg[27]_i_1_n_2 ,\u_sampler/scram1/sum_2_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1029,inst_n_1030,inst_n_1031,inst_n_1032}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return08_out [11:8]),
        .S({inst_n_1033,inst_n_1034,inst_n_1035,inst_n_1036}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_3_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram1/sum_3_reg[19]_i_1_n_0 ,\u_sampler/scram1/sum_3_reg[19]_i_1_n_1 ,\u_sampler/scram1/sum_3_reg[19]_i_1_n_2 ,\u_sampler/scram1/sum_3_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1037,inst_n_1038,inst_n_1039,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return04_out [3:0]),
        .S({inst_n_1040,inst_n_1041,inst_n_1042,inst_n_1043}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_3_reg[23]_i_1 
       (.CI(\u_sampler/scram1/sum_3_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_3_reg[23]_i_1_n_0 ,\u_sampler/scram1/sum_3_reg[23]_i_1_n_1 ,\u_sampler/scram1/sum_3_reg[23]_i_1_n_2 ,\u_sampler/scram1/sum_3_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1044,inst_n_1045,inst_n_1046,inst_n_1047}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return04_out [7:4]),
        .S({inst_n_1048,inst_n_1049,inst_n_1050,inst_n_1051}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_3_reg[27]_i_1 
       (.CI(\u_sampler/scram1/sum_3_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_3_reg[27]_i_1_n_0 ,\u_sampler/scram1/sum_3_reg[27]_i_1_n_1 ,\u_sampler/scram1/sum_3_reg[27]_i_1_n_2 ,\u_sampler/scram1/sum_3_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1052,inst_n_1053,inst_n_1054,inst_n_1055}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return04_out [11:8]),
        .S({inst_n_1056,inst_n_1057,inst_n_1058,inst_n_1059}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_4_reg[19]_i_1 
       (.CI(1'b0),
        .CO({\u_sampler/scram1/sum_4_reg[19]_i_1_n_0 ,\u_sampler/scram1/sum_4_reg[19]_i_1_n_1 ,\u_sampler/scram1/sum_4_reg[19]_i_1_n_2 ,\u_sampler/scram1/sum_4_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1060,inst_n_1061,inst_n_1062,1'b0}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return0 [3:0]),
        .S({inst_n_1063,inst_n_1064,inst_n_1065,inst_n_1066}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_4_reg[23]_i_1 
       (.CI(\u_sampler/scram1/sum_4_reg[19]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_4_reg[23]_i_1_n_0 ,\u_sampler/scram1/sum_4_reg[23]_i_1_n_1 ,\u_sampler/scram1/sum_4_reg[23]_i_1_n_2 ,\u_sampler/scram1/sum_4_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1067,inst_n_1068,inst_n_1069,inst_n_1070}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return0 [7:4]),
        .S({inst_n_1071,inst_n_1072,inst_n_1073,inst_n_1074}));
  (* ADDER_THRESHOLD = "35" *) 
  CARRY4 \u_sampler/scram1/sum_4_reg[27]_i_1 
       (.CI(\u_sampler/scram1/sum_4_reg[23]_i_1_n_0 ),
        .CO({\u_sampler/scram1/sum_4_reg[27]_i_1_n_0 ,\u_sampler/scram1/sum_4_reg[27]_i_1_n_1 ,\u_sampler/scram1/sum_4_reg[27]_i_1_n_2 ,\u_sampler/scram1/sum_4_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({inst_n_1075,inst_n_1076,inst_n_1077,inst_n_1078}),
        .O(\u_axis_ggx_control/u_sampler/scram1/cmul_sum0_return0 [11:8]),
        .S({inst_n_1079,inst_n_1080,inst_n_1081,inst_n_1082}));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep
   (proj_to_skid_ready,
    s00_axis_tlast,
    s00_axis_tvalid,
    m_axis_tdata,
    s_axis_tready_reg_0,
    aclk,
    m00_axis_tlast_0,
    proj_out_valid,
    s00_axis_tready,
    aresetn,
    m00_axis_tdata);
  output proj_to_skid_ready;
  output s00_axis_tlast;
  output s00_axis_tvalid;
  output [63:0]m_axis_tdata;
  input s_axis_tready_reg_0;
  input aclk;
  input m00_axis_tlast_0;
  input proj_out_valid;
  input s00_axis_tready;
  input aresetn;
  input [63:0]m00_axis_tdata;

  wire aclk;
  wire aresetn;
  wire \count[0]_i_1_n_0 ;
  wire \count[1]_i_1_n_0 ;
  wire \count_reg_n_0_[0] ;
  wire \count_reg_n_0_[1] ;
  wire [63:0]m00_axis_tdata;
  wire m00_axis_tlast_0;
  wire [63:0]m_axis_tdata;
  wire p_0_in__0;
  wire proj_out_valid;
  wire proj_to_skid_ready;
  wire rd_ptr;
  wire rd_ptr_i_1__6_n_0;
  wire s00_axis_tlast;
  wire s00_axis_tready;
  wire s00_axis_tvalid;
  wire s_axis_tready_i_1__6_n_0;
  wire s_axis_tready_reg_0;
  wire wr_ptr;
  wire wr_ptr_i_1__6_n_0;
  wire NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_60_63_DOC_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_60_63_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED;

  (* SOFT_HLUTNM = "soft_lutpair1461" *) 
  LUT2 #(
    .INIT(4'hE)) 
    \a0i_data[351]_i_2 
       (.I0(\count_reg_n_0_[1] ),
        .I1(\count_reg_n_0_[0] ),
        .O(s00_axis_tvalid));
  (* SOFT_HLUTNM = "soft_lutpair1462" *) 
  LUT5 #(
    .INIT(32'hA7585858)) 
    \count[0]_i_1 
       (.I0(s00_axis_tready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(proj_to_skid_ready),
        .I4(proj_out_valid),
        .O(\count[0]_i_1_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair1462" *) 
  LUT5 #(
    .INIT(32'h9CC4C4C4)) 
    \count[1]_i_1 
       (.I0(s00_axis_tready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(proj_to_skid_ready),
        .I4(proj_out_valid),
        .O(\count[1]_i_1_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1_n_0 ),
        .Q(\count_reg_n_0_[0] ),
        .R(s_axis_tready_reg_0));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1_n_0 ),
        .Q(\count_reg_n_0_[1] ),
        .R(s_axis_tready_reg_0));
  (* RTL_RAM_BITS = "2" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_last_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_TDP" *) 
  (* XILINX_LEGACY_PRIM = "RAM16X1D" *) 
  (* XILINX_TRANSFORM_PINMAP = "GND:DPRA4,A4" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "0" *) 
  RAM32X1D #(
    .INIT(32'h00000000)) 
    mem_last_reg_0_1_0_0
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(m00_axis_tlast_0),
        .DPO(s00_axis_tlast),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "5" *) 
  RAM32M mem_reg_0_1_0_5
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[1:0]),
        .DIB(m00_axis_tdata[3:2]),
        .DIC(m00_axis_tdata[5:4]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[1:0]),
        .DOB(m_axis_tdata[3:2]),
        .DOC(m_axis_tdata[5:4]),
        .DOD(NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_0_5_i_1__2
       (.I0(proj_to_skid_ready),
        .I1(proj_out_valid),
        .I2(aresetn),
        .O(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[13:12]),
        .DIB(m00_axis_tdata[15:14]),
        .DIC(m00_axis_tdata[17:16]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[13:12]),
        .DOB(m_axis_tdata[15:14]),
        .DOC(m_axis_tdata[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[19:18]),
        .DIB(m00_axis_tdata[21:20]),
        .DIC(m00_axis_tdata[23:22]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[19:18]),
        .DOB(m_axis_tdata[21:20]),
        .DOC(m_axis_tdata[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[25:24]),
        .DIB(m00_axis_tdata[27:26]),
        .DIC(m00_axis_tdata[29:28]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[25:24]),
        .DOB(m_axis_tdata[27:26]),
        .DOC(m_axis_tdata[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[31:30]),
        .DIB(m00_axis_tdata[33:32]),
        .DIC(m00_axis_tdata[35:34]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[31:30]),
        .DOB(m_axis_tdata[33:32]),
        .DOC(m_axis_tdata[35:34]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[37:36]),
        .DIB(m00_axis_tdata[39:38]),
        .DIC(m00_axis_tdata[41:40]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[37:36]),
        .DOB(m_axis_tdata[39:38]),
        .DOC(m_axis_tdata[41:40]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[43:42]),
        .DIB(m00_axis_tdata[45:44]),
        .DIC(m00_axis_tdata[47:46]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[43:42]),
        .DOB(m_axis_tdata[45:44]),
        .DOC(m_axis_tdata[47:46]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[49:48]),
        .DIB(m00_axis_tdata[51:50]),
        .DIC(m00_axis_tdata[53:52]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[49:48]),
        .DOB(m_axis_tdata[51:50]),
        .DOC(m_axis_tdata[53:52]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[55:54]),
        .DIB(m00_axis_tdata[57:56]),
        .DIC(m00_axis_tdata[59:58]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[55:54]),
        .DOB(m_axis_tdata[57:56]),
        .DOC(m_axis_tdata[59:58]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "60" *) 
  (* ram_slice_end = "63" *) 
  RAM32M mem_reg_0_1_60_63
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[61:60]),
        .DIB(m00_axis_tdata[63:62]),
        .DIC({1'b0,1'b0}),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[61:60]),
        .DOB(m_axis_tdata[63:62]),
        .DOC(NLW_mem_reg_0_1_60_63_DOC_UNCONNECTED[1:0]),
        .DOD(NLW_mem_reg_0_1_60_63_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_skid_proj/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "6" *) 
  (* ram_slice_end = "11" *) 
  RAM32M mem_reg_0_1_6_11
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(m00_axis_tdata[7:6]),
        .DIB(m00_axis_tdata[9:8]),
        .DIC(m00_axis_tdata[11:10]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[7:6]),
        .DOB(m_axis_tdata[9:8]),
        .DOC(m_axis_tdata[11:10]),
        .DOD(NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__0));
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__6
       (.I0(s00_axis_tready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__6_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__6_n_0),
        .Q(rd_ptr),
        .R(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1461" *) 
  LUT5 #(
    .INIT(32'h39737373)) 
    s_axis_tready_i_1__6
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(s00_axis_tready),
        .I3(proj_out_valid),
        .I4(proj_to_skid_ready),
        .O(s_axis_tready_i_1__6_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__6_n_0),
        .Q(proj_to_skid_ready),
        .S(s_axis_tready_reg_0));
  LUT3 #(
    .INIT(8'h78)) 
    wr_ptr_i_1__6
       (.I0(proj_out_valid),
        .I1(proj_to_skid_ready),
        .I2(wr_ptr),
        .O(wr_ptr_i_1__6_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__6_n_0),
        .Q(wr_ptr),
        .R(s_axis_tready_reg_0));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep_2
   (join0_in_ready,
    scram0_l,
    E,
    s_axis_tready_reg_0,
    scram0_v,
    scram0_in,
    \count_reg[0]_0 ,
    aclk,
    hash0_l,
    Q,
    \count_reg[1]_0 ,
    scram0_in_ready,
    aresetn,
    \rev_in_reg[0] ,
    out);
  output join0_in_ready;
  output scram0_l;
  output [0:0]E;
  output s_axis_tready_reg_0;
  output scram0_v;
  output [47:0]scram0_in;
  input \count_reg[0]_0 ;
  input aclk;
  input hash0_l;
  input [0:0]Q;
  input [0:0]\count_reg[1]_0 ;
  input scram0_in_ready;
  input aresetn;
  input [15:0]\rev_in_reg[0] ;
  input [31:0]out;

  wire [0:0]E;
  wire [0:0]Q;
  wire aclk;
  wire aresetn;
  wire [1:0]count;
  wire \count[0]_i_1__2_n_0 ;
  wire \count[1]_i_1__2_n_0 ;
  wire \count_reg[0]_0 ;
  wire [0:0]\count_reg[1]_0 ;
  wire hash0_l;
  wire join0_in_ready;
  wire [31:0]out;
  wire p_0_in0_out;
  wire rd_ptr;
  wire rd_ptr_i_1__2_n_0;
  wire [15:0]\rev_in_reg[0] ;
  wire s_axis_tready_i_1__2_n_0;
  wire s_axis_tready_reg_0;
  wire [47:0]scram0_in;
  wire scram0_in_ready;
  wire scram0_l;
  wire scram0_v;
  wire wr_ptr;
  wire wr_ptr_i_1__2_n_0;
  wire NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;

  LUT6 #(
    .INIT(64'hA758585858585858)) 
    \count[0]_i_1__2 
       (.I0(scram0_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(join0_in_ready),
        .I4(\count_reg[1]_0 ),
        .I5(Q),
        .O(\count[0]_i_1__2_n_0 ));
  LUT6 #(
    .INIT(64'h9CC4C4C4C4C4C4C4)) 
    \count[1]_i_1__2 
       (.I0(scram0_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(join0_in_ready),
        .I4(\count_reg[1]_0 ),
        .I5(Q),
        .O(\count[1]_i_1__2_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1__2_n_0 ),
        .Q(count[0]),
        .R(\count_reg[0]_0 ));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1__2_n_0 ),
        .Q(count[1]),
        .R(\count_reg[0]_0 ));
  (* RTL_RAM_BITS = "2" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_last_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_TDP" *) 
  (* XILINX_LEGACY_PRIM = "RAM16X1D" *) 
  (* XILINX_TRANSFORM_PINMAP = "GND:DPRA4,A4" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "0" *) 
  RAM32X1D #(
    .INIT(32'h00000000)) 
    mem_last_reg_0_1_0_0
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(hash0_l),
        .DPO(scram0_l),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M #(
    .INIT_A(64'h0000000000000000),
    .INIT_C(64'h0000000000000000)) 
    mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [1:0]),
        .DIB(out[29:28]),
        .DIC(out[31:30]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[1:0]),
        .DOB(scram0_in[45:44]),
        .DOC(scram0_in[47:46]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT4 #(
    .INIT(16'h8000)) 
    mem_reg_0_1_12_17_i_1__1
       (.I0(join0_in_ready),
        .I1(\count_reg[1]_0 ),
        .I2(Q),
        .I3(aresetn),
        .O(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [3:2]),
        .DIB(\rev_in_reg[0] [5:4]),
        .DIC(\rev_in_reg[0] [7:6]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[3:2]),
        .DOB(scram0_in[5:4]),
        .DOC(scram0_in[7:6]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [9:8]),
        .DIB(\rev_in_reg[0] [11:10]),
        .DIC(\rev_in_reg[0] [13:12]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[9:8]),
        .DOB(scram0_in[11:10]),
        .DOC(scram0_in[13:12]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [15:14]),
        .DIB(out[1:0]),
        .DIC(out[3:2]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[15:14]),
        .DOB(scram0_in[17:16]),
        .DOC(scram0_in[19:18]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[5:4]),
        .DIB(out[7:6]),
        .DIC(out[9:8]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[21:20]),
        .DOB(scram0_in[23:22]),
        .DOC(scram0_in[25:24]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[11:10]),
        .DIB(out[13:12]),
        .DIC(out[15:14]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[27:26]),
        .DOB(scram0_in[29:28]),
        .DOC(scram0_in[31:30]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[17:16]),
        .DIB(out[19:18]),
        .DIC(out[21:20]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[33:32]),
        .DOB(scram0_in[35:34]),
        .DOC(scram0_in[37:36]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join0/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[23:22]),
        .DIB(out[25:24]),
        .DIC(out[27:26]),
        .DID({1'b0,1'b0}),
        .DOA(scram0_in[39:38]),
        .DOB(scram0_in[41:40]),
        .DOC(scram0_in[43:42]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* SOFT_HLUTNM = "soft_lutpair1450" *) 
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__2
       (.I0(scram0_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__2_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__2_n_0),
        .Q(rd_ptr),
        .R(\count_reg[0]_0 ));
  LUT6 #(
    .INIT(64'h3973737373737373)) 
    s_axis_tready_i_1__2
       (.I0(count[0]),
        .I1(count[1]),
        .I2(scram0_in_ready),
        .I3(Q),
        .I4(\count_reg[1]_0 ),
        .I5(join0_in_ready),
        .O(s_axis_tready_i_1__2_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__2_n_0),
        .Q(join0_in_ready),
        .S(\count_reg[0]_0 ));
  LUT2 #(
    .INIT(4'hB)) 
    \valid_pipeline[17]_i_1 
       (.I0(join0_in_ready),
        .I1(\count_reg[1]_0 ),
        .O(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1449" *) 
  LUT2 #(
    .INIT(4'hB)) 
    \valid_pipeline[1]_i_1 
       (.I0(join0_in_ready),
        .I1(Q),
        .O(E));
  (* SOFT_HLUTNM = "soft_lutpair1450" *) 
  LUT2 #(
    .INIT(4'hE)) 
    \valid_pipeline_reg[16]_srl17___inst_u_axis_ggx_control_u_sampler_scram0_valid_pipeline_reg_r_113_i_1 
       (.I0(count[1]),
        .I1(count[0]),
        .O(scram0_v));
  (* SOFT_HLUTNM = "soft_lutpair1449" *) 
  LUT4 #(
    .INIT(16'h7F80)) 
    wr_ptr_i_1__2
       (.I0(Q),
        .I1(\count_reg[1]_0 ),
        .I2(join0_in_ready),
        .I3(wr_ptr),
        .O(wr_ptr_i_1__2_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__2_n_0),
        .Q(wr_ptr),
        .R(\count_reg[0]_0 ));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep_3
   (E,
    s_axis_tready_reg_0,
    scram1_v,
    scram1_in,
    \count_reg[0]_0 ,
    aclk,
    Q,
    \count_reg[1]_0 ,
    scram1_in_ready,
    \rev_in_reg[0] ,
    out,
    aresetn);
  output [0:0]E;
  output s_axis_tready_reg_0;
  output scram1_v;
  output [47:0]scram1_in;
  input \count_reg[0]_0 ;
  input aclk;
  input [0:0]Q;
  input [0:0]\count_reg[1]_0 ;
  input scram1_in_ready;
  input [12:0]\rev_in_reg[0] ;
  input [31:0]out;
  input aresetn;

  wire [0:0]E;
  wire [0:0]Q;
  wire aclk;
  wire aresetn;
  wire [1:0]count;
  wire \count[0]_i_1__3_n_0 ;
  wire \count[1]_i_1__3_n_0 ;
  wire \count_reg[0]_0 ;
  wire [0:0]\count_reg[1]_0 ;
  wire join1_in_ready;
  wire [31:0]out;
  wire p_0_in0_out__0;
  wire rd_ptr;
  wire rd_ptr_i_1__3_n_0;
  wire [12:0]\rev_in_reg[0] ;
  wire s_axis_tready_i_1__3_n_0;
  wire s_axis_tready_reg_0;
  wire [47:0]scram1_in;
  wire scram1_in_ready;
  wire scram1_v;
  wire wr_ptr;
  wire wr_ptr_i_1__3_n_0;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;

  LUT6 #(
    .INIT(64'hA758585858585858)) 
    \count[0]_i_1__3 
       (.I0(scram1_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(join1_in_ready),
        .I4(\count_reg[1]_0 ),
        .I5(Q),
        .O(\count[0]_i_1__3_n_0 ));
  LUT6 #(
    .INIT(64'h9CC4C4C4C4C4C4C4)) 
    \count[1]_i_1__3 
       (.I0(scram1_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(join1_in_ready),
        .I4(\count_reg[1]_0 ),
        .I5(Q),
        .O(\count[1]_i_1__3_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1__3_n_0 ),
        .Q(count[0]),
        .R(\count_reg[0]_0 ));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1__3_n_0 ),
        .Q(count[1]),
        .R(\count_reg[0]_0 ));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M #(
    .INIT_A(64'h0000000000000000),
    .INIT_C(64'h0000000000000000)) 
    mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({1'b0,\rev_in_reg[0] [0]}),
        .DIB(out[29:28]),
        .DIC(out[31:30]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[1:0]),
        .DOB(scram1_in[45:44]),
        .DOC(scram1_in[47:46]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  LUT4 #(
    .INIT(16'h8000)) 
    mem_reg_0_1_12_17_i_1__0
       (.I0(join1_in_ready),
        .I1(\count_reg[1]_0 ),
        .I2(Q),
        .I3(aresetn),
        .O(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [2:1]),
        .DIB({\rev_in_reg[0] [3],1'b0}),
        .DIC({\rev_in_reg[0] [3],\rev_in_reg[0] [4]}),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[3:2]),
        .DOB(scram1_in[5:4]),
        .DOC(scram1_in[7:6]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [6:5]),
        .DIB(\rev_in_reg[0] [8:7]),
        .DIC(\rev_in_reg[0] [10:9]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[9:8]),
        .DOB(scram1_in[11:10]),
        .DOC(scram1_in[13:12]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(\rev_in_reg[0] [12:11]),
        .DIB(out[1:0]),
        .DIC(out[3:2]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[15:14]),
        .DOB(scram1_in[17:16]),
        .DOC(scram1_in[19:18]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[5:4]),
        .DIB(out[7:6]),
        .DIC(out[9:8]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[21:20]),
        .DOB(scram1_in[23:22]),
        .DOC(scram1_in[25:24]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[11:10]),
        .DIB(out[13:12]),
        .DIC(out[15:14]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[27:26]),
        .DOB(scram1_in[29:28]),
        .DOC(scram1_in[31:30]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[17:16]),
        .DIB(out[19:18]),
        .DIC(out[21:20]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[33:32]),
        .DOB(scram1_in[35:34]),
        .DOC(scram1_in[37:36]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "128" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB0/u_sampler/u_join1/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(out[23:22]),
        .DIB(out[25:24]),
        .DIC(out[27:26]),
        .DID({1'b0,1'b0}),
        .DOA(scram1_in[39:38]),
        .DOB(scram1_in[41:40]),
        .DOC(scram1_in[43:42]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out__0));
  (* SOFT_HLUTNM = "soft_lutpair1452" *) 
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__3
       (.I0(scram1_in_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__3_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__3_n_0),
        .Q(rd_ptr),
        .R(\count_reg[0]_0 ));
  LUT6 #(
    .INIT(64'h3973737373737373)) 
    s_axis_tready_i_1__3
       (.I0(count[0]),
        .I1(count[1]),
        .I2(scram1_in_ready),
        .I3(Q),
        .I4(\count_reg[1]_0 ),
        .I5(join1_in_ready),
        .O(s_axis_tready_i_1__3_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__3_n_0),
        .Q(join1_in_ready),
        .S(\count_reg[0]_0 ));
  LUT2 #(
    .INIT(4'hB)) 
    \valid_pipeline[17]_i_1__0 
       (.I0(join1_in_ready),
        .I1(\count_reg[1]_0 ),
        .O(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1451" *) 
  LUT2 #(
    .INIT(4'hB)) 
    \valid_pipeline[1]_i_1__0 
       (.I0(join1_in_ready),
        .I1(Q),
        .O(E));
  (* SOFT_HLUTNM = "soft_lutpair1452" *) 
  LUT2 #(
    .INIT(4'hE)) 
    \valid_pipeline_reg[16]_srl17___inst_u_axis_ggx_control_u_sampler_scram1_valid_pipeline_reg_r_130_i_1 
       (.I0(count[1]),
        .I1(count[0]),
        .O(scram1_v));
  (* SOFT_HLUTNM = "soft_lutpair1451" *) 
  LUT4 #(
    .INIT(16'h7F80)) 
    wr_ptr_i_1__3
       (.I0(Q),
        .I1(\count_reg[1]_0 ),
        .I2(join1_in_ready),
        .I3(wr_ptr),
        .O(wr_ptr_i_1__3_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__3_n_0),
        .Q(wr_ptr),
        .R(\count_reg[0]_0 ));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep__parameterized0
   (in_fifo_last,
    aresetn_0,
    E,
    \count_reg[0]_0 ,
    m_axis_tdata,
    \count_reg[0]_1 ,
    \count_reg[0]_2 ,
    \count_reg[0]_3 ,
    \count_reg[0]_4 ,
    \count_reg[0]_5 ,
    \count_reg[0]_6 ,
    \count_reg[0]_7 ,
    \count_reg[0]_8 ,
    \count_reg[0]_9 ,
    \count_reg[0]_10 ,
    \count_reg[0]_11 ,
    \count_reg[0]_12 ,
    \count_reg[0]_13 ,
    \count_reg[0]_14 ,
    \count_reg[0]_15 ,
    \count_reg[0]_16 ,
    \count_reg[0]_17 ,
    \count_reg[0]_18 ,
    \count_reg[0]_19 ,
    \count_reg[0]_20 ,
    \count_reg[0]_21 ,
    \count_reg[0]_22 ,
    \count_reg[0]_23 ,
    \count_reg[0]_24 ,
    \count_reg[0]_25 ,
    \count_reg[0]_26 ,
    \count_reg[0]_27 ,
    \count_reg[0]_28 ,
    \count_reg[0]_29 ,
    \count_reg[0]_30 ,
    \count_reg[0]_31 ,
    in_fifo_valid,
    scram0_in_ready,
    scram1_in_ready,
    aresetn_1,
    \meta0_wr_ptr_reg[6] ,
    \meta0_wr_ptr_reg[7] ,
    aresetn_2,
    aresetn_3,
    \count_reg[0]_32 ,
    aclk,
    sampler_out_last,
    proj_in_valid,
    aresetn,
    sqrt_r_in_ready,
    Q,
    \yt4_reg[0] ,
    \yt4_reg[0]_0 ,
    scram0_out_v,
    scram1_out_v,
    s_axis_tdata);
  output in_fifo_last;
  output aresetn_0;
  output [0:0]E;
  output \count_reg[0]_0 ;
  output [63:0]m_axis_tdata;
  output \count_reg[0]_1 ;
  output \count_reg[0]_2 ;
  output \count_reg[0]_3 ;
  output \count_reg[0]_4 ;
  output \count_reg[0]_5 ;
  output \count_reg[0]_6 ;
  output \count_reg[0]_7 ;
  output \count_reg[0]_8 ;
  output \count_reg[0]_9 ;
  output \count_reg[0]_10 ;
  output \count_reg[0]_11 ;
  output \count_reg[0]_12 ;
  output \count_reg[0]_13 ;
  output \count_reg[0]_14 ;
  output \count_reg[0]_15 ;
  output \count_reg[0]_16 ;
  output \count_reg[0]_17 ;
  output \count_reg[0]_18 ;
  output \count_reg[0]_19 ;
  output \count_reg[0]_20 ;
  output \count_reg[0]_21 ;
  output \count_reg[0]_22 ;
  output \count_reg[0]_23 ;
  output \count_reg[0]_24 ;
  output \count_reg[0]_25 ;
  output \count_reg[0]_26 ;
  output \count_reg[0]_27 ;
  output \count_reg[0]_28 ;
  output \count_reg[0]_29 ;
  output \count_reg[0]_30 ;
  output \count_reg[0]_31 ;
  output in_fifo_valid;
  output scram0_in_ready;
  output scram1_in_ready;
  output aresetn_1;
  output \meta0_wr_ptr_reg[6] ;
  output \meta0_wr_ptr_reg[7] ;
  output aresetn_2;
  output aresetn_3;
  input \count_reg[0]_32 ;
  input aclk;
  input sampler_out_last;
  input proj_in_valid;
  input aresetn;
  input sqrt_r_in_ready;
  input [1:0]Q;
  input [0:0]\yt4_reg[0] ;
  input \yt4_reg[0]_0 ;
  input scram0_out_v;
  input scram1_out_v;
  input [95:0]s_axis_tdata;

  wire [0:0]E;
  wire [1:0]Q;
  wire aclk;
  wire aresetn;
  wire aresetn_0;
  wire aresetn_1;
  wire aresetn_2;
  wire aresetn_3;
  wire \count[0]_i_1_n_0 ;
  wire \count[1]_i_1_n_0 ;
  wire \count_reg[0]_0 ;
  wire \count_reg[0]_1 ;
  wire \count_reg[0]_10 ;
  wire \count_reg[0]_11 ;
  wire \count_reg[0]_12 ;
  wire \count_reg[0]_13 ;
  wire \count_reg[0]_14 ;
  wire \count_reg[0]_15 ;
  wire \count_reg[0]_16 ;
  wire \count_reg[0]_17 ;
  wire \count_reg[0]_18 ;
  wire \count_reg[0]_19 ;
  wire \count_reg[0]_2 ;
  wire \count_reg[0]_20 ;
  wire \count_reg[0]_21 ;
  wire \count_reg[0]_22 ;
  wire \count_reg[0]_23 ;
  wire \count_reg[0]_24 ;
  wire \count_reg[0]_25 ;
  wire \count_reg[0]_26 ;
  wire \count_reg[0]_27 ;
  wire \count_reg[0]_28 ;
  wire \count_reg[0]_29 ;
  wire \count_reg[0]_3 ;
  wire \count_reg[0]_30 ;
  wire \count_reg[0]_31 ;
  wire \count_reg[0]_32 ;
  wire \count_reg[0]_4 ;
  wire \count_reg[0]_5 ;
  wire \count_reg[0]_6 ;
  wire \count_reg[0]_7 ;
  wire \count_reg[0]_8 ;
  wire \count_reg[0]_9 ;
  wire \count_reg_n_0_[0] ;
  wire \count_reg_n_0_[1] ;
  wire [31:0]in_fifo_data;
  wire in_fifo_last;
  wire in_fifo_valid;
  wire [63:0]m_axis_tdata;
  wire \meta0_wr_ptr_reg[6] ;
  wire \meta0_wr_ptr_reg[7] ;
  wire p_0_in;
  wire proj_in_ready;
  wire proj_in_valid;
  wire rd_ptr;
  wire rd_ptr_i_1__4_n_0;
  wire [95:0]s_axis_tdata;
  wire s_axis_tready_i_1__4_n_0;
  wire sampler_out_last;
  wire scram0_in_ready;
  wire scram0_out_v;
  wire scram1_in_ready;
  wire scram1_out_v;
  wire sqrt_r_in_ready;
  wire wr_ptr;
  wire wr_ptr_i_1__5_n_0;
  wire [0:0]\yt4_reg[0] ;
  wire \yt4_reg[0]_0 ;
  wire NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED;

  (* SOFT_HLUTNM = "soft_lutpair313" *) 
  LUT5 #(
    .INIT(32'hA7585858)) 
    \count[0]_i_1 
       (.I0(sqrt_r_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(proj_in_ready),
        .I4(proj_in_valid),
        .O(\count[0]_i_1_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair313" *) 
  LUT5 #(
    .INIT(32'h9CC4C4C4)) 
    \count[1]_i_1 
       (.I0(sqrt_r_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(proj_in_ready),
        .I4(proj_in_valid),
        .O(\count[1]_i_1_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1_n_0 ),
        .Q(\count_reg_n_0_[0] ),
        .R(\count_reg[0]_32 ));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1_n_0 ),
        .Q(\count_reg_n_0_[1] ),
        .R(\count_reg[0]_32 ));
  (* RTL_RAM_BITS = "2" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_last_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_TDP" *) 
  (* XILINX_LEGACY_PRIM = "RAM16X1D" *) 
  (* XILINX_TRANSFORM_PINMAP = "GND:DPRA4,A4" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "0" *) 
  RAM32X1D #(
    .INIT(32'h00000000)) 
    mem_last_reg_0_1_0_0
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(sampler_out_last),
        .DPO(in_fifo_last),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "5" *) 
  RAM32M mem_reg_0_1_0_5
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[1:0]),
        .DIB(s_axis_tdata[3:2]),
        .DIC(s_axis_tdata[5:4]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[1:0]),
        .DOB(in_fifo_data[3:2]),
        .DOC(in_fifo_data[5:4]),
        .DOD(NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_0_5_i_1__3
       (.I0(proj_in_ready),
        .I1(proj_in_valid),
        .I2(aresetn),
        .O(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[13:12]),
        .DIB(s_axis_tdata[15:14]),
        .DIC(s_axis_tdata[17:16]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[13:12]),
        .DOB(in_fifo_data[15:14]),
        .DOC(in_fifo_data[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[19:18]),
        .DIB(s_axis_tdata[21:20]),
        .DIC(s_axis_tdata[23:22]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[19:18]),
        .DOB(in_fifo_data[21:20]),
        .DOC(in_fifo_data[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[25:24]),
        .DIB(s_axis_tdata[27:26]),
        .DIC(s_axis_tdata[29:28]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[25:24]),
        .DOB(in_fifo_data[27:26]),
        .DOC(in_fifo_data[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[31:30]),
        .DIB(s_axis_tdata[33:32]),
        .DIC(s_axis_tdata[35:34]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[31:30]),
        .DOB(m_axis_tdata[1:0]),
        .DOC(m_axis_tdata[3:2]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[37:36]),
        .DIB(s_axis_tdata[39:38]),
        .DIC(s_axis_tdata[41:40]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[5:4]),
        .DOB(m_axis_tdata[7:6]),
        .DOC(m_axis_tdata[9:8]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[43:42]),
        .DIB(s_axis_tdata[45:44]),
        .DIC(s_axis_tdata[47:46]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[11:10]),
        .DOB(m_axis_tdata[13:12]),
        .DOC(m_axis_tdata[15:14]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[49:48]),
        .DIB(s_axis_tdata[51:50]),
        .DIC(s_axis_tdata[53:52]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[17:16]),
        .DOB(m_axis_tdata[19:18]),
        .DOC(m_axis_tdata[21:20]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[55:54]),
        .DIB(s_axis_tdata[57:56]),
        .DIC(s_axis_tdata[59:58]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[23:22]),
        .DOB(m_axis_tdata[25:24]),
        .DOC(m_axis_tdata[27:26]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "60" *) 
  (* ram_slice_end = "65" *) 
  RAM32M mem_reg_0_1_60_65
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[61:60]),
        .DIB(s_axis_tdata[63:62]),
        .DIC(s_axis_tdata[65:64]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[29:28]),
        .DOB(m_axis_tdata[31:30]),
        .DOC(m_axis_tdata[33:32]),
        .DOD(NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "66" *) 
  (* ram_slice_end = "71" *) 
  RAM32M mem_reg_0_1_66_71
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[67:66]),
        .DIB(s_axis_tdata[69:68]),
        .DIC(s_axis_tdata[71:70]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[35:34]),
        .DOB(m_axis_tdata[37:36]),
        .DOC(m_axis_tdata[39:38]),
        .DOD(NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "6" *) 
  (* ram_slice_end = "11" *) 
  RAM32M mem_reg_0_1_6_11
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[7:6]),
        .DIB(s_axis_tdata[9:8]),
        .DIC(s_axis_tdata[11:10]),
        .DID({1'b0,1'b0}),
        .DOA(in_fifo_data[7:6]),
        .DOB(in_fifo_data[9:8]),
        .DOC(in_fifo_data[11:10]),
        .DOD(NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "72" *) 
  (* ram_slice_end = "77" *) 
  RAM32M mem_reg_0_1_72_77
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[73:72]),
        .DIB(s_axis_tdata[75:74]),
        .DIC(s_axis_tdata[77:76]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[41:40]),
        .DOB(m_axis_tdata[43:42]),
        .DOC(m_axis_tdata[45:44]),
        .DOD(NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "78" *) 
  (* ram_slice_end = "83" *) 
  RAM32M mem_reg_0_1_78_83
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[79:78]),
        .DIB(s_axis_tdata[81:80]),
        .DIC(s_axis_tdata[83:82]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[47:46]),
        .DOB(m_axis_tdata[49:48]),
        .DOC(m_axis_tdata[51:50]),
        .DOD(NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "84" *) 
  (* ram_slice_end = "89" *) 
  RAM32M mem_reg_0_1_84_89
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[85:84]),
        .DIB(s_axis_tdata[87:86]),
        .DIC(s_axis_tdata[89:88]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[53:52]),
        .DOB(m_axis_tdata[55:54]),
        .DOC(m_axis_tdata[57:56]),
        .DOD(NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "192" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_in_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "90" *) 
  (* ram_slice_end = "95" *) 
  RAM32M mem_reg_0_1_90_95
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[91:90]),
        .DIB(s_axis_tdata[93:92]),
        .DIC(s_axis_tdata[95:94]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[59:58]),
        .DOB(m_axis_tdata[61:60]),
        .DOC(m_axis_tdata[63:62]),
        .DOD(NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in));
  LUT5 #(
    .INIT(32'h0000A800)) 
    meta0_last_reg_0_127_0_0_i_1__0
       (.I0(aresetn),
        .I1(\count_reg_n_0_[0] ),
        .I2(\count_reg_n_0_[1] ),
        .I3(sqrt_r_in_ready),
        .I4(Q[1]),
        .O(aresetn_0));
  LUT5 #(
    .INIT(32'hA8000000)) 
    meta0_last_reg_128_255_0_0_i_1
       (.I0(aresetn),
        .I1(\count_reg_n_0_[0] ),
        .I2(\count_reg_n_0_[1] ),
        .I3(sqrt_r_in_ready),
        .I4(Q[1]),
        .O(aresetn_3));
  LUT6 #(
    .INIT(64'h000000000000A800)) 
    meta0_u2_reg_0_63_0_2_i_1
       (.I0(aresetn),
        .I1(\count_reg_n_0_[0] ),
        .I2(\count_reg_n_0_[1] ),
        .I3(sqrt_r_in_ready),
        .I4(Q[0]),
        .I5(Q[1]),
        .O(aresetn_2));
  LUT6 #(
    .INIT(64'h4040400000000000)) 
    meta0_u2_reg_128_191_0_2_i_1
       (.I0(Q[0]),
        .I1(Q[1]),
        .I2(sqrt_r_in_ready),
        .I3(\count_reg_n_0_[1] ),
        .I4(\count_reg_n_0_[0] ),
        .I5(aresetn),
        .O(\meta0_wr_ptr_reg[6] ));
  LUT6 #(
    .INIT(64'hA800000000000000)) 
    meta0_u2_reg_192_255_0_2_i_1
       (.I0(aresetn),
        .I1(\count_reg_n_0_[0] ),
        .I2(\count_reg_n_0_[1] ),
        .I3(sqrt_r_in_ready),
        .I4(Q[0]),
        .I5(Q[1]),
        .O(aresetn_1));
  LUT6 #(
    .INIT(64'h4040400000000000)) 
    meta0_u2_reg_64_127_0_2_i_1
       (.I0(Q[1]),
        .I1(Q[0]),
        .I2(sqrt_r_in_ready),
        .I3(\count_reg_n_0_[1] ),
        .I4(\count_reg_n_0_[0] ),
        .I5(aresetn),
        .O(\meta0_wr_ptr_reg[7] ));
  LUT3 #(
    .INIT(8'hE0)) 
    meta0_vhz_reg_i_2
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_r_in_ready),
        .O(E));
  (* SOFT_HLUTNM = "soft_lutpair317" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][42]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[26]),
        .O(\count_reg[0]_5 ));
  (* SOFT_HLUTNM = "soft_lutpair316" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][43]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[27]),
        .O(\count_reg[0]_4 ));
  (* SOFT_HLUTNM = "soft_lutpair316" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][44]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[28]),
        .O(\count_reg[0]_3 ));
  (* SOFT_HLUTNM = "soft_lutpair315" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][45]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[29]),
        .O(\count_reg[0]_2 ));
  (* SOFT_HLUTNM = "soft_lutpair315" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][46]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[30]),
        .O(\count_reg[0]_1 ));
  (* SOFT_HLUTNM = "soft_lutpair314" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][47]_i_1__0 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[31]),
        .O(\count_reg[0]_0 ));
  (* SOFT_HLUTNM = "soft_lutpair327" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][42]_srl11___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_157_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[6]),
        .O(\count_reg[0]_25 ));
  (* SOFT_HLUTNM = "soft_lutpair326" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][43]_srl11___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_157_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[7]),
        .O(\count_reg[0]_24 ));
  (* SOFT_HLUTNM = "soft_lutpair328" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][42]_srl12___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_158_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[4]),
        .O(\count_reg[0]_27 ));
  (* SOFT_HLUTNM = "soft_lutpair327" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][43]_srl12___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_158_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[5]),
        .O(\count_reg[0]_26 ));
  (* SOFT_HLUTNM = "soft_lutpair329" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][42]_srl13___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_159_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[2]),
        .O(\count_reg[0]_29 ));
  (* SOFT_HLUTNM = "soft_lutpair328" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][43]_srl13___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_159_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[3]),
        .O(\count_reg[0]_28 ));
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][42]_srl14___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_160_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[0]),
        .O(\count_reg[0]_31 ));
  (* SOFT_HLUTNM = "soft_lutpair329" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][43]_srl14___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_160_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[1]),
        .O(\count_reg[0]_30 ));
  (* SOFT_HLUTNM = "soft_lutpair318" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][42]_srl2___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_148_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[24]),
        .O(\count_reg[0]_7 ));
  (* SOFT_HLUTNM = "soft_lutpair317" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][43]_srl2___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_148_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[25]),
        .O(\count_reg[0]_6 ));
  (* SOFT_HLUTNM = "soft_lutpair319" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][42]_srl3___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_149_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[22]),
        .O(\count_reg[0]_9 ));
  (* SOFT_HLUTNM = "soft_lutpair318" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][43]_srl3___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_149_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[23]),
        .O(\count_reg[0]_8 ));
  (* SOFT_HLUTNM = "soft_lutpair320" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][42]_srl4___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_150_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[20]),
        .O(\count_reg[0]_11 ));
  (* SOFT_HLUTNM = "soft_lutpair319" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][43]_srl4___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_150_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[21]),
        .O(\count_reg[0]_10 ));
  (* SOFT_HLUTNM = "soft_lutpair321" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][42]_srl5___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_151_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[18]),
        .O(\count_reg[0]_13 ));
  (* SOFT_HLUTNM = "soft_lutpair320" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][43]_srl5___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_151_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[19]),
        .O(\count_reg[0]_12 ));
  (* SOFT_HLUTNM = "soft_lutpair322" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][42]_srl6___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_152_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[16]),
        .O(\count_reg[0]_15 ));
  (* SOFT_HLUTNM = "soft_lutpair321" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][43]_srl6___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_152_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[17]),
        .O(\count_reg[0]_14 ));
  (* SOFT_HLUTNM = "soft_lutpair323" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][42]_srl7___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_153_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[14]),
        .O(\count_reg[0]_17 ));
  (* SOFT_HLUTNM = "soft_lutpair322" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][43]_srl7___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_153_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[15]),
        .O(\count_reg[0]_16 ));
  (* SOFT_HLUTNM = "soft_lutpair324" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][42]_srl8___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_154_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[12]),
        .O(\count_reg[0]_19 ));
  (* SOFT_HLUTNM = "soft_lutpair323" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][43]_srl8___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_154_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[13]),
        .O(\count_reg[0]_18 ));
  (* SOFT_HLUTNM = "soft_lutpair325" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][42]_srl9___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_155_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[10]),
        .O(\count_reg[0]_21 ));
  (* SOFT_HLUTNM = "soft_lutpair324" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][43]_srl9___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_155_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[11]),
        .O(\count_reg[0]_20 ));
  (* SOFT_HLUTNM = "soft_lutpair326" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][42]_srl10___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_156_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[8]),
        .O(\count_reg[0]_23 ));
  (* SOFT_HLUTNM = "soft_lutpair325" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][43]_srl10___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_156_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(in_fifo_data[9]),
        .O(\count_reg[0]_22 ));
  (* SOFT_HLUTNM = "soft_lutpair314" *) 
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__4
       (.I0(sqrt_r_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__4_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__4_n_0),
        .Q(rd_ptr),
        .R(\count_reg[0]_32 ));
  (* SOFT_HLUTNM = "soft_lutpair312" *) 
  LUT5 #(
    .INIT(32'h39737373)) 
    s_axis_tready_i_1__4
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_r_in_ready),
        .I3(proj_in_valid),
        .I4(proj_in_ready),
        .O(s_axis_tready_i_1__4_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__4_n_0),
        .Q(proj_in_ready),
        .S(\count_reg[0]_32 ));
  LUT4 #(
    .INIT(16'h80FF)) 
    \seed_pipeline[0][31]_i_1 
       (.I0(proj_in_ready),
        .I1(\yt4_reg[0] ),
        .I2(\yt4_reg[0]_0 ),
        .I3(scram0_out_v),
        .O(scram0_in_ready));
  LUT4 #(
    .INIT(16'h80FF)) 
    \seed_pipeline[0][31]_i_1__0 
       (.I0(proj_in_ready),
        .I1(\yt4_reg[0] ),
        .I2(\yt4_reg[0]_0 ),
        .I3(scram1_out_v),
        .O(scram1_in_ready));
  (* SOFT_HLUTNM = "soft_lutpair312" *) 
  LUT2 #(
    .INIT(4'hE)) 
    \valid_reg[22]_srl23___inst_u_axis_ggx_control_u_projected_area_u_sqrt_r_valid_reg_r_169_i_1 
       (.I0(\count_reg_n_0_[1] ),
        .I1(\count_reg_n_0_[0] ),
        .O(in_fifo_valid));
  LUT3 #(
    .INIT(8'h78)) 
    wr_ptr_i_1__5
       (.I0(proj_in_valid),
        .I1(proj_in_ready),
        .I2(wr_ptr),
        .O(wr_ptr_i_1__5_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__5_n_0),
        .Q(wr_ptr),
        .R(\count_reg[0]_32 ));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep__parameterized1
   (sqrt_in_ready,
    s_axis_tready,
    \count_reg[0]_0 ,
    D,
    b0_valid_reg,
    E,
    \count_reg[0]_1 ,
    sqrt_out_valid,
    b0_valid,
    b0_to_b0r,
    aresetn,
    out,
    s_axis_tready_reg_0,
    aclk,
    Q);
  output sqrt_in_ready;
  output s_axis_tready;
  output \count_reg[0]_0 ;
  output [23:0]D;
  output b0_valid_reg;
  output [0:0]E;
  output \count_reg[0]_1 ;
  input sqrt_out_valid;
  input b0_valid;
  input b0_to_b0r;
  input aresetn;
  input [23:0]out;
  input s_axis_tready_reg_0;
  input aclk;
  input [23:0]Q;

  wire [23:0]D;
  wire [0:0]E;
  wire [23:0]Q;
  wire aclk;
  wire aresetn;
  wire [31:8]b0_in_uq032;
  wire b0_to_b0r;
  wire b0_valid;
  wire b0_valid_reg;
  wire [1:0]count;
  wire \count[0]_i_1_n_0 ;
  wire \count[1]_i_1_n_0 ;
  wire \count_reg[0]_0 ;
  wire \count_reg[0]_1 ;
  wire [23:0]out;
  wire p_0_in0_out;
  wire rd_ptr;
  wire rd_ptr_i_1_n_0;
  wire s_axis_tready;
  wire s_axis_tready_i_1_n_0;
  wire s_axis_tready_reg_0;
  wire sqrt_in_ready;
  wire sqrt_out_valid;
  wire wr_ptr;
  wire wr_ptr_i_1__0_n_0;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_31_DOD_UNCONNECTED;

  (* SOFT_HLUTNM = "soft_lutpair1324" *) 
  LUT4 #(
    .INIT(16'hEE0E)) 
    b0_last_i_1
       (.I0(count[0]),
        .I1(count[1]),
        .I2(b0_valid),
        .I3(b0_to_b0r),
        .O(\count_reg[0]_0 ));
  (* SOFT_HLUTNM = "soft_lutpair1326" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[10]_i_1 
       (.I0(b0_in_uq032[11]),
        .I1(aresetn),
        .I2(out[3]),
        .O(D[3]));
  (* SOFT_HLUTNM = "soft_lutpair1327" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[11]_i_1 
       (.I0(b0_in_uq032[12]),
        .I1(aresetn),
        .I2(out[4]),
        .O(D[4]));
  (* SOFT_HLUTNM = "soft_lutpair1327" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[12]_i_1 
       (.I0(b0_in_uq032[13]),
        .I1(aresetn),
        .I2(out[5]),
        .O(D[5]));
  (* SOFT_HLUTNM = "soft_lutpair1328" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[13]_i_1 
       (.I0(b0_in_uq032[14]),
        .I1(aresetn),
        .I2(out[6]),
        .O(D[6]));
  (* SOFT_HLUTNM = "soft_lutpair1328" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[14]_i_1 
       (.I0(b0_in_uq032[15]),
        .I1(aresetn),
        .I2(out[7]),
        .O(D[7]));
  (* SOFT_HLUTNM = "soft_lutpair1329" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[15]_i_1 
       (.I0(b0_in_uq032[16]),
        .I1(aresetn),
        .I2(out[8]),
        .O(D[8]));
  (* SOFT_HLUTNM = "soft_lutpair1329" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[16]_i_1 
       (.I0(b0_in_uq032[17]),
        .I1(aresetn),
        .I2(out[9]),
        .O(D[9]));
  (* SOFT_HLUTNM = "soft_lutpair1330" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[17]_i_1 
       (.I0(b0_in_uq032[18]),
        .I1(aresetn),
        .I2(out[10]),
        .O(D[10]));
  (* SOFT_HLUTNM = "soft_lutpair1330" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[18]_i_1 
       (.I0(b0_in_uq032[19]),
        .I1(aresetn),
        .I2(out[11]),
        .O(D[11]));
  (* SOFT_HLUTNM = "soft_lutpair1331" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[19]_i_1 
       (.I0(b0_in_uq032[20]),
        .I1(aresetn),
        .I2(out[12]),
        .O(D[12]));
  (* SOFT_HLUTNM = "soft_lutpair1331" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[20]_i_1 
       (.I0(b0_in_uq032[21]),
        .I1(aresetn),
        .I2(out[13]),
        .O(D[13]));
  (* SOFT_HLUTNM = "soft_lutpair1332" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[21]_i_1 
       (.I0(b0_in_uq032[22]),
        .I1(aresetn),
        .I2(out[14]),
        .O(D[14]));
  (* SOFT_HLUTNM = "soft_lutpair1332" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[22]_i_1 
       (.I0(b0_in_uq032[23]),
        .I1(aresetn),
        .I2(out[15]),
        .O(D[15]));
  (* SOFT_HLUTNM = "soft_lutpair1333" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[23]_i_1 
       (.I0(b0_in_uq032[24]),
        .I1(aresetn),
        .I2(out[16]),
        .O(D[16]));
  (* SOFT_HLUTNM = "soft_lutpair1333" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[24]_i_1 
       (.I0(b0_in_uq032[25]),
        .I1(aresetn),
        .I2(out[17]),
        .O(D[17]));
  (* SOFT_HLUTNM = "soft_lutpair1334" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[25]_i_1 
       (.I0(b0_in_uq032[26]),
        .I1(aresetn),
        .I2(out[18]),
        .O(D[18]));
  (* SOFT_HLUTNM = "soft_lutpair1334" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[26]_i_1 
       (.I0(b0_in_uq032[27]),
        .I1(aresetn),
        .I2(out[19]),
        .O(D[19]));
  (* SOFT_HLUTNM = "soft_lutpair1335" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[27]_i_1 
       (.I0(b0_in_uq032[28]),
        .I1(aresetn),
        .I2(out[20]),
        .O(D[20]));
  (* SOFT_HLUTNM = "soft_lutpair1335" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[28]_i_1 
       (.I0(b0_in_uq032[29]),
        .I1(aresetn),
        .I2(out[21]),
        .O(D[21]));
  (* SOFT_HLUTNM = "soft_lutpair1336" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[29]_i_1 
       (.I0(b0_in_uq032[30]),
        .I1(aresetn),
        .I2(out[22]),
        .O(D[22]));
  (* SOFT_HLUTNM = "soft_lutpair1323" *) 
  LUT5 #(
    .INIT(32'hEE0EFFFF)) 
    \b0_t3_s[30]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(b0_valid),
        .I3(b0_to_b0r),
        .I4(aresetn),
        .O(E));
  (* SOFT_HLUTNM = "soft_lutpair1336" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[30]_i_2 
       (.I0(b0_in_uq032[31]),
        .I1(aresetn),
        .I2(out[23]),
        .O(D[23]));
  (* SOFT_HLUTNM = "soft_lutpair1323" *) 
  LUT5 #(
    .INIT(32'hEE0E0000)) 
    \b0_t3_s[31]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(b0_valid),
        .I3(b0_to_b0r),
        .I4(aresetn),
        .O(\count_reg[0]_1 ));
  (* SOFT_HLUTNM = "soft_lutpair1325" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[7]_i_1 
       (.I0(b0_in_uq032[8]),
        .I1(aresetn),
        .I2(out[0]),
        .O(D[0]));
  (* SOFT_HLUTNM = "soft_lutpair1325" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[8]_i_1 
       (.I0(b0_in_uq032[9]),
        .I1(aresetn),
        .I2(out[1]),
        .O(D[1]));
  (* SOFT_HLUTNM = "soft_lutpair1326" *) 
  LUT3 #(
    .INIT(8'hB8)) 
    \b0_t3_s[9]_i_1 
       (.I0(b0_in_uq032[10]),
        .I1(aresetn),
        .I2(out[2]),
        .O(D[2]));
  LUT4 #(
    .INIT(16'hFCFE)) 
    b0_valid_i_1
       (.I0(b0_valid),
        .I1(count[1]),
        .I2(count[0]),
        .I3(b0_to_b0r),
        .O(b0_valid_reg));
  LUT6 #(
    .INIT(64'hBB4F44B044B044B0)) 
    \count[0]_i_1 
       (.I0(b0_to_b0r),
        .I1(b0_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(s_axis_tready),
        .I5(sqrt_out_valid),
        .O(\count[0]_i_1_n_0 ));
  LUT6 #(
    .INIT(64'hB4F0F040F040F040)) 
    \count[1]_i_1 
       (.I0(b0_to_b0r),
        .I1(b0_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(s_axis_tready),
        .I5(sqrt_out_valid),
        .O(\count[1]_i_1_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1_n_0 ),
        .Q(count[0]),
        .R(s_axis_tready_reg_0));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1_n_0 ),
        .Q(count[1]),
        .R(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1337" *) 
  LUT2 #(
    .INIT(4'hB)) 
    m00_axis_tvalid_i_1__0
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .O(sqrt_in_ready));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(Q[5:4]),
        .DIB(Q[7:6]),
        .DIC(Q[9:8]),
        .DID({1'b0,1'b0}),
        .DOA(b0_in_uq032[13:12]),
        .DOB(b0_in_uq032[15:14]),
        .DOC(b0_in_uq032[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_12_17_i_1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(aresetn),
        .O(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(Q[11:10]),
        .DIB(Q[13:12]),
        .DIC(Q[15:14]),
        .DID({1'b0,1'b0}),
        .DOA(b0_in_uq032[19:18]),
        .DOB(b0_in_uq032[21:20]),
        .DOC(b0_in_uq032[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(Q[17:16]),
        .DIB(Q[19:18]),
        .DIC(Q[21:20]),
        .DID({1'b0,1'b0}),
        .DOA(b0_in_uq032[25:24]),
        .DOB(b0_in_uq032[27:26]),
        .DOC(b0_in_uq032[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "31" *) 
  RAM32M #(
    .INIT_B(64'h0000000000000000),
    .INIT_C(64'h0000000000000000)) 
    mem_reg_0_1_30_31
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(Q[23:22]),
        .DIB(Q[1:0]),
        .DIC(Q[3:2]),
        .DID({1'b0,1'b0}),
        .DOA(b0_in_uq032[31:30]),
        .DOB(b0_in_uq032[9:8]),
        .DOC(b0_in_uq032[11:10]),
        .DOD(NLW_mem_reg_0_1_30_31_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* SOFT_HLUTNM = "soft_lutpair1324" *) 
  LUT5 #(
    .INIT(32'h444FBBB0)) 
    rd_ptr_i_1
       (.I0(b0_to_b0r),
        .I1(b0_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(rd_ptr),
        .O(rd_ptr_i_1_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1_n_0),
        .Q(rd_ptr),
        .R(s_axis_tready_reg_0));
  LUT6 #(
    .INIT(64'h3393773777377737)) 
    s_axis_tready_i_1
       (.I0(count[0]),
        .I1(count[1]),
        .I2(b0_valid),
        .I3(b0_to_b0r),
        .I4(sqrt_out_valid),
        .I5(s_axis_tready),
        .O(s_axis_tready_i_1_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1_n_0),
        .Q(s_axis_tready),
        .S(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1337" *) 
  LUT3 #(
    .INIT(8'h78)) 
    wr_ptr_i_1__0
       (.I0(sqrt_out_valid),
        .I1(s_axis_tready),
        .I2(wr_ptr),
        .O(wr_ptr_i_1__0_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__0_n_0),
        .Q(wr_ptr),
        .R(s_axis_tready_reg_0));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep__parameterized1_6
   (c0_valid_reg,
    s1b_valid_reg,
    s1bp_valid_reg,
    s2_valid_reg,
    s2p_valid_reg,
    s1_valid_reg,
    s1bp_to_s2,
    s1bp_valid_reg_0,
    aresetn_0,
    s1b_to_s1bp,
    s2_to_s2p,
    s2p_to_c0,
    \count_reg[0]_0 ,
    \count_reg[0]_1 ,
    \count_reg[0]_2 ,
    \count_reg[0]_3 ,
    \count_reg[0]_4 ,
    \count_reg[0]_5 ,
    \count_reg[0]_6 ,
    \count_reg[0]_7 ,
    \count_reg[0]_8 ,
    \count_reg[0]_9 ,
    \count_reg[0]_10 ,
    \count_reg[0]_11 ,
    \count_reg[0]_12 ,
    \count_reg[0]_13 ,
    \count_reg[0]_14 ,
    \count_reg[0]_15 ,
    \count_reg[0]_16 ,
    \count_reg[0]_17 ,
    \count_reg[0]_18 ,
    \count_reg[0]_19 ,
    \count_reg[0]_20 ,
    \count_reg[0]_21 ,
    \count_reg[0]_22 ,
    \count_reg[0]_23 ,
    \count_reg[0]_24 ,
    \count_reg[0]_25 ,
    \count_reg[0]_26 ,
    \count_reg[0]_27 ,
    \count_reg[0]_28 ,
    \count_reg[0]_29 ,
    \count_reg[0]_30 ,
    \count_reg[0]_31 ,
    sqrt_t_fifo_valid,
    aresetn_1,
    \meta2_wr_ptr_reg[6] ,
    \meta2_wr_ptr_reg[7] ,
    aresetn_2,
    aresetn_3,
    s_axis_tready_reg_0,
    aclk,
    s1b_valid,
    c0_valid,
    s2p_valid,
    s2_valid,
    s1bp_valid,
    s1_valid,
    trig_out_valid,
    aresetn,
    sqrt_t_in_ready,
    Q,
    P);
  output c0_valid_reg;
  output s1b_valid_reg;
  output s1bp_valid_reg;
  output s2_valid_reg;
  output s2p_valid_reg;
  output s1_valid_reg;
  output s1bp_to_s2;
  output s1bp_valid_reg_0;
  output aresetn_0;
  output s1b_to_s1bp;
  output s2_to_s2p;
  output s2p_to_c0;
  output \count_reg[0]_0 ;
  output \count_reg[0]_1 ;
  output \count_reg[0]_2 ;
  output \count_reg[0]_3 ;
  output \count_reg[0]_4 ;
  output \count_reg[0]_5 ;
  output \count_reg[0]_6 ;
  output \count_reg[0]_7 ;
  output \count_reg[0]_8 ;
  output \count_reg[0]_9 ;
  output \count_reg[0]_10 ;
  output \count_reg[0]_11 ;
  output \count_reg[0]_12 ;
  output \count_reg[0]_13 ;
  output \count_reg[0]_14 ;
  output \count_reg[0]_15 ;
  output \count_reg[0]_16 ;
  output \count_reg[0]_17 ;
  output \count_reg[0]_18 ;
  output \count_reg[0]_19 ;
  output \count_reg[0]_20 ;
  output \count_reg[0]_21 ;
  output \count_reg[0]_22 ;
  output \count_reg[0]_23 ;
  output \count_reg[0]_24 ;
  output \count_reg[0]_25 ;
  output \count_reg[0]_26 ;
  output \count_reg[0]_27 ;
  output \count_reg[0]_28 ;
  output \count_reg[0]_29 ;
  output \count_reg[0]_30 ;
  output \count_reg[0]_31 ;
  output sqrt_t_fifo_valid;
  output aresetn_1;
  output \meta2_wr_ptr_reg[6] ;
  output \meta2_wr_ptr_reg[7] ;
  output aresetn_2;
  output aresetn_3;
  input s_axis_tready_reg_0;
  input aclk;
  input s1b_valid;
  input c0_valid;
  input s2p_valid;
  input s2_valid;
  input s1bp_valid;
  input s1_valid;
  input trig_out_valid;
  input aresetn;
  input sqrt_t_in_ready;
  input [1:0]Q;
  input [32:0]P;

  wire [32:0]P;
  wire [1:0]Q;
  wire aclk;
  wire aresetn;
  wire aresetn_0;
  wire aresetn_1;
  wire aresetn_2;
  wire aresetn_3;
  wire c0_valid;
  wire c0_valid_reg;
  wire \count[0]_i_1_n_0 ;
  wire \count[1]_i_1_n_0 ;
  wire \count_reg[0]_0 ;
  wire \count_reg[0]_1 ;
  wire \count_reg[0]_10 ;
  wire \count_reg[0]_11 ;
  wire \count_reg[0]_12 ;
  wire \count_reg[0]_13 ;
  wire \count_reg[0]_14 ;
  wire \count_reg[0]_15 ;
  wire \count_reg[0]_16 ;
  wire \count_reg[0]_17 ;
  wire \count_reg[0]_18 ;
  wire \count_reg[0]_19 ;
  wire \count_reg[0]_2 ;
  wire \count_reg[0]_20 ;
  wire \count_reg[0]_21 ;
  wire \count_reg[0]_22 ;
  wire \count_reg[0]_23 ;
  wire \count_reg[0]_24 ;
  wire \count_reg[0]_25 ;
  wire \count_reg[0]_26 ;
  wire \count_reg[0]_27 ;
  wire \count_reg[0]_28 ;
  wire \count_reg[0]_29 ;
  wire \count_reg[0]_3 ;
  wire \count_reg[0]_30 ;
  wire \count_reg[0]_31 ;
  wire \count_reg[0]_4 ;
  wire \count_reg[0]_5 ;
  wire \count_reg[0]_6 ;
  wire \count_reg[0]_7 ;
  wire \count_reg[0]_8 ;
  wire \count_reg[0]_9 ;
  wire \count_reg_n_0_[0] ;
  wire \count_reg_n_0_[1] ;
  wire mem_reg_0_1_0_5_i_2_n_0;
  wire mem_reg_0_1_0_5_i_3_n_0;
  wire mem_reg_0_1_0_5_i_4_n_0;
  wire mem_reg_0_1_0_5_i_5_n_0;
  wire mem_reg_0_1_0_5_i_6_n_0;
  wire mem_reg_0_1_0_5_i_7_n_0;
  wire mem_reg_0_1_12_17_i_1__2_n_0;
  wire mem_reg_0_1_12_17_i_2_n_0;
  wire mem_reg_0_1_12_17_i_3_n_0;
  wire mem_reg_0_1_12_17_i_4_n_0;
  wire mem_reg_0_1_12_17_i_5_n_0;
  wire mem_reg_0_1_12_17_i_6_n_0;
  wire mem_reg_0_1_18_23_i_1_n_0;
  wire mem_reg_0_1_18_23_i_2_n_0;
  wire mem_reg_0_1_18_23_i_3_n_0;
  wire mem_reg_0_1_18_23_i_4_n_0;
  wire mem_reg_0_1_18_23_i_5_n_0;
  wire mem_reg_0_1_18_23_i_6_n_0;
  wire mem_reg_0_1_24_29_i_1_n_0;
  wire mem_reg_0_1_24_29_i_2_n_0;
  wire mem_reg_0_1_24_29_i_3_n_0;
  wire mem_reg_0_1_24_29_i_4_n_0;
  wire mem_reg_0_1_24_29_i_5_n_0;
  wire mem_reg_0_1_24_29_i_6_n_0;
  wire mem_reg_0_1_30_31_i_1__0_n_0;
  wire mem_reg_0_1_30_31_i_1_n_0;
  wire mem_reg_0_1_6_11_i_1_n_0;
  wire mem_reg_0_1_6_11_i_2_n_0;
  wire mem_reg_0_1_6_11_i_3_n_0;
  wire mem_reg_0_1_6_11_i_4_n_0;
  wire mem_reg_0_1_6_11_i_5_n_0;
  wire mem_reg_0_1_6_11_i_6_n_0;
  wire \meta2_wr_ptr_reg[6] ;
  wire \meta2_wr_ptr_reg[7] ;
  wire p_0_in__1;
  wire rd_ptr;
  wire rd_ptr_i_1__5_n_0;
  wire s1_valid;
  wire s1_valid_reg;
  wire s1b_to_s1bp;
  wire s1b_valid;
  wire s1b_valid_reg;
  wire s1bp_to_s2;
  wire s1bp_valid;
  wire s1bp_valid_reg;
  wire s1bp_valid_reg_0;
  wire s2_to_s2p;
  wire s2_valid;
  wire s2_valid_reg;
  wire s2p_to_c0;
  wire s2p_valid;
  wire s2p_valid_reg;
  wire s_axis_tready_i_1__5_n_0;
  wire s_axis_tready_reg_0;
  wire [31:0]sqrt_t_fifo_arg_uq032;
  wire sqrt_t_fifo_ready;
  wire sqrt_t_fifo_valid;
  wire sqrt_t_in_ready;
  wire trig_out_valid;
  wire wr_ptr;
  wire wr_ptr_i_2_n_0;
  wire [1:0]NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire NLW_mem_reg_0_1_30_31_SPO_UNCONNECTED;
  wire NLW_mem_reg_0_1_30_31__0_SPO_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED;

  LUT3 #(
    .INIT(8'hA2)) 
    c0_last_i_1
       (.I0(s2p_valid),
        .I1(c0_valid),
        .I2(sqrt_t_fifo_ready),
        .O(s2p_to_c0));
  LUT5 #(
    .INIT(32'hAAAA2AAA)) 
    c0_t1_sq_q240_reg_i_1
       (.I0(s1bp_valid),
        .I1(s2_valid),
        .I2(s2p_valid),
        .I3(c0_valid),
        .I4(sqrt_t_fifo_ready),
        .O(s1bp_to_s2));
  LUT4 #(
    .INIT(16'hAA2A)) 
    c0_t1_sq_q240_reg_i_2
       (.I0(s2_valid),
        .I1(s2p_valid),
        .I2(c0_valid),
        .I3(sqrt_t_fifo_ready),
        .O(s2_to_s2p));
  LUT3 #(
    .INIT(8'hBA)) 
    c0_valid_i_1
       (.I0(s2p_valid),
        .I1(sqrt_t_fifo_ready),
        .I2(c0_valid),
        .O(s2p_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair374" *) 
  LUT5 #(
    .INIT(32'hA7585858)) 
    \count[0]_i_1 
       (.I0(sqrt_t_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(sqrt_t_fifo_ready),
        .I4(c0_valid),
        .O(\count[0]_i_1_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair374" *) 
  LUT5 #(
    .INIT(32'h9CC4C4C4)) 
    \count[1]_i_1 
       (.I0(sqrt_t_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(sqrt_t_fifo_ready),
        .I4(c0_valid),
        .O(\count[1]_i_1_n_0 ));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1_n_0 ),
        .Q(\count_reg_n_0_[0] ),
        .R(s_axis_tready_reg_0));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1_n_0 ),
        .Q(\count_reg_n_0_[1] ),
        .R(s_axis_tready_reg_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_sqrt_t_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "5" *) 
  RAM32M mem_reg_0_1_0_5
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({mem_reg_0_1_0_5_i_2_n_0,mem_reg_0_1_0_5_i_3_n_0}),
        .DIB({mem_reg_0_1_0_5_i_4_n_0,mem_reg_0_1_0_5_i_5_n_0}),
        .DIC({mem_reg_0_1_0_5_i_6_n_0,mem_reg_0_1_0_5_i_7_n_0}),
        .DID({1'b0,1'b0}),
        .DOA(sqrt_t_fifo_arg_uq032[1:0]),
        .DOB(sqrt_t_fifo_arg_uq032[3:2]),
        .DOC(sqrt_t_fifo_arg_uq032[5:4]),
        .DOD(NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_0_5_i_1__1
       (.I0(sqrt_t_fifo_ready),
        .I1(c0_valid),
        .I2(aresetn),
        .O(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_2
       (.I0(P[1]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_3
       (.I0(P[0]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_3_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_4
       (.I0(P[3]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_4_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_5
       (.I0(P[2]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_5_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_6
       (.I0(P[5]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_6_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_0_5_i_7
       (.I0(P[4]),
        .I1(P[32]),
        .O(mem_reg_0_1_0_5_i_7_n_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_sqrt_t_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({mem_reg_0_1_12_17_i_1__2_n_0,mem_reg_0_1_12_17_i_2_n_0}),
        .DIB({mem_reg_0_1_12_17_i_3_n_0,mem_reg_0_1_12_17_i_4_n_0}),
        .DIC({mem_reg_0_1_12_17_i_5_n_0,mem_reg_0_1_12_17_i_6_n_0}),
        .DID({1'b0,1'b0}),
        .DOA(sqrt_t_fifo_arg_uq032[13:12]),
        .DOB(sqrt_t_fifo_arg_uq032[15:14]),
        .DOC(sqrt_t_fifo_arg_uq032[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_1__2
       (.I0(P[13]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_1__2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_2
       (.I0(P[12]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_3
       (.I0(P[15]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_3_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_4
       (.I0(P[14]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_4_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_5
       (.I0(P[17]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_5_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_12_17_i_6
       (.I0(P[16]),
        .I1(P[32]),
        .O(mem_reg_0_1_12_17_i_6_n_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_sqrt_t_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({mem_reg_0_1_18_23_i_1_n_0,mem_reg_0_1_18_23_i_2_n_0}),
        .DIB({mem_reg_0_1_18_23_i_3_n_0,mem_reg_0_1_18_23_i_4_n_0}),
        .DIC({mem_reg_0_1_18_23_i_5_n_0,mem_reg_0_1_18_23_i_6_n_0}),
        .DID({1'b0,1'b0}),
        .DOA(sqrt_t_fifo_arg_uq032[19:18]),
        .DOB(sqrt_t_fifo_arg_uq032[21:20]),
        .DOC(sqrt_t_fifo_arg_uq032[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_1
       (.I0(P[19]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_1_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_2
       (.I0(P[18]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_3
       (.I0(P[21]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_3_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_4
       (.I0(P[20]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_4_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_5
       (.I0(P[23]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_5_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_18_23_i_6
       (.I0(P[22]),
        .I1(P[32]),
        .O(mem_reg_0_1_18_23_i_6_n_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_sqrt_t_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({mem_reg_0_1_24_29_i_1_n_0,mem_reg_0_1_24_29_i_2_n_0}),
        .DIB({mem_reg_0_1_24_29_i_3_n_0,mem_reg_0_1_24_29_i_4_n_0}),
        .DIC({mem_reg_0_1_24_29_i_5_n_0,mem_reg_0_1_24_29_i_6_n_0}),
        .DID({1'b0,1'b0}),
        .DOA(sqrt_t_fifo_arg_uq032[25:24]),
        .DOB(sqrt_t_fifo_arg_uq032[27:26]),
        .DOC(sqrt_t_fifo_arg_uq032[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_1
       (.I0(P[25]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_1_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_2
       (.I0(P[24]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_3
       (.I0(P[27]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_3_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_4
       (.I0(P[26]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_4_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_5
       (.I0(P[29]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_5_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_24_29_i_6
       (.I0(P[28]),
        .I1(P[32]),
        .O(mem_reg_0_1_24_29_i_6_n_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "design_1_ggx_0_0/inst/u_axis_ggx_control/u_projected_area/u_sqrt_t_fifo/mem_reg_0_1_30_31" *) 
  (* RTL_RAM_STYLE = "NONE" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "30" *) 
  RAM32X1D mem_reg_0_1_30_31
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(mem_reg_0_1_30_31_i_1_n_0),
        .DPO(sqrt_t_fifo_arg_uq032[30]),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_reg_0_1_30_31_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in__1));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "design_1_ggx_0_0/inst/u_axis_ggx_control/u_projected_area/u_sqrt_t_fifo/mem_reg_0_1_30_31" *) 
  (* RTL_RAM_STYLE = "NONE" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "31" *) 
  (* ram_slice_end = "31" *) 
  RAM32X1D mem_reg_0_1_30_31__0
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(mem_reg_0_1_30_31_i_1__0_n_0),
        .DPO(sqrt_t_fifo_arg_uq032[31]),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_reg_0_1_30_31__0_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_30_31_i_1
       (.I0(P[30]),
        .I1(P[32]),
        .O(mem_reg_0_1_30_31_i_1_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_30_31_i_1__0
       (.I0(P[31]),
        .I1(P[32]),
        .O(mem_reg_0_1_30_31_i_1__0_n_0));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "64" *) 
  (* RTL_RAM_NAME = "axis_ggx_control__GCB1/u_projected_area/u_sqrt_t_fifo/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "6" *) 
  (* ram_slice_end = "11" *) 
  RAM32M mem_reg_0_1_6_11
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA({mem_reg_0_1_6_11_i_1_n_0,mem_reg_0_1_6_11_i_2_n_0}),
        .DIB({mem_reg_0_1_6_11_i_3_n_0,mem_reg_0_1_6_11_i_4_n_0}),
        .DIC({mem_reg_0_1_6_11_i_5_n_0,mem_reg_0_1_6_11_i_6_n_0}),
        .DID({1'b0,1'b0}),
        .DOA(sqrt_t_fifo_arg_uq032[7:6]),
        .DOB(sqrt_t_fifo_arg_uq032[9:8]),
        .DOC(sqrt_t_fifo_arg_uq032[11:10]),
        .DOD(NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in__1));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_1
       (.I0(P[7]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_1_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_2
       (.I0(P[6]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_2_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_3
       (.I0(P[9]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_3_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_4
       (.I0(P[8]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_4_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_5
       (.I0(P[11]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_5_n_0));
  LUT2 #(
    .INIT(4'h1)) 
    mem_reg_0_1_6_11_i_6
       (.I0(P[10]),
        .I1(P[32]),
        .O(mem_reg_0_1_6_11_i_6_n_0));
  LUT5 #(
    .INIT(32'hBF00FFFF)) 
    meta1_vhz_reg_i_1
       (.I0(s1bp_to_s2),
        .I1(s1bp_valid),
        .I2(s1b_valid),
        .I3(trig_out_valid),
        .I4(aresetn),
        .O(s1bp_valid_reg_0));
  LUT6 #(
    .INIT(64'hAAAAAAAA2AAAAAAA)) 
    meta1_vhz_reg_i_3
       (.I0(s1b_valid),
        .I1(s1bp_valid),
        .I2(s2_valid),
        .I3(s2p_valid),
        .I4(c0_valid),
        .I5(sqrt_t_fifo_ready),
        .O(s1b_to_s1bp));
  LUT4 #(
    .INIT(16'h0080)) 
    meta2_last_reg_0_127_0_0_i_1
       (.I0(aresetn),
        .I1(c0_valid),
        .I2(sqrt_t_fifo_ready),
        .I3(Q[1]),
        .O(aresetn_0));
  LUT4 #(
    .INIT(16'h8000)) 
    meta2_last_reg_128_255_0_0_i_1
       (.I0(aresetn),
        .I1(c0_valid),
        .I2(sqrt_t_fifo_ready),
        .I3(Q[1]),
        .O(aresetn_3));
  LUT5 #(
    .INIT(32'h00000080)) 
    meta2_t2_reg_0_63_6_8_i_1
       (.I0(aresetn),
        .I1(c0_valid),
        .I2(sqrt_t_fifo_ready),
        .I3(Q[0]),
        .I4(Q[1]),
        .O(aresetn_2));
  LUT5 #(
    .INIT(32'h40000000)) 
    meta2_t2_reg_128_191_6_8_i_1
       (.I0(Q[0]),
        .I1(Q[1]),
        .I2(sqrt_t_fifo_ready),
        .I3(c0_valid),
        .I4(aresetn),
        .O(\meta2_wr_ptr_reg[6] ));
  LUT5 #(
    .INIT(32'h80000000)) 
    meta2_t2_reg_192_255_6_8_i_1
       (.I0(aresetn),
        .I1(c0_valid),
        .I2(sqrt_t_fifo_ready),
        .I3(Q[0]),
        .I4(Q[1]),
        .O(aresetn_1));
  LUT5 #(
    .INIT(32'h40000000)) 
    meta2_t2_reg_64_127_6_8_i_1
       (.I0(Q[1]),
        .I1(Q[0]),
        .I2(sqrt_t_fifo_ready),
        .I3(c0_valid),
        .I4(aresetn),
        .O(\meta2_wr_ptr_reg[7] ));
  (* SOFT_HLUTNM = "soft_lutpair378" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][42]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[26]),
        .O(\count_reg[0]_5 ));
  (* SOFT_HLUTNM = "soft_lutpair377" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][43]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[27]),
        .O(\count_reg[0]_4 ));
  (* SOFT_HLUTNM = "soft_lutpair377" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][44]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[28]),
        .O(\count_reg[0]_3 ));
  (* SOFT_HLUTNM = "soft_lutpair376" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][45]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[29]),
        .O(\count_reg[0]_2 ));
  (* SOFT_HLUTNM = "soft_lutpair376" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][46]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[30]),
        .O(\count_reg[0]_1 ));
  (* SOFT_HLUTNM = "soft_lutpair375" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][47]_i_1__1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[31]),
        .O(\count_reg[0]_0 ));
  (* SOFT_HLUTNM = "soft_lutpair388" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][42]_srl11___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_180_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[6]),
        .O(\count_reg[0]_25 ));
  (* SOFT_HLUTNM = "soft_lutpair387" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][43]_srl11___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_180_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[7]),
        .O(\count_reg[0]_24 ));
  (* SOFT_HLUTNM = "soft_lutpair389" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][42]_srl12___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_181_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[4]),
        .O(\count_reg[0]_27 ));
  (* SOFT_HLUTNM = "soft_lutpair388" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][43]_srl12___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_181_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[5]),
        .O(\count_reg[0]_26 ));
  (* SOFT_HLUTNM = "soft_lutpair390" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][42]_srl13___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_182_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[2]),
        .O(\count_reg[0]_29 ));
  (* SOFT_HLUTNM = "soft_lutpair389" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][43]_srl13___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_182_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[3]),
        .O(\count_reg[0]_28 ));
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][42]_srl14___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_183_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[0]),
        .O(\count_reg[0]_31 ));
  (* SOFT_HLUTNM = "soft_lutpair390" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][43]_srl14___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_183_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[1]),
        .O(\count_reg[0]_30 ));
  (* SOFT_HLUTNM = "soft_lutpair379" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][42]_srl2___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_171_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[24]),
        .O(\count_reg[0]_7 ));
  (* SOFT_HLUTNM = "soft_lutpair378" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][43]_srl2___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_171_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[25]),
        .O(\count_reg[0]_6 ));
  (* SOFT_HLUTNM = "soft_lutpair380" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][42]_srl3___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_172_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[22]),
        .O(\count_reg[0]_9 ));
  (* SOFT_HLUTNM = "soft_lutpair379" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][43]_srl3___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_172_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[23]),
        .O(\count_reg[0]_8 ));
  (* SOFT_HLUTNM = "soft_lutpair381" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][42]_srl4___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_173_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[20]),
        .O(\count_reg[0]_11 ));
  (* SOFT_HLUTNM = "soft_lutpair380" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][43]_srl4___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_173_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[21]),
        .O(\count_reg[0]_10 ));
  (* SOFT_HLUTNM = "soft_lutpair382" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][42]_srl5___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_174_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[18]),
        .O(\count_reg[0]_13 ));
  (* SOFT_HLUTNM = "soft_lutpair381" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][43]_srl5___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_174_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[19]),
        .O(\count_reg[0]_12 ));
  (* SOFT_HLUTNM = "soft_lutpair383" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][42]_srl6___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_175_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[16]),
        .O(\count_reg[0]_15 ));
  (* SOFT_HLUTNM = "soft_lutpair382" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][43]_srl6___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_175_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[17]),
        .O(\count_reg[0]_14 ));
  (* SOFT_HLUTNM = "soft_lutpair384" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][42]_srl7___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_176_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[14]),
        .O(\count_reg[0]_17 ));
  (* SOFT_HLUTNM = "soft_lutpair383" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][43]_srl7___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_176_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[15]),
        .O(\count_reg[0]_16 ));
  (* SOFT_HLUTNM = "soft_lutpair385" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][42]_srl8___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_177_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[12]),
        .O(\count_reg[0]_19 ));
  (* SOFT_HLUTNM = "soft_lutpair384" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][43]_srl8___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_177_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[13]),
        .O(\count_reg[0]_18 ));
  (* SOFT_HLUTNM = "soft_lutpair386" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][42]_srl9___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_178_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[10]),
        .O(\count_reg[0]_21 ));
  (* SOFT_HLUTNM = "soft_lutpair385" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][43]_srl9___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_178_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[11]),
        .O(\count_reg[0]_20 ));
  (* SOFT_HLUTNM = "soft_lutpair387" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][42]_srl10___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_179_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[8]),
        .O(\count_reg[0]_23 ));
  (* SOFT_HLUTNM = "soft_lutpair386" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][43]_srl10___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_179_i_1 
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_fifo_arg_uq032[9]),
        .O(\count_reg[0]_22 ));
  (* SOFT_HLUTNM = "soft_lutpair375" *) 
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__5
       (.I0(sqrt_t_in_ready),
        .I1(\count_reg_n_0_[1] ),
        .I2(\count_reg_n_0_[0] ),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__5_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__5_n_0),
        .Q(rd_ptr),
        .R(s_axis_tready_reg_0));
  LUT6 #(
    .INIT(64'hAA2AAAAAFFFFFFFF)) 
    s1_addr_reg_0_i_1
       (.I0(s1_valid),
        .I1(s1b_valid),
        .I2(s1bp_valid),
        .I3(s1bp_to_s2),
        .I4(trig_out_valid),
        .I5(aresetn),
        .O(s1_valid_reg));
  LUT6 #(
    .INIT(64'hBAAAAAAAAAAAAAAA)) 
    s1bp_valid_i_1
       (.I0(s1b_valid),
        .I1(sqrt_t_fifo_ready),
        .I2(c0_valid),
        .I3(s2p_valid),
        .I4(s2_valid),
        .I5(s1bp_valid),
        .O(s1b_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair372" *) 
  LUT5 #(
    .INIT(32'hBAAAAAAA)) 
    s2_valid_i_1
       (.I0(s1bp_valid),
        .I1(sqrt_t_fifo_ready),
        .I2(c0_valid),
        .I3(s2p_valid),
        .I4(s2_valid),
        .O(s1bp_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair372" *) 
  LUT4 #(
    .INIT(16'hBAAA)) 
    s2p_valid_i_1
       (.I0(s2_valid),
        .I1(sqrt_t_fifo_ready),
        .I2(c0_valid),
        .I3(s2p_valid),
        .O(s2_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair373" *) 
  LUT5 #(
    .INIT(32'h39737373)) 
    s_axis_tready_i_1__5
       (.I0(\count_reg_n_0_[0] ),
        .I1(\count_reg_n_0_[1] ),
        .I2(sqrt_t_in_ready),
        .I3(c0_valid),
        .I4(sqrt_t_fifo_ready),
        .O(s_axis_tready_i_1__5_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__5_n_0),
        .Q(sqrt_t_fifo_ready),
        .S(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair373" *) 
  LUT2 #(
    .INIT(4'hE)) 
    \valid_reg[22]_srl23___inst_u_axis_ggx_control_u_projected_area_u_sqrt_t_valid_reg_r_192_i_1 
       (.I0(\count_reg_n_0_[1] ),
        .I1(\count_reg_n_0_[0] ),
        .O(sqrt_t_fifo_valid));
  LUT2 #(
    .INIT(4'h8)) 
    wr_ptr_i_1__4
       (.I0(c0_valid),
        .I1(sqrt_t_fifo_ready),
        .O(c0_valid_reg));
  LUT1 #(
    .INIT(2'h1)) 
    wr_ptr_i_2
       (.I0(wr_ptr),
        .O(wr_ptr_i_2_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(c0_valid_reg),
        .D(wr_ptr_i_2_n_0),
        .Q(wr_ptr),
        .R(s_axis_tready_reg_0));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep__parameterized2
   (a0p_to_a1a,
    a1a_to_a1,
    E,
    sqrt_in_fire,
    s_axis_tready_reg_0,
    s_axis_tready_reg_1,
    p_0_in,
    a0p_valid_reg,
    a0p_valid_reg_0,
    a0p_valid_reg_1,
    s00_axis_tready,
    a0p_valid_reg_2,
    a0p_valid_reg_3,
    a0_to_a0p,
    a0p_valid_reg_4,
    a1b_valid_reg,
    a1b_valid_reg_0,
    a1b_valid_reg_1,
    SR,
    a1b_valid_reg_2,
    \count_reg[0]_0 ,
    m_axis_tdata,
    \count_reg[0]_1 ,
    \count_reg[0]_2 ,
    \count_reg[0]_3 ,
    \count_reg[0]_4 ,
    \count_reg[0]_5 ,
    \count_reg[0]_6 ,
    \count_reg[0]_7 ,
    \count_reg[0]_8 ,
    \count_reg[0]_9 ,
    \count_reg[0]_10 ,
    \count_reg[0]_11 ,
    \count_reg[0]_12 ,
    \count_reg[0]_13 ,
    \count_reg[0]_14 ,
    \count_reg[0]_15 ,
    \count_reg[0]_16 ,
    \count_reg[0]_17 ,
    \count_reg[0]_18 ,
    \count_reg[0]_19 ,
    \count_reg[0]_20 ,
    \count_reg[0]_21 ,
    \count_reg[0]_22 ,
    \count_reg[0]_23 ,
    \count_reg[0]_24 ,
    \count_reg[0]_25 ,
    \count_reg[0]_26 ,
    \count_reg[0]_27 ,
    \count_reg[0]_28 ,
    \count_reg[0]_29 ,
    \count_reg[0]_30 ,
    \count_reg[0]_31 ,
    m_axis_tlast,
    fifo_sqrt_valid,
    a0p_valid,
    a1a_valid,
    a1b_valid,
    a2_valid,
    s_axis_tready,
    sqrt_out_valid,
    aresetn,
    Q,
    a0_valid,
    a0i_valid,
    s00_axis_tvalid,
    a1_valid,
    a1b_sum_ge_one,
    \count_reg[0]_32 ,
    aclk,
    s_axis_tdata,
    s_axis_tlast);
  output a0p_to_a1a;
  output a1a_to_a1;
  output [0:0]E;
  output sqrt_in_fire;
  output s_axis_tready_reg_0;
  output s_axis_tready_reg_1;
  output p_0_in;
  output a0p_valid_reg;
  output [0:0]a0p_valid_reg_0;
  output a0p_valid_reg_1;
  output s00_axis_tready;
  output [0:0]a0p_valid_reg_2;
  output a0p_valid_reg_3;
  output a0_to_a0p;
  output a0p_valid_reg_4;
  output a1b_valid_reg;
  output a1b_valid_reg_0;
  output [0:0]a1b_valid_reg_1;
  output [0:0]SR;
  output a1b_valid_reg_2;
  output \count_reg[0]_0 ;
  output [319:0]m_axis_tdata;
  output \count_reg[0]_1 ;
  output \count_reg[0]_2 ;
  output \count_reg[0]_3 ;
  output \count_reg[0]_4 ;
  output \count_reg[0]_5 ;
  output \count_reg[0]_6 ;
  output \count_reg[0]_7 ;
  output \count_reg[0]_8 ;
  output \count_reg[0]_9 ;
  output \count_reg[0]_10 ;
  output \count_reg[0]_11 ;
  output \count_reg[0]_12 ;
  output \count_reg[0]_13 ;
  output \count_reg[0]_14 ;
  output \count_reg[0]_15 ;
  output \count_reg[0]_16 ;
  output \count_reg[0]_17 ;
  output \count_reg[0]_18 ;
  output \count_reg[0]_19 ;
  output \count_reg[0]_20 ;
  output \count_reg[0]_21 ;
  output \count_reg[0]_22 ;
  output \count_reg[0]_23 ;
  output \count_reg[0]_24 ;
  output \count_reg[0]_25 ;
  output \count_reg[0]_26 ;
  output \count_reg[0]_27 ;
  output \count_reg[0]_28 ;
  output \count_reg[0]_29 ;
  output \count_reg[0]_30 ;
  output \count_reg[0]_31 ;
  output m_axis_tlast;
  output fifo_sqrt_valid;
  input a0p_valid;
  input a1a_valid;
  input a1b_valid;
  input a2_valid;
  input s_axis_tready;
  input sqrt_out_valid;
  input aresetn;
  input [0:0]Q;
  input a0_valid;
  input a0i_valid;
  input s00_axis_tvalid;
  input a1_valid;
  input a1b_sum_ge_one;
  input \count_reg[0]_32 ;
  input aclk;
  input [351:0]s_axis_tdata;
  input s_axis_tlast;

  wire [0:0]E;
  wire [0:0]Q;
  wire [0:0]SR;
  wire a0_to_a0p;
  wire a0_valid;
  wire a0i_valid;
  wire a0p_to_a1a;
  wire a0p_valid;
  wire a0p_valid_reg;
  wire [0:0]a0p_valid_reg_0;
  wire a0p_valid_reg_1;
  wire [0:0]a0p_valid_reg_2;
  wire a0p_valid_reg_3;
  wire a0p_valid_reg_4;
  wire a1_valid;
  wire a1a_to_a1;
  wire a1a_valid;
  wire a1b_sum_ge_one;
  wire a1b_valid;
  wire a1b_valid_reg;
  wire a1b_valid_reg_0;
  wire [0:0]a1b_valid_reg_1;
  wire a1b_valid_reg_2;
  wire a2_valid;
  wire aclk;
  wire aresetn;
  wire [1:0]count;
  wire \count[0]_i_1__1_n_0 ;
  wire \count[1]_i_1__1_n_0 ;
  wire \count_reg[0]_0 ;
  wire \count_reg[0]_1 ;
  wire \count_reg[0]_10 ;
  wire \count_reg[0]_11 ;
  wire \count_reg[0]_12 ;
  wire \count_reg[0]_13 ;
  wire \count_reg[0]_14 ;
  wire \count_reg[0]_15 ;
  wire \count_reg[0]_16 ;
  wire \count_reg[0]_17 ;
  wire \count_reg[0]_18 ;
  wire \count_reg[0]_19 ;
  wire \count_reg[0]_2 ;
  wire \count_reg[0]_20 ;
  wire \count_reg[0]_21 ;
  wire \count_reg[0]_22 ;
  wire \count_reg[0]_23 ;
  wire \count_reg[0]_24 ;
  wire \count_reg[0]_25 ;
  wire \count_reg[0]_26 ;
  wire \count_reg[0]_27 ;
  wire \count_reg[0]_28 ;
  wire \count_reg[0]_29 ;
  wire \count_reg[0]_3 ;
  wire \count_reg[0]_30 ;
  wire \count_reg[0]_31 ;
  wire \count_reg[0]_32 ;
  wire \count_reg[0]_4 ;
  wire \count_reg[0]_5 ;
  wire \count_reg[0]_6 ;
  wire \count_reg[0]_7 ;
  wire \count_reg[0]_8 ;
  wire \count_reg[0]_9 ;
  wire [31:0]fifo_sqrt_data;
  wire fifo_sqrt_valid;
  wire [319:0]m_axis_tdata;
  wire m_axis_tlast;
  wire p_0_in;
  wire p_0_in0_out;
  wire rd_ptr;
  wire rd_ptr_i_1__1_n_0;
  wire s00_axis_tready;
  wire s00_axis_tvalid;
  wire [351:0]s_axis_tdata;
  wire s_axis_tlast;
  wire s_axis_tready;
  wire s_axis_tready_i_1__1_n_0;
  wire s_axis_tready_reg_0;
  wire s_axis_tready_reg_1;
  wire s_axis_tready_reg_n_0;
  wire sqrt_in_fire;
  wire sqrt_out_valid;
  wire wr_ptr;
  wire wr_ptr_i_1_n_0;
  wire NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_102_107_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_108_113_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_114_119_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_120_125_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_126_131_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_132_137_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_138_143_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_144_149_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_150_155_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_156_161_DOC_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_156_161_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_192_197_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_198_203_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_204_209_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_210_215_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_216_221_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_222_227_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_228_233_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_234_239_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_240_245_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_246_251_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_252_257_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_258_263_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_264_269_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_270_275_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_276_281_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_282_287_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_288_293_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_294_299_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_300_305_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_306_311_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_312_317_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_318_323_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_324_329_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_330_335_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_336_341_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_342_347_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_348_353_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_354_359_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_360_365_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_366_371_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_372_377_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_378_383_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_96_101_DOD_UNCONNECTED;

  (* SOFT_HLUTNM = "soft_lutpair1301" *) 
  LUT5 #(
    .INIT(32'hF7FF0000)) 
    \a0_t2_r25[24]_i_1 
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .I4(a0i_valid),
        .O(a0p_valid_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair1302" *) 
  LUT5 #(
    .INIT(32'hFFFF0800)) 
    a0_valid_i_1
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .I4(a0i_valid),
        .O(a0p_valid_reg_3));
  LUT6 #(
    .INIT(64'hF7FFFFFF00000000)) 
    \a0i_data[351]_i_1 
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .I4(a0i_valid),
        .I5(s00_axis_tvalid),
        .O(a0p_valid_reg_2));
  LUT6 #(
    .INIT(64'hFFFFFFFF08000000)) 
    a0i_valid_i_1
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .I4(a0i_valid),
        .I5(s00_axis_tvalid),
        .O(a0p_valid_reg_1));
  (* SOFT_HLUTNM = "soft_lutpair1302" *) 
  LUT4 #(
    .INIT(16'hFF08)) 
    a0p_valid_i_1
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .O(a0p_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair1304" *) 
  LUT5 #(
    .INIT(32'hF7FF0000)) 
    \a1_t2_sq_q262_u[63]_i_1 
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(a1_valid),
        .I4(a1a_valid),
        .O(a1a_to_a1));
  (* SOFT_HLUTNM = "soft_lutpair1303" *) 
  LUT5 #(
    .INIT(32'hFFFF0800)) 
    a1_valid_i_1
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(a1_valid),
        .I4(a1a_to_a1),
        .O(a1b_valid_reg_0));
  LUT3 #(
    .INIT(8'hAE)) 
    a1a_valid_i_1
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .O(a0p_valid_reg_4));
  (* SOFT_HLUTNM = "soft_lutpair1304" *) 
  LUT4 #(
    .INIT(16'hF700)) 
    a1b_sum_ge_one_i_1
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(a1_valid),
        .O(a1b_valid_reg_1));
  (* SOFT_HLUTNM = "soft_lutpair1303" *) 
  LUT4 #(
    .INIT(16'hFF08)) 
    a1b_valid_i_1
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(a1_valid),
        .O(a1b_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair1305" *) 
  LUT5 #(
    .INIT(32'hA200FFFF)) 
    \a2_t3_arg_uq032[31]_i_1 
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(a1b_sum_ge_one),
        .I4(aresetn),
        .O(SR));
  (* SOFT_HLUTNM = "soft_lutpair1305" *) 
  LUT3 #(
    .INIT(8'hA2)) 
    \a2_t3_arg_uq032[31]_i_2 
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .O(E));
  (* SOFT_HLUTNM = "soft_lutpair1306" *) 
  LUT3 #(
    .INIT(8'hAE)) 
    a2_valid_i_1
       (.I0(a1b_valid),
        .I1(a2_valid),
        .I2(s_axis_tready_reg_n_0),
        .O(a1b_valid_reg_2));
  LUT6 #(
    .INIT(64'hBB4F44B044B044B0)) 
    \count[0]_i_1__1 
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(s_axis_tready_reg_n_0),
        .I5(a2_valid),
        .O(\count[0]_i_1__1_n_0 ));
  LUT6 #(
    .INIT(64'hB4F0F040F040F040)) 
    \count[1]_i_1__1 
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(s_axis_tready_reg_n_0),
        .I5(a2_valid),
        .O(\count[1]_i_1__1_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair1301" *) 
  LUT5 #(
    .INIT(32'hF7FFFFFF)) 
    \count[1]_i_2__0 
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .I4(a0i_valid),
        .O(s00_axis_tready));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1__1_n_0 ),
        .Q(count[0]),
        .R(\count_reg[0]_32 ));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1__1_n_0 ),
        .Q(count[1]),
        .R(\count_reg[0]_32 ));
  (* RTL_RAM_BITS = "2" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_last_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_TDP" *) 
  (* XILINX_LEGACY_PRIM = "RAM16X1D" *) 
  (* XILINX_TRANSFORM_PINMAP = "GND:DPRA4,A4" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "0" *) 
  RAM32X1D #(
    .INIT(32'h00000000)) 
    mem_last_reg_0_1_0_0
       (.A0(wr_ptr),
        .A1(1'b0),
        .A2(1'b0),
        .A3(1'b0),
        .A4(1'b0),
        .D(s_axis_tlast),
        .DPO(m_axis_tlast),
        .DPRA0(rd_ptr),
        .DPRA1(1'b0),
        .DPRA2(1'b0),
        .DPRA3(1'b0),
        .DPRA4(1'b0),
        .SPO(NLW_mem_last_reg_0_1_0_0_SPO_UNCONNECTED),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "5" *) 
  RAM32M mem_reg_0_1_0_5
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[1:0]),
        .DIB(s_axis_tdata[3:2]),
        .DIC(s_axis_tdata[5:4]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[1:0]),
        .DOB(fifo_sqrt_data[3:2]),
        .DOC(fifo_sqrt_data[5:4]),
        .DOD(NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_0_5_i_1
       (.I0(s_axis_tready_reg_n_0),
        .I1(a2_valid),
        .I2(aresetn),
        .O(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "102" *) 
  (* ram_slice_end = "107" *) 
  RAM32M mem_reg_0_1_102_107
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[103:102]),
        .DIB(s_axis_tdata[105:104]),
        .DIC(s_axis_tdata[107:106]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[71:70]),
        .DOB(m_axis_tdata[73:72]),
        .DOC(m_axis_tdata[75:74]),
        .DOD(NLW_mem_reg_0_1_102_107_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "108" *) 
  (* ram_slice_end = "113" *) 
  RAM32M mem_reg_0_1_108_113
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[109:108]),
        .DIB(s_axis_tdata[111:110]),
        .DIC(s_axis_tdata[113:112]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[77:76]),
        .DOB(m_axis_tdata[79:78]),
        .DOC(m_axis_tdata[81:80]),
        .DOD(NLW_mem_reg_0_1_108_113_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "114" *) 
  (* ram_slice_end = "119" *) 
  RAM32M mem_reg_0_1_114_119
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[115:114]),
        .DIB(s_axis_tdata[117:116]),
        .DIC(s_axis_tdata[119:118]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[83:82]),
        .DOB(m_axis_tdata[85:84]),
        .DOC(m_axis_tdata[87:86]),
        .DOD(NLW_mem_reg_0_1_114_119_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "120" *) 
  (* ram_slice_end = "125" *) 
  RAM32M mem_reg_0_1_120_125
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[121:120]),
        .DIB(s_axis_tdata[123:122]),
        .DIC(s_axis_tdata[125:124]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[89:88]),
        .DOB(m_axis_tdata[91:90]),
        .DOC(m_axis_tdata[93:92]),
        .DOD(NLW_mem_reg_0_1_120_125_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "126" *) 
  (* ram_slice_end = "131" *) 
  RAM32M mem_reg_0_1_126_131
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[127:126]),
        .DIB(s_axis_tdata[129:128]),
        .DIC(s_axis_tdata[131:130]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[95:94]),
        .DOB(m_axis_tdata[97:96]),
        .DOC(m_axis_tdata[99:98]),
        .DOD(NLW_mem_reg_0_1_126_131_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[13:12]),
        .DIB(s_axis_tdata[15:14]),
        .DIC(s_axis_tdata[17:16]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[13:12]),
        .DOB(fifo_sqrt_data[15:14]),
        .DOC(fifo_sqrt_data[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "132" *) 
  (* ram_slice_end = "137" *) 
  RAM32M mem_reg_0_1_132_137
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[133:132]),
        .DIB(s_axis_tdata[135:134]),
        .DIC(s_axis_tdata[137:136]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[101:100]),
        .DOB(m_axis_tdata[103:102]),
        .DOC(m_axis_tdata[105:104]),
        .DOD(NLW_mem_reg_0_1_132_137_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "138" *) 
  (* ram_slice_end = "143" *) 
  RAM32M mem_reg_0_1_138_143
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[139:138]),
        .DIB(s_axis_tdata[141:140]),
        .DIC(s_axis_tdata[143:142]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[107:106]),
        .DOB(m_axis_tdata[109:108]),
        .DOC(m_axis_tdata[111:110]),
        .DOD(NLW_mem_reg_0_1_138_143_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "144" *) 
  (* ram_slice_end = "149" *) 
  RAM32M mem_reg_0_1_144_149
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[145:144]),
        .DIB(s_axis_tdata[147:146]),
        .DIC(s_axis_tdata[149:148]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[113:112]),
        .DOB(m_axis_tdata[115:114]),
        .DOC(m_axis_tdata[117:116]),
        .DOD(NLW_mem_reg_0_1_144_149_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "150" *) 
  (* ram_slice_end = "155" *) 
  RAM32M mem_reg_0_1_150_155
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[151:150]),
        .DIB(s_axis_tdata[153:152]),
        .DIC(s_axis_tdata[155:154]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[119:118]),
        .DOB(m_axis_tdata[121:120]),
        .DOC(m_axis_tdata[123:122]),
        .DOD(NLW_mem_reg_0_1_150_155_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "156" *) 
  (* ram_slice_end = "161" *) 
  RAM32M mem_reg_0_1_156_161
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[157:156]),
        .DIB(s_axis_tdata[159:158]),
        .DIC({1'b0,1'b0}),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[125:124]),
        .DOB(m_axis_tdata[127:126]),
        .DOC(NLW_mem_reg_0_1_156_161_DOC_UNCONNECTED[1:0]),
        .DOD(NLW_mem_reg_0_1_156_161_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[19:18]),
        .DIB(s_axis_tdata[21:20]),
        .DIC(s_axis_tdata[23:22]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[19:18]),
        .DOB(fifo_sqrt_data[21:20]),
        .DOC(fifo_sqrt_data[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "192" *) 
  (* ram_slice_end = "197" *) 
  RAM32M mem_reg_0_1_192_197
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[161:160]),
        .DIB(s_axis_tdata[163:162]),
        .DIC(s_axis_tdata[165:164]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[129:128]),
        .DOB(m_axis_tdata[131:130]),
        .DOC(m_axis_tdata[133:132]),
        .DOD(NLW_mem_reg_0_1_192_197_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "198" *) 
  (* ram_slice_end = "203" *) 
  RAM32M mem_reg_0_1_198_203
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[167:166]),
        .DIB(s_axis_tdata[169:168]),
        .DIC(s_axis_tdata[171:170]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[135:134]),
        .DOB(m_axis_tdata[137:136]),
        .DOC(m_axis_tdata[139:138]),
        .DOD(NLW_mem_reg_0_1_198_203_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "204" *) 
  (* ram_slice_end = "209" *) 
  RAM32M mem_reg_0_1_204_209
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[173:172]),
        .DIB(s_axis_tdata[175:174]),
        .DIC(s_axis_tdata[177:176]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[141:140]),
        .DOB(m_axis_tdata[143:142]),
        .DOC(m_axis_tdata[145:144]),
        .DOD(NLW_mem_reg_0_1_204_209_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "210" *) 
  (* ram_slice_end = "215" *) 
  RAM32M mem_reg_0_1_210_215
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[179:178]),
        .DIB(s_axis_tdata[181:180]),
        .DIC(s_axis_tdata[183:182]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[147:146]),
        .DOB(m_axis_tdata[149:148]),
        .DOC(m_axis_tdata[151:150]),
        .DOD(NLW_mem_reg_0_1_210_215_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "216" *) 
  (* ram_slice_end = "221" *) 
  RAM32M mem_reg_0_1_216_221
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[185:184]),
        .DIB(s_axis_tdata[187:186]),
        .DIC(s_axis_tdata[189:188]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[153:152]),
        .DOB(m_axis_tdata[155:154]),
        .DOC(m_axis_tdata[157:156]),
        .DOD(NLW_mem_reg_0_1_216_221_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "222" *) 
  (* ram_slice_end = "227" *) 
  RAM32M mem_reg_0_1_222_227
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[191:190]),
        .DIB(s_axis_tdata[193:192]),
        .DIC(s_axis_tdata[195:194]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[159:158]),
        .DOB(m_axis_tdata[161:160]),
        .DOC(m_axis_tdata[163:162]),
        .DOD(NLW_mem_reg_0_1_222_227_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "228" *) 
  (* ram_slice_end = "233" *) 
  RAM32M mem_reg_0_1_228_233
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[197:196]),
        .DIB(s_axis_tdata[199:198]),
        .DIC(s_axis_tdata[201:200]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[165:164]),
        .DOB(m_axis_tdata[167:166]),
        .DOC(m_axis_tdata[169:168]),
        .DOD(NLW_mem_reg_0_1_228_233_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "234" *) 
  (* ram_slice_end = "239" *) 
  RAM32M mem_reg_0_1_234_239
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[203:202]),
        .DIB(s_axis_tdata[205:204]),
        .DIC(s_axis_tdata[207:206]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[171:170]),
        .DOB(m_axis_tdata[173:172]),
        .DOC(m_axis_tdata[175:174]),
        .DOD(NLW_mem_reg_0_1_234_239_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "240" *) 
  (* ram_slice_end = "245" *) 
  RAM32M mem_reg_0_1_240_245
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[209:208]),
        .DIB(s_axis_tdata[211:210]),
        .DIC(s_axis_tdata[213:212]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[177:176]),
        .DOB(m_axis_tdata[179:178]),
        .DOC(m_axis_tdata[181:180]),
        .DOD(NLW_mem_reg_0_1_240_245_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "246" *) 
  (* ram_slice_end = "251" *) 
  RAM32M mem_reg_0_1_246_251
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[215:214]),
        .DIB(s_axis_tdata[217:216]),
        .DIC(s_axis_tdata[219:218]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[183:182]),
        .DOB(m_axis_tdata[185:184]),
        .DOC(m_axis_tdata[187:186]),
        .DOD(NLW_mem_reg_0_1_246_251_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[25:24]),
        .DIB(s_axis_tdata[27:26]),
        .DIC(s_axis_tdata[29:28]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[25:24]),
        .DOB(fifo_sqrt_data[27:26]),
        .DOC(fifo_sqrt_data[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "252" *) 
  (* ram_slice_end = "257" *) 
  RAM32M mem_reg_0_1_252_257
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[221:220]),
        .DIB(s_axis_tdata[223:222]),
        .DIC(s_axis_tdata[225:224]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[189:188]),
        .DOB(m_axis_tdata[191:190]),
        .DOC(m_axis_tdata[193:192]),
        .DOD(NLW_mem_reg_0_1_252_257_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "258" *) 
  (* ram_slice_end = "263" *) 
  RAM32M mem_reg_0_1_258_263
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[227:226]),
        .DIB(s_axis_tdata[229:228]),
        .DIC(s_axis_tdata[231:230]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[195:194]),
        .DOB(m_axis_tdata[197:196]),
        .DOC(m_axis_tdata[199:198]),
        .DOD(NLW_mem_reg_0_1_258_263_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "264" *) 
  (* ram_slice_end = "269" *) 
  RAM32M mem_reg_0_1_264_269
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[233:232]),
        .DIB(s_axis_tdata[235:234]),
        .DIC(s_axis_tdata[237:236]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[201:200]),
        .DOB(m_axis_tdata[203:202]),
        .DOC(m_axis_tdata[205:204]),
        .DOD(NLW_mem_reg_0_1_264_269_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "270" *) 
  (* ram_slice_end = "275" *) 
  RAM32M mem_reg_0_1_270_275
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[239:238]),
        .DIB(s_axis_tdata[241:240]),
        .DIC(s_axis_tdata[243:242]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[207:206]),
        .DOB(m_axis_tdata[209:208]),
        .DOC(m_axis_tdata[211:210]),
        .DOD(NLW_mem_reg_0_1_270_275_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "276" *) 
  (* ram_slice_end = "281" *) 
  RAM32M mem_reg_0_1_276_281
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[245:244]),
        .DIB(s_axis_tdata[247:246]),
        .DIC(s_axis_tdata[249:248]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[213:212]),
        .DOB(m_axis_tdata[215:214]),
        .DOC(m_axis_tdata[217:216]),
        .DOD(NLW_mem_reg_0_1_276_281_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "282" *) 
  (* ram_slice_end = "287" *) 
  RAM32M mem_reg_0_1_282_287
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[251:250]),
        .DIB(s_axis_tdata[253:252]),
        .DIC(s_axis_tdata[255:254]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[219:218]),
        .DOB(m_axis_tdata[221:220]),
        .DOC(m_axis_tdata[223:222]),
        .DOD(NLW_mem_reg_0_1_282_287_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "288" *) 
  (* ram_slice_end = "293" *) 
  RAM32M mem_reg_0_1_288_293
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[257:256]),
        .DIB(s_axis_tdata[259:258]),
        .DIC(s_axis_tdata[261:260]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[225:224]),
        .DOB(m_axis_tdata[227:226]),
        .DOC(m_axis_tdata[229:228]),
        .DOD(NLW_mem_reg_0_1_288_293_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "294" *) 
  (* ram_slice_end = "299" *) 
  RAM32M mem_reg_0_1_294_299
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[263:262]),
        .DIB(s_axis_tdata[265:264]),
        .DIC(s_axis_tdata[267:266]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[231:230]),
        .DOB(m_axis_tdata[233:232]),
        .DOC(m_axis_tdata[235:234]),
        .DOD(NLW_mem_reg_0_1_294_299_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "300" *) 
  (* ram_slice_end = "305" *) 
  RAM32M mem_reg_0_1_300_305
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[269:268]),
        .DIB(s_axis_tdata[271:270]),
        .DIC(s_axis_tdata[273:272]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[237:236]),
        .DOB(m_axis_tdata[239:238]),
        .DOC(m_axis_tdata[241:240]),
        .DOD(NLW_mem_reg_0_1_300_305_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "306" *) 
  (* ram_slice_end = "311" *) 
  RAM32M mem_reg_0_1_306_311
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[275:274]),
        .DIB(s_axis_tdata[277:276]),
        .DIC(s_axis_tdata[279:278]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[243:242]),
        .DOB(m_axis_tdata[245:244]),
        .DOC(m_axis_tdata[247:246]),
        .DOD(NLW_mem_reg_0_1_306_311_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[31:30]),
        .DIB(s_axis_tdata[33:32]),
        .DIC(s_axis_tdata[35:34]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[31:30]),
        .DOB(m_axis_tdata[1:0]),
        .DOC(m_axis_tdata[3:2]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "312" *) 
  (* ram_slice_end = "317" *) 
  RAM32M mem_reg_0_1_312_317
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[281:280]),
        .DIB(s_axis_tdata[283:282]),
        .DIC(s_axis_tdata[285:284]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[249:248]),
        .DOB(m_axis_tdata[251:250]),
        .DOC(m_axis_tdata[253:252]),
        .DOD(NLW_mem_reg_0_1_312_317_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "318" *) 
  (* ram_slice_end = "323" *) 
  RAM32M mem_reg_0_1_318_323
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[287:286]),
        .DIB(s_axis_tdata[289:288]),
        .DIC(s_axis_tdata[291:290]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[255:254]),
        .DOB(m_axis_tdata[257:256]),
        .DOC(m_axis_tdata[259:258]),
        .DOD(NLW_mem_reg_0_1_318_323_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "324" *) 
  (* ram_slice_end = "329" *) 
  RAM32M mem_reg_0_1_324_329
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[293:292]),
        .DIB(s_axis_tdata[295:294]),
        .DIC(s_axis_tdata[297:296]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[261:260]),
        .DOB(m_axis_tdata[263:262]),
        .DOC(m_axis_tdata[265:264]),
        .DOD(NLW_mem_reg_0_1_324_329_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "330" *) 
  (* ram_slice_end = "335" *) 
  RAM32M mem_reg_0_1_330_335
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[299:298]),
        .DIB(s_axis_tdata[301:300]),
        .DIC(s_axis_tdata[303:302]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[267:266]),
        .DOB(m_axis_tdata[269:268]),
        .DOC(m_axis_tdata[271:270]),
        .DOD(NLW_mem_reg_0_1_330_335_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "336" *) 
  (* ram_slice_end = "341" *) 
  RAM32M mem_reg_0_1_336_341
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[305:304]),
        .DIB(s_axis_tdata[307:306]),
        .DIC(s_axis_tdata[309:308]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[273:272]),
        .DOB(m_axis_tdata[275:274]),
        .DOC(m_axis_tdata[277:276]),
        .DOD(NLW_mem_reg_0_1_336_341_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "342" *) 
  (* ram_slice_end = "347" *) 
  RAM32M mem_reg_0_1_342_347
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[311:310]),
        .DIB(s_axis_tdata[313:312]),
        .DIC(s_axis_tdata[315:314]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[279:278]),
        .DOB(m_axis_tdata[281:280]),
        .DOC(m_axis_tdata[283:282]),
        .DOD(NLW_mem_reg_0_1_342_347_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "348" *) 
  (* ram_slice_end = "353" *) 
  RAM32M mem_reg_0_1_348_353
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[317:316]),
        .DIB(s_axis_tdata[319:318]),
        .DIC(s_axis_tdata[321:320]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[285:284]),
        .DOB(m_axis_tdata[287:286]),
        .DOC(m_axis_tdata[289:288]),
        .DOD(NLW_mem_reg_0_1_348_353_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "354" *) 
  (* ram_slice_end = "359" *) 
  RAM32M mem_reg_0_1_354_359
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[323:322]),
        .DIB(s_axis_tdata[325:324]),
        .DIC(s_axis_tdata[327:326]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[291:290]),
        .DOB(m_axis_tdata[293:292]),
        .DOC(m_axis_tdata[295:294]),
        .DOD(NLW_mem_reg_0_1_354_359_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "360" *) 
  (* ram_slice_end = "365" *) 
  RAM32M mem_reg_0_1_360_365
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[329:328]),
        .DIB(s_axis_tdata[331:330]),
        .DIC(s_axis_tdata[333:332]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[297:296]),
        .DOB(m_axis_tdata[299:298]),
        .DOC(m_axis_tdata[301:300]),
        .DOD(NLW_mem_reg_0_1_360_365_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "366" *) 
  (* ram_slice_end = "371" *) 
  RAM32M mem_reg_0_1_366_371
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[335:334]),
        .DIB(s_axis_tdata[337:336]),
        .DIC(s_axis_tdata[339:338]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[303:302]),
        .DOB(m_axis_tdata[305:304]),
        .DOC(m_axis_tdata[307:306]),
        .DOD(NLW_mem_reg_0_1_366_371_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[37:36]),
        .DIB(s_axis_tdata[39:38]),
        .DIC(s_axis_tdata[41:40]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[5:4]),
        .DOB(m_axis_tdata[7:6]),
        .DOC(m_axis_tdata[9:8]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "372" *) 
  (* ram_slice_end = "377" *) 
  RAM32M mem_reg_0_1_372_377
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[341:340]),
        .DIB(s_axis_tdata[343:342]),
        .DIC(s_axis_tdata[345:344]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[309:308]),
        .DOB(m_axis_tdata[311:310]),
        .DOC(m_axis_tdata[313:312]),
        .DOD(NLW_mem_reg_0_1_372_377_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "378" *) 
  (* ram_slice_end = "383" *) 
  RAM32M mem_reg_0_1_378_383
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[347:346]),
        .DIB(s_axis_tdata[349:348]),
        .DIC(s_axis_tdata[351:350]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[315:314]),
        .DOB(m_axis_tdata[317:316]),
        .DOC(m_axis_tdata[319:318]),
        .DOD(NLW_mem_reg_0_1_378_383_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[43:42]),
        .DIB(s_axis_tdata[45:44]),
        .DIC(s_axis_tdata[47:46]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[11:10]),
        .DOB(m_axis_tdata[13:12]),
        .DOC(m_axis_tdata[15:14]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[49:48]),
        .DIB(s_axis_tdata[51:50]),
        .DIC(s_axis_tdata[53:52]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[17:16]),
        .DOB(m_axis_tdata[19:18]),
        .DOC(m_axis_tdata[21:20]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[55:54]),
        .DIB(s_axis_tdata[57:56]),
        .DIC(s_axis_tdata[59:58]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[23:22]),
        .DOB(m_axis_tdata[25:24]),
        .DOC(m_axis_tdata[27:26]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "60" *) 
  (* ram_slice_end = "65" *) 
  RAM32M mem_reg_0_1_60_65
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[61:60]),
        .DIB(s_axis_tdata[63:62]),
        .DIC(s_axis_tdata[65:64]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[29:28]),
        .DOB(m_axis_tdata[31:30]),
        .DOC(m_axis_tdata[33:32]),
        .DOD(NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "66" *) 
  (* ram_slice_end = "71" *) 
  RAM32M mem_reg_0_1_66_71
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[67:66]),
        .DIB(s_axis_tdata[69:68]),
        .DIC(s_axis_tdata[71:70]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[35:34]),
        .DOB(m_axis_tdata[37:36]),
        .DOC(m_axis_tdata[39:38]),
        .DOD(NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "6" *) 
  (* ram_slice_end = "11" *) 
  RAM32M mem_reg_0_1_6_11
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[7:6]),
        .DIB(s_axis_tdata[9:8]),
        .DIC(s_axis_tdata[11:10]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_sqrt_data[7:6]),
        .DOB(fifo_sqrt_data[9:8]),
        .DOC(fifo_sqrt_data[11:10]),
        .DOD(NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "72" *) 
  (* ram_slice_end = "77" *) 
  RAM32M mem_reg_0_1_72_77
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[73:72]),
        .DIB(s_axis_tdata[75:74]),
        .DIC(s_axis_tdata[77:76]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[41:40]),
        .DOB(m_axis_tdata[43:42]),
        .DOC(m_axis_tdata[45:44]),
        .DOD(NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "78" *) 
  (* ram_slice_end = "83" *) 
  RAM32M mem_reg_0_1_78_83
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[79:78]),
        .DIB(s_axis_tdata[81:80]),
        .DIC(s_axis_tdata[83:82]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[47:46]),
        .DOB(m_axis_tdata[49:48]),
        .DOC(m_axis_tdata[51:50]),
        .DOD(NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "84" *) 
  (* ram_slice_end = "89" *) 
  RAM32M mem_reg_0_1_84_89
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[85:84]),
        .DIB(s_axis_tdata[87:86]),
        .DIC(s_axis_tdata[89:88]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[53:52]),
        .DOB(m_axis_tdata[55:54]),
        .DOC(m_axis_tdata[57:56]),
        .DOD(NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "90" *) 
  (* ram_slice_end = "95" *) 
  RAM32M mem_reg_0_1_90_95
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[91:90]),
        .DIB(s_axis_tdata[93:92]),
        .DIC(s_axis_tdata[95:94]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[59:58]),
        .DOB(m_axis_tdata[61:60]),
        .DOC(m_axis_tdata[63:62]),
        .DOD(NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "768" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "96" *) 
  (* ram_slice_end = "101" *) 
  RAM32M mem_reg_0_1_96_101
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[97:96]),
        .DIB(s_axis_tdata[99:98]),
        .DIC(s_axis_tdata[101:100]),
        .DID({1'b0,1'b0}),
        .DOA(m_axis_tdata[65:64]),
        .DOB(m_axis_tdata[67:66]),
        .DOC(m_axis_tdata[69:68]),
        .DOD(NLW_mem_reg_0_1_96_101_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT6 #(
    .INIT(64'h00000000B0B0B000)) 
    meta0_data_reg_0_63_0_2_i_1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(aresetn),
        .I3(count[0]),
        .I4(count[1]),
        .I5(Q),
        .O(s_axis_tready_reg_1));
  LUT6 #(
    .INIT(64'hB0B0B00000000000)) 
    meta0_data_reg_64_127_0_2_i_1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(aresetn),
        .I3(count[0]),
        .I4(count[1]),
        .I5(Q),
        .O(s_axis_tready_reg_0));
  LUT5 #(
    .INIT(32'hBBB00000)) 
    meta0_last_reg_0_127_0_0_i_1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(aresetn),
        .O(p_0_in));
  (* SOFT_HLUTNM = "soft_lutpair1300" *) 
  LUT4 #(
    .INIT(16'hBBB0)) 
    \meta0_wr_ptr[6]_i_1 
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[0]),
        .I3(count[1]),
        .O(sqrt_in_fire));
  LUT4 #(
    .INIT(16'hF700)) 
    mul_pre_q131_q131_to_q262_return0_i_1
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .I3(a0_valid),
        .O(a0_to_a0p));
  LUT3 #(
    .INIT(8'hA2)) 
    mul_pre_q131_q131_to_q262_return0_i_2
       (.I0(a0p_valid),
        .I1(a1a_valid),
        .I2(a1a_to_a1),
        .O(a0p_to_a1a));
  (* SOFT_HLUTNM = "soft_lutpair1309" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][42]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[26]),
        .O(\count_reg[0]_5 ));
  (* SOFT_HLUTNM = "soft_lutpair1309" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][43]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[27]),
        .O(\count_reg[0]_4 ));
  (* SOFT_HLUTNM = "soft_lutpair1308" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][44]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[28]),
        .O(\count_reg[0]_3 ));
  (* SOFT_HLUTNM = "soft_lutpair1308" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][45]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[29]),
        .O(\count_reg[0]_2 ));
  (* SOFT_HLUTNM = "soft_lutpair1307" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][46]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[30]),
        .O(\count_reg[0]_1 ));
  (* SOFT_HLUTNM = "soft_lutpair1307" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad[0][47]_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[31]),
        .O(\count_reg[0]_0 ));
  (* SOFT_HLUTNM = "soft_lutpair1319" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][42]_srl11___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_84_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[6]),
        .O(\count_reg[0]_25 ));
  (* SOFT_HLUTNM = "soft_lutpair1319" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[10][43]_srl11___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_84_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[7]),
        .O(\count_reg[0]_24 ));
  (* SOFT_HLUTNM = "soft_lutpair1320" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][42]_srl12___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_85_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[4]),
        .O(\count_reg[0]_27 ));
  (* SOFT_HLUTNM = "soft_lutpair1320" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[11][43]_srl12___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_85_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[5]),
        .O(\count_reg[0]_26 ));
  (* SOFT_HLUTNM = "soft_lutpair1321" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][42]_srl13___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_86_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[2]),
        .O(\count_reg[0]_29 ));
  (* SOFT_HLUTNM = "soft_lutpair1321" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[12][43]_srl13___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_86_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[3]),
        .O(\count_reg[0]_28 ));
  (* SOFT_HLUTNM = "soft_lutpair1322" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][42]_srl14___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_87_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[0]),
        .O(\count_reg[0]_31 ));
  (* SOFT_HLUTNM = "soft_lutpair1322" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[13][43]_srl14___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_87_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[1]),
        .O(\count_reg[0]_30 ));
  (* SOFT_HLUTNM = "soft_lutpair1310" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][42]_srl2___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_75_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[24]),
        .O(\count_reg[0]_7 ));
  (* SOFT_HLUTNM = "soft_lutpair1310" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[1][43]_srl2___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_75_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[25]),
        .O(\count_reg[0]_6 ));
  (* SOFT_HLUTNM = "soft_lutpair1311" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][42]_srl3___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_76_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[22]),
        .O(\count_reg[0]_9 ));
  (* SOFT_HLUTNM = "soft_lutpair1311" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[2][43]_srl3___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_76_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[23]),
        .O(\count_reg[0]_8 ));
  (* SOFT_HLUTNM = "soft_lutpair1312" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][42]_srl4___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_77_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[20]),
        .O(\count_reg[0]_11 ));
  (* SOFT_HLUTNM = "soft_lutpair1312" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[3][43]_srl4___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_77_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[21]),
        .O(\count_reg[0]_10 ));
  (* SOFT_HLUTNM = "soft_lutpair1313" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][42]_srl5___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_78_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[18]),
        .O(\count_reg[0]_13 ));
  (* SOFT_HLUTNM = "soft_lutpair1313" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[4][43]_srl5___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_78_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[19]),
        .O(\count_reg[0]_12 ));
  (* SOFT_HLUTNM = "soft_lutpair1314" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][42]_srl6___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_79_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[16]),
        .O(\count_reg[0]_15 ));
  (* SOFT_HLUTNM = "soft_lutpair1314" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[5][43]_srl6___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_79_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[17]),
        .O(\count_reg[0]_14 ));
  (* SOFT_HLUTNM = "soft_lutpair1315" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][42]_srl7___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_80_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[14]),
        .O(\count_reg[0]_17 ));
  (* SOFT_HLUTNM = "soft_lutpair1315" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[6][43]_srl7___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_80_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[15]),
        .O(\count_reg[0]_16 ));
  (* SOFT_HLUTNM = "soft_lutpair1316" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][42]_srl8___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_81_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[12]),
        .O(\count_reg[0]_19 ));
  (* SOFT_HLUTNM = "soft_lutpair1316" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[7][43]_srl8___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_81_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[13]),
        .O(\count_reg[0]_18 ));
  (* SOFT_HLUTNM = "soft_lutpair1317" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][42]_srl9___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_82_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[10]),
        .O(\count_reg[0]_21 ));
  (* SOFT_HLUTNM = "soft_lutpair1317" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[8][43]_srl9___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_82_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[11]),
        .O(\count_reg[0]_20 ));
  (* SOFT_HLUTNM = "soft_lutpair1318" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][42]_srl10___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_83_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[8]),
        .O(\count_reg[0]_23 ));
  (* SOFT_HLUTNM = "soft_lutpair1318" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \rad_reg[9][43]_srl10___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_83_i_1 
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_sqrt_data[9]),
        .O(\count_reg[0]_22 ));
  (* SOFT_HLUTNM = "soft_lutpair1300" *) 
  LUT5 #(
    .INIT(32'h444FBBB0)) 
    rd_ptr_i_1__1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[1]),
        .I3(count[0]),
        .I4(rd_ptr),
        .O(rd_ptr_i_1__1_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__1_n_0),
        .Q(rd_ptr),
        .R(\count_reg[0]_32 ));
  LUT6 #(
    .INIT(64'h40BF0BFF0BFF0BFF)) 
    s_axis_tready_i_1__1
       (.I0(s_axis_tready),
        .I1(sqrt_out_valid),
        .I2(count[0]),
        .I3(count[1]),
        .I4(a2_valid),
        .I5(s_axis_tready_reg_n_0),
        .O(s_axis_tready_i_1__1_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__1_n_0),
        .Q(s_axis_tready_reg_n_0),
        .S(\count_reg[0]_32 ));
  LUT2 #(
    .INIT(4'hE)) 
    \valid_reg[22]_srl23___inst_u_axis_ggx_control_u_reproject_normalize_u_sqrt_t3_valid_reg_r_96_i_1 
       (.I0(count[1]),
        .I1(count[0]),
        .O(fifo_sqrt_valid));
  (* SOFT_HLUTNM = "soft_lutpair1306" *) 
  LUT3 #(
    .INIT(8'h78)) 
    wr_ptr_i_1
       (.I0(a2_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(wr_ptr),
        .O(wr_ptr_i_1_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1_n_0),
        .Q(wr_ptr),
        .R(\count_reg[0]_32 ));
endmodule

(* ORIG_REF_NAME = "axis_fifo_2deep" *) 
module design_1_ggx_0_0_axis_fifo_2deep__parameterized3
   (\count_reg[1]_0 ,
    \count_reg[1]_1 ,
    \count_reg[1]_2 ,
    E,
    aresetn_0,
    \b1c_hx_sum_reg[31] ,
    \b1c_hy_sum_reg[31] ,
    \b1c_hz_sum_reg[31] ,
    b2_hz,
    b2_hy,
    aresetn_1,
    aresetn_2,
    b1p_hx_t1_q241,
    b1a_hx_t1_q241,
    b0p_hx_t1_a,
    b0_to_b0r,
    aresetn_3,
    b2_valid_reg,
    b0_valid_reg,
    b0r_valid_reg,
    b0p_valid_reg,
    b1a_valid_reg,
    b1p_valid_reg,
    b1_valid_reg,
    b1b_valid_reg,
    b1c_valid_reg,
    b0_last_reg,
    b0r_last_reg,
    b0p_last_reg,
    b1a_last_reg,
    b1p_last_reg,
    b1_last_reg,
    b1b_last_reg,
    b1c_last_reg,
    b1c_valid_reg_0,
    b1a_valid_reg_0,
    aresetn_4,
    \b1c_hx_sum_reg[30] ,
    \b1c_hx_sum_reg[29] ,
    \b1c_hx_sum_reg[28] ,
    \b1c_hx_sum_reg[27] ,
    \b1c_hx_sum_reg[26] ,
    \b1c_hx_sum_reg[25] ,
    \b1c_hx_sum_reg[24] ,
    \b1c_hx_sum_reg[23] ,
    \b1c_hx_sum_reg[22] ,
    \b1c_hx_sum_reg[21] ,
    \b1c_hx_sum_reg[20] ,
    \b1c_hx_sum_reg[19] ,
    \b1c_hx_sum_reg[18] ,
    \b1c_hx_sum_reg[17] ,
    \b1c_hx_sum_reg[16] ,
    \b1c_hx_sum_reg[15] ,
    \b1c_hx_sum_reg[14] ,
    \b1c_hx_sum_reg[13] ,
    \b1c_hx_sum_reg[12] ,
    \b1c_hx_sum_reg[11] ,
    \b1c_hx_sum_reg[10] ,
    \b1c_hx_sum_reg[9] ,
    \b1c_hx_sum_reg[8] ,
    \b1c_hx_sum_reg[7] ,
    \b1c_hx_sum_reg[6] ,
    \b1c_hx_sum_reg[5] ,
    \b1c_hx_sum_reg[4] ,
    \b1c_hx_sum_reg[3] ,
    \b1c_hx_sum_reg[2] ,
    \b1c_hx_sum_reg[1] ,
    \b1c_hx_sum_reg[0] ,
    \b1c_hy_sum_reg[30] ,
    \b1c_hy_sum_reg[29] ,
    \b1c_hy_sum_reg[28] ,
    \b1c_hy_sum_reg[27] ,
    \b1c_hy_sum_reg[26] ,
    \b1c_hy_sum_reg[25] ,
    \b1c_hy_sum_reg[24] ,
    \b1c_hy_sum_reg[23] ,
    \b1c_hy_sum_reg[22] ,
    \b1c_hy_sum_reg[21] ,
    \b1c_hy_sum_reg[20] ,
    \b1c_hy_sum_reg[19] ,
    \b1c_hy_sum_reg[18] ,
    \b1c_hy_sum_reg[17] ,
    \b1c_hy_sum_reg[16] ,
    \b1c_hy_sum_reg[15] ,
    \b1c_hy_sum_reg[14] ,
    \b1c_hy_sum_reg[13] ,
    \b1c_hy_sum_reg[12] ,
    \b1c_hy_sum_reg[11] ,
    \b1c_hy_sum_reg[10] ,
    \b1c_hy_sum_reg[9] ,
    \b1c_hy_sum_reg[8] ,
    \b1c_hy_sum_reg[7] ,
    \b1c_hy_sum_reg[6] ,
    \b1c_hy_sum_reg[5] ,
    \b1c_hy_sum_reg[4] ,
    \b1c_hy_sum_reg[3] ,
    \b1c_hy_sum_reg[2] ,
    \b1c_hy_sum_reg[1] ,
    \b1c_hy_sum_reg[0] ,
    \b1c_hz_sum_reg[30] ,
    \b1c_hz_sum_reg[29] ,
    \b1c_hz_sum_reg[28] ,
    \b1c_hz_sum_reg[27] ,
    \b1c_hz_sum_reg[26] ,
    \b1c_hz_sum_reg[25] ,
    \b1c_hz_sum_reg[24] ,
    \b1c_hz_sum_reg[23] ,
    \b1c_hz_sum_reg[22] ,
    \b1c_hz_sum_reg[21] ,
    \b1c_hz_sum_reg[20] ,
    \b1c_hz_sum_reg[19] ,
    \b1c_hz_sum_reg[18] ,
    \b1c_hz_sum_reg[17] ,
    \b1c_hz_sum_reg[16] ,
    \b1c_hz_sum_reg[15] ,
    \b1c_hz_sum_reg[14] ,
    \b1c_hz_sum_reg[13] ,
    \b1c_hz_sum_reg[12] ,
    \b1c_hz_sum_reg[11] ,
    \b1c_hz_sum_reg[10] ,
    \b1c_hz_sum_reg[9] ,
    \b1c_hz_sum_reg[8] ,
    \b1c_hz_sum_reg[7] ,
    \b1c_hz_sum_reg[6] ,
    \b1c_hz_sum_reg[5] ,
    \b1c_hz_sum_reg[4] ,
    \b1c_hz_sum_reg[3] ,
    \b1c_hz_sum_reg[2] ,
    \b1c_hz_sum_reg[1] ,
    \b1c_hz_sum_reg[0] ,
    s_axis_tready_reg_0,
    D,
    \s0_mag_x[31]_i_4_0 ,
    \s0_mag_z[31]_i_4_0 ,
    fifo_norm_valid,
    fifo_norm_ready,
    s0_nz,
    s0_sy,
    s0_sx_reg,
    aresetn,
    b2_valid,
    Q,
    \b2_hx_reg[31] ,
    CO,
    \b2_hy_reg[31] ,
    \b2_hy_reg[31]_0 ,
    \b2_hz_reg[31] ,
    \b2_hz_reg[31]_0 ,
    \b2_hz_reg[31]_1 ,
    b1c_valid,
    \b2_hy_reg[31]_1 ,
    b1b_valid,
    b1_valid,
    b1p_valid,
    b1a_valid,
    b0p_valid,
    b0r_valid,
    b0_valid,
    \b2_hx_reg[31]_0 ,
    b0_last,
    b0r_last,
    b0p_last,
    b1a_last,
    b1p_last,
    b1_last,
    b1b_last,
    b1c_last,
    b2_last,
    s_axis_tready_reg_1,
    aclk,
    s_axis_tdata);
  output \count_reg[1]_0 ;
  output \count_reg[1]_1 ;
  output \count_reg[1]_2 ;
  output [0:0]E;
  output aresetn_0;
  output \b1c_hx_sum_reg[31] ;
  output \b1c_hy_sum_reg[31] ;
  output \b1c_hz_sum_reg[31] ;
  output b2_hz;
  output b2_hy;
  output [0:0]aresetn_1;
  output [0:0]aresetn_2;
  output b1p_hx_t1_q241;
  output b1a_hx_t1_q241;
  output b0p_hx_t1_a;
  output b0_to_b0r;
  output aresetn_3;
  output [0:0]b2_valid_reg;
  output b0_valid_reg;
  output b0r_valid_reg;
  output b0p_valid_reg;
  output b1a_valid_reg;
  output b1p_valid_reg;
  output b1_valid_reg;
  output b1b_valid_reg;
  output b1c_valid_reg;
  output b0_last_reg;
  output b0r_last_reg;
  output b0p_last_reg;
  output b1a_last_reg;
  output b1p_last_reg;
  output b1_last_reg;
  output b1b_last_reg;
  output b1c_last_reg;
  output [0:0]b1c_valid_reg_0;
  output [0:0]b1a_valid_reg_0;
  output aresetn_4;
  output \b1c_hx_sum_reg[30] ;
  output \b1c_hx_sum_reg[29] ;
  output \b1c_hx_sum_reg[28] ;
  output \b1c_hx_sum_reg[27] ;
  output \b1c_hx_sum_reg[26] ;
  output \b1c_hx_sum_reg[25] ;
  output \b1c_hx_sum_reg[24] ;
  output \b1c_hx_sum_reg[23] ;
  output \b1c_hx_sum_reg[22] ;
  output \b1c_hx_sum_reg[21] ;
  output \b1c_hx_sum_reg[20] ;
  output \b1c_hx_sum_reg[19] ;
  output \b1c_hx_sum_reg[18] ;
  output \b1c_hx_sum_reg[17] ;
  output \b1c_hx_sum_reg[16] ;
  output \b1c_hx_sum_reg[15] ;
  output \b1c_hx_sum_reg[14] ;
  output \b1c_hx_sum_reg[13] ;
  output \b1c_hx_sum_reg[12] ;
  output \b1c_hx_sum_reg[11] ;
  output \b1c_hx_sum_reg[10] ;
  output \b1c_hx_sum_reg[9] ;
  output \b1c_hx_sum_reg[8] ;
  output \b1c_hx_sum_reg[7] ;
  output \b1c_hx_sum_reg[6] ;
  output \b1c_hx_sum_reg[5] ;
  output \b1c_hx_sum_reg[4] ;
  output \b1c_hx_sum_reg[3] ;
  output \b1c_hx_sum_reg[2] ;
  output \b1c_hx_sum_reg[1] ;
  output \b1c_hx_sum_reg[0] ;
  output \b1c_hy_sum_reg[30] ;
  output \b1c_hy_sum_reg[29] ;
  output \b1c_hy_sum_reg[28] ;
  output \b1c_hy_sum_reg[27] ;
  output \b1c_hy_sum_reg[26] ;
  output \b1c_hy_sum_reg[25] ;
  output \b1c_hy_sum_reg[24] ;
  output \b1c_hy_sum_reg[23] ;
  output \b1c_hy_sum_reg[22] ;
  output \b1c_hy_sum_reg[21] ;
  output \b1c_hy_sum_reg[20] ;
  output \b1c_hy_sum_reg[19] ;
  output \b1c_hy_sum_reg[18] ;
  output \b1c_hy_sum_reg[17] ;
  output \b1c_hy_sum_reg[16] ;
  output \b1c_hy_sum_reg[15] ;
  output \b1c_hy_sum_reg[14] ;
  output \b1c_hy_sum_reg[13] ;
  output \b1c_hy_sum_reg[12] ;
  output \b1c_hy_sum_reg[11] ;
  output \b1c_hy_sum_reg[10] ;
  output \b1c_hy_sum_reg[9] ;
  output \b1c_hy_sum_reg[8] ;
  output \b1c_hy_sum_reg[7] ;
  output \b1c_hy_sum_reg[6] ;
  output \b1c_hy_sum_reg[5] ;
  output \b1c_hy_sum_reg[4] ;
  output \b1c_hy_sum_reg[3] ;
  output \b1c_hy_sum_reg[2] ;
  output \b1c_hy_sum_reg[1] ;
  output \b1c_hy_sum_reg[0] ;
  output \b1c_hz_sum_reg[30] ;
  output \b1c_hz_sum_reg[29] ;
  output \b1c_hz_sum_reg[28] ;
  output \b1c_hz_sum_reg[27] ;
  output \b1c_hz_sum_reg[26] ;
  output \b1c_hz_sum_reg[25] ;
  output \b1c_hz_sum_reg[24] ;
  output \b1c_hz_sum_reg[23] ;
  output \b1c_hz_sum_reg[22] ;
  output \b1c_hz_sum_reg[21] ;
  output \b1c_hz_sum_reg[20] ;
  output \b1c_hz_sum_reg[19] ;
  output \b1c_hz_sum_reg[18] ;
  output \b1c_hz_sum_reg[17] ;
  output \b1c_hz_sum_reg[16] ;
  output \b1c_hz_sum_reg[15] ;
  output \b1c_hz_sum_reg[14] ;
  output \b1c_hz_sum_reg[13] ;
  output \b1c_hz_sum_reg[12] ;
  output \b1c_hz_sum_reg[11] ;
  output \b1c_hz_sum_reg[10] ;
  output \b1c_hz_sum_reg[9] ;
  output \b1c_hz_sum_reg[8] ;
  output \b1c_hz_sum_reg[7] ;
  output \b1c_hz_sum_reg[6] ;
  output \b1c_hz_sum_reg[5] ;
  output \b1c_hz_sum_reg[4] ;
  output \b1c_hz_sum_reg[3] ;
  output \b1c_hz_sum_reg[2] ;
  output \b1c_hz_sum_reg[1] ;
  output \b1c_hz_sum_reg[0] ;
  output s_axis_tready_reg_0;
  output [31:0]D;
  output [31:0]\s0_mag_x[31]_i_4_0 ;
  output [31:0]\s0_mag_z[31]_i_4_0 ;
  output fifo_norm_valid;
  input fifo_norm_ready;
  input s0_nz;
  input s0_sy;
  input s0_sx_reg;
  input aresetn;
  input b2_valid;
  input [0:0]Q;
  input [31:0]\b2_hx_reg[31] ;
  input [0:0]CO;
  input [31:0]\b2_hy_reg[31] ;
  input [0:0]\b2_hy_reg[31]_0 ;
  input [31:0]\b2_hz_reg[31] ;
  input [0:0]\b2_hz_reg[31]_0 ;
  input [0:0]\b2_hz_reg[31]_1 ;
  input b1c_valid;
  input [0:0]\b2_hy_reg[31]_1 ;
  input b1b_valid;
  input b1_valid;
  input b1p_valid;
  input b1a_valid;
  input b0p_valid;
  input b0r_valid;
  input b0_valid;
  input [0:0]\b2_hx_reg[31]_0 ;
  input b0_last;
  input b0r_last;
  input b0p_last;
  input b1a_last;
  input b1p_last;
  input b1_last;
  input b1b_last;
  input b1c_last;
  input b2_last;
  input s_axis_tready_reg_1;
  input aclk;
  input [95:0]s_axis_tdata;

  wire [0:0]CO;
  wire [31:0]D;
  wire [0:0]E;
  wire [0:0]Q;
  wire aclk;
  wire aresetn;
  wire aresetn_0;
  wire [0:0]aresetn_1;
  wire [0:0]aresetn_2;
  wire aresetn_3;
  wire aresetn_4;
  wire b0_last;
  wire b0_last_reg;
  wire b0_to_b0r;
  wire b0_valid;
  wire b0_valid_reg;
  wire b0p_hx_t1_a;
  wire b0p_last;
  wire b0p_last_reg;
  wire b0p_valid;
  wire b0p_valid_reg;
  wire b0r_last;
  wire b0r_last_reg;
  wire b0r_valid;
  wire b0r_valid_reg;
  wire b1_last;
  wire b1_last_reg;
  wire b1_valid;
  wire b1_valid_reg;
  wire b1a_hx_t1_q241;
  wire b1a_last;
  wire b1a_last_reg;
  wire b1a_to_b1p;
  wire b1a_valid;
  wire b1a_valid_reg;
  wire [0:0]b1a_valid_reg_0;
  wire b1b_last;
  wire b1b_last_reg;
  wire b1b_valid;
  wire b1b_valid_reg;
  wire \b1c_hx_sum_reg[0] ;
  wire \b1c_hx_sum_reg[10] ;
  wire \b1c_hx_sum_reg[11] ;
  wire \b1c_hx_sum_reg[12] ;
  wire \b1c_hx_sum_reg[13] ;
  wire \b1c_hx_sum_reg[14] ;
  wire \b1c_hx_sum_reg[15] ;
  wire \b1c_hx_sum_reg[16] ;
  wire \b1c_hx_sum_reg[17] ;
  wire \b1c_hx_sum_reg[18] ;
  wire \b1c_hx_sum_reg[19] ;
  wire \b1c_hx_sum_reg[1] ;
  wire \b1c_hx_sum_reg[20] ;
  wire \b1c_hx_sum_reg[21] ;
  wire \b1c_hx_sum_reg[22] ;
  wire \b1c_hx_sum_reg[23] ;
  wire \b1c_hx_sum_reg[24] ;
  wire \b1c_hx_sum_reg[25] ;
  wire \b1c_hx_sum_reg[26] ;
  wire \b1c_hx_sum_reg[27] ;
  wire \b1c_hx_sum_reg[28] ;
  wire \b1c_hx_sum_reg[29] ;
  wire \b1c_hx_sum_reg[2] ;
  wire \b1c_hx_sum_reg[30] ;
  wire \b1c_hx_sum_reg[31] ;
  wire \b1c_hx_sum_reg[3] ;
  wire \b1c_hx_sum_reg[4] ;
  wire \b1c_hx_sum_reg[5] ;
  wire \b1c_hx_sum_reg[6] ;
  wire \b1c_hx_sum_reg[7] ;
  wire \b1c_hx_sum_reg[8] ;
  wire \b1c_hx_sum_reg[9] ;
  wire \b1c_hy_sum_reg[0] ;
  wire \b1c_hy_sum_reg[10] ;
  wire \b1c_hy_sum_reg[11] ;
  wire \b1c_hy_sum_reg[12] ;
  wire \b1c_hy_sum_reg[13] ;
  wire \b1c_hy_sum_reg[14] ;
  wire \b1c_hy_sum_reg[15] ;
  wire \b1c_hy_sum_reg[16] ;
  wire \b1c_hy_sum_reg[17] ;
  wire \b1c_hy_sum_reg[18] ;
  wire \b1c_hy_sum_reg[19] ;
  wire \b1c_hy_sum_reg[1] ;
  wire \b1c_hy_sum_reg[20] ;
  wire \b1c_hy_sum_reg[21] ;
  wire \b1c_hy_sum_reg[22] ;
  wire \b1c_hy_sum_reg[23] ;
  wire \b1c_hy_sum_reg[24] ;
  wire \b1c_hy_sum_reg[25] ;
  wire \b1c_hy_sum_reg[26] ;
  wire \b1c_hy_sum_reg[27] ;
  wire \b1c_hy_sum_reg[28] ;
  wire \b1c_hy_sum_reg[29] ;
  wire \b1c_hy_sum_reg[2] ;
  wire \b1c_hy_sum_reg[30] ;
  wire \b1c_hy_sum_reg[31] ;
  wire \b1c_hy_sum_reg[3] ;
  wire \b1c_hy_sum_reg[4] ;
  wire \b1c_hy_sum_reg[5] ;
  wire \b1c_hy_sum_reg[6] ;
  wire \b1c_hy_sum_reg[7] ;
  wire \b1c_hy_sum_reg[8] ;
  wire \b1c_hy_sum_reg[9] ;
  wire \b1c_hz_sum_reg[0] ;
  wire \b1c_hz_sum_reg[10] ;
  wire \b1c_hz_sum_reg[11] ;
  wire \b1c_hz_sum_reg[12] ;
  wire \b1c_hz_sum_reg[13] ;
  wire \b1c_hz_sum_reg[14] ;
  wire \b1c_hz_sum_reg[15] ;
  wire \b1c_hz_sum_reg[16] ;
  wire \b1c_hz_sum_reg[17] ;
  wire \b1c_hz_sum_reg[18] ;
  wire \b1c_hz_sum_reg[19] ;
  wire \b1c_hz_sum_reg[1] ;
  wire \b1c_hz_sum_reg[20] ;
  wire \b1c_hz_sum_reg[21] ;
  wire \b1c_hz_sum_reg[22] ;
  wire \b1c_hz_sum_reg[23] ;
  wire \b1c_hz_sum_reg[24] ;
  wire \b1c_hz_sum_reg[25] ;
  wire \b1c_hz_sum_reg[26] ;
  wire \b1c_hz_sum_reg[27] ;
  wire \b1c_hz_sum_reg[28] ;
  wire \b1c_hz_sum_reg[29] ;
  wire \b1c_hz_sum_reg[2] ;
  wire \b1c_hz_sum_reg[30] ;
  wire \b1c_hz_sum_reg[31] ;
  wire \b1c_hz_sum_reg[3] ;
  wire \b1c_hz_sum_reg[4] ;
  wire \b1c_hz_sum_reg[5] ;
  wire \b1c_hz_sum_reg[6] ;
  wire \b1c_hz_sum_reg[7] ;
  wire \b1c_hz_sum_reg[8] ;
  wire \b1c_hz_sum_reg[9] ;
  wire b1c_last;
  wire b1c_last_reg;
  wire b1c_to_b2;
  wire b1c_valid;
  wire b1c_valid_reg;
  wire [0:0]b1c_valid_reg_0;
  wire b1p_hx_t1_q241;
  wire b1p_last;
  wire b1p_last_reg;
  wire b1p_to_b1;
  wire b1p_valid;
  wire b1p_valid_reg;
  wire [31:0]\b2_hx_reg[31] ;
  wire [0:0]\b2_hx_reg[31]_0 ;
  wire b2_hy;
  wire [31:0]\b2_hy_reg[31] ;
  wire [0:0]\b2_hy_reg[31]_0 ;
  wire [0:0]\b2_hy_reg[31]_1 ;
  wire b2_hz;
  wire [31:0]\b2_hz_reg[31] ;
  wire [0:0]\b2_hz_reg[31]_0 ;
  wire [0:0]\b2_hz_reg[31]_1 ;
  wire b2_last;
  wire b2_valid;
  wire [0:0]b2_valid_reg;
  wire [1:0]count;
  wire \count[0]_i_1__0_n_0 ;
  wire \count[1]_i_1__0_n_0 ;
  wire \count_reg[1]_0 ;
  wire \count_reg[1]_1 ;
  wire \count_reg[1]_2 ;
  wire [95:0]fifo_norm_data;
  wire fifo_norm_ready;
  wire fifo_norm_valid;
  wire p_0_in0_out;
  wire rd_ptr;
  wire rd_ptr_i_1__0_n_0;
  wire [31:0]\s0_mag_x[31]_i_4_0 ;
  wire \s0_mag_x_reg[11]_i_1_n_0 ;
  wire \s0_mag_x_reg[11]_i_1_n_1 ;
  wire \s0_mag_x_reg[11]_i_1_n_2 ;
  wire \s0_mag_x_reg[11]_i_1_n_3 ;
  wire \s0_mag_x_reg[15]_i_1_n_0 ;
  wire \s0_mag_x_reg[15]_i_1_n_1 ;
  wire \s0_mag_x_reg[15]_i_1_n_2 ;
  wire \s0_mag_x_reg[15]_i_1_n_3 ;
  wire \s0_mag_x_reg[19]_i_1_n_0 ;
  wire \s0_mag_x_reg[19]_i_1_n_1 ;
  wire \s0_mag_x_reg[19]_i_1_n_2 ;
  wire \s0_mag_x_reg[19]_i_1_n_3 ;
  wire \s0_mag_x_reg[23]_i_1_n_0 ;
  wire \s0_mag_x_reg[23]_i_1_n_1 ;
  wire \s0_mag_x_reg[23]_i_1_n_2 ;
  wire \s0_mag_x_reg[23]_i_1_n_3 ;
  wire \s0_mag_x_reg[27]_i_1_n_0 ;
  wire \s0_mag_x_reg[27]_i_1_n_1 ;
  wire \s0_mag_x_reg[27]_i_1_n_2 ;
  wire \s0_mag_x_reg[27]_i_1_n_3 ;
  wire \s0_mag_x_reg[31]_i_1_n_2 ;
  wire \s0_mag_x_reg[31]_i_1_n_3 ;
  wire \s0_mag_x_reg[3]_i_1_n_0 ;
  wire \s0_mag_x_reg[3]_i_1_n_1 ;
  wire \s0_mag_x_reg[3]_i_1_n_2 ;
  wire \s0_mag_x_reg[3]_i_1_n_3 ;
  wire \s0_mag_x_reg[7]_i_1_n_0 ;
  wire \s0_mag_x_reg[7]_i_1_n_1 ;
  wire \s0_mag_x_reg[7]_i_1_n_2 ;
  wire \s0_mag_x_reg[7]_i_1_n_3 ;
  wire \s0_mag_y[11]_i_2_n_0 ;
  wire \s0_mag_y[11]_i_3_n_0 ;
  wire \s0_mag_y[11]_i_4_n_0 ;
  wire \s0_mag_y[11]_i_5_n_0 ;
  wire \s0_mag_y[15]_i_2_n_0 ;
  wire \s0_mag_y[15]_i_3_n_0 ;
  wire \s0_mag_y[15]_i_4_n_0 ;
  wire \s0_mag_y[15]_i_5_n_0 ;
  wire \s0_mag_y[19]_i_2_n_0 ;
  wire \s0_mag_y[19]_i_3_n_0 ;
  wire \s0_mag_y[19]_i_4_n_0 ;
  wire \s0_mag_y[19]_i_5_n_0 ;
  wire \s0_mag_y[23]_i_2_n_0 ;
  wire \s0_mag_y[23]_i_3_n_0 ;
  wire \s0_mag_y[23]_i_4_n_0 ;
  wire \s0_mag_y[23]_i_5_n_0 ;
  wire \s0_mag_y[27]_i_2_n_0 ;
  wire \s0_mag_y[27]_i_3_n_0 ;
  wire \s0_mag_y[27]_i_4_n_0 ;
  wire \s0_mag_y[27]_i_5_n_0 ;
  wire \s0_mag_y[31]_i_3_n_0 ;
  wire \s0_mag_y[31]_i_4_n_0 ;
  wire \s0_mag_y[31]_i_5_n_0 ;
  wire \s0_mag_y[3]_i_2_n_0 ;
  wire \s0_mag_y[3]_i_3_n_0 ;
  wire \s0_mag_y[3]_i_4_n_0 ;
  wire \s0_mag_y[7]_i_2_n_0 ;
  wire \s0_mag_y[7]_i_3_n_0 ;
  wire \s0_mag_y[7]_i_4_n_0 ;
  wire \s0_mag_y[7]_i_5_n_0 ;
  wire \s0_mag_y_reg[11]_i_1_n_0 ;
  wire \s0_mag_y_reg[11]_i_1_n_1 ;
  wire \s0_mag_y_reg[11]_i_1_n_2 ;
  wire \s0_mag_y_reg[11]_i_1_n_3 ;
  wire \s0_mag_y_reg[15]_i_1_n_0 ;
  wire \s0_mag_y_reg[15]_i_1_n_1 ;
  wire \s0_mag_y_reg[15]_i_1_n_2 ;
  wire \s0_mag_y_reg[15]_i_1_n_3 ;
  wire \s0_mag_y_reg[19]_i_1_n_0 ;
  wire \s0_mag_y_reg[19]_i_1_n_1 ;
  wire \s0_mag_y_reg[19]_i_1_n_2 ;
  wire \s0_mag_y_reg[19]_i_1_n_3 ;
  wire \s0_mag_y_reg[23]_i_1_n_0 ;
  wire \s0_mag_y_reg[23]_i_1_n_1 ;
  wire \s0_mag_y_reg[23]_i_1_n_2 ;
  wire \s0_mag_y_reg[23]_i_1_n_3 ;
  wire \s0_mag_y_reg[27]_i_1_n_0 ;
  wire \s0_mag_y_reg[27]_i_1_n_1 ;
  wire \s0_mag_y_reg[27]_i_1_n_2 ;
  wire \s0_mag_y_reg[27]_i_1_n_3 ;
  wire \s0_mag_y_reg[31]_i_2_n_2 ;
  wire \s0_mag_y_reg[31]_i_2_n_3 ;
  wire \s0_mag_y_reg[3]_i_1_n_0 ;
  wire \s0_mag_y_reg[3]_i_1_n_1 ;
  wire \s0_mag_y_reg[3]_i_1_n_2 ;
  wire \s0_mag_y_reg[3]_i_1_n_3 ;
  wire \s0_mag_y_reg[7]_i_1_n_0 ;
  wire \s0_mag_y_reg[7]_i_1_n_1 ;
  wire \s0_mag_y_reg[7]_i_1_n_2 ;
  wire \s0_mag_y_reg[7]_i_1_n_3 ;
  wire \s0_mag_z[11]_i_2_n_0 ;
  wire \s0_mag_z[11]_i_3_n_0 ;
  wire \s0_mag_z[11]_i_4_n_0 ;
  wire \s0_mag_z[11]_i_5_n_0 ;
  wire \s0_mag_z[15]_i_2_n_0 ;
  wire \s0_mag_z[15]_i_3_n_0 ;
  wire \s0_mag_z[15]_i_4_n_0 ;
  wire \s0_mag_z[15]_i_5_n_0 ;
  wire \s0_mag_z[19]_i_2_n_0 ;
  wire \s0_mag_z[19]_i_3_n_0 ;
  wire \s0_mag_z[19]_i_4_n_0 ;
  wire \s0_mag_z[19]_i_5_n_0 ;
  wire \s0_mag_z[23]_i_2_n_0 ;
  wire \s0_mag_z[23]_i_3_n_0 ;
  wire \s0_mag_z[23]_i_4_n_0 ;
  wire \s0_mag_z[23]_i_5_n_0 ;
  wire \s0_mag_z[27]_i_2_n_0 ;
  wire \s0_mag_z[27]_i_3_n_0 ;
  wire \s0_mag_z[27]_i_4_n_0 ;
  wire \s0_mag_z[27]_i_5_n_0 ;
  wire \s0_mag_z[31]_i_2_n_0 ;
  wire \s0_mag_z[31]_i_3_n_0 ;
  wire [31:0]\s0_mag_z[31]_i_4_0 ;
  wire \s0_mag_z[31]_i_4_n_0 ;
  wire \s0_mag_z[3]_i_2_n_0 ;
  wire \s0_mag_z[3]_i_3_n_0 ;
  wire \s0_mag_z[3]_i_4_n_0 ;
  wire \s0_mag_z[7]_i_2_n_0 ;
  wire \s0_mag_z[7]_i_3_n_0 ;
  wire \s0_mag_z[7]_i_4_n_0 ;
  wire \s0_mag_z[7]_i_5_n_0 ;
  wire \s0_mag_z_reg[11]_i_1_n_0 ;
  wire \s0_mag_z_reg[11]_i_1_n_1 ;
  wire \s0_mag_z_reg[11]_i_1_n_2 ;
  wire \s0_mag_z_reg[11]_i_1_n_3 ;
  wire \s0_mag_z_reg[15]_i_1_n_0 ;
  wire \s0_mag_z_reg[15]_i_1_n_1 ;
  wire \s0_mag_z_reg[15]_i_1_n_2 ;
  wire \s0_mag_z_reg[15]_i_1_n_3 ;
  wire \s0_mag_z_reg[19]_i_1_n_0 ;
  wire \s0_mag_z_reg[19]_i_1_n_1 ;
  wire \s0_mag_z_reg[19]_i_1_n_2 ;
  wire \s0_mag_z_reg[19]_i_1_n_3 ;
  wire \s0_mag_z_reg[23]_i_1_n_0 ;
  wire \s0_mag_z_reg[23]_i_1_n_1 ;
  wire \s0_mag_z_reg[23]_i_1_n_2 ;
  wire \s0_mag_z_reg[23]_i_1_n_3 ;
  wire \s0_mag_z_reg[27]_i_1_n_0 ;
  wire \s0_mag_z_reg[27]_i_1_n_1 ;
  wire \s0_mag_z_reg[27]_i_1_n_2 ;
  wire \s0_mag_z_reg[27]_i_1_n_3 ;
  wire \s0_mag_z_reg[31]_i_1_n_2 ;
  wire \s0_mag_z_reg[31]_i_1_n_3 ;
  wire \s0_mag_z_reg[3]_i_1_n_0 ;
  wire \s0_mag_z_reg[3]_i_1_n_1 ;
  wire \s0_mag_z_reg[3]_i_1_n_2 ;
  wire \s0_mag_z_reg[3]_i_1_n_3 ;
  wire \s0_mag_z_reg[7]_i_1_n_0 ;
  wire \s0_mag_z_reg[7]_i_1_n_1 ;
  wire \s0_mag_z_reg[7]_i_1_n_2 ;
  wire \s0_mag_z_reg[7]_i_1_n_3 ;
  wire s0_nz;
  wire s0_sx_reg;
  wire s0_sy;
  wire [95:0]s_axis_tdata;
  wire s_axis_tready_i_1__0_n_0;
  wire s_axis_tready_reg_0;
  wire s_axis_tready_reg_1;
  wire s_axis_tready_reg_n_0;
  wire [30:1]\u_oct32/p_0_out ;
  wire wr_ptr;
  wire wr_ptr_i_1__1_n_0;
  wire [1:0]NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED;
  wire [1:0]NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED;
  wire [2:2]\NLW_s0_mag_x_reg[31]_i_1_CO_UNCONNECTED ;
  wire [3:3]\NLW_s0_mag_x_reg[31]_i_1_O_UNCONNECTED ;
  wire [2:2]\NLW_s0_mag_y_reg[31]_i_2_CO_UNCONNECTED ;
  wire [3:3]\NLW_s0_mag_y_reg[31]_i_2_O_UNCONNECTED ;
  wire [2:2]\NLW_s0_mag_z_reg[31]_i_1_CO_UNCONNECTED ;
  wire [3:3]\NLW_s0_mag_z_reg[31]_i_1_O_UNCONNECTED ;

  LUT6 #(
    .INIT(64'hBBBBFBBB88880888)) 
    b0p_last_i_1
       (.I0(b0r_last),
        .I1(b0r_valid),
        .I2(b0p_valid),
        .I3(b1a_valid),
        .I4(b1a_to_b1p),
        .I5(b0p_last),
        .O(b0r_last_reg));
  (* SOFT_HLUTNM = "soft_lutpair432" *) 
  LUT5 #(
    .INIT(32'hBAAAAAAA)) 
    b0p_valid_i_1
       (.I0(b0r_valid),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .I4(b0p_valid),
        .O(b0r_valid_reg));
  LUT3 #(
    .INIT(8'hB8)) 
    b0r_last_i_1
       (.I0(b0_last),
        .I1(b0_to_b0r),
        .I2(b0r_last),
        .O(b0_last_reg));
  LUT6 #(
    .INIT(64'hBFFF0000FFFFFFFF)) 
    \b0r_t3_b[24]_i_1 
       (.I0(b1a_to_b1p),
        .I1(b1a_valid),
        .I2(b0p_valid),
        .I3(b0r_valid),
        .I4(b0_valid),
        .I5(aresetn),
        .O(b1a_valid_reg_0));
  LUT6 #(
    .INIT(64'hAAAAAAAA2AAAAAAA)) 
    \b0r_t3_b[24]_i_3 
       (.I0(b1a_valid),
        .I1(b1p_valid),
        .I2(b1_valid),
        .I3(b1b_valid),
        .I4(b1c_valid),
        .I5(b1c_to_b2),
        .O(b1a_to_b1p));
  LUT6 #(
    .INIT(64'hBAAAAAAAAAAAAAAA)) 
    b0r_valid_i_1
       (.I0(b0_valid),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .I4(b0p_valid),
        .I5(b0r_valid),
        .O(b0_valid_reg));
  LUT6 #(
    .INIT(64'hBFFF0000FFFFFFFF)) 
    \b1_hx_vh[31]_i_1 
       (.I0(b1c_to_b2),
        .I1(b1c_valid),
        .I2(b1b_valid),
        .I3(b1_valid),
        .I4(b1p_valid),
        .I5(aresetn),
        .O(b1c_valid_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair429" *) 
  LUT3 #(
    .INIT(8'hA2)) 
    \b1_hx_vh[31]_i_3 
       (.I0(b1c_valid),
        .I1(b2_valid),
        .I2(s_axis_tready_reg_n_0),
        .O(b1c_to_b2));
  LUT3 #(
    .INIT(8'hB8)) 
    b1_last_i_1
       (.I0(b1p_last),
        .I1(b1p_to_b1),
        .I2(b1_last),
        .O(b1p_last_reg));
  LUT6 #(
    .INIT(64'hBAAAAAAAAAAAAAAA)) 
    b1_valid_i_1
       (.I0(b1p_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(b1c_valid),
        .I4(b1b_valid),
        .I5(b1_valid),
        .O(b1p_valid_reg));
  LUT6 #(
    .INIT(64'hBBBBFBBB88880888)) 
    b1a_last_i_1
       (.I0(b0p_last),
        .I1(b0p_valid),
        .I2(b1a_valid),
        .I3(b1p_valid),
        .I4(b1p_to_b1),
        .I5(b1a_last),
        .O(b0p_last_reg));
  (* SOFT_HLUTNM = "soft_lutpair432" *) 
  LUT4 #(
    .INIT(16'hBAAA)) 
    b1a_valid_i_1
       (.I0(b0p_valid),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .O(b0p_valid_reg));
  LUT6 #(
    .INIT(64'h8AAAAAAA00000000)) 
    \b1b_hx_vh[31]_i_1 
       (.I0(aresetn),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(b1c_valid),
        .I4(b1b_valid),
        .I5(b1_valid),
        .O(aresetn_2));
  LUT6 #(
    .INIT(64'hBBBBFBBB88880888)) 
    b1b_last_i_1
       (.I0(b1_last),
        .I1(b1_valid),
        .I2(b1b_valid),
        .I3(b1c_valid),
        .I4(b1c_to_b2),
        .I5(b1b_last),
        .O(b1_last_reg));
  (* SOFT_HLUTNM = "soft_lutpair433" *) 
  LUT5 #(
    .INIT(32'hBAAAAAAA)) 
    b1b_valid_i_1
       (.I0(b1_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(b1c_valid),
        .I4(b1b_valid),
        .O(b1_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair430" *) 
  LUT5 #(
    .INIT(32'h8AAA0000)) 
    \b1c_hx_sum[33]_i_1 
       (.I0(aresetn),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(b1c_valid),
        .I4(b1b_valid),
        .O(aresetn_1));
  LUT6 #(
    .INIT(64'hBBBBFBBB88880888)) 
    b1c_last_i_1
       (.I0(b1b_last),
        .I1(b1b_valid),
        .I2(b1c_valid),
        .I3(b2_valid),
        .I4(s_axis_tready_reg_n_0),
        .I5(b1c_last),
        .O(b1b_last_reg));
  (* SOFT_HLUTNM = "soft_lutpair430" *) 
  LUT4 #(
    .INIT(16'hBAAA)) 
    b1c_valid_i_1
       (.I0(b1b_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(b1c_valid),
        .O(b1b_valid_reg));
  LUT6 #(
    .INIT(64'h8AAAAAAA00000000)) 
    b1p_hx_vh_q241_reg_i_1
       (.I0(aresetn),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .I4(b0p_valid),
        .I5(b0r_valid),
        .O(b0p_hx_t1_a));
  LUT5 #(
    .INIT(32'h8AAA0000)) 
    b1p_hx_vh_q241_reg_i_2
       (.I0(aresetn),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .I4(b0p_valid),
        .O(b1a_hx_t1_q241));
  LUT4 #(
    .INIT(16'h8A00)) 
    b1p_hx_vh_q241_reg_i_3
       (.I0(aresetn),
        .I1(b1p_to_b1),
        .I2(b1p_valid),
        .I3(b1a_valid),
        .O(b1p_hx_t1_q241));
  LUT6 #(
    .INIT(64'hAAAAAAAA2AAAAAAA)) 
    b1p_hx_vh_q241_reg_i_4
       (.I0(b1p_valid),
        .I1(b1_valid),
        .I2(b1b_valid),
        .I3(b1c_valid),
        .I4(b2_valid),
        .I5(s_axis_tready_reg_n_0),
        .O(b1p_to_b1));
  LUT5 #(
    .INIT(32'hBBFB8808)) 
    b1p_last_i_1
       (.I0(b1a_last),
        .I1(b1a_valid),
        .I2(b1p_valid),
        .I3(b1p_to_b1),
        .I4(b1p_last),
        .O(b1a_last_reg));
  LUT6 #(
    .INIT(64'hBAAAAAAAAAAAAAAA)) 
    b1p_valid_i_1
       (.I0(b1a_valid),
        .I1(b1c_to_b2),
        .I2(b1c_valid),
        .I3(b1b_valid),
        .I4(b1_valid),
        .I5(b1p_valid),
        .O(b1a_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair452" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[0]_i_1 
       (.I0(\b2_hx_reg[31] [0]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[0] ));
  (* SOFT_HLUTNM = "soft_lutpair447" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[10]_i_1 
       (.I0(\b2_hx_reg[31] [10]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[10] ));
  (* SOFT_HLUTNM = "soft_lutpair447" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[11]_i_1 
       (.I0(\b2_hx_reg[31] [11]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[11] ));
  (* SOFT_HLUTNM = "soft_lutpair446" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[12]_i_1 
       (.I0(\b2_hx_reg[31] [12]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[12] ));
  (* SOFT_HLUTNM = "soft_lutpair446" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[13]_i_1 
       (.I0(\b2_hx_reg[31] [13]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[13] ));
  (* SOFT_HLUTNM = "soft_lutpair445" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[14]_i_1 
       (.I0(\b2_hx_reg[31] [14]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[14] ));
  (* SOFT_HLUTNM = "soft_lutpair445" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[15]_i_1 
       (.I0(\b2_hx_reg[31] [15]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[15] ));
  (* SOFT_HLUTNM = "soft_lutpair444" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[16]_i_1 
       (.I0(\b2_hx_reg[31] [16]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[16] ));
  (* SOFT_HLUTNM = "soft_lutpair444" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[17]_i_1 
       (.I0(\b2_hx_reg[31] [17]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[17] ));
  (* SOFT_HLUTNM = "soft_lutpair443" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[18]_i_1 
       (.I0(\b2_hx_reg[31] [18]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[18] ));
  (* SOFT_HLUTNM = "soft_lutpair443" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[19]_i_1 
       (.I0(\b2_hx_reg[31] [19]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[19] ));
  (* SOFT_HLUTNM = "soft_lutpair452" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[1]_i_1 
       (.I0(\b2_hx_reg[31] [1]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[1] ));
  (* SOFT_HLUTNM = "soft_lutpair442" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[20]_i_1 
       (.I0(\b2_hx_reg[31] [20]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[20] ));
  (* SOFT_HLUTNM = "soft_lutpair442" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[21]_i_1 
       (.I0(\b2_hx_reg[31] [21]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[21] ));
  (* SOFT_HLUTNM = "soft_lutpair441" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[22]_i_1 
       (.I0(\b2_hx_reg[31] [22]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[22] ));
  (* SOFT_HLUTNM = "soft_lutpair441" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[23]_i_1 
       (.I0(\b2_hx_reg[31] [23]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[23] ));
  (* SOFT_HLUTNM = "soft_lutpair440" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[24]_i_1 
       (.I0(\b2_hx_reg[31] [24]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[24] ));
  (* SOFT_HLUTNM = "soft_lutpair440" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[25]_i_1 
       (.I0(\b2_hx_reg[31] [25]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[25] ));
  (* SOFT_HLUTNM = "soft_lutpair439" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[26]_i_1 
       (.I0(\b2_hx_reg[31] [26]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[26] ));
  (* SOFT_HLUTNM = "soft_lutpair439" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[27]_i_1 
       (.I0(\b2_hx_reg[31] [27]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[27] ));
  (* SOFT_HLUTNM = "soft_lutpair438" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[28]_i_1 
       (.I0(\b2_hx_reg[31] [28]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[28] ));
  (* SOFT_HLUTNM = "soft_lutpair438" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[29]_i_1 
       (.I0(\b2_hx_reg[31] [29]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[29] ));
  (* SOFT_HLUTNM = "soft_lutpair451" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[2]_i_1 
       (.I0(\b2_hx_reg[31] [2]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[2] ));
  (* SOFT_HLUTNM = "soft_lutpair435" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[30]_i_1 
       (.I0(\b2_hx_reg[31] [30]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[30] ));
  (* SOFT_HLUTNM = "soft_lutpair431" *) 
  LUT5 #(
    .INIT(32'h80800080)) 
    \b2_hx[31]_i_1 
       (.I0(aresetn),
        .I1(\b2_hx_reg[31]_0 ),
        .I2(b1c_valid),
        .I3(b2_valid),
        .I4(s_axis_tready_reg_n_0),
        .O(aresetn_3));
  (* SOFT_HLUTNM = "soft_lutpair428" *) 
  LUT4 #(
    .INIT(16'hB000)) 
    \b2_hx[31]_i_2 
       (.I0(s_axis_tready_reg_n_0),
        .I1(b2_valid),
        .I2(b1c_valid),
        .I3(aresetn),
        .O(s_axis_tready_reg_0));
  (* SOFT_HLUTNM = "soft_lutpair435" *) 
  LUT4 #(
    .INIT(16'hEFAA)) 
    \b2_hx[31]_i_3 
       (.I0(\b2_hx_reg[31] [31]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[31] ));
  (* SOFT_HLUTNM = "soft_lutpair451" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[3]_i_1 
       (.I0(\b2_hx_reg[31] [3]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[3] ));
  (* SOFT_HLUTNM = "soft_lutpair450" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[4]_i_1 
       (.I0(\b2_hx_reg[31] [4]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[4] ));
  (* SOFT_HLUTNM = "soft_lutpair450" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[5]_i_1 
       (.I0(\b2_hx_reg[31] [5]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[5] ));
  (* SOFT_HLUTNM = "soft_lutpair449" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[6]_i_1 
       (.I0(\b2_hx_reg[31] [6]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[6] ));
  (* SOFT_HLUTNM = "soft_lutpair449" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[7]_i_1 
       (.I0(\b2_hx_reg[31] [7]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[7] ));
  (* SOFT_HLUTNM = "soft_lutpair448" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[8]_i_1 
       (.I0(\b2_hx_reg[31] [8]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[8] ));
  (* SOFT_HLUTNM = "soft_lutpair448" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hx[9]_i_1 
       (.I0(\b2_hx_reg[31] [9]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(CO),
        .O(\b1c_hx_sum_reg[9] ));
  (* SOFT_HLUTNM = "soft_lutpair467" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[0]_i_1 
       (.I0(\b2_hy_reg[31] [0]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[0] ));
  (* SOFT_HLUTNM = "soft_lutpair462" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[10]_i_1 
       (.I0(\b2_hy_reg[31] [10]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[10] ));
  (* SOFT_HLUTNM = "soft_lutpair462" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[11]_i_1 
       (.I0(\b2_hy_reg[31] [11]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[11] ));
  (* SOFT_HLUTNM = "soft_lutpair461" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[12]_i_1 
       (.I0(\b2_hy_reg[31] [12]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[12] ));
  (* SOFT_HLUTNM = "soft_lutpair461" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[13]_i_1 
       (.I0(\b2_hy_reg[31] [13]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[13] ));
  (* SOFT_HLUTNM = "soft_lutpair460" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[14]_i_1 
       (.I0(\b2_hy_reg[31] [14]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[14] ));
  (* SOFT_HLUTNM = "soft_lutpair460" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[15]_i_1 
       (.I0(\b2_hy_reg[31] [15]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[15] ));
  (* SOFT_HLUTNM = "soft_lutpair459" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[16]_i_1 
       (.I0(\b2_hy_reg[31] [16]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[16] ));
  (* SOFT_HLUTNM = "soft_lutpair459" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[17]_i_1 
       (.I0(\b2_hy_reg[31] [17]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[17] ));
  (* SOFT_HLUTNM = "soft_lutpair458" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[18]_i_1 
       (.I0(\b2_hy_reg[31] [18]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[18] ));
  (* SOFT_HLUTNM = "soft_lutpair458" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[19]_i_1 
       (.I0(\b2_hy_reg[31] [19]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[19] ));
  (* SOFT_HLUTNM = "soft_lutpair467" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[1]_i_1 
       (.I0(\b2_hy_reg[31] [1]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[1] ));
  (* SOFT_HLUTNM = "soft_lutpair457" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[20]_i_1 
       (.I0(\b2_hy_reg[31] [20]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[20] ));
  (* SOFT_HLUTNM = "soft_lutpair457" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[21]_i_1 
       (.I0(\b2_hy_reg[31] [21]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[21] ));
  (* SOFT_HLUTNM = "soft_lutpair456" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[22]_i_1 
       (.I0(\b2_hy_reg[31] [22]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[22] ));
  (* SOFT_HLUTNM = "soft_lutpair456" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[23]_i_1 
       (.I0(\b2_hy_reg[31] [23]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[23] ));
  (* SOFT_HLUTNM = "soft_lutpair455" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[24]_i_1 
       (.I0(\b2_hy_reg[31] [24]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[24] ));
  (* SOFT_HLUTNM = "soft_lutpair455" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[25]_i_1 
       (.I0(\b2_hy_reg[31] [25]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[25] ));
  (* SOFT_HLUTNM = "soft_lutpair454" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[26]_i_1 
       (.I0(\b2_hy_reg[31] [26]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[26] ));
  (* SOFT_HLUTNM = "soft_lutpair454" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[27]_i_1 
       (.I0(\b2_hy_reg[31] [27]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[27] ));
  (* SOFT_HLUTNM = "soft_lutpair453" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[28]_i_1 
       (.I0(\b2_hy_reg[31] [28]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[28] ));
  (* SOFT_HLUTNM = "soft_lutpair453" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[29]_i_1 
       (.I0(\b2_hy_reg[31] [29]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[29] ));
  (* SOFT_HLUTNM = "soft_lutpair466" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[2]_i_1 
       (.I0(\b2_hy_reg[31] [2]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[2] ));
  (* SOFT_HLUTNM = "soft_lutpair436" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[30]_i_1 
       (.I0(\b2_hy_reg[31] [30]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[30] ));
  (* SOFT_HLUTNM = "soft_lutpair429" *) 
  LUT5 #(
    .INIT(32'h80800080)) 
    \b2_hy[31]_i_1 
       (.I0(aresetn),
        .I1(\b2_hy_reg[31]_1 ),
        .I2(b1c_valid),
        .I3(b2_valid),
        .I4(s_axis_tready_reg_n_0),
        .O(b2_hy));
  (* SOFT_HLUTNM = "soft_lutpair436" *) 
  LUT4 #(
    .INIT(16'hEFAA)) 
    \b2_hy[31]_i_2 
       (.I0(\b2_hy_reg[31] [31]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[31] ));
  (* SOFT_HLUTNM = "soft_lutpair466" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[3]_i_1 
       (.I0(\b2_hy_reg[31] [3]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[3] ));
  (* SOFT_HLUTNM = "soft_lutpair465" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[4]_i_1 
       (.I0(\b2_hy_reg[31] [4]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[4] ));
  (* SOFT_HLUTNM = "soft_lutpair465" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[5]_i_1 
       (.I0(\b2_hy_reg[31] [5]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[5] ));
  (* SOFT_HLUTNM = "soft_lutpair464" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[6]_i_1 
       (.I0(\b2_hy_reg[31] [6]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[6] ));
  (* SOFT_HLUTNM = "soft_lutpair464" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[7]_i_1 
       (.I0(\b2_hy_reg[31] [7]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[7] ));
  (* SOFT_HLUTNM = "soft_lutpair463" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[8]_i_1 
       (.I0(\b2_hy_reg[31] [8]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[8] ));
  (* SOFT_HLUTNM = "soft_lutpair463" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hy[9]_i_1 
       (.I0(\b2_hy_reg[31] [9]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hy_reg[31]_0 ),
        .O(\b1c_hy_sum_reg[9] ));
  (* SOFT_HLUTNM = "soft_lutpair482" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[0]_i_1 
       (.I0(\b2_hz_reg[31] [0]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[0] ));
  (* SOFT_HLUTNM = "soft_lutpair477" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[10]_i_1 
       (.I0(\b2_hz_reg[31] [10]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[10] ));
  (* SOFT_HLUTNM = "soft_lutpair477" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[11]_i_1 
       (.I0(\b2_hz_reg[31] [11]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[11] ));
  (* SOFT_HLUTNM = "soft_lutpair476" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[12]_i_1 
       (.I0(\b2_hz_reg[31] [12]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[12] ));
  (* SOFT_HLUTNM = "soft_lutpair476" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[13]_i_1 
       (.I0(\b2_hz_reg[31] [13]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[13] ));
  (* SOFT_HLUTNM = "soft_lutpair475" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[14]_i_1 
       (.I0(\b2_hz_reg[31] [14]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[14] ));
  (* SOFT_HLUTNM = "soft_lutpair475" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[15]_i_1 
       (.I0(\b2_hz_reg[31] [15]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[15] ));
  (* SOFT_HLUTNM = "soft_lutpair474" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[16]_i_1 
       (.I0(\b2_hz_reg[31] [16]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[16] ));
  (* SOFT_HLUTNM = "soft_lutpair474" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[17]_i_1 
       (.I0(\b2_hz_reg[31] [17]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[17] ));
  (* SOFT_HLUTNM = "soft_lutpair473" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[18]_i_1 
       (.I0(\b2_hz_reg[31] [18]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[18] ));
  (* SOFT_HLUTNM = "soft_lutpair473" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[19]_i_1 
       (.I0(\b2_hz_reg[31] [19]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[19] ));
  (* SOFT_HLUTNM = "soft_lutpair482" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[1]_i_1 
       (.I0(\b2_hz_reg[31] [1]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[1] ));
  (* SOFT_HLUTNM = "soft_lutpair472" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[20]_i_1 
       (.I0(\b2_hz_reg[31] [20]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[20] ));
  (* SOFT_HLUTNM = "soft_lutpair472" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[21]_i_1 
       (.I0(\b2_hz_reg[31] [21]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[21] ));
  (* SOFT_HLUTNM = "soft_lutpair471" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[22]_i_1 
       (.I0(\b2_hz_reg[31] [22]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[22] ));
  (* SOFT_HLUTNM = "soft_lutpair471" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[23]_i_1 
       (.I0(\b2_hz_reg[31] [23]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[23] ));
  (* SOFT_HLUTNM = "soft_lutpair470" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[24]_i_1 
       (.I0(\b2_hz_reg[31] [24]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[24] ));
  (* SOFT_HLUTNM = "soft_lutpair470" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[25]_i_1 
       (.I0(\b2_hz_reg[31] [25]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[25] ));
  (* SOFT_HLUTNM = "soft_lutpair469" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[26]_i_1 
       (.I0(\b2_hz_reg[31] [26]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[26] ));
  (* SOFT_HLUTNM = "soft_lutpair469" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[27]_i_1 
       (.I0(\b2_hz_reg[31] [27]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[27] ));
  (* SOFT_HLUTNM = "soft_lutpair468" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[28]_i_1 
       (.I0(\b2_hz_reg[31] [28]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[28] ));
  (* SOFT_HLUTNM = "soft_lutpair468" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[29]_i_1 
       (.I0(\b2_hz_reg[31] [29]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[29] ));
  (* SOFT_HLUTNM = "soft_lutpair481" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[2]_i_1 
       (.I0(\b2_hz_reg[31] [2]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[2] ));
  (* SOFT_HLUTNM = "soft_lutpair437" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[30]_i_1 
       (.I0(\b2_hz_reg[31] [30]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[30] ));
  (* SOFT_HLUTNM = "soft_lutpair428" *) 
  LUT5 #(
    .INIT(32'h80800080)) 
    \b2_hz[31]_i_1 
       (.I0(aresetn),
        .I1(\b2_hz_reg[31]_1 ),
        .I2(b1c_valid),
        .I3(b2_valid),
        .I4(s_axis_tready_reg_n_0),
        .O(b2_hz));
  (* SOFT_HLUTNM = "soft_lutpair437" *) 
  LUT4 #(
    .INIT(16'hEFAA)) 
    \b2_hz[31]_i_2 
       (.I0(\b2_hz_reg[31] [31]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[31] ));
  (* SOFT_HLUTNM = "soft_lutpair481" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[3]_i_1 
       (.I0(\b2_hz_reg[31] [3]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[3] ));
  (* SOFT_HLUTNM = "soft_lutpair480" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[4]_i_1 
       (.I0(\b2_hz_reg[31] [4]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[4] ));
  (* SOFT_HLUTNM = "soft_lutpair480" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[5]_i_1 
       (.I0(\b2_hz_reg[31] [5]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[5] ));
  (* SOFT_HLUTNM = "soft_lutpair479" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[6]_i_1 
       (.I0(\b2_hz_reg[31] [6]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[6] ));
  (* SOFT_HLUTNM = "soft_lutpair479" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[7]_i_1 
       (.I0(\b2_hz_reg[31] [7]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[7] ));
  (* SOFT_HLUTNM = "soft_lutpair478" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[8]_i_1 
       (.I0(\b2_hz_reg[31] [8]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[8] ));
  (* SOFT_HLUTNM = "soft_lutpair478" *) 
  LUT4 #(
    .INIT(16'h20AA)) 
    \b2_hz[9]_i_1 
       (.I0(\b2_hz_reg[31] [9]),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .I3(\b2_hz_reg[31]_0 ),
        .O(\b1c_hz_sum_reg[9] ));
  LUT5 #(
    .INIT(32'hBBFB8808)) 
    b2_last_i_1
       (.I0(b1c_last),
        .I1(b1c_valid),
        .I2(b2_valid),
        .I3(s_axis_tready_reg_n_0),
        .I4(b2_last),
        .O(b1c_last_reg));
  (* SOFT_HLUTNM = "soft_lutpair431" *) 
  LUT3 #(
    .INIT(8'hBA)) 
    b2_valid_i_1
       (.I0(b1c_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(b2_valid),
        .O(b1c_valid_reg));
  (* SOFT_HLUTNM = "soft_lutpair434" *) 
  LUT5 #(
    .INIT(32'hA7585858)) 
    \count[0]_i_1__0 
       (.I0(fifo_norm_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(s_axis_tready_reg_n_0),
        .I4(b2_valid),
        .O(\count[0]_i_1__0_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair434" *) 
  LUT5 #(
    .INIT(32'h9CC4C4C4)) 
    \count[1]_i_1__0 
       (.I0(fifo_norm_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(s_axis_tready_reg_n_0),
        .I4(b2_valid),
        .O(\count[1]_i_1__0_n_0 ));
  LUT6 #(
    .INIT(64'hAAAAAAAA2AAAAAAA)) 
    \count[1]_i_2 
       (.I0(b0_valid),
        .I1(b0r_valid),
        .I2(b0p_valid),
        .I3(b1a_valid),
        .I4(b1p_valid),
        .I5(b1p_to_b1),
        .O(b0_to_b0r));
  FDRE \count_reg[0] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[0]_i_1__0_n_0 ),
        .Q(count[0]),
        .R(s_axis_tready_reg_1));
  FDRE \count_reg[1] 
       (.C(aclk),
        .CE(1'b1),
        .D(\count[1]_i_1__0_n_0 ),
        .Q(count[1]),
        .R(s_axis_tready_reg_1));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "0" *) 
  (* ram_slice_end = "5" *) 
  RAM32M mem_reg_0_1_0_5
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[1:0]),
        .DIB(s_axis_tdata[3:2]),
        .DIC(s_axis_tdata[5:4]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[1:0]),
        .DOB(fifo_norm_data[3:2]),
        .DOC(fifo_norm_data[5:4]),
        .DOD(NLW_mem_reg_0_1_0_5_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT3 #(
    .INIT(8'h80)) 
    mem_reg_0_1_0_5_i_1__0
       (.I0(s_axis_tready_reg_n_0),
        .I1(b2_valid),
        .I2(aresetn),
        .O(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "12" *) 
  (* ram_slice_end = "17" *) 
  RAM32M mem_reg_0_1_12_17
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[13:12]),
        .DIB(s_axis_tdata[15:14]),
        .DIC(s_axis_tdata[17:16]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[13:12]),
        .DOB(fifo_norm_data[15:14]),
        .DOC(fifo_norm_data[17:16]),
        .DOD(NLW_mem_reg_0_1_12_17_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "18" *) 
  (* ram_slice_end = "23" *) 
  RAM32M mem_reg_0_1_18_23
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[19:18]),
        .DIB(s_axis_tdata[21:20]),
        .DIC(s_axis_tdata[23:22]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[19:18]),
        .DOB(fifo_norm_data[21:20]),
        .DOC(fifo_norm_data[23:22]),
        .DOD(NLW_mem_reg_0_1_18_23_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "24" *) 
  (* ram_slice_end = "29" *) 
  RAM32M mem_reg_0_1_24_29
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[25:24]),
        .DIB(s_axis_tdata[27:26]),
        .DIC(s_axis_tdata[29:28]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[25:24]),
        .DOB(fifo_norm_data[27:26]),
        .DOC(fifo_norm_data[29:28]),
        .DOD(NLW_mem_reg_0_1_24_29_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "30" *) 
  (* ram_slice_end = "35" *) 
  RAM32M mem_reg_0_1_30_35
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[31:30]),
        .DIB(s_axis_tdata[33:32]),
        .DIC(s_axis_tdata[35:34]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[31:30]),
        .DOB(fifo_norm_data[33:32]),
        .DOC(fifo_norm_data[35:34]),
        .DOD(NLW_mem_reg_0_1_30_35_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "36" *) 
  (* ram_slice_end = "41" *) 
  RAM32M mem_reg_0_1_36_41
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[37:36]),
        .DIB(s_axis_tdata[39:38]),
        .DIC(s_axis_tdata[41:40]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[37:36]),
        .DOB(fifo_norm_data[39:38]),
        .DOC(fifo_norm_data[41:40]),
        .DOD(NLW_mem_reg_0_1_36_41_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "42" *) 
  (* ram_slice_end = "47" *) 
  RAM32M mem_reg_0_1_42_47
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[43:42]),
        .DIB(s_axis_tdata[45:44]),
        .DIC(s_axis_tdata[47:46]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[43:42]),
        .DOB(fifo_norm_data[45:44]),
        .DOC(fifo_norm_data[47:46]),
        .DOD(NLW_mem_reg_0_1_42_47_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "48" *) 
  (* ram_slice_end = "53" *) 
  RAM32M mem_reg_0_1_48_53
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[49:48]),
        .DIB(s_axis_tdata[51:50]),
        .DIC(s_axis_tdata[53:52]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[49:48]),
        .DOB(fifo_norm_data[51:50]),
        .DOC(fifo_norm_data[53:52]),
        .DOD(NLW_mem_reg_0_1_48_53_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "54" *) 
  (* ram_slice_end = "59" *) 
  RAM32M mem_reg_0_1_54_59
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[55:54]),
        .DIB(s_axis_tdata[57:56]),
        .DIC(s_axis_tdata[59:58]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[55:54]),
        .DOB(fifo_norm_data[57:56]),
        .DOC(fifo_norm_data[59:58]),
        .DOD(NLW_mem_reg_0_1_54_59_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "60" *) 
  (* ram_slice_end = "65" *) 
  RAM32M mem_reg_0_1_60_65
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[61:60]),
        .DIB(s_axis_tdata[63:62]),
        .DIC(s_axis_tdata[65:64]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[61:60]),
        .DOB(fifo_norm_data[63:62]),
        .DOC(fifo_norm_data[65:64]),
        .DOD(NLW_mem_reg_0_1_60_65_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "66" *) 
  (* ram_slice_end = "71" *) 
  RAM32M mem_reg_0_1_66_71
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[67:66]),
        .DIB(s_axis_tdata[69:68]),
        .DIC(s_axis_tdata[71:70]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[67:66]),
        .DOB(fifo_norm_data[69:68]),
        .DOC(fifo_norm_data[71:70]),
        .DOD(NLW_mem_reg_0_1_66_71_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "6" *) 
  (* ram_slice_end = "11" *) 
  RAM32M mem_reg_0_1_6_11
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[7:6]),
        .DIB(s_axis_tdata[9:8]),
        .DIC(s_axis_tdata[11:10]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[7:6]),
        .DOB(fifo_norm_data[9:8]),
        .DOC(fifo_norm_data[11:10]),
        .DOD(NLW_mem_reg_0_1_6_11_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "72" *) 
  (* ram_slice_end = "77" *) 
  RAM32M mem_reg_0_1_72_77
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[73:72]),
        .DIB(s_axis_tdata[75:74]),
        .DIC(s_axis_tdata[77:76]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[73:72]),
        .DOB(fifo_norm_data[75:74]),
        .DOC(fifo_norm_data[77:76]),
        .DOD(NLW_mem_reg_0_1_72_77_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "78" *) 
  (* ram_slice_end = "83" *) 
  RAM32M mem_reg_0_1_78_83
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[79:78]),
        .DIB(s_axis_tdata[81:80]),
        .DIC(s_axis_tdata[83:82]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[79:78]),
        .DOB(fifo_norm_data[81:80]),
        .DOC(fifo_norm_data[83:82]),
        .DOD(NLW_mem_reg_0_1_78_83_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "84" *) 
  (* ram_slice_end = "89" *) 
  RAM32M mem_reg_0_1_84_89
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[85:84]),
        .DIB(s_axis_tdata[87:86]),
        .DIC(s_axis_tdata[89:88]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[85:84]),
        .DOB(fifo_norm_data[87:86]),
        .DOC(fifo_norm_data[89:88]),
        .DOD(NLW_mem_reg_0_1_84_89_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  (* METHODOLOGY_DRC_VIOS = "" *) 
  (* RTL_RAM_BITS = "256" *) 
  (* RTL_RAM_NAME = "axis_fifo_2deep/mem_reg" *) 
  (* RTL_RAM_STYLE = "auto" *) 
  (* RTL_RAM_TYPE = "RAM_SDP" *) 
  (* ram_addr_begin = "0" *) 
  (* ram_addr_end = "1" *) 
  (* ram_offset = "0" *) 
  (* ram_slice_begin = "90" *) 
  (* ram_slice_end = "95" *) 
  RAM32M mem_reg_0_1_90_95
       (.ADDRA({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRB({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRC({1'b0,1'b0,1'b0,1'b0,rd_ptr}),
        .ADDRD({1'b0,1'b0,1'b0,1'b0,wr_ptr}),
        .DIA(s_axis_tdata[91:90]),
        .DIB(s_axis_tdata[93:92]),
        .DIC(s_axis_tdata[95:94]),
        .DID({1'b0,1'b0}),
        .DOA(fifo_norm_data[91:90]),
        .DOB(fifo_norm_data[93:92]),
        .DOC(fifo_norm_data[95:94]),
        .DOD(NLW_mem_reg_0_1_90_95_DOD_UNCONNECTED[1:0]),
        .WCLK(aclk),
        .WE(p_0_in0_out));
  LUT4 #(
    .INIT(16'h0080)) 
    meta1_last_reg_0_127_0_0_i_1
       (.I0(aresetn),
        .I1(b2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(Q),
        .O(aresetn_4));
  LUT4 #(
    .INIT(16'h8000)) 
    meta1_last_reg_128_255_0_0_i_1
       (.I0(aresetn),
        .I1(b2_valid),
        .I2(s_axis_tready_reg_n_0),
        .I3(Q),
        .O(aresetn_0));
  (* SOFT_HLUTNM = "soft_lutpair433" *) 
  LUT2 #(
    .INIT(4'h8)) 
    \meta1_wr_ptr[7]_i_1 
       (.I0(b2_valid),
        .I1(s_axis_tready_reg_n_0),
        .O(b2_valid_reg));
  LUT4 #(
    .INIT(16'h57A8)) 
    rd_ptr_i_1__0
       (.I0(fifo_norm_ready),
        .I1(count[1]),
        .I2(count[0]),
        .I3(rd_ptr),
        .O(rd_ptr_i_1__0_n_0));
  FDRE rd_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(rd_ptr_i_1__0_n_0),
        .Q(rd_ptr),
        .R(s_axis_tready_reg_1));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[11]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[11]),
        .O(\u_oct32/p_0_out [11]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[11]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[10]),
        .O(\u_oct32/p_0_out [10]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[11]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[9]),
        .O(\u_oct32/p_0_out [9]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[11]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[8]),
        .O(\u_oct32/p_0_out [8]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[15]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[15]),
        .O(\u_oct32/p_0_out [15]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[15]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[14]),
        .O(\u_oct32/p_0_out [14]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[15]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[13]),
        .O(\u_oct32/p_0_out [13]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[15]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[12]),
        .O(\u_oct32/p_0_out [12]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[19]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[19]),
        .O(\u_oct32/p_0_out [19]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[19]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[18]),
        .O(\u_oct32/p_0_out [18]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[19]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[17]),
        .O(\u_oct32/p_0_out [17]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[19]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[16]),
        .O(\u_oct32/p_0_out [16]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[23]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[23]),
        .O(\u_oct32/p_0_out [23]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[23]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[22]),
        .O(\u_oct32/p_0_out [22]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[23]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[21]),
        .O(\u_oct32/p_0_out [21]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[23]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[20]),
        .O(\u_oct32/p_0_out [20]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[27]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[27]),
        .O(\u_oct32/p_0_out [27]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[27]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[26]),
        .O(\u_oct32/p_0_out [26]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[27]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[25]),
        .O(\u_oct32/p_0_out [25]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[27]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[24]),
        .O(\u_oct32/p_0_out [24]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[31]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[30]),
        .O(\u_oct32/p_0_out [30]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[31]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[29]),
        .O(\u_oct32/p_0_out [29]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[31]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[28]),
        .O(\u_oct32/p_0_out [28]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[3]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[3]),
        .O(\u_oct32/p_0_out [3]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[3]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[2]),
        .O(\u_oct32/p_0_out [2]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[3]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[1]),
        .O(\u_oct32/p_0_out [1]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[7]_i_2 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[7]),
        .O(\u_oct32/p_0_out [7]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[7]_i_3 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[6]),
        .O(\u_oct32/p_0_out [6]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[7]_i_4 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[5]),
        .O(\u_oct32/p_0_out [5]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_x[7]_i_5 
       (.I0(fifo_norm_data[31]),
        .I1(fifo_norm_data[4]),
        .O(\u_oct32/p_0_out [4]));
  CARRY4 \s0_mag_x_reg[11]_i_1 
       (.CI(\s0_mag_x_reg[7]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[11]_i_1_n_0 ,\s0_mag_x_reg[11]_i_1_n_1 ,\s0_mag_x_reg[11]_i_1_n_2 ,\s0_mag_x_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [11:8]),
        .S(\u_oct32/p_0_out [11:8]));
  CARRY4 \s0_mag_x_reg[15]_i_1 
       (.CI(\s0_mag_x_reg[11]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[15]_i_1_n_0 ,\s0_mag_x_reg[15]_i_1_n_1 ,\s0_mag_x_reg[15]_i_1_n_2 ,\s0_mag_x_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [15:12]),
        .S(\u_oct32/p_0_out [15:12]));
  CARRY4 \s0_mag_x_reg[19]_i_1 
       (.CI(\s0_mag_x_reg[15]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[19]_i_1_n_0 ,\s0_mag_x_reg[19]_i_1_n_1 ,\s0_mag_x_reg[19]_i_1_n_2 ,\s0_mag_x_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [19:16]),
        .S(\u_oct32/p_0_out [19:16]));
  CARRY4 \s0_mag_x_reg[23]_i_1 
       (.CI(\s0_mag_x_reg[19]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[23]_i_1_n_0 ,\s0_mag_x_reg[23]_i_1_n_1 ,\s0_mag_x_reg[23]_i_1_n_2 ,\s0_mag_x_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [23:20]),
        .S(\u_oct32/p_0_out [23:20]));
  CARRY4 \s0_mag_x_reg[27]_i_1 
       (.CI(\s0_mag_x_reg[23]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[27]_i_1_n_0 ,\s0_mag_x_reg[27]_i_1_n_1 ,\s0_mag_x_reg[27]_i_1_n_2 ,\s0_mag_x_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [27:24]),
        .S(\u_oct32/p_0_out [27:24]));
  CARRY4 \s0_mag_x_reg[31]_i_1 
       (.CI(\s0_mag_x_reg[27]_i_1_n_0 ),
        .CO({\s0_mag_x[31]_i_4_0 [31],\NLW_s0_mag_x_reg[31]_i_1_CO_UNCONNECTED [2],\s0_mag_x_reg[31]_i_1_n_2 ,\s0_mag_x_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\NLW_s0_mag_x_reg[31]_i_1_O_UNCONNECTED [3],\s0_mag_x[31]_i_4_0 [30:28]}),
        .S({1'b1,\u_oct32/p_0_out [30:28]}));
  CARRY4 \s0_mag_x_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\s0_mag_x_reg[3]_i_1_n_0 ,\s0_mag_x_reg[3]_i_1_n_1 ,\s0_mag_x_reg[3]_i_1_n_2 ,\s0_mag_x_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,fifo_norm_data[31]}),
        .O(\s0_mag_x[31]_i_4_0 [3:0]),
        .S({\u_oct32/p_0_out [3:1],fifo_norm_data[0]}));
  CARRY4 \s0_mag_x_reg[7]_i_1 
       (.CI(\s0_mag_x_reg[3]_i_1_n_0 ),
        .CO({\s0_mag_x_reg[7]_i_1_n_0 ,\s0_mag_x_reg[7]_i_1_n_1 ,\s0_mag_x_reg[7]_i_1_n_2 ,\s0_mag_x_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_x[31]_i_4_0 [7:4]),
        .S(\u_oct32/p_0_out [7:4]));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[11]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[43]),
        .O(\s0_mag_y[11]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[11]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[42]),
        .O(\s0_mag_y[11]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[11]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[41]),
        .O(\s0_mag_y[11]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[11]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[40]),
        .O(\s0_mag_y[11]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[15]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[47]),
        .O(\s0_mag_y[15]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[15]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[46]),
        .O(\s0_mag_y[15]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[15]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[45]),
        .O(\s0_mag_y[15]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[15]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[44]),
        .O(\s0_mag_y[15]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[19]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[51]),
        .O(\s0_mag_y[19]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[19]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[50]),
        .O(\s0_mag_y[19]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[19]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[49]),
        .O(\s0_mag_y[19]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[19]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[48]),
        .O(\s0_mag_y[19]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[23]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[55]),
        .O(\s0_mag_y[23]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[23]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[54]),
        .O(\s0_mag_y[23]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[23]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[53]),
        .O(\s0_mag_y[23]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[23]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[52]),
        .O(\s0_mag_y[23]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[27]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[59]),
        .O(\s0_mag_y[27]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[27]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[58]),
        .O(\s0_mag_y[27]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[27]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[57]),
        .O(\s0_mag_y[27]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[27]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[56]),
        .O(\s0_mag_y[27]_i_5_n_0 ));
  (* SOFT_HLUTNM = "soft_lutpair426" *) 
  LUT3 #(
    .INIT(8'hE0)) 
    \s0_mag_y[31]_i_1 
       (.I0(count[1]),
        .I1(count[0]),
        .I2(fifo_norm_ready),
        .O(E));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[31]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[62]),
        .O(\s0_mag_y[31]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[31]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[61]),
        .O(\s0_mag_y[31]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[31]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[60]),
        .O(\s0_mag_y[31]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[3]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[35]),
        .O(\s0_mag_y[3]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[3]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[34]),
        .O(\s0_mag_y[3]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[3]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[33]),
        .O(\s0_mag_y[3]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[7]_i_2 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[39]),
        .O(\s0_mag_y[7]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[7]_i_3 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[38]),
        .O(\s0_mag_y[7]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[7]_i_4 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[37]),
        .O(\s0_mag_y[7]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_y[7]_i_5 
       (.I0(fifo_norm_data[63]),
        .I1(fifo_norm_data[36]),
        .O(\s0_mag_y[7]_i_5_n_0 ));
  CARRY4 \s0_mag_y_reg[11]_i_1 
       (.CI(\s0_mag_y_reg[7]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[11]_i_1_n_0 ,\s0_mag_y_reg[11]_i_1_n_1 ,\s0_mag_y_reg[11]_i_1_n_2 ,\s0_mag_y_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[11:8]),
        .S({\s0_mag_y[11]_i_2_n_0 ,\s0_mag_y[11]_i_3_n_0 ,\s0_mag_y[11]_i_4_n_0 ,\s0_mag_y[11]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[15]_i_1 
       (.CI(\s0_mag_y_reg[11]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[15]_i_1_n_0 ,\s0_mag_y_reg[15]_i_1_n_1 ,\s0_mag_y_reg[15]_i_1_n_2 ,\s0_mag_y_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[15:12]),
        .S({\s0_mag_y[15]_i_2_n_0 ,\s0_mag_y[15]_i_3_n_0 ,\s0_mag_y[15]_i_4_n_0 ,\s0_mag_y[15]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[19]_i_1 
       (.CI(\s0_mag_y_reg[15]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[19]_i_1_n_0 ,\s0_mag_y_reg[19]_i_1_n_1 ,\s0_mag_y_reg[19]_i_1_n_2 ,\s0_mag_y_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[19:16]),
        .S({\s0_mag_y[19]_i_2_n_0 ,\s0_mag_y[19]_i_3_n_0 ,\s0_mag_y[19]_i_4_n_0 ,\s0_mag_y[19]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[23]_i_1 
       (.CI(\s0_mag_y_reg[19]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[23]_i_1_n_0 ,\s0_mag_y_reg[23]_i_1_n_1 ,\s0_mag_y_reg[23]_i_1_n_2 ,\s0_mag_y_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[23:20]),
        .S({\s0_mag_y[23]_i_2_n_0 ,\s0_mag_y[23]_i_3_n_0 ,\s0_mag_y[23]_i_4_n_0 ,\s0_mag_y[23]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[27]_i_1 
       (.CI(\s0_mag_y_reg[23]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[27]_i_1_n_0 ,\s0_mag_y_reg[27]_i_1_n_1 ,\s0_mag_y_reg[27]_i_1_n_2 ,\s0_mag_y_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[27:24]),
        .S({\s0_mag_y[27]_i_2_n_0 ,\s0_mag_y[27]_i_3_n_0 ,\s0_mag_y[27]_i_4_n_0 ,\s0_mag_y[27]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[31]_i_2 
       (.CI(\s0_mag_y_reg[27]_i_1_n_0 ),
        .CO({D[31],\NLW_s0_mag_y_reg[31]_i_2_CO_UNCONNECTED [2],\s0_mag_y_reg[31]_i_2_n_2 ,\s0_mag_y_reg[31]_i_2_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\NLW_s0_mag_y_reg[31]_i_2_O_UNCONNECTED [3],D[30:28]}),
        .S({1'b1,\s0_mag_y[31]_i_3_n_0 ,\s0_mag_y[31]_i_4_n_0 ,\s0_mag_y[31]_i_5_n_0 }));
  CARRY4 \s0_mag_y_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\s0_mag_y_reg[3]_i_1_n_0 ,\s0_mag_y_reg[3]_i_1_n_1 ,\s0_mag_y_reg[3]_i_1_n_2 ,\s0_mag_y_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,fifo_norm_data[63]}),
        .O(D[3:0]),
        .S({\s0_mag_y[3]_i_2_n_0 ,\s0_mag_y[3]_i_3_n_0 ,\s0_mag_y[3]_i_4_n_0 ,fifo_norm_data[32]}));
  CARRY4 \s0_mag_y_reg[7]_i_1 
       (.CI(\s0_mag_y_reg[3]_i_1_n_0 ),
        .CO({\s0_mag_y_reg[7]_i_1_n_0 ,\s0_mag_y_reg[7]_i_1_n_1 ,\s0_mag_y_reg[7]_i_1_n_2 ,\s0_mag_y_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(D[7:4]),
        .S({\s0_mag_y[7]_i_2_n_0 ,\s0_mag_y[7]_i_3_n_0 ,\s0_mag_y[7]_i_4_n_0 ,\s0_mag_y[7]_i_5_n_0 }));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[11]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[75]),
        .O(\s0_mag_z[11]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[11]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[74]),
        .O(\s0_mag_z[11]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[11]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[73]),
        .O(\s0_mag_z[11]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[11]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[72]),
        .O(\s0_mag_z[11]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[15]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[79]),
        .O(\s0_mag_z[15]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[15]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[78]),
        .O(\s0_mag_z[15]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[15]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[77]),
        .O(\s0_mag_z[15]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[15]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[76]),
        .O(\s0_mag_z[15]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[19]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[83]),
        .O(\s0_mag_z[19]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[19]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[82]),
        .O(\s0_mag_z[19]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[19]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[81]),
        .O(\s0_mag_z[19]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[19]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[80]),
        .O(\s0_mag_z[19]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[23]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[87]),
        .O(\s0_mag_z[23]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[23]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[86]),
        .O(\s0_mag_z[23]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[23]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[85]),
        .O(\s0_mag_z[23]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[23]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[84]),
        .O(\s0_mag_z[23]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[27]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[91]),
        .O(\s0_mag_z[27]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[27]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[90]),
        .O(\s0_mag_z[27]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[27]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[89]),
        .O(\s0_mag_z[27]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[27]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[88]),
        .O(\s0_mag_z[27]_i_5_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[31]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[94]),
        .O(\s0_mag_z[31]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[31]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[93]),
        .O(\s0_mag_z[31]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[31]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[92]),
        .O(\s0_mag_z[31]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[3]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[67]),
        .O(\s0_mag_z[3]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[3]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[66]),
        .O(\s0_mag_z[3]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[3]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[65]),
        .O(\s0_mag_z[3]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[7]_i_2 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[71]),
        .O(\s0_mag_z[7]_i_2_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[7]_i_3 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[70]),
        .O(\s0_mag_z[7]_i_3_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[7]_i_4 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[69]),
        .O(\s0_mag_z[7]_i_4_n_0 ));
  LUT2 #(
    .INIT(4'h6)) 
    \s0_mag_z[7]_i_5 
       (.I0(fifo_norm_data[95]),
        .I1(fifo_norm_data[68]),
        .O(\s0_mag_z[7]_i_5_n_0 ));
  CARRY4 \s0_mag_z_reg[11]_i_1 
       (.CI(\s0_mag_z_reg[7]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[11]_i_1_n_0 ,\s0_mag_z_reg[11]_i_1_n_1 ,\s0_mag_z_reg[11]_i_1_n_2 ,\s0_mag_z_reg[11]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [11:8]),
        .S({\s0_mag_z[11]_i_2_n_0 ,\s0_mag_z[11]_i_3_n_0 ,\s0_mag_z[11]_i_4_n_0 ,\s0_mag_z[11]_i_5_n_0 }));
  CARRY4 \s0_mag_z_reg[15]_i_1 
       (.CI(\s0_mag_z_reg[11]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[15]_i_1_n_0 ,\s0_mag_z_reg[15]_i_1_n_1 ,\s0_mag_z_reg[15]_i_1_n_2 ,\s0_mag_z_reg[15]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [15:12]),
        .S({\s0_mag_z[15]_i_2_n_0 ,\s0_mag_z[15]_i_3_n_0 ,\s0_mag_z[15]_i_4_n_0 ,\s0_mag_z[15]_i_5_n_0 }));
  CARRY4 \s0_mag_z_reg[19]_i_1 
       (.CI(\s0_mag_z_reg[15]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[19]_i_1_n_0 ,\s0_mag_z_reg[19]_i_1_n_1 ,\s0_mag_z_reg[19]_i_1_n_2 ,\s0_mag_z_reg[19]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [19:16]),
        .S({\s0_mag_z[19]_i_2_n_0 ,\s0_mag_z[19]_i_3_n_0 ,\s0_mag_z[19]_i_4_n_0 ,\s0_mag_z[19]_i_5_n_0 }));
  CARRY4 \s0_mag_z_reg[23]_i_1 
       (.CI(\s0_mag_z_reg[19]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[23]_i_1_n_0 ,\s0_mag_z_reg[23]_i_1_n_1 ,\s0_mag_z_reg[23]_i_1_n_2 ,\s0_mag_z_reg[23]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [23:20]),
        .S({\s0_mag_z[23]_i_2_n_0 ,\s0_mag_z[23]_i_3_n_0 ,\s0_mag_z[23]_i_4_n_0 ,\s0_mag_z[23]_i_5_n_0 }));
  CARRY4 \s0_mag_z_reg[27]_i_1 
       (.CI(\s0_mag_z_reg[23]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[27]_i_1_n_0 ,\s0_mag_z_reg[27]_i_1_n_1 ,\s0_mag_z_reg[27]_i_1_n_2 ,\s0_mag_z_reg[27]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [27:24]),
        .S({\s0_mag_z[27]_i_2_n_0 ,\s0_mag_z[27]_i_3_n_0 ,\s0_mag_z[27]_i_4_n_0 ,\s0_mag_z[27]_i_5_n_0 }));
  CARRY4 \s0_mag_z_reg[31]_i_1 
       (.CI(\s0_mag_z_reg[27]_i_1_n_0 ),
        .CO({\s0_mag_z[31]_i_4_0 [31],\NLW_s0_mag_z_reg[31]_i_1_CO_UNCONNECTED [2],\s0_mag_z_reg[31]_i_1_n_2 ,\s0_mag_z_reg[31]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O({\NLW_s0_mag_z_reg[31]_i_1_O_UNCONNECTED [3],\s0_mag_z[31]_i_4_0 [30:28]}),
        .S({1'b1,\s0_mag_z[31]_i_2_n_0 ,\s0_mag_z[31]_i_3_n_0 ,\s0_mag_z[31]_i_4_n_0 }));
  CARRY4 \s0_mag_z_reg[3]_i_1 
       (.CI(1'b0),
        .CO({\s0_mag_z_reg[3]_i_1_n_0 ,\s0_mag_z_reg[3]_i_1_n_1 ,\s0_mag_z_reg[3]_i_1_n_2 ,\s0_mag_z_reg[3]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,fifo_norm_data[95]}),
        .O(\s0_mag_z[31]_i_4_0 [3:0]),
        .S({\s0_mag_z[3]_i_2_n_0 ,\s0_mag_z[3]_i_3_n_0 ,\s0_mag_z[3]_i_4_n_0 ,fifo_norm_data[64]}));
  CARRY4 \s0_mag_z_reg[7]_i_1 
       (.CI(\s0_mag_z_reg[3]_i_1_n_0 ),
        .CO({\s0_mag_z_reg[7]_i_1_n_0 ,\s0_mag_z_reg[7]_i_1_n_1 ,\s0_mag_z_reg[7]_i_1_n_2 ,\s0_mag_z_reg[7]_i_1_n_3 }),
        .CYINIT(1'b0),
        .DI({1'b0,1'b0,1'b0,1'b0}),
        .O(\s0_mag_z[31]_i_4_0 [7:4]),
        .S({\s0_mag_z[7]_i_2_n_0 ,\s0_mag_z[7]_i_3_n_0 ,\s0_mag_z[7]_i_4_n_0 ,\s0_mag_z[7]_i_5_n_0 }));
  (* SOFT_HLUTNM = "soft_lutpair426" *) 
  LUT5 #(
    .INIT(32'hF1FFE000)) 
    s0_nz_i_1
       (.I0(count[1]),
        .I1(count[0]),
        .I2(fifo_norm_data[95]),
        .I3(fifo_norm_ready),
        .I4(s0_nz),
        .O(\count_reg[1]_0 ));
  LUT5 #(
    .INIT(32'hF1FFE000)) 
    s0_sx_i_1
       (.I0(count[1]),
        .I1(count[0]),
        .I2(fifo_norm_data[31]),
        .I3(fifo_norm_ready),
        .I4(s0_sx_reg),
        .O(\count_reg[1]_2 ));
  (* SOFT_HLUTNM = "soft_lutpair427" *) 
  LUT5 #(
    .INIT(32'hF1FFE000)) 
    s0_sy_i_1
       (.I0(count[1]),
        .I1(count[0]),
        .I2(fifo_norm_data[63]),
        .I3(fifo_norm_ready),
        .I4(s0_sy),
        .O(\count_reg[1]_1 ));
  (* SOFT_HLUTNM = "soft_lutpair427" *) 
  LUT2 #(
    .INIT(4'hE)) 
    s0_valid_i_2
       (.I0(count[1]),
        .I1(count[0]),
        .O(fifo_norm_valid));
  LUT5 #(
    .INIT(32'h39737373)) 
    s_axis_tready_i_1__0
       (.I0(count[0]),
        .I1(count[1]),
        .I2(fifo_norm_ready),
        .I3(b2_valid),
        .I4(s_axis_tready_reg_n_0),
        .O(s_axis_tready_i_1__0_n_0));
  FDSE s_axis_tready_reg
       (.C(aclk),
        .CE(1'b1),
        .D(s_axis_tready_i_1__0_n_0),
        .Q(s_axis_tready_reg_n_0),
        .S(s_axis_tready_reg_1));
  LUT3 #(
    .INIT(8'h78)) 
    wr_ptr_i_1__1
       (.I0(b2_valid),
        .I1(s_axis_tready_reg_n_0),
        .I2(wr_ptr),
        .O(wr_ptr_i_1__1_n_0));
  FDRE wr_ptr_reg
       (.C(aclk),
        .CE(1'b1),
        .D(wr_ptr_i_1__1_n_0),
        .Q(wr_ptr),
        .R(s_axis_tready_reg_1));
endmodule

(* ORIG_REF_NAME = "axis_fixed_div" *) 
module design_1_ggx_0_0_axis_fixed_div
   (SR,
    valid_reg_r_1_0,
    valid_reg_r_2_0,
    valid_reg_r_3_0,
    valid_reg_r_4_0,
    valid_reg_r_5_0,
    valid_reg_r_6_0,
    valid_reg_r_7_0,
    valid_reg_r_8_0,
    valid_reg_r_9_0,
    valid_reg_r_10_0,
    valid_reg_r_11_0,
    valid_reg_r_12_0,
    valid_reg_r_13_0,
    valid_reg_r_14_0,
    valid_reg_r_15_0,
    valid_reg_r_16_0,
    valid_reg_r_17_0,
    valid_reg_r_18_0,
    valid_reg_r_19_0,
    valid_reg_r_20_0,
    valid_reg_r_21_0,
    valid_reg_r_22_0,
    valid_reg_r_23_0,
    valid_reg_r_24_0,
    valid_reg_r_25_0,
    valid_reg_r_26_0,
    valid_reg_r_27_0,
    valid_reg_r_28_0,
    valid_reg_r_29_0,
    valid_reg_r_30_0,
    valid_reg_r_31_0,
    valid_reg_r_32_0,
    valid_reg_r_33_0,
    valid_reg_r_34_0,
    valid_reg_r_35_0,
    valid_reg_r_36_0,
    valid_reg_r_74_0,
    div_x_out_valid,
    out_pipe_en,
    m00_axis_tlast_reg,
    \g_rigid.m00_axis_tvalid_reg_0 ,
    \g_rigid.m00_axis_tuser_reg[0]_0 ,
    \g_rigid.m00_axis_tuser_reg[1]_0 ,
    s1_l1_zero_reg,
    \g_rigid.credits_reg[0]_0 ,
    aresetn_0,
    s0b_mag_x,
    s2_d,
    s1_l1,
    s1_l1_zero_reg_0,
    D,
    \g_rigid.m00_axis_tdata_reg[18]_0 ,
    aclk,
    s2_nz,
    s2_sy,
    \g_rigid.user_pipe_reg[63][0]_srl32___inst_u_axis_ggx_control_u_reproject_normalize_u_oct32_u_div_x_valid_reg_r_62_0 ,
    norm_out_valid,
    m00_axis_tlast_reg_0,
    m00_axis_tlast_reg_1,
    skid_full,
    m_axis_tready,
    \divisor_reg[0][19]_0 ,
    \divisor_reg[0][18]_0 ,
    \divisor_reg[0][17]_0 ,
    \divisor_reg[0][16]_0 ,
    \divisor_reg[0][15]_0 ,
    \divisor_reg[0][14]_0 ,
    \divisor_reg[0][13]_0 ,
    \divisor_reg[0][12]_0 ,
    \divisor_reg[0][11]_0 ,
    \divisor_reg[0][10]_0 ,
    \divisor_reg[0][9]_0 ,
    \divisor_reg[0][8]_0 ,
    \divisor_reg[0][7]_0 ,
    \divisor_reg[0][6]_0 ,
    \divisor_reg[0][5]_0 ,
    \divisor_reg[0][4]_0 ,
    \divisor_reg[0][3]_0 ,
    \divisor_reg[0][2]_0 ,
    \divisor_reg[0][1]_0 ,
    \s2_d_reg[0] ,
    aresetn,
    div_y_out_valid,
    f_valid,
    DI,
    f_sy_reg,
    ggx_m_axis_tvalid,
    d_shifted,
    \s2_d_reg[0]_0 ,
    s1_valid,
    s1_shamt,
    \s1_shamt_reg[0] ,
    \s1_shamt_reg[0]_0 ,
    Q,
    s0_valid,
    s0b_valid,
    \f_abs_w_reg[18] ,
    abs_u_c0,
    \dividend_reg[0][37]_0 ,
    s2_valid);
  output [0:0]SR;
  output valid_reg_r_1_0;
  output valid_reg_r_2_0;
  output valid_reg_r_3_0;
  output valid_reg_r_4_0;
  output valid_reg_r_5_0;
  output valid_reg_r_6_0;
  output valid_reg_r_7_0;
  output valid_reg_r_8_0;
  output valid_reg_r_9_0;
  output valid_reg_r_10_0;
  output valid_reg_r_11_0;
  output valid_reg_r_12_0;
  output valid_reg_r_13_0;
  output valid_reg_r_14_0;
  output valid_reg_r_15_0;
  output valid_reg_r_16_0;
  output valid_reg_r_17_0;
  output valid_reg_r_18_0;
  output valid_reg_r_19_0;
  output valid_reg_r_20_0;
  output valid_reg_r_21_0;
  output valid_reg_r_22_0;
  output valid_reg_r_23_0;
  output valid_reg_r_24_0;
  output valid_reg_r_25_0;
  output valid_reg_r_26_0;
  output valid_reg_r_27_0;
  output valid_reg_r_28_0;
  output valid_reg_r_29_0;
  output valid_reg_r_30_0;
  output valid_reg_r_31_0;
  output valid_reg_r_32_0;
  output valid_reg_r_33_0;
  output valid_reg_r_34_0;
  output valid_reg_r_35_0;
  output valid_reg_r_36_0;
  output valid_reg_r_74_0;
  output div_x_out_valid;
  output out_pipe_en;
  output m00_axis_tlast_reg;
  output \g_rigid.m00_axis_tvalid_reg_0 ;
  output \g_rigid.m00_axis_tuser_reg[0]_0 ;
  output \g_rigid.m00_axis_tuser_reg[1]_0 ;
  output s1_l1_zero_reg;
  output \g_rigid.credits_reg[0]_0 ;
  output aresetn_0;
  output s0b_mag_x;
  output s2_d;
  output s1_l1;
  output s1_l1_zero_reg_0;
  output [18:0]D;
  output [18:0]\g_rigid.m00_axis_tdata_reg[18]_0 ;
  input aclk;
  input s2_nz;
  input s2_sy;
  input \g_rigid.user_pipe_reg[63][0]_srl32___inst_u_axis_ggx_control_u_reproject_normalize_u_oct32_u_div_x_valid_reg_r_62_0 ;
  input norm_out_valid;
  input m00_axis_tlast_reg_0;
  input m00_axis_tlast_reg_1;
  input skid_full;
  input m_ax