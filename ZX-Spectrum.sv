//============================================================================
//  Sinclair ZX Spectrum for MiSTer
//  Copyright (C) 2017-2019 Sorgelig
//
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

assign USER_OUT = '1;
assign VGA_F1 = 0;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;

assign AUDIO_S   = 1;
assign AUDIO_MIX = status[3:2];

assign LED_USER  = ioctl_download | tape_led | tape_adc_act | (sd_act & ~vsd_sel) | ss_active;
assign LED_DISK  = 0;
assign LED_POWER = 0;
assign BUTTONS   = 0;
assign VGA_SCALER= 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

localparam ARCH_ZX48  = 6'b011_000; // ZX 48
localparam ARCH_ZX128 = 6'b000_001; // ZX 128/+2
localparam ARCH_ZX3   = 6'b100_100; // ZX 128 +3
localparam ARCH_P48   = 6'b011_010; // Pentagon 48
localparam ARCH_P128  = 6'b000_010; // Pentagon 128
localparam ARCH_P1024 = 6'b001_010; // Pentagon 1024
localparam ARCH_SCORP = 6'b101_011; // Scorpion ZS-256

localparam CONF_BDI   = "(BDI)";
localparam CONF_PLUSD = "(+D) ";
localparam CONF_PLUS3 = "(+3) ";

// Status Bit Map:
//              Upper                          Lower
// 0         1         2         3          4         5         6
// 01234567890123456789012345678901 23456789012345678901234567890123
// 0123456789ABCDEFGHIJKLMNOPQRSTUV 0123456789ABCDEFGHIJKLMNOPQRSTUV
//  XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX XXXXXXXXXXXX     X       XX

`include "build_id.v"
localparam CONF_STR = {
	"Spectrum;;",
	"S0,TRDIMGDSKMGT,Load Disk;",
	"F2,TAPCSWTZXPZX,Load Tape;",
	"F4,Z80SNA,Load Snapshot;",
	"S1,VHD,Load DivMMC;",
	"F6,ROMMLD,Load Dandanator;",
	"SC2,SAV,Savestate Disk;",
	"-;",

	"P1,Video;",
	"P1-;",
	"P1O[5:4],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1O[16:15],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%;",
	"P1-;",
	"P1O[38],Narrow Border,No,Yes;",
	"D4P1O[58:57],Pentagon Overscan,Off,Centered,Full;",
	"H2d1P1O[28],Vertical Crop,No,Yes;",
	"h2d1P1O[29:28],Vertical Crop,No,270,216;",
	"P1O[27:26],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",

	"P3,Audio;",
	"P3-;",
	"P3O[21:20],General Sound,512KB,1MB,2MB,Disabled;",
	"P3O[61:59],Covox,Disabled,#FB,#DD (Scorpion),#5F/#3F (Profi),#DF (SpecDrum);",
	"P3O[3:2],Stereo Mix,none,25%,50%,100%;",
	"P3-;",
	"P3O[39],PSG/FM,Enabled,Disabled;",
	"P3O[40],PSG Stereo,ABC,ACB;",
	"P3O[41],PSG Model,YM2149,AY8910;",
	"P3-;",
	"P3O[55],HQ Audio,On,Off;",
	"d5P3O[54],PSG Anti-alias,On,Off;",
	"D5P3O[56],HQ Punch,On,Off;",
	"D5P3O[48],HQ FIR,On,Off;",
	"D5P3O[50],HQ DC Filter,On,Off;",
	"D5P3O[47:44],HQ Room,9dB,Off,15dB,14dB,13dB,12dB,6dB,3dB,2dB,1dB;",
	"D5P3O[53:51],HQ Voicing,Classic,Flat,Headphones,Warm,TV,Small Speaker;",

	"P2,Hardware;",
	"P2-;",
	"P2O[7],Port #FE,Issue 2,Issue 3;",
	"P2O[13],Port #FF,Timex,SAA1099;",
	"P2O[14],ULA+,Enabled,Disabled;",
	"D3P2OP,Snow Bug,Disabled,Enabled;",
	"P2-;",
	"P2O[66:64],Video Timings,ULA-48,ULA-128,Pentagon,Scorpion,ULA +2A/+3;",
	"P2O[12:10],Memory,Spectrum 128K/+2,Pentagon 1024K,Profi 1024K,Spectrum 48K,Spectrum +2A/+3,Scorpion ZS-256;",
	"P2-;",
	"P2O[33:32],MMC Mode,Auto(VHD),SD Card 14MHz,SD Card 28MHz;",
	"P2O[31:30],MMC Version,DivMMC+ESXDOS,DivMMC,ZXMMC;",
	"P2-;",
	"P2O[62],Dandanator,Disabled,Enabled;",

	"P4,Input;",
	"P4-;",
	"P4O[37:36],Keyboard,Normal,Ghosting,Recreated ZX,Recr+Ghosting;",
	"P4O[19:17],Joystick,Kempston,Sinclair I,Sinclair II,Sinclair I+II,Cursor;",
	"P4O[35:34],Mouse,Disabled,Kempston L/R,Kempston R/L;",
	"P4O[49],Mouse Wheel,Normal,Inverted;",
	"P4-;",
	"P4O[72:70],Light Gun,Off,Magnum (MIC),Magnum (AUX),Defender,Gunstick (Kempston),Gunstick (Sinclair I),Gunstick (Sinclair II),Stack Light Rifle;",
	"D6P4O[73],Gun Aim,Joystick,Mouse;",
	"D6P4O[74],Gun Crosshair,On,Off;",

	"-;",
	"O[6],Fast Tape Load,On,Off;",
	"O[1],Tape Sound,On,Off;",
	"O[80:79],Tape Info,Off,While Loading,Always;",
	"O[81],Tape Info Position,Border,Picture;",
	"O[24:22],CPU Speed,Original,7MHz,14MHz,28MHz,56MHz;",
	"-;",
	"R[0],Reset & Apply;",
	"R[63],Reset & Detach Cartridge;",
	"J,Fire 1,Fire 2,Savestates;",
	"V,v",`BUILD_DATE
};


////////////////////   CLOCKS   ///////////////////

wire locked;
wire clk_sys, clk_56;
wire clk_aud = clk_56;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_56),
	.locked(locked)
);


reg  ce_7mp;
reg  ce_7mn;

reg  pause;
reg  snap_ay_busy = 0;
reg  cpu_en = 1;
reg  ce_cpu_tp;
reg  ce_cpu_tn;
reg  ce_tape;
reg  ce_wd1793;
reg  ce_u765;
reg  ce_spi;
reg  ce_half;

wire ce_cpu_p = cpu_en & cpu_p & ~snap_ay_busy;
wire ce_cpu_n = cpu_en & cpu_n & ~snap_ay_busy;

wire cpu_p = ~&turbo ? ce_cpu_tp : ce_cpu_sp;
wire cpu_n = ~&turbo ? ce_cpu_tn : ce_cpu_sn;

// Hold the tape while a faster CPU is halted: frame interrupts keep real time, so it would run ahead of a HALT delay
reg cpu_halted;
always @(posedge clk_sys) if(ce_cpu_p) cpu_halted <= ~nHALT;
wire tape_hold = cpu_halted & ~&turbo;

always @(posedge clk_sys) begin
	reg [5:0] counter = 0;

	counter   <=  counter + 1'd1;

	ce_7mp    <= !counter[3] & !counter[2:0];
	ce_7mn    <=  counter[3] & !counter[2:0];

	// split ce for relaxed fitting
	ce_cpu_tp <= !(counter & turbo);
	ce_tape   <= !(counter & turbo) & cpu_en & ~ss_active & ~tape_hold;
	ce_wd1793 <= !(counter & turbo) & cpu_en & ~ss_active;
	ce_u765   <= !(counter & turbo) & cpu_en & ~ss_active;

	ce_cpu_tn <= !((counter & turbo) ^ turbo ^ turbo[4:1]);

	ce_spi    <= vsd_sel | ((status[33] | !counter[1]) & !counter[0]);

	// every 2nd clock; ce_tape always falls on it (turbo[0] is 1)
	ce_half   <= !counter[0];
end

wire [4:0] turbo_req;
always_comb begin
	casex({tape_active & ~status[6], status[24:22]})
		 'b1XXX: turbo_req = 5'b00001;
		 'b0001: turbo_req = 5'b01111;
		 'b0010: turbo_req = 5'b00111;
		 'b0011: turbo_req = 5'b00011;
		 'b0100: turbo_req = 5'b00001;
		default: turbo_req = 5'b11111;
	endcase
	if(ss_active) turbo_req = 5'b00011;
end

reg [2:0] speed_req;
reg       speed_set;
always @(posedge clk_sys) begin
	reg [9:4] old_Fn;
	old_Fn <= Fn[9:4];

	if(reset) pause <= 0;

	speed_set <= 0;
	if(!mod) begin
		if(~old_Fn[4] & Fn[4]) {speed_set,speed_req} <= 4'b1_000;
		if(~old_Fn[5] & Fn[5]) {speed_set,speed_req} <= 4'b1_001;
		if(~old_Fn[6] & Fn[6]) {speed_set,speed_req} <= 4'b1_010;
		if(~old_Fn[7] & Fn[7]) {speed_set,speed_req} <= 4'b1_011;
		if(~old_Fn[8] & Fn[8]) {speed_set,speed_req} <= 4'b1_100;
		if(~old_Fn[9] & Fn[9]) pause <= ~pause;
	end
end

reg [4:0] turbo = 5'b11111;
always @(posedge clk_sys) begin
	reg [1:0] timeout;

	if(cpu_n) begin
		if(timeout) timeout <= timeout + 1'd1;
		if(turbo != turbo_req) begin
			cpu_en  <= 0;
			timeout <= 1;
			turbo   <= turbo_req;
		end else if(!cpu_en & !timeout & ram_ready) begin
			cpu_en  <= (~pause | ss_freezing | ss_active) & ~ss_stopped;
		end else if(!turbo[4:2] & !ram_ready) begin // SDRAM wait for 28MHz/56MHz turbo
			cpu_en  <= 0;
		end else if(!turbo[4:3] & !ram_ready & tape_active) begin // SDRAM wait for TAPE load on 14MHz
			cpu_en  <= 0;
		end else if(cpu_en & ((pause & ~ss_freezing & ~ss_active) | ss_stop_req)) begin
			cpu_en  <= 0;
		end
	end
end


//////////////////   HPS I/O   ///////////////////
wire [10:0] ps2_key;
wire [10:0] ss_ps2_key;
wire [24:0] ps2_mouse;
wire [15:0] ps2_mouse_ext;

wire [15:0] joy0_hps;
wire [15:0] joy0_analog;
wire [15:0] joy1_hps;
// Main also turns the aiming stick into directions: drop them
wire        gun_stick = |status[72:70] & ~status[73];
wire [15:0] joy0 = ss_joy_block ? 16'd0 : gun_stick ? {joy0_hps[15:4], 4'd0} : joy0_hps;
wire [15:0] joy1 = ss_joy_block ? 16'd0 : joy1_hps;
wire  [1:0] buttons;
wire        forced_scandoubler;
wire [127:0] status;

wire 			sd_rd_plus3;
wire 			sd_wr_plus3;
wire [31:0] sd_lba_plus3;
wire [7:0]  sd_buff_din_plus3;

wire 			sd_rd_wd;
wire 			sd_wr_wd;
wire [31:0] sd_lba_wd;
wire [7:0]  sd_buff_din_wd;

wire        sd_rd_mmc;
wire        sd_wr_mmc;
wire [31:0] sd_lba_mmc;
wire [7:0]  sd_buff_din_mmc;

wire        sd_rd_ss;
wire        sd_wr_ss;
wire [31:0] sd_lba_ss;
wire  [5:0] sd_blk_cnt_ss;
wire  [7:0] sd_buff_din_ss;

wire 			sd_rd_bdi;
wire 			sd_wr_bdi;
wire [31:0] sd_lba_bdi;
wire [7:0]  sd_buff_din_bdi;

wire [31:0] sd_lba_fdd = plus3_fdd_ready ? sd_lba_plus3 : plusd_en ? sd_lba_wd : sd_lba_bdi;
wire        sd_rd_fdd  = plus3_fdd_ready ? sd_rd_plus3  : plusd_en ? sd_rd_wd  : sd_rd_bdi;
wire        sd_wr_fdd  = plus3_fdd_ready ? sd_wr_plus3  : plusd_en ? sd_wr_wd  : sd_wr_bdi;
wire  [7:0] sd_din_fdd = plus3_fdd_ready ? sd_buff_din_plus3 : plusd_en ? sd_buff_din_wd : sd_buff_din_bdi;
wire [31:0] sd_lba[3] = '{sd_lba_fdd, sd_lba_mmc, sd_lba_ss};
wire  [5:0] sd_blk_cnt[3] = '{6'd0, 6'd0, sd_blk_cnt_ss};
wire  [2:0] sd_rd = {sd_rd_ss, sd_rd_mmc, sd_rd_fdd};
wire  [2:0] sd_wr = {sd_wr_ss, sd_wr_mmc, sd_wr_fdd};
wire  [2:0] sd_ack;
wire [13:0] sd_buff_addr;
wire  [7:0] sd_buff_dout;
wire  [7:0] sd_buff_din[3] = '{sd_din_fdd, sd_buff_din_mmc, sd_buff_din_ss};
wire        sd_buff_wr;
wire  [2:0] img_mounted;
wire [63:0] img_size;
wire        img_readonly;

wire        ioctl_wr;
wire [24:0] ioctl_addr;
wire  [7:0] ioctl_dout;
wire        ioctl_download;
wire  [7:0] ioctl_index;
wire        ioctl_wait;

wire        dl_dan = ioctl_download && ioctl_index[4:0] == 6;

// Loading a cartridge turns the Dandanator option on.
reg         opt_dan = 0;
always @(posedge clk_sys) begin
	reg old_dan = 0;
	old_dan <= dl_dan;
	opt_dan <= old_dan & ~dl_dan & ~status[62];
end

wire [21:0] gamma_bus;
wire [64:0] RTC;
wire [32:0] TIMESTAMP;

wire  [5:0] arch_cur = {status[12:10], status[66:64]};
wire  [5:0] arch_sel = arch_set ? arch : snap_hwset ? snap_hw : arch_cur;

hps_io #(.CONF_STR(CONF_STR), .VDNUM(3)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),

	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),
	.ps2_mouse_ext(ps2_mouse_ext),

	.joystick_0(joy0_hps),
	.joystick_1(joy1_hps),
	.joystick_l_analog_0(joy0_analog),
	.buttons(buttons),
	.forced_scandoubler(forced_scandoubler),
	.new_vmode(new_vmode),
	.status(status),
	.status_menumask({~|status[72:70],status[55],status[66:64] != 2,|status[66:64],en1080p,|vcrop,~need_apply}),
	.status_set(speed_set|arch_set|snap_hwset|opt_dan),
	.status_in({status[127:67], arch_sel[2:0], status[63], status[62] | opt_dan, status[61:25],
	             speed_set ? speed_req : (arch_set | snap_hwset) ? 3'b000 : status[24:22], status[21:13],
	             arch_sel[5:3], status[9:0]}),

	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),
	.img_mounted(img_mounted),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wait(ioctl_wait),
	
	.RTC(RTC),
	.TIMESTAMP(TIMESTAMP),

	.gamma_bus(gamma_bus)
);

reg  [2:0] cur_mode = 0;
wire       need_apply = status[12:10] != cur_mode;

always @(posedge clk_sys) begin
	if(reset) cur_mode <= status[12:10];
end


///////////////////   CPU   ///////////////////
wire [15:0] addr;
wire  [7:0] cpu_dout;
wire        nM1;
wire        nMREQ;
wire        nIORQ;
wire        nRD;
wire        nWR;
wire        nRFSH;
wire        nBUSACK;
wire        nINT;
wire        nBUSRQ = ~ioctl_download;
wire        dan_reset, dan_nmi_n;
wire        reset_core = buttons[1] | status[0] | status[63] | cold_reset | warm_reset | shdw_reset | Fn[10] | mmc_reset;
wire        reset  = reset_core | dan_reset;

wire        cold_reset =((mod[2:1] == 1) & Fn[11]) | init_reset | arch_reset | snap_reset | mmc_reset;
wire        warm_reset = (mod[2:1] == 2) & Fn[11];
wire        shdw_reset = (mod[2:1] == 3) & Fn[11] & ~plus3;

wire        io_wr = ~nIORQ & ~nWR & nM1;
wire        io_rd = ~nIORQ & ~nRD & nM1;
wire        m1    = ~nM1 & ~nMREQ;

wire[211:0]	cpu_reg;  // IFF2, IFF1, IM, IY, HL', DE', BC', IX, HL, DE, BC, PC, SP, R, I, F', A', F, A
wire        nHALT;
wire [15:0] reg_DE  = cpu_reg[111:96];
wire  [7:0] reg_A   = cpu_reg[7:0];

T80pa cpu
(
	.RESET_n(~(reset | ss_cpu_reset)),
	.CLK(clk_sys),
	.CEN_p(ce_cpu_p),
	.CEN_n(ce_cpu_n),
	.WAIT_n(mmc_ready & ~bdi_hold),
	.INT_n(nINT),
	.NMI_n(~NMI & dan_nmi_n),
	.BUSRQ_n(nBUSRQ),
	.M1_n(nM1),
	.MREQ_n(nMREQ),
	.IORQ_n(nIORQ),
	.RD_n(nRD),
	.WR_n(nWR),
	.RFSH_n(nRFSH),
	.HALT_n(nHALT),
	.BUSAK_n(nBUSACK),
	.A(addr),
	.DO(cpu_dout),
	.DI(cpu_din),
	.REG(cpu_reg),
	.DIR(ss_dir_set ? ss_dir : snap_REG),
	.DIRSet(snap_REGSet | ss_dir_set)
);

wire [7:0] cpu_din =  
		ss_dout_en ? ss_dout                                  :
		~nMREQ   ? (tape_dout_en ? tape_dout : ram_dout)      :
		~io_rd   ? port_ff                                    :
		// non-Turbo base model: #1FFD reads return #FF, #7FFD is write-only
		(scorp & (addr[14:0] == 15'h1FFD)) ? 8'hFF            :
		(gun_aux & psg_bffd) ? {2'b11, ~gun_trig, gun_light, 4'hF} :
		fdc_sel  ? fdc_dout                                   :
		mf3_port ? (&addr[14:13] ? page_reg : page_reg_plus3) :
		mmc_sel  ? mmc_dout                                   :
		(kemp_sel | mouse_sel | stack_sel) ? kemp_dout        :
		portBF   ? {page_scr_copy, 7'b1111111}                :
		gs_sel   ? gs_dout                                    :
		psg_rd   ? (gun_aux ? {2'b11, ~gun_trig, gun_light, 4'hF} : psg_dout) :
		ulap_sel ? ulap_dout                                  :
		~addr[0] ? {1'b1, fe_ear, 1'b1, kbd_dout}             :
		(scorp & (addr[7:0] == 8'hFF)) ? port_ff               :
		scorp    ? 8'hFF                                      :
					  port_ff;

reg init_reset = 1;
always @(posedge clk_sys) begin
	reg old_rst = 0;
	old_rst <= status[0];
	if(old_rst & ~status[0]) init_reset <= 0;
end

reg NMI;
reg old_F11;
wire mni_pulse = ~old_F11 & Fn[11] & (mod[2:1] == 0); // F11 rising edge, mod 0/1 -> MNI
always @(posedge clk_sys) begin
	old_F11 <= Fn[11];

	if(reset | ~Fn[11] | (m1 & (addr == 'h66))) NMI <= 0;
	else if(mni_pulse) NMI <= 1;
end


//////////////////   DANDANATOR   //////////////////
// The cartridge ROM (512 KB) sits in SDRAM bank 2, from 16 MB.
wire [4:0] dan_page;
wire       dan_rom;

dandanator dan
(
	.clk(clk_sys),
	.reset(reset_core),
	.en(status[62]),
	.dl(dl_dan),
	.home_req(status[0] | ((mod[2:1] == 1) & Fn[11])),
	.detach(status[63]),
	.addr(addr),
	.nMREQ(nMREQ | ss_active),
	.nWR(nWR),
	.page(dan_page),
	.rom(dan_rom),
	.nmi_n(dan_nmi_n),
	.reset_req(dan_reset)
);


//////////////////   MEMORY   //////////////////
reg  [24:0] ram_addr;
reg   [7:0] ram_din;
reg         ram_we;
reg         ram_rd;
wire  [7:0] ram_dout;
wire        ram_ready;

reg [24:0] load_addr;
always @(posedge clk_sys) load_addr <= ioctl_addr + ((ioctl_index[4:0] == 6) ? 25'h1000000 : ioctl_index[4:0] ? 25'h400000 : ioctl_index[7:6] ? 25'h14C000 : 25'h150000);

reg load;
always @(posedge clk_sys) load <= (reset | ~nBUSACK) & ~nBUSRQ;

always_comb begin
	casex({snap_reset, load, tape_req, mmc_ram_en, page_special, addr[15:14]})
		'b1XXX_X_XX: ram_addr = snap_addr;
		'b01XX_X_XX: ram_addr = load_addr;
		'b001X_X_XX: ram_addr = tape_addr;
		'b0001_X_XX: ram_addr = { 4'b1000, mmc_ram_bank,                                     addr[12:0]};
		'b0000_0_00: ram_addr = dan_rom ? { 6'b100000, dan_page, addr[13:0] } : scorp ? (scorp_1ffd[0] ? { 1'b0, 4'd0, addr[13:0] } : { 3'b110, page_rom, addr[13:0] })
		                              : { 3'b101, page_rom, addr[13:0] }; //ROM (scorp: RAM bank 0 / Scorpion ROM window)
		'b0000_0_01: ram_addr = scorp ? { 1'b0, 4'd5, addr[13:0] } : { 4'b0000, 3'd5, addr[13:0] }; // #4000: bank 5 fixed (screen)
		'b0000_0_10: ram_addr = scorp ? { 1'b0, 4'd2, addr[13:0] } : { 4'b0000, 3'd2, addr[13:0] }; // #8000: bank 2 fixed
		'b0000_0_11: ram_addr = { 1'b0, (scorp ? {1'b0, scorp_page} : page_ram), addr[13:0]};          // #C000: paged bank
		'b0000_1_00: ram_addr = { 4'b0000, |page_reg_plus3[2:1],                      2'b00, addr[13:0]}; //Special page modes
		'b0000_1_01: ram_addr = { 4'b0000, |page_reg_plus3[2:1], &page_reg_plus3[2:1], 1'b1, addr[13:0]};
		'b0000_1_10: ram_addr = { 4'b0000, |page_reg_plus3[2:1],                      2'b10, addr[13:0]};
		'b0000_1_11: ram_addr = { 4'b0000, ~page_reg_plus3[2] & page_reg_plus3[1],    2'b11, addr[13:0]};
	endcase

	casex({snap_reset, load, tape_req})
		'b1XX: ram_din = snap_data;
		'b01X: ram_din = ioctl_dout;
		'b001: ram_din = 0;
		'b000: ram_din = cpu_dout;
	endcase

	casex({load, tape_req})
		'b1X: ram_rd = 0;
		'b01: ram_rd = ~nMREQ;
		'b00: ram_rd = ~nMREQ & ~nRD;
	endcase

	casex({snap_reset, load, tape_req})
		'b1XX: ram_we = snap_wr;
		'b01X: ram_we = ioctl_wr;
		'b001: ram_we = 0;
		'b000: ram_we = (mmc_ram_en | page_special | addr[15] | addr[14] | (~dan_rom & ~scorp & (plusd_mem | mf128_mem) & addr[13]) | (~dan_rom & scorp & scorp_1ffd[0] & ~addr[14] & ~addr[15])) & ~nMREQ & ~nWR;
	endcase

	if(ss_active) begin
		ram_addr = {7'd0, addr[15] ? (addr[14] ? ss_bank : 4'd2) : 4'd5, addr[13:0]};
		if(~addr[15] & ~addr[14]) ram_we = 0;
	end
end

sdram ram
(
	.*,
	.init(~locked),
	.clk(clk_sys),
	.dout(ram_dout),
	.din (ram_din),
	.addr(ram_addr),
	.we(ram_we),
	.rd(ram_rd),
	.ready(ram_ready)
);

wire vram_we = (ram_addr[24:16] == 1) & ram_addr[14];
dpram #(.ADDRWIDTH(15)) vram
(
	.clock(clk_sys),

	.address_a({ram_addr[15], ram_addr[13:0]}),
	.data_a(ram_din),
	.wren_a(ram_we & vram_we),

	.address_b(vram_addr),
	.q_b(vram_dout)
);

reg        zx48;
reg        p1024;
reg        pf1024;
reg        plus3;
reg        scorp;
reg        page_scr_copy;
reg  [7:0] scorp_1ffd;
reg        mni_pending = 0;
reg        shadow_rom;
reg  [7:0] page_reg;
reg  [7:0] page_reg_plus3;
reg  [7:0] page_reg_p1024;
wire       page_disable = zx48 | (~p1024 & ~scorp & page_reg[5]) | (p1024 & page_reg_p1024[2] & page_reg[5]);
wire       page_scr     = page_reg[3];
wire [5:0] page_ram     = {page_128k, page_reg[2:0]};
wire       page_write   = ~addr[15] & ~addr[1] & (addr[14] | ~plus3) & ~page_disable; //7ffd
wire       page_write_plus3 = ~addr[1] & addr[12] & ~addr[13] & ~addr[14] & ~addr[15] & plus3 & ~page_disable; //1ffd
wire       page_special = page_reg_plus3[0];
wire       motor_plus3 = page_reg_plus3[3];
wire       page_p1024 = addr[15] & addr[14] & addr[13] & ~addr[12] & ~addr[3]; //eff7
wire [3:0] scorp_page    = {scorp_1ffd[4], page_reg[2:0]};
wire       scorp_1ffd_wr = scorp & ~addr[15] & ~addr[1] & addr[12] & ~addr[13] & ~addr[14]; // #1FFD
wire       scorp_cur_rom = scorp_1ffd[1] | page_reg[4];
wire       scorp_rom1    = ~scorp_1ffd[0] & scorp_cur_rom; // ROM1 or ROM2 at #0000
wire       scorp_lock    = scorp & page_reg[5];
reg  [2:0] page_128k;

reg  [3:0] page_rom;
wire       active_48_rom = zx48 | (page_reg[4] & ~plus3) | (plus3 & page_reg[4] & page_reg_plus3[2] & ~page_special);

always_comb begin
	if(scorp) begin
		if(scorp_1ffd[1]) page_rom <= 4'd2;                        // ROM2 Shadow Service Monitor
		else if(trdos_en) page_rom <= 4'd3;                        // TR-DOS ROMCS
		else              page_rom <= {3'b000, page_reg[4]};       // 0=BASIC128 1=48K
	end else begin
		casex({mmc_rom_en, shadow_rom, trdos_en, plusd_mem, mf128_mem, plus3})
			'b1XXXXX: page_rom <=   4'b0011; //esxdos
			'b01XXXX: page_rom <=   4'b0100; //shadow
			'b001XXX: page_rom <=   4'b0101; //trdos
			'b0001XX: page_rom <=   4'b1100; //plusd
			'b00001X: page_rom <= { 2'b11, plus3, ~plus3 }; //MF128/+3
			'b000001: page_rom <= { 2'b10, page_reg_plus3[2], page_reg[4] }; //+3
			'b000000: page_rom <= { zx48, 2'b11, zx48 | page_reg[4] }; //up to +2
		endcase
	end
end

always @(posedge clk_sys) begin
	reg old_wr, old_m1, old_reset;
	reg [2:0] rmod;

	old_wr <= io_wr;
	old_m1 <= m1;
	
	old_reset <= reset;
	if(~old_reset & reset) rmod <= mod;

	if(reset) begin
		page_scr_copy <= 0;
		page_reg    <= 0;
		page_reg_plus3 <= 0; 
		page_reg_p1024 <= 0;
		page_128k   <= 0;
		scorp_1ffd  <= 0;
		mni_pending <= 0;
		scorp       <= (status[12:10] == 5);
		page_reg[4] <= Fn[10];
		page_reg_plus3[2] <= Fn[10];
		shadow_rom <= shdw_reset & ~plusd_en;
		if(Fn[10] && (rmod == 1) && (status[12:10] != 5)) begin
			p1024  <= 0;
			pf1024 <= 0;
			zx48   <= ~plus3;
		end else begin
			p1024 <= (status[12:10] == 1);
			pf1024<= (status[12:10] == 2);
			zx48  <= (status[12:10] == 3);
			plus3 <= (status[12:10] == 4);
		end
	end else begin
		if(snap_REGSet) begin
			if((snap_hw == ARCH_ZX128) || (snap_hw == ARCH_P128) || (snap_hw == ARCH_ZX3) || (snap_hw == ARCH_SCORP)) page_reg <= snap_7ffd;
			if(snap_hw == ARCH_ZX3) page_reg_plus3 <= snap_1ffd;
			if(snap_hw == ARCH_SCORP) scorp_1ffd <= snap_1ffd;
		end
		else if(ss_set_ports) begin
			page_reg      <= ss_new_7ffd;
			page_scr_copy <= ss_new_7ffd[3];
			if(plus3) page_reg_plus3 <= ss_new_1ffd;
			if(scorp) scorp_1ffd <= ss_new_1ffd;
		end
		else begin
			if(m1 && ~old_m1 && addr[15:14]) shadow_rom <= 0;
			if(m1 && ~old_m1 && ~plusd_en && ~mod[0] && (addr == 'h66) && ~plus3) shadow_rom <= 1; 

			if(io_wr & ~old_wr) begin
				if(scorp_1ffd_wr) begin
					scorp_1ffd <= cpu_dout;
				end else if(page_write & ~scorp_lock) begin
					page_reg  <= cpu_dout;
					if(p1024 & ~page_reg_p1024[2]) page_128k[2:0] <= { cpu_dout[5], cpu_dout[7:6] };
					if(~plusd_mem) page_scr_copy <= cpu_dout[3];
				end else if (page_write_plus3) begin
					page_reg_plus3 <= cpu_dout; 
				end
				if(pf1024 & (addr == 'hDFFD)) page_128k <= cpu_dout[2:0];
				if(p1024 & page_p1024) page_reg_p1024 <= cpu_dout;
			end
		end
		if(mni_pending) begin
			scorp_1ffd <= {scorp_1ffd[7:2], 1'b1, scorp_1ffd[0]};
			mni_pending <= 0;
		end
		if(mni_pulse & scorp) mni_pending <= 1;
	end
end


////////////////////  ULA PORT  ///////////////////
wire      ula_nWR;
reg [2:0] border_color = 3'b000;   // Scorpion reads this before write
reg       ear_out;
reg       mic_out;

always @(posedge clk_sys) begin
	if(reset) {ear_out, mic_out} <= 2'b00;
	else if((&turbo & mZX & ~scorp_tim) ? ~ula_nWR : (io_wr & ~addr[0])) begin
		border_color <= cpu_dout[2:0];
		ear_out <= cpu_dout[4]; 
		mic_out <= cpu_dout[3];
	end
	
	if(snap_REGSet) border_color <= snap_border;
	if(ss_set_ports) {ear_out, mic_out, border_color} <= {ss_new_ear, ss_new_mic, ss_new_border};
end


////////////////////   AUDIO   ///////////////////
wire  [7:0] psg_dout;
wire signed [17:0] ts_l, ts_r;
wire        psg_sel = /*addr[0] &*/ addr[15] & ~addr[1];
wire        psg_we  = psg_sel & ~nIORQ & ~nWR & nM1;
wire        psg_rd  = psg_sel & addr[14];
reg         psg_reset;
reg         snap_ay_bdir = 0;
reg         snap_ay_bc;
reg   [7:0] snap_ay_di;
reg         psg_active;

wire        aud_reset = reset | psg_reset;

reg  ce_ym;  //3.5MHz
always @(posedge clk_aud) begin
	reg [3:0] counter = 0;
	reg p1,p2,p3;
	
	p1 <= pause | ss_active;
	p2 <= p1;
	p3 <= p2;

	counter <=  counter + 1'd1;
	ce_ym   <= !counter & ~p3;
end

wire        ce_gen, ay_valid;
wire signed [31:0] ay_l, ay_r;
wire signed [15:0] fm_0, fm_1;

// Turbosound FM: dual YM2203 chips
turbosound turbosound
(
	.RESET(aud_reset),
	.CLK(clk_aud),
	.CE(ce_ym),
	.BDIR(snap_ay_busy ? snap_ay_bdir : psg_we),
	.BC(snap_ay_busy ? snap_ay_bc : addr[14]),
	.DI(snap_ay_busy ? snap_ay_di : cpu_dout),
	.DO(psg_dout),

	.ENABLE(~status[39]),
	.PSG_MIX(status[40]),
	.PSG_TYPE(status[41]),

	// menu index 0 is the default: room 0 = -9dB (level 5), voicing 0 = Classic (1)
	.HQ_ENABLE(~status[55]),
	.STEREO_MODE({1'b0, status[40]}),
	.PUNCH_ENABLE(~status[56]),
	.FIR_BYPASS(status[48]),
	.DC_BYPASS(status[50]),
	.ROOM_LEVEL((status[47:44] == 4'd0) ? 4'd5 :
	            (status[47:44] == 4'd1) ? 4'd0 :
	            (status[47:44] <= 4'd5) ? status[47:44] - 4'd1 :
	                                      status[47:44]),
	.VOICING((status[53:51] == 3'd0) ? 3'd1 :
	         (status[53:51] == 3'd1) ? 3'd0 :
	                                   status[53:51]),
	.LEGACY_AA(~status[54]),

	.CHANNEL_L(ts_l),
	.CHANNEL_R(ts_r),

	.CE_GEN(ce_gen),
	.AY_VALID(ay_valid),
	.AY_L(ay_l),
	.AY_R(ay_r),
	.FM_0(fm_0),
	.FM_1(fm_1)
);

reg  ce_saa;  //8MHz
always @(posedge clk_aud) begin
	reg [3:0] counter = 0;

	counter <=  counter + 1'd1;
	if(counter == 6) counter <= 0;
	
	ce_saa <= !counter;
end

wire [7:0] saa_l;
wire [7:0] saa_r;

saa1099 saa1099
(
	.clk_sys(clk_aud),
	.ce(ce_saa),
	.rst_n(~aud_reset),
	.cs_n((addr[7:0] != 255) | nIORQ | tmx_avail),
	.a0(addr[8]),
	.wr_n(nWR),
	.din(cpu_dout),
	.out_l(saa_l),
	.out_r(saa_r)
);

wire [7:0] gs_dout;
wire [14:0] gs_l, gs_r;

reg ce_gs = 0;
always @(posedge clk_aud) ce_gs <= ~ce_gs;

gs #("rtl/gs105b.mif") gs
(
	.RESET(aud_reset),
	.CLK(clk_aud),
	.CE(ce_gs),

	.A(addr[3]),
	.DI(cpu_dout),
	.DO(gs_dout),
	.CS_n(~nM1 | nIORQ | ~gs_sel),
	.WR_n(nWR),
	.RD_n(nRD),

	.MEM_ADDR(gs_mem_addr),
	.MEM_DI(gs_mem_din),
	.MEM_DO(gs_mem_dout | gs_mem_mask),
	.MEM_RD(gs_mem_rd),
	.MEM_WR(gs_mem_wr),
	.MEM_WAIT(~gs_mem_ready),

	.OUTL(gs_l),
	.OUTR(gs_r)
);

wire [20:0] gs_mem_addr;
wire  [7:0] gs_mem_dout;
wire  [7:0] gs_mem_din;
wire        gs_mem_rd;
wire        gs_mem_wr;
wire        gs_mem_ready;
reg   [7:0] gs_mem_mask;

always_comb begin
	gs_mem_mask = 0;
	case(status[21:20])
		0: if(gs_mem_addr[20:19]) gs_mem_mask = 8'hFF;
		1: if(gs_mem_addr[20])    gs_mem_mask = 8'hFF;
	 2,3:                        gs_mem_mask = 0;
	endcase
end

assign DDRAM_CLK = clk_aud;
ddram ddram
(
	.*,

	.addr(gs_mem_addr),
	.dout(gs_mem_dout),
	.din(gs_mem_din),
	.we(gs_mem_wr),
	.rd(gs_mem_rd),
	.ready(gs_mem_ready)
);

wire gs_sel = (addr[7:0] ==? 'b1011?011) & ~&status[21:20];

// Covox: write-only 8-bit DAC
// #FB         - mono (Pentagon/classic)
// #DD         - mono (Scorpion)
// #5F/#3F     - left/right (Profi), outside of TR-DOS where these are WD1793 ports
// #DF         - mono (Cheetah SpecDrum)
reg [7:0] covox_l = 8'h80, covox_r = 8'h80;
always @(posedge clk_sys) begin
	if(reset) {covox_l, covox_r} <= 16'h8080;
	else if(io_wr) begin
		case(status[61:59])
			1: if(addr[7:0] == 8'hFB) {covox_l, covox_r} <= {cpu_dout, cpu_dout};
			2: if(addr[7:0] == 8'hDD) {covox_l, covox_r} <= {cpu_dout, cpu_dout};
			3: if(~trdos_en) begin
					if(addr[7:0] == 8'h5F) covox_l <= cpu_dout;
					if(addr[7:0] == 8'h3F) covox_r <= cpu_dout;
				end
			4: if(addr[7:0] == 8'hDF) {covox_l, covox_r} <= {cpu_dout, cpu_dout};
			default: ;
		endcase
	end
end

localparam [3:0] comp_f = 4;
localparam [3:0] comp_a = 2;
localparam       comp_x = ((32767 * (comp_f - 1)) / ((comp_f * comp_a) - 1)) + 1; // +1 to make sure it won't overflow
localparam       comp_b = comp_x * comp_a;

function [15:0] compr; input [15:0] inp;
	reg [15:0] v, v2;
	begin
		v  = inp[15] ? (~inp) + 1'd1 : inp;
		v2 = (v < comp_x[15:0]) ? (v * comp_a) : (((v - comp_x[15:0])/comp_f) + comp_b[15:0]);
		if(v2 > 16'd32767) v2 = 16'd32767;
		compr = inp[15] ? ~(v2-1'd1) : v2;
	end
endfunction

function [15:0] sat16; input signed [18:0] inp;
	sat16 = (inp > 19'sd32767) ? 16'h7FFF : (inp < -19'sd32768) ? 16'h8000 : inp[15:0];
endfunction

reg [7:0] hq_cov_l, hq_cov_r;
always @(posedge clk_aud) {hq_cov_l, hq_cov_r} <= {covox_l, covox_r};

wire signed [15:0] hq_l, hq_r;

hq_mix hq_mix
(
	.clk(clk_aud),
	.reset(aud_reset),
	.ce(ce_ym),
	.ce_gen(ce_gen),

	.ay_valid(ay_valid),
	.ay_l(ay_l),
	.ay_r(ay_r),

	.fm_0(fm_0),
	.fm_1(fm_1),
	.gs_l(gs_l),
	.gs_r(gs_r),
	.covox_l(hq_cov_l),
	.covox_r(hq_cov_r),
	.saa_l(saa_l),
	.saa_r(saa_r),
	.ear(ear_out),
	.mic(mic_out),
	.tape(tape_aud),

	.out_l(hq_l),
	.out_r(hq_r)
);

reg [15:0] audio_l, audio_r;
always @(posedge clk_aud) begin
	reg signed [18:0] pre_l, pre_r;
	reg  [7:0] cov_l, cov_r;
	cov_l <= covox_l ^ 8'h80; // unsigned -> signed, #80 is silence
	cov_r <= covox_r ^ 8'h80;
	pre_l <= {ts_l[17], ts_l} + {{6{gs_l[14]}}, gs_l[13:1]} + {5'b00000, saa_l, 6'd0} + {{5{cov_l[7]}}, cov_l, 6'd0} + {6'b000000, ear_out, mic_out, tape_aud, 10'd0};
	pre_r <= {ts_r[17], ts_r} + {{6{gs_r[14]}}, gs_r[13:1]} + {5'b00000, saa_r, 6'd0} + {{5{cov_r[7]}}, cov_r, 6'd0} + {6'b000000, ear_out, mic_out, tape_aud, 10'd0};

	audio_l <= ~status[55] ? hq_l : compr(sat16(pre_l));
	audio_r <= ~status[55] ? hq_r : compr(sat16(pre_r));
end

assign AUDIO_L = audio_l;
assign AUDIO_R = audio_r;


////////////////////   VIDEO   ///////////////////
wire        ce_cpu_sn;
wire        ce_cpu_sp;
wire [14:0] vram_addr;
wire  [7:0] vram_dout;
wire  [7:0] port_ff;
wire        ulap_sel;
wire  [7:0] ulap_dout;

reg scorp_tim;
always @(posedge clk_sys) scorp_tim <= (status[66:64] == 3);

reg p3_tim;
always @(posedge clk_sys) p3_tim <= (status[66:64] == 4);

reg mZX, m128;
always @(posedge clk_sys) begin
	case(status[66:64])
		      0: {mZX, m128} <= 2'b10; // ULA-48
		      1: {mZX, m128} <= 2'b11; // ULA-128
		      3: {mZX, m128} <= 2'b10; // Scorpion - ULA-48 raster
		      4: {mZX, m128} <= 2'b11;
		default: {mZX, m128} <= 2'b00; // Pentagon
	endcase
end

wire [1:0] scale = status[16:15];
wire       HSync, VSync, HBlank, VBlank;
wire       ulap_ena, ulap_mono, mode512;
wire       ulap_avail = ~status[14] & ~trdos_en;
wire       tmx_avail = ~status[13] & ~trdos_en;
wire       snow_ena = status[25] & &turbo & ~plus3;
wire       I,R,G,B;
wire [7:0] ulap_color;
wire [8:0] hcnt, vcnt;

wire       contend_p3 = page_special ?
                        ((addr[15:14] == 2'b11) ? (~page_reg_plus3[2] & page_reg_plus3[1]) : |page_reg_plus3[2:1]) :
                        ((addr[15:14] == 2'b01) | ((addr[15:14] == 2'b11) & page_ram[2]));

ULA ULA(.*, .din(cpu_dout), .page_ram(page_ram[2:0]), .tmx_avail(tmx_avail & ~scorp),
        .vram_dout(ss_ula_q), .border_color(ss_ula_border), .nPortWR(ula_nWR));

//////////////////   LIGHT GUN   ///////////////////
// 1 Magnum (#FE bit 6), 2 Magnum (AY R14), 3 Defender, 4-6 Gunstick, 7 Stack (#DF)
wire [2:0] gun = status[72:70];
wire       gun_trig, gun_shot, gun_light, gun_white, gun_reticle;
reg        gun_ce;
always @(posedge clk_sys) gun_ce <= ce_7mn;

lightgun lightgun
(
	.clk(clk_sys),
	.reset(reset),
	.ce(gun_ce),
	.hc(hcnt),
	.vc(vcnt),
	.hblank(HBlank),
	.vblank(VBlank),
	.int_n(nINT),
	.I(I), .R(R), .G(G), .B(B),
	.scr_wr(ram_we & vram_we & (ram_addr[15] == vram_addr[14])),
	.scr_off(ram_addr[13:0]),
	.scr_data(ram_din),
	.mouse_aim(status[73]),
	.ps2_mouse(ps2_mouse),
	.analog(joy0_analog),
	.joy_trigger(joy0[4]),
	.long_light(gun == 7),
	.stack_early(stack_hn),
	.late_light(gun == 2),
	.t128(status[66:64] == 1 || status[66:64] == 4),
	.long_click(gun == 1),
	.trigger(gun_trig),
	.shot(gun_shot),
	.light(gun_light),
	.white(gun_white),
	.reticle(gun_reticle)
);

// #FE bit 6 is the tape while it can play, else the gun: a toggling signal, or the light while the trigger is held
wire       fe_ear = (gun == 1 && !tape_act && (!tape_loaded || tape_held)) ? (gun_trig ? gun_light : vcnt[0]) : ula_tape_in;

// the AY register selected on the default chip (Turbosound: #FF selects it)
reg  [4:0] psg_reg;
reg        psg_chip1 = 1;
always @(posedge clk_sys) begin
	if(reset) psg_chip1 <= 1;
	else if(psg_we & addr[14]) begin
		if(&cpu_dout[7:3]) psg_chip1 <= cpu_dout[0];
		else psg_reg <= {|cpu_dout[7:4], cpu_dout[3:0]};
	end
end
wire       gun_aux = (gun == 2) & psg_chip1 & (psg_reg == 14);
// the +2A/+3 also reads the AY at #BFFD (The Living Daylights)
wire       psg_bffd = addr[15] & ~addr[14] & ~addr[1];

wire ce_sys = ce_7mp | (mode512 & ce_7mn);
reg ce_sys1;
always @(posedge clk_sys) begin
	reg [1:0] ce_sys2;
	ce_sys2 <= {ce_sys2[0],ce_sys};
	ce_sys1 <= |ce_sys2;
end

assign CLK_VIDEO = clk_56;

reg ce_pix;
always @(posedge CLK_VIDEO) begin
	reg ce1;
	ce1 <= ce_sys1;
	ce_pix <= ce1;
end

reg [7:0] Rx, Gx, Bx;
reg       hs,vs,hbl,vbl;
reg       ret_on, ret_dark, ov_on, ov_px;
wire      ti_on, ti_px;
always @(posedge CLK_VIDEO) if (ce_pix) begin
	hs <= HSync;
	if(~hs & HSync) vs <= VSync;

	hbl <= HBlank;
	vbl <= VBlank;

	casex({ulap_ena & ~ss_active, ulap_mono})
		'b0X: {Gx,Rx,Bx} <= {G, G, {6{I & G}}, R, R, {6{I & R}}, B, B, {6{I & B}}};
		'b10: {Gx,Rx,Bx} <= {{2{ulap_color[7:5]}}, ulap_color[7:6], {2{ulap_color[4:2]}}, ulap_color[4:3], {4{ulap_color[1:0]}}};
		'b11: {Gx,Rx,Bx} <= {3{ulap_color}};
	endcase

	ret_on   <= gun_reticle && gun && ~status[74];
	ret_dark <= G | (R & B);
	{ov_on, ov_px} <= {ti_on, ti_px};
end

// tape info: white text on the picture at half brightness
wire [23:0] ov_rgb = ov_px ? 24'hFFFFFF : {1'b0, Gx[7:1], 1'b0, Rx[7:1], 1'b0, Bx[7:1]};

// the reticle replaces the pixel after the register, not in front of it
wire [23:0] gun_rgb = ret_on ? {24{~ret_dark}} : ov_on ? ov_rgb : {Gx,Rx,Bx};

reg [9:0] vcrop;
wire [1:0] overscan = status[58:57];
reg [1:0] wide;
always @(posedge CLK_VIDEO) begin
	vcrop <= 0;
	wide[0] <= 0;
	wide[1] <= status[38] & ~vcrop_en;
	if(HDMI_WIDTH >= (HDMI_HEIGHT + HDMI_HEIGHT[11:1]) && !forced_scandoubler && !scale) begin
		if(HDMI_HEIGHT == 480)  vcrop <= 240;
		if(HDMI_HEIGHT == 600)  begin vcrop <= 200; wide <= vcrop_en; end
		if(HDMI_HEIGHT == 720)  vcrop <= 240;
		if(HDMI_HEIGHT == 768)  vcrop <= 256;
		if(HDMI_HEIGHT == 800)  begin vcrop <= 200; wide <= vcrop_en; end
		if(HDMI_HEIGHT == 1080) vcrop <= status[29] ? 10'd216 : 10'd270;
		if(HDMI_HEIGHT == 1200) vcrop <= 240;
	end
end

reg en1080p;
always @(posedge CLK_VIDEO) en1080p <= (HDMI_WIDTH == 1920) && (HDMI_HEIGHT == 1080);

wire [1:0] ar = status[5:4];
wire vcrop_en = en1080p ? |status[29:28] : status[28];
wire vga_de;
video_freak video_freak
(
	.*,
	.VGA_DE_IN(vga_de),
	.ARX((!ar) ? (wide[0] ? 12'd2903 : 12'd3307) : (ar - 1'd1)),
	.ARY((!ar) ? 12'd2588 : 12'd0),
	.CROP_SIZE(vcrop_en ? vcrop : 10'd0),
	.CROP_OFF(0),
	.SCALE(status[27:26])
);

video_mixer #(.LINE_LENGTH(896), .GAMMA(1)) video_mixer
(
	.*,
	.hq2x(scale == 1),
	.scandoubler(scale || forced_scandoubler),
	.freeze_sync(),

	.VGA_DE(vga_de),
	.HSync(hs),
	.VSync(vs),
	.HBlank(hbl),
	.VBlank(vbl),
	.R(gun_rgb[15:8]),
	.G(gun_rgb[23:16]),
	.B(gun_rgb[7:0])
);

assign VGA_SL = {scale==3, scale==2};

reg new_vmode = 0;
always @(posedge clk_sys) begin
	reg [2:0] vmode;
	
	vmode<=status[66:64];
	if(vmode != status[66:64]) new_vmode <= ~new_vmode;
end

////////////////////   HID   ////////////////////
wire [11:1] Fn;
wire  [2:0] mod;
wire  [4:0] key_data;
wire recreated_zx = status[37];
wire ghosting     = status[36];
keyboard kbd( .*, .ps2_key(ss_ps2_key) );

wire        mouse_reg_sel;   // #FADF/#FBDF/#FFDF -> buttons/x/y, from A10:A8
wire  [7:0] mouse_data;
mouse mouse( .*, .reset(cold_reset), .addr(addr[10:8]), .sel(mouse_reg_sel), .dout(mouse_data), .btn_swap(status[35]), .wheel_inv(status[49]));

// Joystick on #1F #5F #9F #DF (games read it on all four); with the mouse
// enabled #xxDF goes to the mouse. An unanswered port reads the floating bus,
// which looks like directions held.
wire       beta_port = &addr[4:0] & (~addr[7] | &addr[7:5]); // #1F #3F #5F #7F #FF
wire       mouse_sel = |status[35:34] & (addr[7:0] == 8'hDF) & mouse_reg_sel;
wire       kemp_sel  = (addr[5:0] == 6'h1F) & ~mouse_sel & ~(scorp & beta_port & scorp_1ffd[1]);
reg  [7:0] kemp_dout;
// Stack: games read #00DF and wait for #FD (trigger, no light)
wire       stack_sel = (gun == 7) & (addr[7:0] == 8'hDF);
reg [15:0] m1_addr;
reg        stack_hn;
always @(posedge clk_sys) begin
	if(m1) m1_addr <= addr;
	if(io_rd & stack_sel) stack_hn <= (m1_addr == 16'hCFEC);
end
always @(posedge clk_sys) kemp_dout <= stack_sel ? {3'b111, ~gun_light, 2'b11, ~gun_trig, 1'b1} :
                                       mouse_sel ? mouse_data :
                                       (gun == 3) ? {3'b000, gun_light, ~gun_trig, 3'b000} :
                                       (gun == 4) ? {2'b00, joyk | {1'b0, gun_trig, 1'b0, gun_shot & gun_white, 2'b00}} :
                                       {2'b00, joyk};

wire [2:0] jsel  = status[19:17];

//kempston port 1F
wire [5:0] joyk  = !jsel ? (joy0[5:0] | joy1[5:0]) : 6'd0;

//sinclair 1 67890
wire [4:0] joys1 = ({5{jsel[0]}} & {joy0[1:0], joy0[2], joy0[3], joy0[4]}) | ({5{jsel[1:0]==1}} & {joy1[1:0], joy1[2], joy1[3], joy1[4]});

//sinclair 2 12345
wire [4:0] joys2 = ({5{jsel[1]}} & {joy1[4:2], joy1[0], joy1[1]})          | ({5{jsel[1:0]==2}} & {joy0[4:2],joy0[0],joy0[1]});

//cursor 56780
wire [4:0] joyc1 = {5{jsel[2]}} & ({joy0[2], joy0[3], joy0[0],1'b0, joy0[4]} | {joy1[2], joy1[3], joy1[0], 1'b0, joy1[4]});
wire [4:0] joyc2 = {5{jsel[2]}} & {joy0[1] | joy1[1], 4'b0000};

//map to keyboard
wire [4:0] joy_kbd = ({5{addr[12]}} | ~(joys1 | joyc1)) & ({5{addr[11]}} | ~(joys2 | joyc2));

reg  [4:0] kbd_dout;
// Gunstick on Sinclair rows: trigger on the fire key, light on the down key
wire       gun_lit   = gun_shot & gun_white;
wire [4:0] gun_keys1 = ~{2'b00, gun_lit, 1'b0, gun_trig};
wire [4:0] gun_keys2 = ~{gun_trig, 1'b0, gun_lit, 2'b00};
wire [4:0] gun_kbd   = ({5{addr[12] | (gun != 5)}} | gun_keys1) & ({5{addr[11] | (gun != 6)}} | gun_keys2);

always @(posedge clk_sys) kbd_dout <= key_data & joy_kbd & gun_kbd;

//////////////////   MF128   ///////////////////
reg         mf128_mem;
reg         mf128_en; // enable MF128 page-in from NMI till reset (or soft off)
wire        mf128_port = ~addr[6] & addr[5] & addr[4] & addr[1];
// read paging registers saved in MF3 (7f3f, 1f3f)
wire        mf3_port = mf128_port & ~addr[7] & (addr[12:8] == 'h1f) & plus3 & mf128_en;

always @(posedge clk_sys) begin
	reg old_m1, old_rd, old_wr;

	old_rd <= io_rd;
	old_wr <= io_wr;
	if(reset) {mf128_mem, mf128_en} <= 0;
	else if(~old_rd & io_rd) begin
		//page in/out for port IN
		if(mf128_port) mf128_mem <= (addr[7] ^ plus3) & mf128_en;
	end else if(~old_wr & io_wr) begin
		//Soft hide
		if(mf128_port) mf128_en <= addr[7] & mf128_en;
	end

	old_m1 <= m1;
	if(~old_m1 & m1 & mod[0] & (addr == 'h66) & ~&mmc_mode) {mf128_mem, mf128_en} <= 2'b11;
end

//////////////////   MMC   //////////////////

reg [1:0] mmc_mode;
reg       vsd_sel = 0;
always @(posedge clk_sys) begin
	reg vhd_en = 0;

	if(img_mounted[1]) vhd_en <= |img_size;
	if(RESET) vhd_en <= 0;
	
	if(reset) begin
		vsd_sel  <= (vhd_en && !status[33:32]);
		mmc_mode <= ((vhd_en || status[33:32]) && (status[12:10] != 5)) ? (status[31:30] ? status[31:30] : 2'b11) : 2'b00; //no DivMMC on Scorpion
	end
end

wire       mmc_reset = (img_mounted[1] & !status[33:32]);

wire       mmc_sel;
wire [7:0] mmc_dout;
wire       mmc_mem_en;
wire       mmc_rom_en;
wire       mmc_ram_en;
wire [3:0] mmc_ram_bank;
wire       mmc_ready;

divmmc divmmc
(
	.*,
	.disable_pagein(tape_loaded | ss_active),
	.mode(mmc_mode), //00-off, 01-divmmc, 10-zxmmc, 11-divmmc+esxdos
	.din(cpu_dout),
	.dout(mmc_dout),
	.active_io(mmc_sel),
	.ready(mmc_ready),

	.rom_active(mmc_rom_en),
	.ram_active(mmc_ram_en),
	.ram_bank(mmc_ram_bank),
	
	.spi_ce(ce_spi),
	.spi_ss(sdss),
	.spi_clk(sdclk),
	.spi_di(sdmiso),
	.spi_do(sdmosi)
);

wire sdss;
wire sdclk;
wire vsdmiso;
wire sdmosi;
wire sdmiso = vsd_sel ? vsdmiso : SD_MISO; 

sd_card sd_card
(
	.*,
	.sdhc(1),
	.img_mounted(img_mounted[1]),
	.sd_rd(sd_rd_mmc),
	.sd_wr(sd_wr_mmc),
	.sd_ack(sd_ack[1]),
	.sd_lba(sd_lba_mmc),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_din(sd_buff_din_mmc),
	.sd_buff_wr(sd_buff_wr),

	.clk_spi(clk_sys),
	.ss(sdss | ~vsd_sel),
	.sck(sdclk),
	.mosi(sdmosi),
	.miso(vsdmiso)
);

assign SD_CS   = sdss   |  vsd_sel;
assign SD_SCK  = sdclk  & ~vsd_sel;
assign SD_MOSI = sdmosi & ~vsd_sel;

reg sd_act;
always @(posedge clk_sys) begin
	reg old_mosi, old_miso;
	integer timeout = 0;

	old_mosi <= sdmosi;
	old_miso <= sdmiso;

	sd_act <= 0;
	if(timeout < 1000000) begin
		timeout <= timeout + 1;
		sd_act <= 1;
	end

	if((old_mosi ^ sdmosi) || (old_miso ^ sdmiso)) timeout <= 0;
end
 

///////////////////   FDC   ///////////////////
reg         plusd_en;
reg         plusd_mem;
wire        plusd_ena = plusd_stealth ? plusd_mem : plusd_en;
wire        fdd_sel2 = plusd_ena & &addr[7:5] & ~addr[2] & &addr[1:0];

reg         trdos_en;
wire  [7:0] wd_dout;
wire        fdd_rd;
reg         fdd_ready;
reg         fdd_drive1;
reg         fdd_side;
reg         fdd_reset;
wire        wd_intrq, bdi_intrq;
wire        wd_drq, bdi_drq;
wire        fdd_intrq = plusd_en ? wd_intrq : bdi_intrq;
wire        fdd_drq   = plusd_en ? wd_drq   : bdi_drq;
wire  [7:0] bdi_dout;
wire        bdi_hold;
reg         bdi_sys_wr;
wire        fdd_sel  = trdos_en & addr[2] & addr[1] & (~scorp | addr[0]);
reg         fdd_ro;
wire  [7:0] wdc_dout = (addr[7] & ~plusd_en) ? {fdd_intrq, fdd_drq, 6'h3F} : plusd_en ? wd_dout : bdi_dout;

reg         plus3_fdd_ready;
wire        plus3_fdd = ~addr[1] & addr[13] & ~addr[14] & ~addr[15] & plus3 & ~page_disable;
wire [7:0]  u765_dout;

wire  [7:0] fdc_dout = plus3_fdd ? u765_dout : wdc_dout; 
wire        fdc_sel  = fdd_sel | fdd_sel2 | plus3_fdd;

//
// current +D implementation notes:
// 1) all +D ports (except page out port) are disabled if +D memory isn't paged in.
// 2) only possible way to page in is through hooks at h08, h3A, h66 addresses.
//
// This may break compatibility with some apps written specifically for +D using 
// direct port access (badly written apps), but won't introduce
// incompatibilities with +D unaware apps.
//
wire        plusd_stealth = 1;

// read video page.
// available for MF128 and PlusD(patched).
wire        portBF = mf128_port & addr[7] & (mf128_mem | plusd_mem);

always @(posedge clk_sys) begin
	reg old_wr, old_rd;
	reg old_mounted;
	reg old_m1;

	if(cold_reset) {plus3_fdd_ready, fdd_ready, plusd_en} <= 0;
	if(reset)      {plusd_mem, trdos_en} <= 0;
	bdi_sys_wr <= 0;

	old_mounted <= img_mounted[0];
	if(~old_mounted & img_mounted[0]) begin
		fdd_ro    <= img_readonly;

	   //Only TRDs on +3
		fdd_ready <= ((!ioctl_index[7:6] & plus3) | ~plus3) && (img_size != 0);
		plusd_en  <= (|ioctl_index[7:6] & ~plus3) && (img_size != 0);
		//DSK only for +3
		plus3_fdd_ready <= (plus3 & (ioctl_index[7:6] == 2)) && (img_size != 0);
	end

	old_rd <= io_rd;
	old_wr <= io_wr;
	old_m1 <= m1;

	psg_reset <= m1 && (addr == 'h66); // reset AY upon NMI.

	if(plusd_en) begin
		trdos_en <= 0;
		if(~old_wr & io_wr  & (addr[7:0] == 'hEF) & plusd_ena) {fdd_side, fdd_drive1} <= {cpu_dout[7], cpu_dout[1:0] != 2};
		if(~old_wr & io_wr  & (addr[7:0] == 'hE7)) plusd_mem <= 0;
		if(~old_rd & io_rd  & (addr[7:0] == 'hE7) & ~plusd_stealth) plusd_mem <= 1;
		if(~old_m1 & m1 & ((addr == 'h08) | (addr == 'h3A) | (~mod[0] & ~&mmc_mode & (addr == 'h66)))) plusd_mem <= 1;
	end else begin
		plusd_mem <= 0;
		if(~old_wr & io_wr & fdd_sel & addr[7]) {fdd_side, fdd_reset, fdd_drive1} <= {~cpu_dout[4], ~cpu_dout[2], !cpu_dout[1:0]};
		bdi_sys_wr <= ~old_wr & io_wr & fdd_sel & addr[7];
		if(m1 && ~old_m1) begin
			// Keep the reduction OR: `addr[15:14] & <1 bit>` zero-extends and tests
			// addr[14] alone, which stops TR-DOS paging out in #8000-#BFFF.
			if((|addr[15:14]) & (~scorp | scorp_cur_rom)) trdos_en <= 0;
				else if((addr[13:8] == 'h3D) & (scorp ? scorp_rom1 : active_48_rom) & ~&mmc_mode) trdos_en <= 1;
				//else if(~mod[0] & (addr == 'h66)) trdos_en <= 1;
		end
		if(mni_pending & scorp) trdos_en <= 1;
	end
end

wd1793 #(1) wd1793
(
	.clk_sys(clk_sys),
	.ce(ce_wd1793),
	.reset((fdd_reset & ~plusd_en) | reset),
	.io_en((fdd_sel2 | (fdd_sel & ~addr[7])) & ~nIORQ & nM1),
	.rd(~nRD),
	.wr(~nWR),
	.addr(plusd_en ? addr[4:3] : addr[6:5]),
	.din(cpu_dout),
	.dout(wd_dout),
	.drq(wd_drq),
	.intrq(wd_intrq),

	.img_mounted(img_mounted[0]),
	.img_size(img_size[19:0]),
	.sd_lba(sd_lba_wd),
	.sd_rd(sd_rd_wd),
	.sd_wr(sd_wr_wd), 
	.sd_ack(sd_ack[0]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din_wd), 
	.sd_buff_wr(sd_buff_wr),

	.wp(fdd_ro),

	.size_code(plusd_en ? 3'd4 : 3'd1),
	.layout(ioctl_index[7:6] == 1),
	.side(fdd_side),
	.ready(fdd_drive1 & fdd_ready),

	.input_active(0),
	.input_addr(0),
	.input_data(0),
	.input_wr(0),
	.buff_din(0)
);


bdi_vg93 bdi
(
	.clk(clk_sys),
	.reset(reset),
	.io_en(fdd_sel & ~addr[7] & ~plusd_en & ~nIORQ & nM1),
	.rd(~nRD),
	.wr(~nWR),
	.addr(addr[6:5]),
	.din(cpu_dout),
	.dout(bdi_dout),
	.sys_wr(bdi_sys_wr),
	.drq(bdi_drq),
	.intrq(bdi_intrq),
	.hold(bdi_hold),

	.img_mounted(img_mounted[0]),
	.img_size(fdd_ready ? img_size[19:0] : 20'd0),
	.img_ro(fdd_ro),
	.layout(ioctl_index[7:6] == 1),
	.sd_lba(sd_lba_bdi),
	.sd_rd(sd_rd_bdi),
	.sd_wr(sd_wr_bdi),
	.sd_ack(sd_ack[0]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din_bdi),
	.sd_buff_wr(sd_buff_wr),
	.ready()
);

u765 #(20'd1800,1) u765
(
	.clk_sys(clk_sys),
	.ce(ce_u765),
	.reset(reset),
	.a0(addr[12]),
	.ready(plus3_fdd_ready),
	.motor(motor_plus3),
	.available(2'b01),
	.fast(1),
	.nRD(~plus3_fdd | nIORQ | ~nM1 | nRD),
	.nWR(~plus3_fdd | nIORQ | ~nM1 | nWR),
	.din(cpu_dout),
	.dout(u765_dout),

	.img_mounted(img_mounted[0]),
	.img_size(img_size[19:0]),
	.img_wp(fdd_ro),
	.sd_lba(sd_lba_plus3),
	.sd_rd(sd_rd_plus3),
	.sd_wr(sd_wr_plus3),
	.sd_ack(sd_ack[0]),
	.sd_buff_addr(sd_buff_addr[8:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din_plus3),
	.sd_buff_wr(sd_buff_wr)
);

///////////////////   TAPE   ///////////////////
wire [24:0] tape_addr = 25'h400000 + tape_addr_raw;
wire [24:0] tape_addr_raw;
wire        tape_req;
wire        tape_dout_en;
wire        tape_turbo;
wire  [7:0] tape_dout;
wire        tape_led;
wire        tape_active;
wire        tape_held;
wire        tape_loaded;
wire        tape_vin;

smart_tape tape
(
	.*,
	.reset(reset & ~Fn[10]),
	.ce(ce_tape),

	.turbo(tape_turbo),
	.mode48k(page_disable),
	.pause(Fn[1] & !mod),
	.prev(Fn[2] & !mod),
	.next(Fn[3] & !mod),
	.audio_out(tape_vin),
	.led(tape_led),
	.active(tape_active),
	.held(tape_held),
	.available(tape_loaded),
	.req_hdr((reg_DE == 'h11) & !reg_A),

	.buff_rd_en(~nRFSH),
	.buff_rd(tape_req),
	.buff_addr(tape_addr_raw),
	.buff_din(ram_dout),

	.ioctl_download(ioctl_download & (ioctl_index[4:0] == 2)),
	.tape_size(ioctl_addr),
	.tape_mode(ioctl_index[7:6]),

	.m1(~nM1 & ~nMREQ),
	.ula_rd(io_rd & ~addr[0]),
	.reg_b(cpu_reg[95:88]),
	.rom_en(active_48_rom & ~ss_active),
	.dout_en(tape_dout_en),
	.dout(tape_dout),

	.info_mode((|status[80:79] & ~ss_active) ? status[80:79] - 1'd1 : 2'd2),
	.info_pos(status[81]),
	.clk_vid(CLK_VIDEO),
	.hdly(p3_tim ? 4'd8 : (mZX & ~scorp_tim) ? 4'd2 : 4'd0),
	.info_on(ti_on),
	.info_px(ti_px)
);

reg tape_act = 0;
always @(posedge clk_sys) begin
	int timeout = 0;
	reg old_vin;
	
	old_vin <= tape_vin;

	tape_act <= 1;
	if(old_vin ^ tape_vin) timeout <= 50000000;
	else if(timeout) timeout <= timeout - 1;
	else tape_act <= 0;
end

wire tape_aud    = ~status[1] & (tape_act ? ~tape_vin : tape_adc_act & ~tape_adc);
wire ula_tape_in = tape_act ? ~tape_vin : tape_adc_act ? ~tape_adc : (ear_out | (~status[7] & mic_out));

wire tape_adc, tape_adc_act;
ltc2308_tape ltc2308_tape
(
	.clk(CLK_50M),
	.ADC_BUS(ADC_BUS),
	.dout(tape_adc),
	.active(tape_adc_act)
);

//////////////////  ARCH SET  //////////////////

reg       arch_set = 0;
reg [5:0] arch;
reg       arch_reset = 0;
always @(posedge clk_sys) begin
	reg [7:0] timeout = 0;
	reg [6:1] old_Fn;
	reg       setwait = 0;

	arch_set <= 0;
	old_Fn <= Fn[6:1];
	if(mod == 2 && (old_Fn != Fn[6:1])) begin
		if(~old_Fn[1] & Fn[1]) {setwait,arch_set,arch} <= {2'b11,ARCH_ZX48 }; // Alt+F1 - ZX 48
		if(~old_Fn[2] & Fn[2]) {setwait,arch_set,arch} <= {2'b11,ARCH_ZX128}; // Alt+F2 - ZX 128/+2
		if(~old_Fn[3] & Fn[3]) {setwait,arch_set,arch} <= {2'b11,ARCH_ZX3  }; // Alt+F3 - ZX 128 +3
		if(~old_Fn[4] & Fn[4]) {setwait,arch_set,arch} <= {2'b11,ARCH_P48  }; // Alt+F4 - Pentagon 48
		if(~old_Fn[5] & Fn[5]) {setwait,arch_set,arch} <= {2'b11,ARCH_P128 }; // Alt+F5 - Pentagon 128
		if(~old_Fn[6] & Fn[6]) {setwait,arch_set,arch} <= {2'b11,ARCH_P1024}; // Alt+F6 - Pentagon 1024
	end

	if(timeout) timeout <= timeout - 1'd1;
	else arch_reset <= 0;

	if(setwait && (arch_cur == arch)) begin
		timeout <= '1;
		arch_reset <= 1;
		setwait <= 0;
	end
end


//////////////////  SNAPSHOT  //////////////////

wire [211:0] snap_REG;
wire         snap_REGSet;
wire  [24:0] snap_addr;
wire   [7:0] snap_data;
wire         snap_wr;
wire         snap_reset;
wire         snap_hwset;
wire   [5:0] snap_hw;
wire  [31:0] snap_status;
wire   [2:0] snap_border;
wire   [7:0] snap_1ffd;
wire   [7:0] snap_7ffd;
wire         snap_ay_valid;
wire [135:0] snap_ay_regs;

snap_loader #(ARCH_ZX48, ARCH_ZX128, ARCH_ZX3, ARCH_P128, ARCH_SCORP) snap_loader
(
	.clk_sys(clk_sys),

	.ioctl_download(ioctl_download && ioctl_index[4:0] == 4),
	.ioctl_addr(ioctl_addr),
	.ioctl_data(ioctl_dout),
	.ioctl_wr(ioctl_wr),
	.ioctl_wait(ioctl_wait),
	.snap_sna(|ioctl_index[7:6]),

	.ram_ready(ram_ready),

	.REG(snap_REG),
	.REGSet(snap_REGSet),

	.addr(snap_addr),
	.dout(snap_data),
	.wr(snap_wr),

   .reset(snap_reset),
   .hwset(snap_hwset),
   .hw(snap_hw),
   .hw_ack(arch_cur),

   .border(snap_border),
   .reg_1ffd(snap_1ffd),
   .reg_7ffd(snap_7ffd),

   .ay_valid(snap_ay_valid),
   .ay_regs(snap_ay_regs)
);

// Replay the snapshot AY registers through the AY bus while the CPU is held
always @(posedge clk_sys) begin
	reg       old_snap_reset;
	reg [5:0] step;
	reg [5:0] tick;

	old_snap_reset <= snap_reset;
	if(old_snap_reset & ~snap_reset & snap_ay_valid) begin
		snap_ay_busy <= 1;
		step <= 0;
		tick <= 0;
	end
	else if(snap_ay_busy & ~reset) begin
		// step 2n: select Rn, step 2n+1: write Rn, step 32: restore the selected register
		snap_ay_bc   <= ~step[0];
		snap_ay_di   <= step[5] ? {4'd0, snap_ay_regs[131:128]} :
		                step[0] ? snap_ay_regs[step[4:1]*8 +: 8] : {4'd0, step[4:1]};
		snap_ay_bdir <= tick[5:4] == 2'b01 || tick[5:4] == 2'b10;
		tick <= tick + 1'd1;
		if(&tick) begin
			step <= step + 1'd1;
			if(step[5]) snap_ay_busy <= 0;
		end
	end
end

wire        ss_active;
wire        ss_joy_block;
wire        ss_stop_req;
wire        ss_stopped;
wire        ss_freezing;
wire        ss_cpu_reset;
wire[211:0] ss_dir;
wire        ss_dir_set;
wire        ss_set_ports;
wire  [2:0] ss_new_border;
wire        ss_new_ear;
wire        ss_new_mic;
wire  [7:0] ss_new_7ffd;
wire  [7:0] ss_new_1ffd;
wire  [3:0] ss_bank;
wire        ss_dout_en;
wire  [7:0] ss_dout;
wire  [7:0] ss_ula_q;
wire  [2:0] ss_ula_border;

wire [63:0] ss_rtc;
wire [31:0] ss_timestamp;

savestate_clock savestate_clock
(
	.clk(clk_sys),
	.RTC(RTC),
	.TIMESTAMP(TIMESTAMP),
	.rtc(ss_rtc),
	.timestamp(ss_timestamp)
);

reg ss_old_download;
always @(posedge clk_sys) ss_old_download <= ioctl_download;

savestate_dev #("rtl/savestate_rom.mif") savestate_dev
(
	.clk_sys(clk_sys),
	.reset(reset),
	.new_game(ss_old_download & ~ioctl_download),
	.game_load(ioctl_download & ((ioctl_index[4:0] == 2) | (ioctl_index[4:0] == 4))),
	.ioctl_wr(ioctl_wr),
	.ioctl_dout(ioctl_dout),
	.other_image(|img_mounted[1:0]),

	.ps2_key(ps2_key),
	.ps2_key_kbd(ss_ps2_key),
	.joy0(joy0_hps),
	.joy1(joy1_hps),
	.joy_block(ss_joy_block),

	.m1(m1),
	.cpu_din(cpu_din),
	.ce_cpu_p(ce_cpu_p),
	.cpu_n(cpu_n),
	.cpu_en(cpu_en),
	.cpu_halted(~nHALT),
	.no_stop(NMI | trdos_en | plusd_mem | mf128_mem | mmc_rom_en | mmc_ram_en | shadow_rom | (scorp & scorp_1ffd[1])),
	.stop_req(ss_stop_req),
	.stopped(ss_stopped),
	.freezing(ss_freezing),

	.cpu_reg(cpu_reg),
	.cpu_reset(ss_cpu_reset),
	.dir(ss_dir),
	.dir_set(ss_dir_set),

	.border(border_color),
	.ear(ear_out),
	.mic(mic_out),
	.port_7ffd(page_reg),
	.port_1ffd(scorp ? scorp_1ffd : page_reg_plus3),
	.arch({cur_mode, p3_tim ? 2'd1 : status[65:64]}),
	.issue2(~status[7]),
	.set_ports(ss_set_ports),
	.new_border(ss_new_border),
	.new_ear(ss_new_ear),
	.new_mic(ss_new_mic),
	.new_7ffd(ss_new_7ffd),
	.new_1ffd(ss_new_1ffd),
	.rtc(ss_rtc),
	.timestamp(ss_timestamp),
	.nINT(nINT),

	.aud_reset(aud_reset),
	.psg_bdir(psg_we),
	.psg_bc(addr[14]),
	.psg_di(cpu_dout),

	.addr(addr),
	.cpu_dout(cpu_dout),
	.nMREQ(nMREQ),
	.nIORQ(nIORQ),
	.nRD(nRD),
	.nWR(nWR),
	.nM1(nM1),
	.active(ss_active),
	.bank(ss_bank),
	.dout_en(ss_dout_en),
	.dout(ss_dout),

	.vram_addr(vram_addr[12:0]),
	.vram_q(vram_dout),
	.ula_q(ss_ula_q),
	.border_in(border_color),
	.ula_border(ss_ula_border),

	.img_mounted(img_mounted[2]),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba(sd_lba_ss),
	.sd_blk_cnt(sd_blk_cnt_ss),
	.sd_rd(sd_rd_ss),
	.sd_wr(sd_wr_ss),
	.sd_ack(sd_ack[2]),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din_ss),
	.sd_buff_wr(sd_buff_wr)
);

endmodule
