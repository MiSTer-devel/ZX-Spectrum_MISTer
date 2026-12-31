// Beta Disk (TR-DOS) floppy controller of the core: the VG93 model with a virtual drive.
//
// The glue is the one of the Pentagon 1024zp Beta Disk (see rtl/vg93): HLD of the controller is READY and the drive
// select enable, the HLT bit of the system register pulls /IP low while it is 0. The CPU side is that of
// wd1793.sv: the core decodes the ports, this module gets the chip register accesses and the writes of the system
// register (#FF); the read of the system register is {INTRQ, DRQ} at the core.
module bdi_vg93
#(
	parameter CLK_DIV = 56            // clk / (2 x CLK_DIV) = 1 MHz: 56 for clk = 112 MHz
)
(
	input         clk,
	input         reset,

	input         io_en,              // access to the controller registers (a port #1F #3F #5F #7F)
	input         rd,
	input         wr,
	input   [1:0] addr,
	input   [7:0] din,
	output  [7:0] dout,
	input         sys_wr,             // write to the system register (#FF), din holds the value
	output        drq,
	output        intrq,
	output        hold,               // hold the CPU (WAIT): the next access is too early for the controller

	// image
	input         img_mounted,
	input  [19:0] img_size,
	input         img_ro,
	input         layout,
	output [31:0] sd_lba,
	output        sd_rd,
	output        sd_wr,
	input         sd_ack,
	input   [8:0] sd_buff_addr,
	input   [7:0] sd_buff_dout,
	output  [7:0] sd_buff_din,
	input         sd_buff_wr,

	output        ready               // a disk is in the drive and selected
);

// CLK of the controller
reg [5:0] cdiv;
reg       clk1;
always @(posedge clk) begin
	if (cdiv == CLK_DIV - 1) begin cdiv <= 0; clk1 <= ~clk1; end
	else cdiv <= cdiv + 1'd1;
end

// system register: 1..0 drive, 2 /MR, 3 HLT, 4 side (0 = side 1)
reg [4:0] sysreg;
always @(posedge clk) begin
	if (reset) sysreg <= 0;
	else if (sys_wr) sysreg <= din[4:0];
end


wire        rclk, rawread_n, ip_n, tr00_n, wprt_n, loaded;
wire        vg_step, vg_dirc, vg_wg, vg_wd, vg_hld;
wire        vg_early, vg_late, vg_tg43;
wire  [7:0] dal_out;
wire        dal_oe;

wire        sel = (sysreg[1:0] == 2'd0);

vg93_top fdc
(
	.SYSCLK(clk),
	.CLK(clk1),
	.MR_n(sysreg[2] & ~reset),
	.CS_n(~(io_en & ~hold)),
	.RE_n(~rd),
	.WE_n(~wr),
	.A(addr),
	.DAL_IN(din),
	.DAL_OUT(dal_out),
	.DAL_OE(dal_oe),
	.DRQ(drq),
	.INTRQ(intrq),
	.STEP(vg_step),
	.DIRC(vg_dirc),
	.EARLY(vg_early),
	.LATE(vg_late),
	.HLD(vg_hld),
	.TG43(vg_tg43),
	.WG(vg_wg),
	.WD(vg_wd),
	.RCLK(rclk),
	.RAWREAD_n(rawread_n),
	.READY(vg_hld & loaded & sel),
	.TR00_n(tr00_n),
	.IP_n(ip_n & sysreg[3]),
	.WPRT_n(wprt_n),
	.HLT(sysreg[3])
);

assign dout  = dal_out;
assign ready = loaded & sel;

// the drive wires go through flip-flops: WD of the model is combinational
reg step_r, dirc_r, wg_r, wd_r;
always @(posedge clk) begin
	step_r <= vg_step;
	dirc_r <= vg_dirc;
	wg_r   <= vg_wg;
	wd_r   <= vg_wd & vg_wg;
end

fdd_drive drive
(
	.clk(clk),
	.reset(reset),
	.clk1(clk1),
	.step(step_r & sel),
	.dirc(dirc_r),
	.wg(wg_r & sel),
	.wd(wd_r & sel),
	.side1(~sysreg[4]),
	.rclk(rclk),
	.rawread_n(rawread_n),
	.ip_n(ip_n),
	.tr00_n(tr00_n),
	.wprt_n(wprt_n),
	.loaded(loaded),
	.img_mounted(img_mounted),
	.img_size(img_size),
	.img_ro(img_ro),
	.layout(layout),
	.sd_lba(sd_lba),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr)
);

// two accesses to the registers of the chip go through one input latch: keep them 9 us apart
reg [10:0] gap;
reg        acc_d;
wire       acc = io_en & (rd | wr);
always @(posedge clk) begin
	acc_d <= acc;
	if (reset) gap <= 0;
	else if (acc_d & ~acc) gap <= 11'd1008;          // 9 us at 112 MHz
	else if (gap != 0) gap <= gap - 1'd1;
end
assign hold = acc & (gap != 0);

endmodule
