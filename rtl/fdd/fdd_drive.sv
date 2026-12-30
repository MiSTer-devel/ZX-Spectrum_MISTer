// Virtual 3.5" floppy drive with an ideal data separator for the VG93 model (rtl/vg93).
//
// The disk is a .TRD style image on the SD card (16 sectors of 256 bytes per track, track-interleaved sides, or the
// side-major layout). The track under the head (track and side as selected by the controller) is built in a track RAM
// as the bytes of a TR-DOS formatted track with their clock marks, turned at 300 rpm and played as MFM flux
// transitions: RCLK toggles every cell (2 us), a RAWREAD pulse sits in the middle of a cell that carries a 1.
// The write stream of the controller (WG, WD) is decoded back into the track RAM; a track written to is parsed into
// sectors (ID field with N = 1, data field after it) and the changed sectors go back to the SD card as 512 byte
// blocks.
//
// The time base is the CLK of the controller (1 MHz): a cell is two CLK periods, a byte 16 cells (32 us), a track
// TLEN bytes (6250: 200 ms).
module fdd_drive
(
	input         clk,            // system clock
	input         reset,
	input         clk1,           // CLK of the controller, 1 MHz square wave

	// drive lines
	input         step,           // step pulse (registered, active high)
	input         dirc,           // 1: towards the centre (track number grows)
	input         wg,             // write gate
	input         wd,             // write data, a pulse per flux transition (registered, active high)
	input         side1,          // 1: side 1
	output        rclk,
	output        rawread_n,
	output        ip_n,
	output        tr00_n,
	output        wprt_n,
	output        loaded,         // a disk is in the drive

	// image on the SD card
	input         img_mounted,
	input  [19:0] img_size,
	input         img_ro,
	input         layout,         // 0: track-side-sector, 1: side-track-sector
	output [31:0] sd_lba,
	output reg    sd_rd,
	output reg    sd_wr,
	input         sd_ack,
	input   [8:0] sd_buff_addr,
	input   [7:0] sd_buff_dout,
	output  [7:0] sd_buff_din,
	input         sd_buff_wr
);

localparam TLEN      = 6250;          // bytes per revolution
localparam SEC_LEN   = 388;           // bytes per sector (TR-DOS layout), 16 x 388 = 6208, 42 bytes of end gap
localparam DATA_OFF  = 70;            // the first data byte inside a sector
localparam IP_BYTES  = 125;           // index pulse 4 ms
localparam MAX_TRK   = 83;
localparam SETTLE    = 4000;          // head settle after the last step, ticks (us)
localparam FLUSH_IDLE = 20000;        // flush a written track 20 ms after the last write

// calibration of the write decoder (see tb_fdd_drive)
parameter  WSH = 0;                   // ticks added to the pulse time before it is cut into cells
parameter  WK  = 0;                   // ticks from the write gate to the first cell of the first byte
parameter  WRND = 8;                  // cells added to the rotation position before it is rounded to a byte

function [15:0] crc16b(input [15:0] c, input [7:0] d);
	integer i;
	reg [15:0] r;
	begin
		r = c ^ {d, 8'h00};
		for (i = 0; i < 8; i = i + 1) r = r[15] ? {r[14:0], 1'b0} ^ 16'h1021 : {r[14:0], 1'b0};
		crc16b = r;
	end
endfunction

// state of the CRC after A1 A1 A1 FB
localparam [15:0] CRC_DAM = crc16b(crc16b(crc16b(crc16b(16'hFFFF, 8'hA1), 8'hA1), 8'hA1), 8'hFB);

////////////////////////////////////////////////////////////////////////////
// time base

reg clk1_d;
always @(posedge clk) clk1_d <= clk1;
wire tick = clk1 & ~clk1_d;                  // every CLK period, 1 us

reg cph;                                     // 1: the next tick starts a cell
reg rclk_r;
always @(posedge clk) begin
	if (reset) begin
		cph <= 0;
		rclk_r <= 0;
	end else if (tick) begin
		cph <= ~cph;
		if (cph) rclk_r <= ~rclk_r;
	end
end
wire cell_start = tick & cph;
wire cell_mid   = tick & ~cph;
assign rclk = rclk_r;

////////////////////////////////////////////////////////////////////////////
// RAMs: the track {dirty, mark[1:0], data[7:0]} (mark 1 = A1 with a missing clock, 2 = C2), the SD block

(* ramstyle = "no_rw_check, M10K" *) reg [10:0] trk_ram[0:8191];

reg  [12:0] a_addr;
reg  [10:0] a_d;
reg         a_we;
reg  [10:0] a_q;
always @(posedge clk) begin
	if (a_we) trk_ram[a_addr] <= a_d;
	a_q <= trk_ram[a_addr];
end

reg  [12:0] b_addr;
reg  [10:0] b_d;
reg         b_we;
reg  [10:0] b_q;
always @(posedge clk) begin
	if (b_we) trk_ram[b_addr] <= b_d;
	b_q <= trk_ram[b_addr];
end

(* ramstyle = "no_rw_check, M10K" *) reg [7:0] sd_ram[0:511];
reg [7:0] sd_buff_din_r;
always @(posedge clk) begin
	if (sd_buff_wr & sd_ack) sd_ram[sd_buff_addr] <= sd_buff_dout;
	sd_buff_din_r <= sd_ram[sd_buff_addr];
end
assign sd_buff_din = sd_buff_din_r;

reg [8:0] c_addr;
reg [7:0] c_d;
reg       c_we;
reg [7:0] c_q;
always @(posedge clk) begin
	if (c_we) sd_ram[c_addr] <= c_d;
	c_q <= sd_ram[c_addr];
end

////////////////////////////////////////////////////////////////////////////
// the disk and the head

reg         has_disk, ro, lay;
reg  [19:0] disk_size;
reg   [6:0] trk;
reg         old_mounted;
wire        mount = old_mounted & ~img_mounted;

reg         step_d;
always @(posedge clk) begin
	old_mounted <= img_mounted;
	step_d <= step;

	if (reset) begin
		trk      <= 0;
		has_disk <= 0;
	end

	if (mount) begin
		disk_size <= img_size;
		has_disk  <= |img_size;
		ro        <= img_ro;
		lay       <= layout;
	end

	if (step & ~step_d) begin
		if (dirc) begin if (trk < MAX_TRK) trk <= trk + 1'd1; end
		else if (trk != 0) trk <= trk - 1'd1;
	end
end

assign tr00_n = (trk != 0);
assign wprt_n = ~(ro | ~has_disk);
assign loaded = has_disk;

// the head has stopped: the track RAM is loaded after it
reg [15:0] settle_cnt;
reg  [6:0] trk_old;
reg        side_old;
always @(posedge clk) begin
	trk_old  <= trk;
	side_old <= side1;
	if (trk_old != trk || side_old != side1 || mount) settle_cnt <= SETTLE;
	else if (tick && settle_cnt != 0) settle_cnt <= settle_cnt - 1'd1;
end
wire head_still = (settle_cnt == 0);

////////////////////////////////////////////////////////////////////////////
// controller of the track RAM: load and flush

typedef enum logic [4:0] {
	S_IDLE,
	S_SKEL,
	S_RD, S_RD1, S_RD2,
	S_CP, S_CP1, S_CP2, S_CP3, S_CP4, S_CP5,
	S_SC, S_SC1, S_SC2,
	S_FB, S_FB1, S_FB2, S_FB3, S_FB4, S_FB5, S_FB6, S_FB7, S_FB8, S_FB9
} st_t;
st_t st;

reg         trk_ok;                          // the track RAM holds the track at (ld_trk, ld_side)
reg         blank;                           // the track is outside the image
reg   [6:0] ld_trk;
reg         ld_side;
reg         dirty;                           // the track RAM has been written to
reg         wr_flag;                         // written during the flush
reg         flush_move;                      // flush because the head has left the track
reg         wr_store;                        // from the decoder: a byte has been stored
reg  [14:0] idle_cnt;

// the track number written into the ID fields of the last formatted track of each side: kept like the real disk keeps
// it on the track (TR-DOS probes for a second side by formatting side 1 with a track number that differs from the
// physical one and reading it back); it is lost when the image is changed
reg         ov_v [0:1];
reg   [6:0] ov_t [0:1];
reg   [7:0] ov_c [0:1];
reg         got_c;
reg   [7:0] first_c;
wire        ov_use = ov_v[ld_side] && (ov_t[ld_side] == ld_trk);

wire want_ok = trk_ok & (ld_trk == trk) & (ld_side == side1);

reg  [12:0] pos;
reg   [8:0] off;
reg   [3:0] sec;
reg  [15:0] crc;
reg   [2:0] blk;
reg         half;
reg   [8:0] j;
reg  [31:0] lba_r;
assign sd_lba = lba_r;

// the skeleton byte at (sec, off)
reg  [10:0] sk;
always @* begin
	sk = 11'd0;
	if (pos >= 16 * SEC_LEN) sk[7:0] = 8'h4E;
	else begin
		if      (off <  10) sk[7:0] = 8'h4E;
		else if (off <  22) sk[7:0] = 8'h00;
		else if (off <  25) begin sk[7:0] = 8'hA1; sk[9:8] = 2'd1; end
		else if (off == 25) sk[7:0] = 8'hFE;
		else if (off == 26) sk[7:0] = ov_use ? ov_c[ld_side] : {1'b0, ld_trk};
		else if (off == 27) sk[7:0] = 8'h00;
		else if (off == 28) sk[7:0] = {4'd0, sec} + 8'd1;
		else if (off == 29) sk[7:0] = 8'h01;
		else if (off == 30) sk[7:0] = crc[15:8];
		else if (off == 31) sk[7:0] = crc[7:0];
		else if (off <  54) sk[7:0] = 8'h4E;
		else if (off <  66) sk[7:0] = 8'h00;
		else if (off <  69) begin sk[7:0] = 8'hA1; sk[9:8] = 2'd1; end
		else if (off == 69) sk[7:0] = 8'hFB;
		else if (off < 328) sk[7:0] = 8'h00;
		else                sk[7:0] = 8'h4E;
	end
end

// where the track is on the SD card
wire [19:0] half_sz   = {1'b0, disk_size[19:1]};
wire [19:0] lba_trk   = lay ? ((ld_side ? (half_sz >> 9) : 20'd0) + {ld_trk, 3'b000}) : {10'd0, ld_trk, ld_side, 3'b000};
wire        in_image  = {1'b0, lba_trk} < ({1'b0, disk_size[19:9]} + {20'd0, |disk_size[8:0]});

// the sectors found when parsing the track
reg [12:0] tbl_pos[0:15];
reg [15:0] tbl_ok;
reg [15:0] tbl_dirty;

reg  [2:0] a1cnt;
reg  [1:0] ps;                    // 0: hunt for FE, 1: ID bytes, 2: wait for the data mark, 3: data
reg  [2:0] idn;
reg  [7:0] id_r, id_n;
reg  [7:0] gap;
reg  [8:0] dcnt;
reg  [3:0] data_sec;
reg        data_ok;
reg        data_dirty;

wire [10:0] bq = b_q;

always @(posedge clk) begin
	b_we <= 0;
	c_we <= 0;

	if (wg) idle_cnt <= FLUSH_IDLE;
	else if (tick && idle_cnt != 0) idle_cnt <= idle_cnt - 1'd1;

	if (reset | mount) begin
		st      <= S_IDLE;
		sd_rd   <= 0;
		sd_wr   <= 0;
		trk_ok  <= 0;
		dirty   <= 0;
		blank   <= 0;
		ld_trk  <= 0;
		ld_side <= 0;
		ov_v[0] <= 0;
		ov_v[1] <= 0;
	end else case (st)
	S_IDLE: if (has_disk) begin
		if (!want_ok && head_still) begin
			if (dirty & trk_ok & ~ro) begin
				flush_move <= 1;
				st <= S_SC;
				pos <= 0; a1cnt <= 0; ps <= 0; tbl_ok <= 0; tbl_dirty <= 0; gap <= 0; wr_flag <= 0;
			end else begin
				trk_ok  <= 0;
				dirty   <= 0;
				ld_trk  <= trk;
				ld_side <= side1;
				st      <= S_SKEL;
				pos <= 0; off <= 0; sec <= 0;
			end
		end
		else if (dirty && trk_ok && !ro && !wg && idle_cnt == 0) begin
			flush_move <= 0;
			st <= S_SC;
			pos <= 0; a1cnt <= 0; ps <= 0; tbl_ok <= 0; tbl_dirty <= 0; gap <= 0; wr_flag <= 0;
		end
	end

	// ---- the skeleton of the track: gaps, ID fields with their CRC, empty data fields
	S_SKEL: begin
		b_addr <= pos;
		b_d    <= sk;
		b_we   <= 1;
		if (pos < 16 * SEC_LEN) begin
			if (off >= 22 && off <= 29) crc <= crc16b(off == 22 ? 16'hFFFF : crc, sk[7:0]);
			if (off == SEC_LEN - 1) begin off <= 0; sec <= sec + 1'd1; end
			else off <= off + 1'd1;
		end
		if (pos == TLEN - 1) begin
			blk <= 0;
			if (in_image) st <= S_RD;
			else begin blank <= 1; trk_ok <= 1; st <= S_IDLE; end
		end else pos <= pos + 1'd1;
	end

	// ---- the 8 blocks of the track
	S_RD: begin
		lba_r <= {12'd0, lba_trk} + blk;
		sd_rd <= 1;
		st <= S_RD1;
	end
	S_RD1: if (sd_ack) begin
		sd_rd <= 0;
		st <= S_RD2;
	end
	S_RD2: if (!sd_ack) begin
		half <= 0;
		j <= 0;
		crc <= CRC_DAM;
		st <= S_CP;
	end

	// ---- the two sectors of the block into the track RAM, with the CRC of the data field
	S_CP: begin
		c_addr <= {half, j[7:0]};
		st <= S_CP1;
	end
	S_CP1: st <= S_CP2;
	S_CP2: begin
		b_addr <= {blk, half} * SEC_LEN + DATA_OFF + j[8:0];
		b_d    <= {3'b000, c_q};
		b_we   <= 1;
		crc    <= crc16b(crc, c_q);
		st <= S_CP3;
	end
	S_CP3: begin
		if (j[7:0] == 8'hFF) begin
			b_addr <= {blk, half} * SEC_LEN + DATA_OFF + 256;
			b_d    <= {3'b000, crc[15:8]};
			b_we   <= 1;
			st <= S_CP4;
		end else begin
			j <= j + 1'd1;
			st <= S_CP;
		end
	end
	S_CP4: begin
		b_addr <= {blk, half} * SEC_LEN + DATA_OFF + 257;
		b_d    <= {3'b000, crc[7:0]};
		b_we   <= 1;
		st <= S_CP5;
	end
	S_CP5: begin
		crc <= CRC_DAM;
		j <= 0;
		if (!half) begin
			half <= 1;
			st <= S_CP;
		end else if (blk == 7) begin
			blank  <= 0;
			trk_ok <= 1;
			st <= S_IDLE;
		end else begin
			blk  <= blk + 1'd1;
			st <= S_RD;
		end
	end

	// ---- parse the track into the table of sectors
	S_SC: begin
		if (pos == 0) got_c <= 0;
		b_addr <= pos;
		st <= S_SC1;
	end
	S_SC1: st <= S_SC2;
	S_SC2: begin
		case (ps)
		0: begin
			if (bq[9:8] == 2'd1) begin
				if (a1cnt != 3'd3) a1cnt <= a1cnt + 1'd1;
			end else begin
				if (a1cnt == 3'd3 && bq[9:8] == 0 && bq[7:0] == 8'hFE) begin ps <= 1; idn <= 0; end
				a1cnt <= 0;
			end
		end
		1: begin
			idn <= idn + 1'd1;
			if (idn == 0 && !got_c) begin got_c <= 1; first_c <= bq[7:0]; end
			if (idn == 2) id_r <= bq[7:0];
			if (idn == 3) id_n <= bq[7:0];
			if (idn == 5) begin ps <= 2; gap <= 0; a1cnt <= 0; end
		end
		2: begin
			gap <= gap + 1'd1;
			if (gap > 60) ps <= 0;
			if (bq[9:8] == 2'd1) begin
				if (a1cnt != 3'd3) a1cnt <= a1cnt + 1'd1;
			end else begin
				if (a1cnt == 3'd3 && bq[9:8] == 0) begin
					if (bq[7:0] >= 8'hF8 && bq[7:0] <= 8'hFB) begin
						ps <= 3;
						dcnt <= 0;
						data_ok    <= (id_n == 8'd1) && (id_r >= 8'd1) && (id_r <= 8'd16);
						data_sec   <= id_r[3:0] - 1'd1;
						data_dirty <= 0;
						if ((id_n == 8'd1) && (id_r >= 8'd1) && (id_r <= 8'd16)) tbl_pos[id_r[3:0] - 1'd1] <= pos + 1'd1;
					end else if (bq[7:0] == 8'hFE) begin ps <= 1; idn <= 0; end
				end
				a1cnt <= 0;
			end
		end
		3: begin
			dcnt <= dcnt + 1'd1;
			if (bq[10]) data_dirty <= 1;
			if (dcnt == 255) begin
				ps <= 0;
				a1cnt <= 0;
				if (data_ok) begin
					tbl_ok[data_sec]    <= 1;
					tbl_dirty[data_sec] <= data_dirty | bq[10];
				end
			end
		end
		endcase
		if (pos == TLEN - 1) begin
			blk <= 0;
			st <= S_FB;
		end else begin
			pos <= pos + 1'd1;
			st <= S_SC;
		end
	end

	// ---- write back the blocks with changed sectors
	S_FB: begin
		half <= 0;
		j <= 0;
		if (!tbl_dirty[{blk, 1'b0}] && !tbl_dirty[{blk, 1'b1}]) begin
			if (blk == 7) st <= S_FB9;
			else blk <= blk + 1'd1;
		end
		else if (tbl_ok[{blk, 1'b0}] && tbl_ok[{blk, 1'b1}]) begin
			st <= S_FB3;
		end else begin
			lba_r <= {12'd0, lba_trk} + blk;
			sd_rd <= 1;
			st <= S_FB1;
		end
	end
	S_FB1: if (sd_ack) begin sd_rd <= 0; st <= S_FB2; end
	S_FB2: if (!sd_ack) st <= S_FB3;
	// the sectors that are in the track RAM go into the block
	S_FB3: begin
		if (!tbl_ok[{blk, half}]) begin
			half <= ~half;
			j <= 0;
			if (half) st <= S_FB7;
		end else begin
			b_addr <= tbl_pos[{blk, half}] + j[7:0];
			st <= S_FB4;
		end
	end
	S_FB4: st <= S_FB5;
	S_FB5: begin
		c_addr <= {half, j[7:0]};
		c_d    <= bq[7:0];
		c_we   <= 1;
		b_addr <= tbl_pos[{blk, half}] + j[7:0];
		b_d    <= {1'b0, bq[9:0]};
		b_we   <= 1;
		if (j[7:0] == 8'hFF) begin
			j <= 0;
			half <= ~half;
			if (half) st <= S_FB7; else st <= S_FB3;
		end else begin
			j <= j + 1'd1;
			st <= S_FB3;
		end
	end
	S_FB7: begin
		lba_r <= {12'd0, lba_trk} + blk;
		sd_wr <= 1;
		st <= S_FB8;
	end
	S_FB8: if (sd_ack) begin sd_wr <= 0; st <= S_FB6; end
	S_FB6: if (!sd_ack) begin
		if (blk == 7) st <= S_FB9;
		else begin blk <= blk + 1'd1; st <= S_FB; end
	end
	S_FB9: begin
		if (got_c) begin
			ov_v[ld_side] <= (first_c != {1'b0, ld_trk});
			ov_t[ld_side] <= ld_trk;
			ov_c[ld_side] <= first_c;
		end
		dirty <= wr_flag;                  // a write during the flush leaves the track dirty
		if (flush_move) trk_ok <= 0;
		st <= S_IDLE;
	end
	default: st <= S_IDLE;
	endcase

	if (wr_store) begin
		dirty   <= 1;
		wr_flag <= 1;
	end
end

////////////////////////////////////////////////////////////////////////////
// rotation: the read stream

reg [12:0] bpos;                 // the byte under the head
reg  [3:0] cellno;
reg [15:0] cur;                  // channel word of the byte
reg        prevbit;              // last data bit of the previous byte
reg  [2:0] bph;                  // after a byte boundary
reg        started;
reg  [1:0] init;
reg        pulse;
reg  [3:0] pcnt;

wire [12:0] bnext = (bpos == TLEN - 1) ? 13'd0 : bpos + 1'd1;

function [15:0] mfm(input [10:0] w, input p);
	mfm = (w[9:8] == 2'd1) ? 16'h4489 :
	      (w[9:8] == 2'd2) ? 16'h5224 :
	      { ~(p    | w[7]), w[7], ~(w[7] | w[6]), w[6], ~(w[6] | w[5]), w[5], ~(w[5] | w[4]), w[4],
	        ~(w[4] | w[3]), w[3], ~(w[3] | w[2]), w[2], ~(w[2] | w[1]), w[1], ~(w[1] | w[0]), w[0] };
endfunction
function last_bit(input [10:0] w);
	last_bit = (w[9:8] == 2'd1) ? 1'b1 : (w[9:8] == 2'd2) ? 1'b0 : w[0];
endfunction

assign rawread_n = ~pulse;
assign ip_n      = ~(want_ok & started & (bpos < IP_BYTES));

// the decoded bytes wait in two places for the port A
reg        f0_v, f1_v;
reg [12:0] f0_p, f1_p;
reg [10:0] f0_d, f1_d;
reg        f_push;
reg [12:0] f_pp;
reg [10:0] f_pd;

always @(posedge clk) begin
	a_we     <= 0;
	wr_store <= 0;

	// the decoder pushes a byte
	if (f_push) begin
		if (!f0_v) begin f0_v <= 1; f0_p <= f_pp; f0_d <= f_pd; end
		else begin f1_v <= 1; f1_p <= f_pp; f1_d <= f_pd; end
	end

	if (reset | ~want_ok) begin
		bpos    <= 0;
		cellno  <= 0;
		bph     <= 0;
		pulse   <= 0;
		started <= 0;
		init    <= 0;
		f0_v    <= 0;
		f1_v    <= 0;
	end else begin
		if (!started) begin
			// first byte: a_addr = 0, then the cell clock runs
			case (init)
			0: begin a_addr <= 0; init <= 1; end
			1: init <= 2;
			2: begin
				cur     <= mfm(a_q, 1'b0);
				prevbit <= last_bit(a_q);
				a_addr  <= 13'd1;
				cellno  <= 0;
				started <= 1;
			end
			endcase
		end else begin
			if (cell_start) begin
				cellno <= cellno + 1'd1;
				if (cellno == 15) begin
					bpos    <= bnext;
					cur     <= mfm(a_q, prevbit);
					prevbit <= last_bit(a_q);
					bph     <= 1;
				end else cur <= {cur[14:0], 1'b0};
			end
			if (bph != 0) begin
				bph <= bph + 1'd1;
				if (bph == 1) begin
					if (f0_v) begin
						a_addr <= f0_p;
						a_d    <= f0_d;
						a_we   <= 1;
						wr_store <= 1;
						f0_v <= f1_v;
						f0_p <= f1_p;
						f0_d <= f1_d;
						f1_v <= 0;
					end
				end
				if (bph == 2) a_addr <= bnext;
				if (bph == 3) bph <= 0;
			end
			if (cell_mid && cur[15] && !blank) begin
				pulse <= 1;
				pcnt  <= 0;
			end
			if (pulse) begin
				pcnt <= pcnt + 1'd1;
				if (pcnt == 15) pulse <= 0;
			end
		end
	end
end

////////////////////////////////////////////////////////////////////////////
// write decoder: the pulses of WD into bytes

reg        wg_d, wd_d;
reg [18:0] wtick;                // ticks since the write gate
reg        wlive;                // the session has begun
reg [12:0] wpos0;                // track position of the first byte of the session
reg [15:0] wword;
reg [13:0] wbyte;                // the byte of the session that is being collected
wire       wg_rise = wg & ~wg_d;
wire       wg_fall = ~wg & wg_d;
wire       wd_rise = wd & ~wd_d;

wire [17:0] cells_now = {bpos, 4'b0000} + cellno + WRND;
wire [12:0] pos_rnd = cells_now[17:4];

wire signed [19:0] ct   = $signed({1'b0, wtick}) + WSH - WK;                  // ticks of the session from the first cell
wire        ct_neg      = ct[19];
wire [18:0] cidx        = ct[19:1];                                           // cell of the session
wire [13:0] cbyte       = cidx[17:4];
wire  [3:0] cbit        = cidx[3:0];

function [10:0] unmfm(input [15:0] w);
	unmfm = (w == 16'h4489) ? {1'b1, 2'd1, 8'hA1} :
	        (w == 16'h5224) ? {1'b1, 2'd2, 8'hC2} :
	        {1'b1, 2'd0, w[14], w[12], w[10], w[8], w[6], w[4], w[2], w[0]};
endfunction

always @(posedge clk) begin
	f_push <= 0;
	wg_d   <= wg;
	wd_d   <= wd;

	if (reset | ~want_ok) begin
		wlive <= 0;
	end else begin
		if (wg_rise) begin
			wlive <= 1;
			wtick <= 0;
			wpos0 <= (pos_rnd >= TLEN) ? pos_rnd - TLEN : pos_rnd;
			wword <= 0;
			wbyte <= 0;
		end
		if (wlive & wg) begin
			if (tick) wtick <= wtick + 1'd1;
			// the byte of the session moves on: store the finished one
			if (!ct_neg && cbyte != wbyte) begin
				f_push <= 1;
				f_pp   <= (wpos0 + wbyte >= TLEN) ? wpos0 + wbyte - TLEN : wpos0 + wbyte;
				f_pd   <= unmfm(wword);
				wword  <= 0;
				wbyte  <= wbyte + 1'd1;
			end
			if (wd_rise && !ct_neg && cbyte == wbyte) wword[15 - cbit] <= 1;
		end
		if (wg_fall) begin
			wlive <= 0;
			if (wlive && wword != 0) begin
				f_push <= 1;
				f_pp   <= (wpos0 + wbyte >= TLEN) ? wpos0 + wbyte - TLEN : wpos0 + wbyte;
				f_pd   <= unmfm(wword);
			end
		end
	end
end

endmodule
