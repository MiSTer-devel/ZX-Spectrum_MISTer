//
// tape.v
//
// tape implementation for the spectrum core for the MiST board
// http://code.google.com/p/mist-board/
//
// Copyright (c) 2014 Till Harbaum <till@harbaum.org>
//
// This source file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published
// by the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This source file is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
// This reads a CSW1 file as described here:
// http://ramsoft.bbk.org.omegahg.com/csw.html#CSW1FORMAT
//
////////////////////////////////////////////////////////////////////
//
// TAP format addition and turbo loading. Copyright (c) 2016 Sorgelig.
//

module tape 
(
	input         clk_sys,
	input         ce_half, // the logic steps on it
	input         ce,      // tape time, falls on ce_half

	input         mode48k,
	input         turbo,
	input         byte_wait,
	output reg    byte_ready,
	output  [7:0] dout,

	input         pause,
	input         prev,
	input         next,
	output reg    active,
	output reg    available,
	output reg    held,

	input         tape_ready,
	input   [1:0] tape_mode, //0 - TAP, 1 - CSW, 2 - TZX, 3 - PZX
	input  [24:0] tape_size,
	input         stdload,
	input         loader,
	input         req_hdr,

	output reg    audio_out,

	input         rd_en,
	output        rd,
	output reg [24:0] addr,
	input   [7:0] din
);

localparam  CLOCK = 32'd3500000;

reg         play_pause;
reg   [7:0] din_r;
wire        tzx_audio;
wire        tzx_req;
reg         tzx_ack;
wire        tzx_loop_start;
wire        tzx_loop_next;
wire        tzx_stop;
wire        tzx_stop48k;
wire        tzx_new_block;
reg         tzx_restart_block;
reg         tzx_skip_block;
wire        pzx_audio;
wire        pzx_req;
wire        pzx_stop;
wire        pzx_stop48k;
wire        pzx_new_block;

tzxplayer #(.TZX_MS(CLOCK/1000)) tzxplayer
(
	.clk(clk_sys),
	.clk_en(ce_half),
	.ce(ce),
	.tzx_req(tzx_req),
	.tzx_ack(tzx_ack),
	.loop_start(tzx_loop_start),
	.loop_next(tzx_loop_next),
	.stop(tzx_stop),
	.stop48k(tzx_stop48k),
	.restart_tape(~tape_ready || tape_mode != 2'b10),
	.restart_block(tzx_restart_block),
	.skip_block(tzx_skip_block),
	.new_block(tzx_new_block),
	.host_tap_in(din_r),
	.cass_read(tzx_audio),
	.cass_motor(!play_pause && tape_mode == 2'b10)
);

pzxplayer #(.PZX_MS(CLOCK/1000)) pzxplayer
(
	.clk(clk_sys),
	.clk_en(ce_half),
	.ce(ce),
	.pzx_req(pzx_req),
	.pzx_ack(tzx_ack),
	.stop(pzx_stop),
	.stop48k(pzx_stop48k),
	.restart_tape(~tape_ready || tape_mode != 2'b11),
	.restart_block(tzx_restart_block),
	.skip_block(tzx_skip_block),
	.new_block(pzx_new_block),
	.host_tap_in(din_r),
	.cass_read(pzx_audio),
	.cass_motor(!play_pause && tape_mode == 2'b11)
);

reg   [7:0] data;
reg         rd_req;

assign rd   = rd_req & rd_en;
assign dout = data;

reg  [24:0] read_cnt;
reg         read_done;
reg  [24:0] size;

// TAP pulse length less the time since the last edge (at least one tick)
function [12:0] tap_due(input [12:0] len, input [12:0] lag);
	tap_due = ({1'b0, len} > {1'b0, lag} + 14'd1) ? len - lag - 1'd1 : 13'd1;
endfunction

wire        plr_audio     = tape_mode[0] ? pzx_audio     : tzx_audio;
wire        plr_req       = tape_mode[0] ? pzx_req       : tzx_req;
wire        plr_stop      = tape_mode[0] ? pzx_stop      : tzx_stop;
wire        plr_stop48k   = tape_mode[0] ? pzx_stop48k   : tzx_stop48k;
wire        plr_new_block = tape_mode[0] ? pzx_new_block : tzx_new_block;

always @(posedge clk_sys) if(ce_half) begin
	reg old_pause, old_prev, old_next, old_ready, old_rden;

	reg [24:0] blk_list[128];
	reg [15:0] blocksz;
	reg  [5:0] hdrsz;
	reg [15:0] pilot;
	reg [12:0] tick;
	reg [12:0] tlag;
	reg  [7:0] state;
	reg [31:0] bitcnt;
	reg [31:0] timeout;
	reg [15:0] freq;
	reg  [2:0] reload32;
	reg [31:0] clk_play_cnt;
	reg [31:0] ncnt;
	reg        nvalid;
	reg        blk_type;
	reg        skip;
	reg        turboskip;
	reg        auto_blk;
	reg  [6:0] blk_num;
	reg        blk_pending;
	reg        old_stdload;
	reg        old_read_done;
	reg [24:0] tzx_loop_addr;

	old_rden <= rd_en;

	if(~rd_en) begin
		if(rd_req) begin
			if(old_rden) begin
				if(~read_done) begin
					din_r <= din;
					read_done <= 1;
				end
				rd_req <= 0;
			end
		end else begin
			rd_req <= ~read_done;
		end
	end

	active <= !play_pause && read_cnt && !(tape_mode == 2'b00 && state == 4 && !blocksz && blk_type);
	available <= |read_cnt;
	held <= play_pause & auto_blk;

	old_ready <= tape_ready;
	if(tape_ready & ~old_ready) begin
		read_cnt <= tape_size;
		addr <= 0;
		size <= tape_size;
		blk_list[0] <= tape_size;
		if((tape_mode == 2'b01) && tape_size) begin
			// CSW
			hdrsz <= 32;
			read_done <= 0;
		end
		if(tape_mode == 2'b10 && tape_size > 25'd10) begin
			blk_list[1] <= tape_size - 25'd10;
		end
		if(tape_mode == 2'b11) begin
			blk_list[1] <= tape_size;
		end
	end

	// supply TZX/PZX data
	old_read_done <= read_done;
	tzx_restart_block <= 0;
	if (tape_ready && tape_mode[1]) begin
		audio_out <= plr_audio;
		if((plr_stop | (mode48k & plr_stop48k)) & ~tzx_restart_block) play_pause <= 1;
		if(tzx_loop_start & ~tzx_restart_block) tzx_loop_addr <= addr;
		if(tzx_loop_next & ~tzx_restart_block) begin
			addr <= tzx_loop_addr;
			read_cnt <= read_cnt + (addr - tzx_loop_addr);
		end
		if(~old_read_done & read_done) begin
			tzx_ack <= plr_req;
			read_cnt <= read_cnt - 1'd1;
			addr <= addr + 1'b1;
		end else if (read_cnt && read_done && (plr_req ^ tzx_ack)) begin
			read_done <= 0;
		end

		if(plr_new_block & ~tzx_restart_block) begin
			blk_pending <= 0;
			if(blk_num != 7'd127) begin
				blk_num <= blk_num + 1'b1;
				blk_list[blk_num + 1'b1] <= read_cnt + (tape_mode[0] ? 25'd8 : 25'd1);
			end
		end

		old_prev <= prev;
		if(prev & ~old_prev) begin
			play_pause <= 0;
			if(blk_pending & (blk_num >= 1)) begin
				addr     <= size - blk_list[blk_num];
				read_cnt <= blk_list[blk_num];
				blk_num  <= blk_num - 1'b1;
			end else if(~blk_pending & (blk_num >= 2)) begin
				addr     <= size - blk_list[blk_num - 1'b1];
				read_cnt <= blk_list[blk_num - 1'b1];
				blk_num  <= blk_num - 2'd2;
			end else begin
				addr     <= size - blk_list[1];
				read_cnt <= blk_list[1];
				blk_num  <= 0;
			end
			blk_pending <= 1;
			tzx_restart_block <= 1;
			tzx_skip_block    <= 0;  // cancel any pending F3 skip on direction change
			rd_req    <= 0;
			read_done <= 0;
		end

		if(plr_new_block) tzx_skip_block <= 0;

		old_next <= next;
		if(next & ~old_next) begin
			play_pause     <= 0;
			tzx_skip_block <= 1;
		end
	end

	if(~tape_ready) begin
		old_stdload<= 0;
		read_cnt   <= 0;
		read_done  <= 1;
		play_pause <= 1;
		hdrsz    <= 0;
		state    <= 0;
		reload32 <= 0;
		bitcnt   <= 1;
		nvalid   <= 0;
		blk_type <= 0;
		skip     <= 0;
		turboskip <= 0;
		auto_blk <= 0;
		blk_list <= '{default:0};
		blk_num  <= 0;
		blk_pending <= 0;
		rd_req   <= 0;
		audio_out<= 1;
		tzx_skip_block <= 0;
	end else if(ce) begin

		old_stdload <= stdload;
		if((stdload | loader | turbo) & ~auto_blk) play_pause <= 0;

		old_pause <= pause;
		if(pause & ~old_pause & ~turbo) begin
			play_pause <= ~play_pause;
			auto_blk <= ~play_pause;
		end

		case (tape_mode)
		2'b00: begin // TAP file
			if(hdrsz && read_done) begin
				read_done <= 0;
				if(hdrsz == 2) blocksz[7:0] <= din_r;
					else blocksz[15:8] <= din_r;
				hdrsz <= hdrsz - 1'b1;
				read_cnt <= read_cnt - 1'b1;
				addr <= addr + 1'b1;
			end

			if(!play_pause & (read_cnt || state)) begin
				if(tick) begin
					tick <= tick - 1'b1;
					if(tick == 1) begin
						audio_out <= ~audio_out;
						tlag <= 0;
					end
				end else begin
					// time since the last edge, taken out of the next pulse
					if(~&tlag) tlag <= tlag + 1'd1;
					case(state)
						0: begin  //new block
								tlag  <= 0;
								hdrsz <= 2;
								read_done <= 0;
								pilot <= turbo ? 16'd20 : 16'd3220;
								timeout <= 3500000;
								state <= state + 1'b1;
							end
						1: begin  //tone
								if(skip) begin
									if(!hdrsz && read_done) begin
										blk_type <= din_r[7];
										state <= 4;
									end
								end else begin
									if(pilot) begin
										tick <= tap_due(2168, tlag);
										pilot <= pilot - 1'b1;
									end else begin
										blk_type <= din_r[7];
										if(~din_r[7] & ~turbo) pilot <= 4844;
										state <= state + 1'b1;
										if(req_hdr & (din_r != 0)) begin
											state <= 4;
											skip  <= 1;
										end
									end
								end
							end
						2: begin
								if(pilot) begin
									tick  <= tap_due(2168, tlag);
									pilot <= pilot - 1'b1;
								end else begin
									tick  <= tap_due(667, tlag);
									state <= state + 1'b1;
								end
							end
						3: begin
								tick <= tap_due(735, tlag);
								state <= state + 1'b1;
							end
						4: begin  //data
								if(blocksz) begin
									if(read_done) begin
										read_done <= 0;
										data <= din_r;
										read_cnt <= read_cnt - 1'b1;
										addr <= addr + 1'b1;
										bitcnt <= 8;
										if(skip || turboskip) begin
											blocksz <= blocksz - 1'b1;
											timeout <= 0;
										end else begin
											state <= state + 1'b1;
											if(turbo) state <= 7;
										end
									end
								end else begin
									turboskip <= 0;
									if(!read_cnt || !timeout) begin
										if(blk_type && read_cnt) begin
											blk_num <= blk_num + 1'b1;
											blk_list[blk_num + 1'b1] <= read_cnt;
											play_pause <= ~skip;
											auto_blk <= 0;
											skip <= 0;
										end
										blk_type <= 0;
										state <= 0;
									end else begin
										timeout <= timeout - 1'b1;
									end
								end
							end
						5: begin
								if(bitcnt) begin
									tick  <= tap_due(data[7] ? 13'd1710 : 13'd855, tlag);
									state <= state + 1'b1;
								end else begin
									blocksz <= blocksz - 1'b1;
									state <= state - 1'b1;
								end
							end
						6: begin
								tick   <= tap_due(data[7] ? 13'd1710 : 13'd855, tlag);
								data   <= {data[6:0], 1'b0};
								bitcnt <= bitcnt - 1'b1;
								state  <= state - 1'b1;
							end
						7: begin //turbo mode
								if(byte_wait) begin
									byte_ready <= 1;
									state <= state + 1'b1;
								end else if (!turbo) begin
									//skip to the block's end if the Speccy
									//already finished loading
									turboskip <= 1;
									blocksz <= blocksz - 1'b1;
									state <= 4;
								end
							end
						8: begin
								if(!byte_wait) begin
									byte_ready <= 0;
									blocksz <= blocksz - 1'b1;
									state <= 4;
								end
							end
						default:;
					endcase
				end
			end

			old_prev <= prev;
			if(prev & ~old_prev & ~turbo) begin 
				play_pause <= 0;
				auto_blk   <= 0;
				if((state>3) || !blk_num) begin
					read_cnt <= blk_list[blk_num];
					addr <= size - blk_list[blk_num];
				end else begin
					blk_num  <= blk_num - 1'b1;
					read_cnt <= blk_list[blk_num - 1'b1];
					addr <= size - blk_list[blk_num - 1'b1];
				end
				state <= 0;
				tick <= 0;
			end

			old_next <= next;
			if(next & ~old_next & ~turbo) begin 
				play_pause <= 0;
				auto_blk   <= 0;
				skip <= 1;
				tick <= 0;
			end
		end

		2'b01: begin // CSW file

			if(old_stdload & ~stdload) play_pause <= 1;

			if(hdrsz && read_done) begin
				if(hdrsz == 7) freq[ 7:0] <= din_r;
				if(hdrsz == 6) freq[15:8] <= din_r;
				read_done <= 0;
				read_cnt  <= read_cnt - 1'd1;
				addr <= addr + 1'b1;
				hdrsz <= hdrsz - 1'd1;
			end

			// fetch the next pulse while the current one plays
			if(!hdrsz && read_cnt && !nvalid && read_done) begin
				if(reload32 != 0) begin
					ncnt     <= {din_r, ncnt[31:8]};
					reload32 <= reload32 - 1'd1;
					if(reload32 == 1) nvalid <= 1;
				end
				else if(din_r != 0) begin
					ncnt   <= {24'd0, din_r};
					nvalid <= 1;
				end
				else reload32 <= 4;

				read_done <= 0;
				read_cnt  <= read_cnt - 1'd1;
				addr <= addr + 1'b1;
			end

			// the edge of the next pulse comes exactly when the current one ends
			if(!hdrsz && !play_pause) begin
				if(bitcnt) begin
					clk_play_cnt <= clk_play_cnt + freq;
					if(clk_play_cnt + freq >= CLOCK) begin
						clk_play_cnt <= clk_play_cnt + freq - CLOCK;
						bitcnt <= bitcnt - 1'd1;
						if(bitcnt == 1 && nvalid) begin
							bitcnt    <= ncnt;
							nvalid    <= 0;
							audio_out <= ~audio_out;
						end
					end
				end
				else if(nvalid) begin
					bitcnt    <= ncnt;
					nvalid    <= 0;
					audio_out <= ~audio_out;
				end
			end
		end

		default: ;

		endcase
	end
end

endmodule

//////////////////////////////////////////////////////////////////////////

module smart_tape
(
	input         reset,
	input         clk_sys,
	input         ce_half,
	input         ce,

	input         mode48k,
	output reg    turbo,
	input         pause,
	input         prev,
	input         next,

	output        led,
	output        active,
	output        available,
	output        held,

	input         buff_rd_en,
	output        buff_rd,
	output [24:0] buff_addr,
	input   [7:0] buff_din,

	input         ioctl_download,
	input   [1:0] tape_mode, // 0 - TAP, 1 - CSW, 2 - TZX, 3 - PZX
	input  [24:0] tape_size,
	input         req_hdr,

	output        audio_out,

	input  [15:0] addr,
	input         m1,
	input         ula_rd,
	input   [7:0] reg_b,
	input         rom_en,
	output        dout_en,
	output  [7:0] dout
);

wire tape_ld1 = ((addr >= 'h5CA) & (addr < 'h5D8) & rom_en & turbo);
wire tape_ld2 = ((addr >= 'h56C) & (addr < 'h58F) & rom_en & turbo);
reg [24:0] act_cnt;
reg  [7:0] tape_stub[14] = '{'h18, 'hFE, 'h2E, 'hFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

assign dout_en = tape_ld1 | tape_ld2;
assign dout    = tape_ld2 ? 8'h0 : tape_stub[addr - 16'h5CA];
assign led     = act_cnt[24] ? act_cnt[23:16] > act_cnt[7:0] : act_cnt[23:16] <= act_cnt[7:0];

always @(posedge clk_sys) if(active || ~(available ^ act_cnt[24]) || act_cnt[23:0]) act_cnt <= act_cnt + 1'd1;
wire [7:0] tape_dout;
reg  [1:0] tape_mode_reg;

wire byte_ready;
reg  byte_wait;
reg  stdload;
reg  stdhdr;
reg  tape_ready;

tape tape
(
	.*,
	.tape_mode(tape_mode_reg),
	.req_hdr(stdhdr),

	.addr(buff_addr),
	.din(buff_din),
	.dout(tape_dout),
	.rd_en(buff_rd_en),
	.rd(buff_rd)
);

reg  [8:0] ld_gap = '1;
reg  [7:0] ld_b;
reg  [3:0] ld_cnt;
wire       loader = (ld_cnt > 10) & ~&ld_gap;

always @(posedge clk_sys) begin
	reg old_m1;
	reg old_download;
	reg allow_turbo;
	reg old_ula_rd;

	old_m1 <= m1;

	if(m1 & ~old_m1) begin
		if((addr == 'h5ED) & rom_en) stdload <= 1;
		if((addr == 'h562) & rom_en) {turbo, stdhdr} <= {allow_turbo & available, req_hdr};
		if((addr >= 'h605) | (addr < 'h53F) | ~rom_en) {turbo, stdhdr, stdload} <= 0;

		if(tape_ld1 & (addr < 'h5CC)) begin
			byte_wait <= 1;
			tape_stub[3] <= tape_dout;
			if(byte_ready) tape_stub[1] <= 0;
		end else begin
			byte_wait <= 0;
		end
		if(!tape_ld1) tape_stub[1] <= 'hFE;
	end

	// Custom loader: ULA port reads less than ~500T apart with B stepping by one
	old_ula_rd <= ula_rd;
	if(ce & ~&ld_gap) ld_gap <= ld_gap + 1'd1;
	if(ula_rd & ~old_ula_rd) begin
		ld_gap <= 0;
		ld_b   <= reg_b;
		if(~&ld_gap & ((reg_b == ld_b + 1'd1) | (reg_b == ld_b - 1'd1))) begin
			if(~&ld_cnt) ld_cnt <= ld_cnt + 1'd1;
		end else begin
			ld_cnt <= 0;
		end
	end

	// the tape logic steps on ce_half: change its mode inputs on ce_half only
	if(ce_half) begin
		old_download <= ioctl_download;
		if(reset | (prev & next) | ioctl_download) {tape_ready, allow_turbo} <= 0;
		if(old_download & ~ioctl_download)         {tape_ready, allow_turbo, tape_mode_reg} <= {1'b1, ~stdload & !tape_mode, tape_mode};
	end
end

endmodule
