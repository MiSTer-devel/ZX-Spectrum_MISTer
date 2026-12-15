// Tape info over the picture: one row with format, state, block, time left and a progress bar.
// A header or a tape text alternates with the left part.

module tape_info
(
	input         clk_sys,

	input         dl,
	input   [1:0] dl_fmt,
	input         dl_wr,
	input  [24:0] dl_addr,
	input   [7:0] dl_data,

	input         ready,
	input   [1:0] fmt,            // 0 TAP, 1 CSW, 2 TZX, 3 PZX
	input         ce,
	input         playing,
	input         turbo,          // ROM loading
	input         key_prev,
	input         key_next,
	input  [24:0] size,
	input  [24:0] left,
	input   [6:0] nav_idx,        // TZX/PZX: navigable block (F2/F3)

	input         i_blk,
	input  [24:0] i_pos,          // TAP: block start
	input         i_len_we,
	input  [23:0] i_len,
	input         i_dat_we,
	input         i_txt_clr,
	input         i_txt_we,
	input   [7:0] i_byte,

	input   [1:0] mode,           // 0 while loading, 1 always, 2 never
	input         pos,            // 0 bottom border, 1 over the picture
	input   [8:0] vc_sys,

	input         clk_vid,
	input         ce_pix,
	input   [8:0] hc,
	input   [8:0] vc,
	input   [3:0] hdly,           // pixels the picture comes out late
	output reg    ov_on,
	output reg    ov_px
);

localparam F_TAP = 0, F_CSW = 1;

reg  [15:0] tbl [0:511];
reg  [15:0] tbl_q;
reg   [8:0] tbl_a;
reg   [9:0] tot = 0;
reg  [24:0] nxt;
reg   [7:0] lo;
reg         old_dl;
always @(posedge clk_sys) begin
	old_dl <= dl;
	if(dl & ~old_dl) begin tot <= 0; nxt <= 0; end
	else if(dl & dl_wr & (dl_fmt == F_TAP)) begin
		if(dl_addr == nxt) lo <= dl_data;
		if(dl_addr == nxt + 1'd1) begin
			if(~tot[9]) begin tbl[tot[8:0]] <= {dl_data, lo}; tot <= tot + 1'd1; end
			nxt <= nxt + 25'd2 + {dl_data, lo};
		end
	end
end
always @(posedge clk_sys) tbl_q <= tbl[tbl_a];

reg  [23:0] len, cnt;
reg   [7:0] flag;
reg   [1:0] htype;
reg         hdr;
reg   [5:0] tlen;
reg   [7:0] tb [0:31];
reg   [7:0] tb_q;
reg   [4:0] tb_a;
reg         tb_we;
reg   [4:0] tb_wa;
reg         started;
reg  [24:0] scan_pos;
reg         scan_req;
reg   [9:0] tap_idx = 0;
reg         old_ready;
wire        cap = i_dat_we && len == 19 && flag == 0 && cnt >= 2 && cnt <= 11;

always @(*) begin
	tb_we = cap || (i_txt_we && !tlen[5]);
	tb_wa = cap ? cnt[4:0] - 5'd2 : tlen[4:0];
end
always @(posedge clk_sys) begin
	if(tb_we) tb[tb_wa] <= i_byte;
	tb_q <= tb[tb_a];
end

always @(posedge clk_sys) begin
	old_ready <= ready;
	if(ready & ~old_ready) begin started <= 0; hdr <= 0; tlen <= 0; len <= 0; cnt <= 0; end
	if(playing) started <= 1;

	scan_req <= 0;
	if(i_blk) begin
		len <= 0; cnt <= 0;
		scan_pos <= i_pos; scan_req <= fmt == F_TAP;
	end
	if(i_len_we) len <= i_len;
	if(i_dat_we) begin
		if(cnt != len) cnt <= cnt + 1'd1;
		if(cnt == 0) flag <= i_byte;
		if(len == 19 && flag == 0 && cnt == 1) begin htype <= i_byte[1:0]; hdr <= 0; tlen <= 0; end
		if(len == 19 && flag == 0 && cnt == 11) hdr <= 1;
	end
	if(i_txt_clr) begin hdr <= 0; tlen <= 0; end
	if(i_txt_we && !tlen[5]) tlen <= tlen + 1'd1;
end

reg   [1:0] ss;
reg  [24:0] sum;
reg   [9:0] si;
always @(posedge clk_sys) begin
	case(ss)
		1: ss <= 2;
		2: if(sum >= scan_pos || si == tot) begin tap_idx <= si; ss <= 0; end
		   else begin sum <= sum + tbl_q + 2'd2; si <= si + 1'd1; tbl_a <= si[8:0] + 1'd1; ss <= 1; end
		default: ss <= 0;
	endcase
	if(scan_req) begin sum <= 0; si <= 0; tbl_a <= 0; ss <= 1; end
end

// progress and digits by repeated subtraction
reg  [23:0] bcd_n, bcd_t;
reg  [31:0] num;
reg  [24:0] den;
reg   [6:0] q;
reg   [6:0] pct_t;
reg  [23:0] cv;
reg   [2:0] cp;
reg   [3:0] dg;
reg  [23:0] cd;
reg   [2:0] cw;
reg   [2:0] as;

function [23:0] pw(input [2:0] k);
	case(k)
		0: pw = 100000; 1: pw = 10000; 2: pw = 1000; 3: pw = 100; 4: pw = 10; default: pw = 1;
	endcase
endfunction

wire [24:0] done = size - left;
wire  [9:0] n_shown = (fmt == F_TAP) ? ((tap_idx < tot) ? tap_idx + 1'd1 : tot) : (nav_idx == 0) ? 10'd1 : {3'd0, nav_idx};

always @(posedge clk_sys) begin
	case(as)
		0: begin num <= {1'b0, done, 6'd0} - {2'b00, done, 4'd0}; den <= size; q <= 0; as <= 1; end
		1: if(den != 0 && num >= den && q != 48) begin num <= num - den; q <= q + 1'd1; end
		   else begin pct_t <= q; cw <= 0; as <= 3; end
		3: begin
				cv <= {14'd0, cw[0] ? tot : n_shown};
				cp <= 0; dg <= 0; as <= 4;
			end
		4: if(cv >= pw(cp)) begin cv <= cv - pw(cp); dg <= dg + 1'd1; end
		   else begin
				cd <= {cd[19:0], dg}; dg <= 0;
				if(cp == 5) as <= 5; else cp <= cp + 1'd1;
			end
		5: begin
				if(cw[0]) bcd_t <= cd; else bcd_n <= cd;
				if(cw[0]) as <= 0; else begin cw <= cw + 1'd1; as <= 3; end
			end
		default: as <= 0;
	endcase
end

wire        eta_ok;
wire [15:0] eta;
wire  [9:0] blk_left = (fmt == F_TAP && tot > tap_idx + 1'd1) ? tot - tap_idx - 1'd1 : 10'd0;
tape_eta tape_eta(.clk(clk_sys), .clr(ready & ~old_ready), .ce(ce), .csw(fmt == F_CSW), .playing(playing), .turbo(turbo),
                  .left(left), .blk_left(blk_left), .vc(vc_sys), .ok(eta_ok), .mmss(eta));

// A picks each character's source, B reads the fixed texts and tb, C writes
reg   [4:0] col = 0;
reg   [7:0] sa;
wire  [7:0] sq;
reg   [1:0] src_a, src_b;         // 0 literal, 1 fixed texts, 2 tb
reg   [7:0] lit_a, lit_b;
reg   [4:0] wa_a, wa_b;
reg   [2:0] st;
reg   [7:0] alt = 0;              // frames; alt[7] shows the name or the notice
reg   [1:0] view;                 // 0 data, 1 name, 2 notice
reg         bar_on;

dpram #(.ADDRWIDTH(8), .MEM_INIT_FILE("rtl/tape_info_str.mif")) str
(
	.clock(clk_sys),
	.address_a(sa), .data_a(8'd0), .wren_a(1'b0), .q_a(sq),
	.address_b(8'd0), .data_b(8'd0), .wren_b(1'b0), .q_b()
);

wire        hint_go = ~started;
wire        hint_f1 = started & ~playing & (left != 0);

always @(*) begin
	if(playing) st = turbo ? 3'd1 : 3'd0;
	else if(left == 0) st = 3'd3;
	else if(~started) st = 3'd4;
	else st = 3'd2;
end

reg  [8:0] old_vc;
reg  [5:0] key_t = 0;
reg        key_n;
reg        old_kp, old_kn;
wire [7:0] icon = key_t ? (key_n ? 8'h84 : 8'h85) :
                  (st == 0) ? 8'h80 : (st == 1) ? 8'h81 : (st == 2) ? 8'h82 : 8'h83;
always @(posedge clk_sys) begin
	old_kp <= key_prev; old_kn <= key_next;
	if((key_prev & ~old_kp) | (key_next & ~old_kn)) begin key_t <= 6'd50; key_n <= key_next; end
	else if(vc_sys == 0 && old_vc != 0 && key_t) key_t <= key_t - 1'd1;
end

function [7:0] dch(input [23:0] b, input [2:0] k);   // digit k of 6, 0 the most significant
	dch = 8'h30 + b[{3'd5 - k, 2'b00} +: 4];
endfunction

function [3:0] etad(input [4:0] c);                  // MM:SS in columns 20-24
	case(c)
		20: etad = eta[15:12]; 21: etad = eta[11:8]; 23: etad = eta[7:4]; default: etad = eta[3:0];
	endcase
endfunction

reg  [7:0] scr [0:31];

always @(posedge clk_sys) begin
	view <= (key_t != 0) ? 2'd0 : (alt[7] & (hint_go | hint_f1)) ? 2'd2 : (alt[7] & (hdr | (tlen != 0))) ? 2'd1 : 2'd0;
	bar_on <= started | (view != 2);

	src_a <= 0; lit_a <= " "; sa <= 0; tb_a <= col;
	case(view)
		0: case(col)
				0,1,2:         begin src_a <= 1; sa <= {fmt, 2'b00} + col; end
				4,5,6,7,8:     begin src_a <= 1; sa <= 8'h10 + {st, 3'b000} + col - 3'd4; end
				10:            lit_a <= icon;
				12,13,14:      if(fmt != F_CSW) lit_a <= dch(bcd_n, col - 5'd9);
				15:            if(fmt == F_TAP) lit_a <= "/";
				16,17,18:      if(fmt == F_TAP) lit_a <= dch(bcd_t, col - 5'd13);
				default: ;
			endcase
		1: if(hdr) begin
				if(col < 8) begin src_a <= 1; sa <= 8'h50 + {htype, 3'b000} + col; end
				else if(col < 18) begin src_a <= 2; tb_a <= col - 5'd8; end
			end
			else if(col < 18 && col < tlen) src_a <= 2;
		default: begin src_a <= 1; sa <= (hint_go ? 8'hD0 : 8'hB0) + col; end
	endcase
	// while playing, time and bar stay: only the left part alternates
	if(started && col >= 19) begin
		src_a <= 0;
		lit_a <= (col == 22) ? ":" : (col < 20 || col > 24) ? " " : (st == 3) ? "0" : eta_ok ? 8'h30 + etad(col) : "-";
	end
	wa_a <= col;
	col <= col + 1'd1;

	src_b <= src_a; lit_b <= lit_a; wa_b <= wa_a;

	case(src_b)
		1: scr[wa_b] <= sq;
		2: scr[wa_b] <= (tb_q < 8'h20 || tb_q > 8'h7F) ? 8'h20 : tb_q;
		default: scr[wa_b] <= lit_b;
	endcase
end

// visible while the tape plays and 5 s after
reg  [8:0] tmr;
reg        show;
reg        old_hdr, old_hint;
reg  [5:0] old_tlen;
always @(posedge clk_sys) begin
	old_vc <= vc_sys;
	if((ready & ~old_ready) | playing | (key_t != 0)) tmr <= 9'd250;
	else if(vc_sys == 0 && old_vc != 0 && tmr) tmr <= tmr - 1'd1;
	show <= ready && (mode == 1 || (mode == 0 && (playing || tmr != 0)));

	// something new (name, text or notice) shows first
	old_hdr <= hdr; old_tlen <= tlen; old_hint <= hint_f1;
	if((ready & ~old_ready) | (hdr & ~old_hdr) | (tlen != old_tlen && tlen != 0) | (hint_f1 & ~old_hint)) alt <= 8'h80;
	else if(vc_sys == 0 && old_vc != 0) alt <= alt + 1'd1;
end

// drawing (clk_vid): a pixel's position is used on the next one
reg  [1:0] show_s;
reg  [8:0] hl, vl;
reg  [2:0] ly;
reg  [7:0] sq2;
reg  [9:0] fa;
wire [7:0] fq;
reg  [2:0] bx, bx2;
reg        in_box, in_txt, in_box2, in_txt2, bar, bar2;
reg  [2:0] ph;
// clk_sys values, registered before the arithmetic
reg  [3:0] hdly_v;
reg  [6:0] pct_v;
reg        bar_on_v;

// font from the 48K ROM, then the icons
dpram #(.ADDRWIDTH(10), .MEM_INIT_FILE("rtl/tape_info_font.mif")) font
(
	.clock(clk_vid),
	.address_a(fa), .data_a(8'd0), .wren_a(1'b0), .q_a(fq),
	.address_b(10'd0), .data_b(8'd0), .wren_b(1'b0), .q_b()
);

// 10-line box: under the picture or over its last lines
wire [8:0] y0 = pos ? 9'd182 : 9'd193;
wire [8:0] dy = vl - y0;
wire [8:0] dt = dy - 9'd1;
wire [8:0] hx = hl - 9'd10 - hdly_v;      // the picture comes out 10 pixels late, plus hdly
wire [8:0] bx0 = hx - 9'd204;             // bar: 48 pixels, after the time

always @(posedge clk_vid) begin
	show_s <= {show_s[0], show};
	hdly_v <= hdly; pct_v <= pct_t; bar_on_v <= bar_on;
	ph <= {ph[1:0], ce_pix};
	if(ce_pix) begin
		hl <= hc; vl <= vc;
		ov_on <= in_box2;
		ov_px <= (in_txt2 & fq[~bx2]) | bar2;
	end
	if(ph[0]) begin
		ly <= dt[2:0];
		in_box <= show_s[1] && hx < 256 && dy < 10;
		in_txt <= dy >= 1 && dy < 9;
		bar    <= bar_on_v && hx >= 203 && hx <= 252 && dy >= 1 && dy < 9 &&
		          (hx == 203 || hx == 252 || dy == 1 || dy == 8 || (dy >= 3 && dy < 7 && bx0 < pct_v));
		bx <= hx[2:0];
		sq2 <= scr[hx[7:3]];
	end
	if(ph[1]) begin
		fa <= {sq2 - 8'd32, 3'b000} + ly;
		bx2 <= bx; in_box2 <= in_box; in_txt2 <= in_txt; bar2 <= bar;
	end
end

endmodule

// Time left: left * (ce per data byte) + blocks left * 2 * (ce per gap), turned into seconds
// with the ce of the last second of play, so it follows the CPU speed and Fast Tape Load.
// It drops a second per second, moves 1/8 of the way to the estimate and jumps when far off (F2/F3).
// A byte LIMIT ce after the last one closes a gap; bytes under SKIP ce apart do not count.
module tape_eta
#(
	parameter LIMIT   = 65536,
	parameter SKIP    = 32,
	parameter PRIOR_B = 64,
	parameter PRIOR_T = 20520,
	parameter PRIOR_C = 1700,             // CSW: a byte per pulse
	parameter PRIOR_O = 12250000,         // pilot and pause of a block (3.5 s)
	parameter SEC_L   = 15600             // video lines in a second
)
(
	input             clk,
	input             clr,
	input             ce,             // tape clock: 3.5 MHz times the CPU speed
	input             csw,
	input             playing,
	input             turbo,          // ROM loading
	input      [24:0] left,
	input       [9:0] blk_left,
	input       [8:0] vc,
	output reg        ok = 0,
	output reg [15:0] mmss
);

reg  [26:0] run = 0;
reg  [33:0] dtk = 0, otk = 0;
reg  [24:0] dnb = 0;
reg   [9:0] onb = 0;
reg  [24:0] old_left;
reg  [25:0] cc = 0;                   // ce in the last second of play
reg         rom = 0;                  // the ROM took a block and no byte has come at tape speed since
reg   [8:0] old_vc;
reg  [13:0] ln = 0;
reg   [5:0] still = 0;                // clocks since the last ce, at most 32 apart while the tape runs
reg   [3:0] ds = 0, ret;
reg  [47:0] quo;
reg  [33:0] den;
reg  [34:0] rem;
reg   [5:0] k;
reg  [16:0] davg;
reg  [25:0] oavg;
reg  [42:0] acc;
reg  [12:0] est, shown = 0, s1, t;
reg  [13:0] diff;
// 1/8 of the way, at least a second
wire [13:0] adiff = diff[13] ? 14'd0 - diff : diff;
wire [10:0] step  = (adiff[13:3] != 0) ? adiff[13:3] : {10'd0, adiff != 0};
reg   [3:0] m1, m0, s10;

wire [34:0] dsub = {rem[33:0], quo[47]} - {1'b0, den};
wire [13:0] tol = {3'd0, s1[12:2]} + 14'd5;

always @(posedge clk) begin
	old_vc <= vc;
	old_left <= left;
	still <= ce ? 6'd0 : still + ~&still;
	if(playing & ~turbo) begin
		if(ce) begin
			if(~rom) cc <= cc + 1'd1;
			if(~&run) run <= run + 1'd1;
		end
		if(left == old_left - 1'd1) begin
			run <= 0;
			if(run >= SKIP) begin
				rom <= 0;
				if(run < LIMIT) begin dtk <= dtk + run; dnb <= dnb + 1'd1; end
				else if(~&onb) begin otk <= otk + run; onb <= onb + 1'd1; end
			end
		end
	end

	// only lines with the tape running count: stops, CPU pauses and HALT waits would skew the rate
	if(vc != old_vc && playing && ~&still && ~turbo && ~rom) begin
		if(ln == SEC_L - 1) begin
			ln <= 0;
			if(ds != 0) cc <= 0;
			else if(cc != 0) begin
				quo <= {14'd0, dtk} + PRIOR_B * (csw ? PRIOR_C : PRIOR_T);
				den <= {9'd0, dnb} + PRIOR_B;
				rem <= 0; k <= 47; ds <= 1; ret <= 2;
			end
		end
		else ln <= ln + 1'd1;
	end

	case(ds)
		0: ;
		1: begin
				if(~dsub[34]) begin rem <= dsub; quo <= {quo[46:0], 1'b1}; end
				else begin rem <= {rem[33:0], quo[47]}; quo <= {quo[46:0], 1'b0}; end
				if(k == 0) ds <= ret; else k <= k - 1'd1;
			end
		2: begin
				davg <= (quo > 17'h1FFFF) ? 17'h1FFFF : quo[16:0];
				quo <= {14'd0, otk} + PRIOR_O;
				den <= {24'd0, onb} + 2'd2;
				rem <= 0; k <= 47; ds <= 1; ret <= 3;
			end
		3: begin
				oavg <= (quo > 26'h3FFFFFF) ? 26'h3FFFFFF : quo[25:0];
				acc <= 0; k <= 16; ds <= 4;
			end
		// left * davg, then blk_left * 2 * oavg, a bit per cycle
		4: begin
				acc <= {acc[41:0], 1'b0} + (davg[k[4:0]] ? {18'd0, left} : 43'd0);
				if(k == 0) begin k <= 9; ds <= 5; end else k <= k - 1'd1;
			end
		5: begin
				if(blk_left[k[3:0]]) acc <= acc + ({16'd0, oavg, 1'b0} << k[3:0]);
				if(k == 0) ds <= 6; else k <= k - 1'd1;
			end
		6: begin quo <= {5'd0, acc}; den <= {8'd0, cc}; cc <= 0; rem <= 0; k <= 47; ds <= 1; ret <= 7; end
		7: begin
				est <= (quo > 5999) ? 13'd5999 : quo[12:0];
				s1  <= (shown != 0) ? shown - 1'd1 : 13'd0;
				ds  <= 8;
			end
		8: begin diff <= {1'b0, est} - {1'b0, s1}; ds <= 9; end
		9: begin
				if(~ok || $signed(diff) > $signed(tol) || $signed(diff) < -$signed(tol)) t <= est;
				else t <= diff[13] ? s1 - step : s1 + step;
				ds <= 10;
			end
		10: begin shown <= t; m1 <= 0; m0 <= 0; s10 <= 0; ds <= 11; end
		11: if(t >= 600) begin t <= t - 13'd600; m1 <= m1 + 1'd1; end else ds <= 12;
		12: if(t >= 60)  begin t <= t - 13'd60;  m0 <= m0 + 1'd1; end else ds <= 13;
		13: if(t >= 10)  begin t <= t - 13'd10;  s10 <= s10 + 1'd1; end
		    else begin mmss <= {m1, m0, s10, t[3:0]}; ok <= 1; ds <= 0; end
		default: ds <= 0;
	endcase

	if(turbo) begin rom <= 1; ok <= 0; end
	if(clr) begin run <= 0; dtk <= 0; dnb <= 0; otk <= 0; onb <= 0; ok <= 0; ds <= 0; shown <= 0; ln <= 0; cc <= 0; rom <= 0; end
end

endmodule
