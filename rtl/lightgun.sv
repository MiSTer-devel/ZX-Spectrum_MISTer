// Light gun: aim from the left stick or the mouse; light when the beam draws a lit pixel in the lens.
// Lens 3 px wide, 4 lines above the aim to 8 below, 200 T late; Magnum (AUX) 1 line above, 300 T;
// Stack timed from the interrupt, as its games count #DF reads.
// white: the aim is on white (Gunstick), from the screen memory and CPU writes.
// The beam position takes three register stages: one adder per 112 MHz path.

module lightgun
(
	input             clk,
	input             reset,
	input             ce,             // one pixel: the ULA outputs are valid

	input       [8:0] hc,
	input       [8:0] vc,
	input             hblank,
	input             vblank,
	input             int_n,
	input             I, R, G, B,

	input             scr_wr,         // CPU write to the screen being shown
	input      [13:0] scr_off,
	input       [7:0] scr_data,

	input             mouse_aim,
	input      [24:0] ps2_mouse,
	input      [15:0] analog,
	input             joy_trigger,
	input             long_light,     // Stack
	input             stack_early,    // Stack: High Noon, 20 lines earlier
	input             late_light,     // Magnum (AUX)
	input             t128,           // ULA-128 and +2A/+3 timings
	input             long_click,     // Magnum (MIC): a click lasts 12 frames

	output            trigger,
	output            shot,           // 500 ms from the click: the Gunstick light window
	output reg        light,
	output reg        white,
	output reg        reticle
);

reg  [8:0] hmax = 448, vmax = 312, old_hc, old_vc;

reg        ce1, ce2, ce3;
reg        left1;
reg  signed [10:0] hx1, hl1, sx2, sy2, dx3, dy3;
reg  [8:0] vl1;
reg        hbl1, vbl1, hbl2, vbl2, hbl3, vbl3;
reg        lit1, lit2, lit3, wpx1, wpx2, wpx3;
reg  signed [10:0] sx3, sy3;

reg  signed [10:0] x0 = -32, x1 = 287, y0 = -24, y1 = 215;
reg  old_hbl, old_vbl;

reg  signed [10:0] gx = 128, gy = 96;
wire signed [8:0]  mdx = {ps2_mouse[4], ps2_mouse[15:8]};
wire signed [8:0]  mdy = {ps2_mouse[5], ps2_mouse[23:16]};
reg  old_msg;
reg  signed [10:0] mx, my;
reg        mmove;
wire [7:0] ax = analog[7:0] + 8'd128;
wire [7:0] ay = analog[15:8] + 8'd128;
reg  [9:0] wx, wy;
reg  [17:0] px, py;

// a click lasts 6 frames: games test trigger, black screen and beam one frame each;
// 12 on MIC
wire       trig_in = mouse_aim ? ps2_mouse[0] : joy_trigger;
reg  [3:0] trig_hold = 0;
reg        old_trig = 0;
assign trigger = trig_in | (trig_hold != 0);

// the Gunstick games read the light one frame per target after the shot: it stays on 500 ms
reg  [5:0] shot_win = 0;
assign shot = trig_in | (shot_win != 0);

reg  [10:0] lcnt;
reg         seen;
reg   [2:0] dsub = 0;
reg  [74:0] dline = 0;               // the photodiode signal, a bit every 8 pixels (4 T)

// lens above the aim, and the delay (line 155): 4 lines and 200 T, 5 and 150 T with 128K timings;
// Stack and Magnum (AUX) 1 line, AUX 300 T
wire signed [10:0] lens_up = long_light | late_light ? 11'sd1 : t128 ? 11'sd5 : 11'sd4;

// Stack: the light starts at line 1.324 * aim - 17 (High Noon 20 lines earlier),
// timed from the interrupt as its games count #DF reads
reg  signed [21:0] gy339;
reg  signed [10:0] stack_y;
reg  signed [18:0] stack_t;          // in pixels from the interrupt
reg         [17:0] pcnt;
reg                old_int;
reg         stack_lit, stack_prev;

reg         on_paper;
reg  [13:0] aim_attr;
reg         sw;
reg  [13:0] so;
reg   [7:0] sd;
wire        all_white = sd[2:0] == 7 && sd[5:3] == 7;
wire        no_white  = sd[2:0] != 7 && sd[5:3] != 7;

wire        frame = ce && vc == 0 && hc == 0;

always @(posedge clk) begin
	// paper is hc 12..267, vc 0..191; the left border ends the previous line, the top border the frame
	// stage 1: the two candidates and the line
	ce1   <= ce;
	left1 <= hc >= 9'd400;
	hx1   <= $signed({2'b00, hc}) - 11'sd12;
	hl1   <= $signed({2'b00, hc}) - $signed({2'b00, hmax}) - 11'sd12;
	vl1   <= (hc >= 9'd400) ? ((vc + 1'd1 == vmax) ? 9'd0 : vc + 1'd1) : vc;
	hbl1  <= hblank; vbl1 <= vblank;
	lit1  <= R | G | B; wpx1 <= R & G & B;

	// stage 2: the position
	ce2  <= ce1;
	sx2  <= left1 ? hl1 : hx1;
	sy2  <= (vl1 >= 9'd256) ? $signed({2'b00, vl1}) - $signed({2'b00, vmax}) : $signed({2'b00, vl1});
	hbl2 <= hbl1; vbl2 <= vbl1; lit2 <= lit1; wpx2 <= wpx1;

	// stage 3: the distance to the aim
	ce3  <= ce2;
	dx3  <= sx2 - gx;
	dy3  <= sy2 - gy;
	sx3  <= sx2; sy3 <= sy2;
	hbl3 <= hbl2; vbl3 <= vbl2; lit3 <= lit2; wpx3 <= wpx2;

	if(ce) begin
		old_hc <= hc;
		old_vc <= vc;
		if(hc == 0 && old_hc != 0) hmax <= old_hc + 1'd1;
		if(vc == 0 && old_vc != 0) vmax <= old_vc + 1'd1;
	end

	if(ce3) begin
		old_hbl <= hbl3;
		old_vbl <= vbl3;
		if(old_hbl & ~hbl3) x0 <= sx3;
		if(~old_hbl & hbl3) x1 <= sx3 - 1'd1;
		if(old_vbl & ~vbl3) y0 <= sy3;
		if(~old_vbl & vbl3) y1 <= sy3 - 1'd1;

		if(dx3 >= -1 && dx3 <= 1 && dy3 >= -lens_up && dy3 <= (long_light ? 11'sd1 : 11'sd8)) begin
			if(lit3) begin seen <= 1; lcnt <= {2'b00, hmax}; end
			if(dx3 == 0 && dy3 == 0) white <= wpx3;
		end
		else if(lcnt) lcnt <= lcnt - 1'd1;
		else seen <= 0;

		// delay: a tap is 4 T
		dsub <= dsub + 1'd1;
		if(&dsub) dline <= {dline[73:0], seen};
		light <= long_light ? stack_prev && $signed({1'b0, pcnt}) >= stack_t && $signed({1'b0, pcnt}) < stack_t + 19'sd2240 :
		         late_light ? dline[74] : (t128 ? dline[37] : dline[49]);

		if(seen) stack_lit <= 1;
		if(~old_vbl & vbl3) begin stack_prev <= stack_lit | seen; stack_lit <= 0; end

		reticle <= ((dy3 == 0 && dx3 >= -4 && dx3 <= 4) || (dx3 == 0 && dy3 >= -4 && dy3 <= 4)) && (dx3 != 0 || dy3 != 0);
	end

	gy339   <= gy * 12'sd339;
	stack_y <= gy339[18:8] - (stack_early ? 11'sd37 : 11'sd17);
	stack_t <= 19'sd28612 + stack_y * 10'sd448;
	if(ce) begin
		old_int <= int_n;
		if(old_int & ~int_n) pcnt <= 0;
		else if(~&pcnt) pcnt <= pcnt + 1'd1;
	end

	on_paper <= gx >= 0 && gx < 256 && gy >= 0 && gy < 192;
	aim_attr <= {4'b0110, gy[7:3], gx[7:3]};
	sw <= scr_wr; so <= scr_off; sd <= scr_data;
	if(sw && on_paper && so == aim_attr) begin
		if(all_white) white <= 1;
		else if(no_white) white <= 0;
	end

	old_trig <= trig_in;
	if(trig_in & ~old_trig) trig_hold <= long_click ? 4'd12 : 4'd6;
	else if(frame && trig_hold) trig_hold <= trig_hold - 1'd1;
	if(trig_in & ~old_trig) shot_win <= 25;
	else if(frame && shot_win) shot_win <= shot_win - 1'd1;

	// aim: mouse in two steps (move, clamp), stick in three (width, product, origin)
	old_msg <= ps2_mouse[24];
	mmove <= mouse_aim & (old_msg ^ ps2_mouse[24]);
	mx <= gx + mdx;
	my <= gy - mdy;
	wx <= x1 - x0;
	wy <= y1 - y0;
	px <= ax * wx;
	py <= ay * wy;
	if(mouse_aim) begin
		if(mmove) begin
			gx <= (mx < x0) ? x0 : (mx > x1) ? x1 : mx;
			gy <= (my < y0) ? y0 : (my > y1) ? y1 : my;
		end
	end
	else begin
		gx <= x0 + $signed({1'b0, px[17:8]});
		gy <= y0 + $signed({1'b0, py[17:8]});
	end

	if(reset) begin light <= 0; seen <= 0; lcnt <= 0; dline <= 0; white <= 0; stack_lit <= 0; stack_prev <= 0; end
end

endmodule
