// Thanks to deathsoft for the transistor-level schematic of the chip and to dr.Titus for the gate-level RTL.
//
// Microcode store: the ROM in logic cells, read at the word end (REG_MCMD takes the word there, as on the chip).
// The next address is not formed before the read: the words at all the candidate addresses are read from PC alone
// (PC + 0 / 1 / 2, each also with the jump nibbles) and the late jump / skip / vector decision selects one of them. The image is docs/microcode/vg93-microcode-rom.hex (the simulation scripts copy
// it next to the model, Quartus reads it from the project directory).
// rtl_epm570/rtl/vg93_urom.v replaces this module in the MAX II build: the re-encoded program in the UFM, read
// serially after the word end (fetching meanwhile; keep spares a read).
module vg93_urom (
    input  wire sysclk,
    input  wire word_ends,
    input  wire [7:0] pc,                 // address of the current word
    input  wire power_on,                 // the power-on edge reloads the word at PC
    input  wire vector,                   // a vector: the address is {6'd0, vec}
    input  wire [1:0] vec,
    input  wire jump,                     // a taken jump: the nibbles with jump_hi / jump_lo come from jump_addr
    input  wire jump_hi, jump_lo,
    input  wire [7:0] jump_addr,
    input  wire [1:0] inc,                // PC + 0 / 1 / 2 (the +3 is never used)
    output reg  [18:0] mword = 19'd0      // the current microword (REG_MCMD)
);
`ifndef VG93_ROM_FILE
`define VG93_ROM_FILE "vg93-microcode-rom.hex"
`endif
    (* romstyle = "logic" *) reg [18:0] rom [0:255];
    initial $readmemh(`VG93_ROM_FILE, rom);

    wire [7:0] s0 = pc;
    wire [7:0] s1 = pc + 8'd1;
    wire [7:0] s2 = pc + 8'd2;
    wire [7:0] j0 = {jump_hi ? jump_addr[7:4] : s0[7:4], jump_lo ? jump_addr[3:0] : s0[3:0]};
    wire [7:0] j1 = {jump_hi ? jump_addr[7:4] : s1[7:4], jump_lo ? jump_addr[3:0] : s1[3:0]};
    wire [7:0] j2 = {jump_hi ? jump_addr[7:4] : s2[7:4], jump_lo ? jump_addr[3:0] : s2[3:0]};
    wire [18:0] ws0 = rom[s0], ws1 = rom[s1], ws2 = rom[s2];
    wire [18:0] wj0 = rom[j0], wj1 = rom[j1], wj2 = rom[j2];
    wire [18:0] wv0 = rom[8'd0], wv1 = rom[8'd1], wv2 = rom[8'd2], wv3 = rom[8'd3];

    reg [18:0] nxt;
    always @* begin
        if (power_on) nxt = ws0;
        else if (vector) nxt = vec[1] ? (vec[0] ? wv3 : wv2) : (vec[0] ? wv1 : wv0);
        else if (jump) nxt = inc[1] ? wj2 : inc[0] ? wj1 : wj0;
        else nxt = inc[1] ? ws2 : inc[0] ? ws1 : ws0;
    end
    always @(posedge sysclk)
        if (word_ends) mword <= nxt;
endmodule
