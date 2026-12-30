// Build configuration of the VG93 model in the ZX Spectrum core: SYSCLK = clk_sys (112 MHz), Beta Disk only (MFM),
// the cuts and options are described in vg93_top.v
`ifndef VG93_CONFIG_VH
`define VG93_CONFIG_VH
`define VG93_MFM_ONLY
`define VG93_NO_TEST
`define VG93_NO_RG
`define VG93_NO_PIN33
`define VG93_FAST_SYSCLK
`define VG93_EMBEDDED
`define VG93_SPLIT_DAL
`ifndef VG93_ROM_FILE
`define VG93_ROM_FILE "rtl/vg93/vg93-microcode-rom.hex"
`endif
`endif
