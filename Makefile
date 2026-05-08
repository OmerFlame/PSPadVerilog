## PSPad ECP5 Synthesis — LFE5UM5G-85F-EVN
## Toolchain: yosys + nextpnr-ecp5 + ecppack (Project Trellis)

DEVICE    = um5g-85k
PACKAGE   = CABGA381
SPEED     = 8
TOP       = top
LPF       = constraints.lpf

VERILOG   = rtl/top.v rtl/ps_pad.v rtl/pll_12_50.v

BUILD_DIR = build

.PHONY: all prog prog-flash clean

all: $(BUILD_DIR)/$(TOP).bit

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Synthesis: Verilog -> JSON netlist
$(BUILD_DIR)/$(TOP).json: $(VERILOG) | $(BUILD_DIR)
	yosys -p "read_verilog $(VERILOG); synth_ecp5 -top $(TOP) -json $@"

# Place & Route: JSON -> config
$(BUILD_DIR)/$(TOP).config: $(BUILD_DIR)/$(TOP).json $(LPF)
	nextpnr-ecp5 \
		--$(DEVICE) \
		--package $(PACKAGE) \
		--speed $(SPEED) \
		--json $< \
		--lpf $(LPF) \
		--textcfg $@ \
		--freq 50

# Pack: config -> bitstream
$(BUILD_DIR)/$(TOP).bit: $(BUILD_DIR)/$(TOP).config
	ecppack --compress --input $< --bit $@

# Program SRAM (volatile)
prog: $(BUILD_DIR)/$(TOP).bit
	openFPGALoader --board evn $<

# Program SPI flash (persistent)
prog-flash: $(BUILD_DIR)/$(TOP).bit
	openFPGALoader --board evn --write-flash $<

clean:
	rm -rf $(BUILD_DIR)
