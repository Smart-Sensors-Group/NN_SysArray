# iCE40UP5K Neural Network Accelerator — build flow (Yosys + nextpnr + IceStorm)

PROJ      = nn_sys_array
BUILD_DIR = build
LOG_DIR   = log
RTL_DIR   = rtl

DEVICE  = up5k
PACKAGE = sg48
PIN_DEF = constraints/pinmap.pcf

# Synthesis source list (top first)
SRC = $(RTL_DIR)/top_system.v \
      $(RTL_DIR)/dsp_cluster.v \
      $(RTL_DIR)/mac32single.v \
      $(RTL_DIR)/mul64_v2.v \
      $(RTL_DIR)/mem_controller.v \
      $(RTL_DIR)/uart_loader.v \
      $(RTL_DIR)/uart_rx.v \
      $(RTL_DIR)/uart_tx.v \
      $(RTL_DIR)/sync_fifo.v

# Toolchain
YOSYS   = yosys
NEXTPNR = nextpnr-ice40
ICEPACK = icepack
ICEPROG = iceprog

.PHONY: all clean flash run

all: $(BUILD_DIR)/$(PROJ).bin

$(BUILD_DIR)/$(PROJ).json: $(SRC) | $(BUILD_DIR) $(LOG_DIR)
	$(YOSYS) -p "synth_ice40 -device u -dsp -top top_system -json $@" -l $(LOG_DIR)/synth.log $(SRC)

$(BUILD_DIR)/$(PROJ).asc: $(BUILD_DIR)/$(PROJ).json $(PIN_DEF) | $(LOG_DIR)
	$(NEXTPNR) --$(DEVICE) --package $(PACKAGE) --json $< --pcf $(PIN_DEF) --asc $@ --log $(LOG_DIR)/pnr.log

$(BUILD_DIR)/$(PROJ).bin: $(BUILD_DIR)/$(PROJ).asc
	$(ICEPACK) $< $@

$(BUILD_DIR) $(LOG_DIR):
	mkdir -p $@

flash: $(BUILD_DIR)/$(PROJ).bin
	$(ICEPROG) $<

run: flash

clean:
	rm -rf $(BUILD_DIR) $(LOG_DIR)
