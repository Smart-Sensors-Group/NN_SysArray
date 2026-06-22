`default_nettype none

// -----------------------------------------------------------------------------
// top_system
//
// Top level for the iCE40UP5K neural-network accelerator. Integrates the UART
// command interface, weight/feature memories (SPRAM + BRAM ROMs), the layer
// sequencer, the systolic DSP cluster, and the result capture/readout path.
// Runs entirely from the internal oscillator (no external clock pin).
//
// The debug buses are brought out for logic-analyzer observation.
// -----------------------------------------------------------------------------
module top_system (
    // UART
    input  wire        uart_rx,
    output wire        uart_tx,

    // Status LEDs
    output wire        led_green,
    output wire        led_blue,
    output wire        led_red,

    // Debug buses (logic-analyzer observation)
    output wire [7:0] debug_bus1,
    output wire [7:0] debug_bus2,
    output wire [7:0] debug_bus3
);

    // -------------------------------------------------------------------------
    // Clock generation (internal 48 MHz -> 24 MHz)
    // -------------------------------------------------------------------------
    wire clk_48m;
    SB_HFOSC inthosc (
        .CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(clk_48m)
    );
    reg clk_div = 0;
    always @(posedge clk_48m) clk_div <= ~clk_div;
    wire clk = clk_div;

    // Power-on reset: hold reset for the first 32 cycles.
    reg [8:0] por_cnt = 0;
    always @(posedge clk) if (por_cnt < 511) por_cnt <= por_cnt + 1;
    wire rst_n = (por_cnt > 32);

    // -------------------------------------------------------------------------
    // Global signal declarations
    // -------------------------------------------------------------------------

    // Controller <-> memory
    wire [13:0] ctrl_write_addr;
    wire [15:0] ctrl_write_data;
    wire        ctrl_mem_we;
    wire        sel_ping;

    // Memory data / address
    wire [15:0] mem_ping_rdata, mem_pong_rdata;
    wire [15:0] mem_addr_a;
    wire [15:0] mem_addr_b;
    wire [15:0] mem_rdata_a, mem_rdata_b;

    // DSP cluster
    wire [15:0]  cluster_a_stream;
    wire [15:0]  cluster_b_stream;
    wire [31:0]  cluster_bias;
    wire         cluster_en, cluster_clr, cluster_shift_en;

    // Layer sequencer
    reg [2:0] seq_layer_id;
    reg [1:0] seq_state;

    // ==========================================
    // Loader & Arbitration
    // ==========================================
    
    wire [15:0] loader_addr;
    wire [15:0] loader_wdata;
    wire        loader_we;

    // Run-mode latch, driven by the command parser below.
    reg system_run_mode;

    // Rising-edge detect on run mode -> start pulse.
    reg system_run_d;
    always @(posedge clk) system_run_d <= system_run_mode;
    wire start_pulse = system_run_mode && !system_run_d;

    // Auto-restart timer: re-trigger inference roughly once per second.
    reg [24:0] loop_timer;
    wire timer_fire = (loop_timer == 25'd24000000);

    // Pipeline the address LSB to match the 1-cycle memory read latency.
    reg mem_addr_a_lsb_r, mem_addr_b_lsb_r;
    always @(posedge clk) begin
        mem_addr_a_lsb_r <= mem_addr_a[0];
        mem_addr_b_lsb_r <= mem_addr_b[0];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) loop_timer <= 0;
        else begin
            if (timer_fire) loop_timer <= 0;
            // Run the timer while idle (0) or done (3) so it can (re)trigger.
            else if (seq_state == 3 || seq_state == 0) loop_timer <= loop_timer + 1;
            else loop_timer <= 0;
        end
    end

    // Start trigger: explicit pulse or timer fire while in run mode.
    wire start_trigger = start_pulse || (system_run_mode && timer_fire);

    // -------------------------------------------------------------------------
    // UART transmitter (memory readback / verification)
    // -------------------------------------------------------------------------
    wire tx_ready;
    reg  tx_valid;
    reg  [7:0] tx_data;

    uart_tx #(
        .CLK_FREQ(24000000),
        .BAUD_RATE(38400)
    ) u_tx (
        .clk(clk), .rst_n(rst_n),
        .valid(tx_valid), .data(tx_data),
        .tx(uart_tx), .ready(tx_ready)
    );

    // -------------------------------------------------------------------------
    // Monolithic control FSM (command parser + loader + dump)
    // -------------------------------------------------------------------------

    // Commands
    localparam CMD_LOAD   = 8'h4C; // 'L'
    localparam CMD_CHECK  = 8'h43; // 'C'
    localparam CMD_VERIFY = 8'h56; // 'V'
    localparam CMD_NEXT   = 8'h4E; // 'N'
    localparam CMD_GO     = 8'h47; // 'G'
    localparam CMD_STOP   = 8'h53; // 'S'
    // Responses
    localparam RESP_ACK   = 8'h41; // 'A'
    localparam RESP_DONE  = 8'h44; // 'D'
    localparam RESP_WAIT  = 8'h77; // 'w'
    localparam RESP_OK    = 8'h4B; // 'K'
    localparam RESP_RUN   = 8'h52; // 'R'
    localparam RESP_FOOTER= 8'hAA; 

    // FSM States
    localparam S_IDLE       = 0;
    localparam S_SEND_RESP  = 1;
    localparam S_WAIT_TX    = 2;
    localparam S_DELAY_RESP = 3;
    
    // Loading States
    localparam S_LOAD_MAGIC = 10;
    localparam S_LOAD_SIZE  = 11; 
    localparam S_LOAD_ADDR  = 12; 
    localparam S_LOAD_DATA  = 13; 
    localparam S_LOAD_DATA_LO = 14; 
    localparam S_LOAD_WRITE = 15;
    localparam S_LOAD_DONE  = 16; 

    // Dump States
    localparam D_READ    = 20;
    localparam D_SEND_HI = 21;
    localparam D_WAIT_HI = 22;
    localparam D_SEND_LO = 23;
    localparam D_WAIT_LO = 24;
    localparam D_INC     = 25;
    localparam D_FOOTER  = 26;
    localparam D_WAIT_FOOTER = 27;

    reg [5:0] state;
    reg [23:0] generic_timer;
    reg [7:0] tx_byte;
    
    // Loader Registers
    reg [31:0] load_expected_bytes;
    reg [31:0] load_received_bytes;
    reg [15:0] load_addr;
    reg [15:0] load_wdata;
    reg        load_we;
    reg [2:0]  magic_cnt; 
    reg [2:0]  byte_cnt;  
    
    reg loader_active;    
    reg loader_finished;  
    
    // Dump Registers
    reg [14:0] dump_addr;
    reg [7:0]  dump_chunk_cnt;
    reg        dump_active;

    // UART RX
    wire [7:0] rx_data;
    wire       rx_valid;

    uart_rx #(
        .CLK_FREQ(24000000),
        .BAUD_RATE(38400)
    ) u_uart_rx (
        .clk(clk), .rst_n(rst_n),
        .rx(uart_rx),
        .data(rx_data),
        .valid(rx_valid)
    );

    // Drive the loader output ports from the FSM registers.
    wire [3:0] loader_state;
    assign loader_addr  = load_addr;
    assign loader_wdata = load_wdata;
    assign loader_we    = load_we;
    assign loader_state = state[3:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            tx_valid <= 0;
            tx_data <= 0;
            generic_timer <= 0;
            
            load_addr <= 0;
            load_expected_bytes <= 0;
            load_received_bytes <= 0;
            load_we <= 0;
            magic_cnt <= 0;
            loader_active <= 0;
            loader_finished <= 0;
            
            dump_addr <= 0;
            dump_active <= 0;
            
            system_run_mode <= 0;
        end else begin
            // Default pulses
            tx_valid <= 0;
            load_we <= 0;
            
            case (state)
                S_IDLE: begin
                    if (rx_valid) begin
                        case (rx_data)
                            CMD_LOAD: begin
                                system_run_mode <= 0;
                                loader_active <= 1;
                                loader_finished <= 0;
                                magic_cnt <= 0;
                                tx_byte <= RESP_ACK;
                                state <= S_SEND_RESP;
                            end
                            CMD_CHECK: begin
                                generic_timer <= 240000; // 10ms
                                state <= S_DELAY_RESP;
                            end
                            CMD_VERIFY: begin
                                dump_addr <= 0;
                                tx_byte <= RESP_OK;
                                state <= S_SEND_RESP;
                            end
                            CMD_NEXT: begin
                                dump_active <= 1;
                                dump_chunk_cnt <= 128; // 128 words = 256 bytes
                                state <= D_READ;
                            end
                            CMD_GO: begin
                                system_run_mode <= 1;
                                tx_byte <= RESP_RUN;
                                state <= S_SEND_RESP;
                            end
                            CMD_STOP: begin
                                system_run_mode <= 0;
                                tx_byte <= RESP_ACK;
                                state <= S_SEND_RESP;
                            end
                        endcase
                    end
                end
                
                S_DELAY_RESP: begin
                    if (generic_timer == 0) begin
                         tx_byte <= (loader_finished) ? RESP_DONE : RESP_WAIT;
                         state <= S_SEND_RESP;
                    end else generic_timer <= generic_timer - 1;
                end
                
                S_SEND_RESP: begin
                    if (tx_ready) begin
                        tx_valid <= 1;
                        tx_data <= tx_byte;
                        state <= S_WAIT_TX;
                    end
                end
                
                S_WAIT_TX: begin
                    if (tx_ready) begin
                         if (loader_active) state <= S_LOAD_MAGIC;
                         else state <= S_IDLE;
                    end
                end
                
                
                // --- Loader Logic ---
                S_LOAD_MAGIC: begin
                    if (rx_valid) begin
                        if ((magic_cnt == 0 && rx_data == 8'h55) ||
                            (magic_cnt == 1 && rx_data == 8'hAA) ||
                            (magic_cnt == 2 && rx_data == 8'h55) ||
                            (magic_cnt == 3 && rx_data == 8'hAA)) begin
                             if (magic_cnt == 3) begin
                                 byte_cnt <= 0;
                                 state <= S_LOAD_SIZE;
                             end else magic_cnt <= magic_cnt + 1;
                        end else magic_cnt <= 0;
                    end
                end
                
                S_LOAD_SIZE: begin 
                    if (rx_valid) begin
                        case (byte_cnt)
                            0: load_expected_bytes[31:24] <= rx_data;
                            1: load_expected_bytes[23:16] <= rx_data;
                            2: load_expected_bytes[15:8]  <= rx_data;
                            3: load_expected_bytes[7:0]   <= rx_data;
                        endcase
                        if (byte_cnt == 3) begin
                            byte_cnt <= 0;
                            load_received_bytes <= 0;
                            state <= S_LOAD_ADDR;
                        end else byte_cnt <= byte_cnt + 1;
                    end
                end
                
                S_LOAD_ADDR: begin
                    if (rx_valid) begin
                        if (byte_cnt == 0) load_addr[7:0] <= rx_data;
                        else load_addr[15:8] <= rx_data;
                        
                        if (byte_cnt == 1) state <= S_LOAD_DATA; 
                        else byte_cnt <= byte_cnt + 1;
                    end
                end 
                
                S_LOAD_DATA: begin // First Byte = MSB
                    if (rx_valid) begin
                        load_wdata[15:8] <= rx_data;
                        load_received_bytes <= load_received_bytes + 1;
                        state <= S_LOAD_DATA_LO;
                    end
                end
                
                S_LOAD_DATA_LO: begin // Second Byte = LSB
                    if (rx_valid) begin
                        load_wdata[7:0] <= rx_data;
                        load_received_bytes <= load_received_bytes + 1;
                        state <= S_LOAD_WRITE;
                        generic_timer <= 0; 
                    end
                end
                
                S_LOAD_WRITE: begin
                    load_we <= 1;
                    if (generic_timer == 7) state <= S_LOAD_DONE; 
                    else generic_timer <= generic_timer + 1;
                end
                
                S_LOAD_DONE: begin 
                    load_addr <= load_addr + 1;
                    if (load_received_bytes >= load_expected_bytes) begin
                        loader_finished <= 1;
                        loader_active <= 0;
                        state <= S_IDLE;
                    end else state <= S_LOAD_DATA;
                end
                
                // --- Dump Logic ---
                D_READ: state <= D_SEND_HI;
                
                D_SEND_HI: begin
                    if (tx_ready) begin
                        tx_valid <= 1;
                        tx_data <= wram_word[15:8];
                        state <= D_WAIT_HI;
                    end
                end
                
                D_WAIT_HI: begin
                    tx_valid <= 0; // Clear to allow next byte to be registered
                    if (tx_ready) state <= D_SEND_LO;
                end
                
                D_SEND_LO: begin
                    if (tx_ready) begin
                        tx_valid <= 1;
                        tx_data <= wram_word[7:0];
                        state <= D_WAIT_LO;
                    end
                end
                
                D_WAIT_LO: begin
                    tx_valid <= 0;
                    if (tx_ready) state <= D_INC;
                end
                
                D_INC: begin
                    dump_addr <= dump_addr + 1;
                    dump_chunk_cnt <= dump_chunk_cnt - 1;
                    if (dump_chunk_cnt == 1) state <= D_FOOTER;
                    else state <= D_READ;
                end
                
                D_FOOTER: begin
                    if (tx_ready) begin
                        tx_valid <= 1;
                        tx_data <= 8'hAA; // RESP_FOOTER
                        state <= D_WAIT_FOOTER;
                    end
                end

                D_WAIT_FOOTER: begin
                    tx_valid <= 0;
                    if (tx_ready) begin
                        dump_active <= 0;
                        state <= S_IDLE;
                    end
                end
            endcase
        end
    end

    // ==========================================
    // Memories 
    // ==========================================
    
    // 1. Weights (Cascaded SPRAM 0 + 1 = 32K x 16)
    // Address Selection: Dump > System > Loader
    // Only mem_addr_b is a Byte Address (requires shift).
    // loader_addr and dump_addr are already Word Addresses.
    wire [14:0] wram_addr = (dump_active)     ? dump_addr : 
                            (system_run_mode) ? mem_addr_b[15:1] : loader_addr[14:0];
                            
    wire [15:0] wram_wdata = loader_wdata;
    wire        wram_we = (system_run_mode || dump_active) ? 1'b0 : loader_we;
    
    // Chip Select Decode
    wire wram_cs_lo = (wram_addr[14] == 1'b0);
    wire wram_cs_hi = (wram_addr[14] == 1'b1);
    
    wire [15:0] wram_rdata_lo, wram_rdata_hi;
    
    // Pipeline the Select bit for Read Data Mux (1 Cycle Latency)
    reg wram_sel_hi_r;
    always @(posedge clk) wram_sel_hi_r <= wram_addr[14];
    
    // Mux Read Data (Standardized for Byte-Access via top_system mux)
    wire [15:0] wram_word = (wram_sel_hi_r) ? wram_rdata_hi : wram_rdata_lo;
    
    // Lower 16K (0x0000 - 0x3FFF)
    SB_SPRAM256KA weight_ram_lo (
        .ADDRESS(wram_addr[13:0]),
        .DATAIN(wram_wdata),
        .MASKWREN(4'b1111),
        .WREN(wram_we),
        .CHIPSELECT(wram_cs_lo), // active high
        .CLOCK(clk),
        .STANDBY(1'b0),
        .SLEEP(1'b0),
        .POWEROFF(1'b1),
        .DATAOUT(wram_rdata_lo)
    );
    
    // Upper 16K (0x4000 - 0x7FFF)
    SB_SPRAM256KA weight_ram_hi (
        .ADDRESS(wram_addr[13:0]),
        .DATAIN(wram_wdata),
        .MASKWREN(4'b1111),
        .WREN(wram_we),
        .CHIPSELECT(wram_cs_hi),
        .CLOCK(clk),
        .STANDBY(1'b0),
        .SLEEP(1'b0),
        .POWEROFF(1'b1),
        .DATAOUT(wram_rdata_hi)
    );
    
    assign mem_rdata_b = mem_addr_b_lsb_r ? {8'd0, wram_word[15:8]} : {8'd0, wram_word[7:0]};

    // 2. Ping Buffer (SPRAM 2)
    wire [13:0] ping_addr_phys = !sel_ping ? mem_addr_a[14:1] : ctrl_write_addr;
    wire [15:0] ping_wdata = ctrl_write_data;
    wire        ping_we    = !sel_ping && ctrl_mem_we; 
    
    SB_SPRAM256KA ping_ram (
        .ADDRESS(ping_addr_phys),
        .DATAIN(ping_wdata),
        .MASKWREN(4'b1111),
        .WREN(ping_we),
        .CHIPSELECT(1'b1),
        .CLOCK(clk),
        .STANDBY(1'b0),
        .SLEEP(1'b0),
        .POWEROFF(1'b1),
        .DATAOUT(mem_ping_rdata)
    );
    
    // 3. Pong Buffer (SPRAM 3)
    wire [13:0] pong_addr_phys = sel_ping ? mem_addr_a[14:1] : ctrl_write_addr;
    wire [15:0] pong_wdata = ctrl_write_data;
    wire        pong_we    = sel_ping && ctrl_mem_we;
    
    SB_SPRAM256KA pong_ram (
        .ADDRESS(pong_addr_phys),
        .DATAIN(pong_wdata),
        .MASKWREN(4'b1111),
        .WREN(pong_we),
        .CHIPSELECT(1'b1),
        .CLOCK(clk),
        .STANDBY(1'b0),
        .SLEEP(1'b0),
        .POWEROFF(1'b1),
        .DATAOUT(mem_pong_rdata)
    );
    
    // 4. Input Sources (BRAM Integration)
    wire [15:0] rom_rdata_lo, rom_rdata_hi;
    
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'h76787775757573737676726F717272727576757475787C77706F72726F6C6A6B),
        .INIT_1(256'hA9AFB5B7B1A2907A583F3D454A515A656E727274757375767677767579787575),
        .INIT_2(256'h726D6C6B69696B6B6F736F69686A68666D777A7A7B7775716D6F716F71768298),
        .INIT_3(256'h777876757B7C7A7A7B7F7F7C7C7A76727275716F6F6A686D6D6A686A6D6B6D72),
        .INIT_4(256'h7372737676736F6F767875767876726E6E727476757272737176797676767677),
        .INIT_5(256'h75727475706F74757377767373767876757777777977726E6F72757776716D71),
        .INIT_6(256'h77797A7978797A7A787B7D7B797A7B7D7B7775767674777B7673777B7B767576),
        .INIT_7(256'h7C7C7C7A78797E7E7B7B7B7B7F817E7A7A7A797C81807D7B7977777B7E7F7D78),
        .INIT_8(256'h767776757577747072747476767375797A7A7B787677797A787575797B7A7B7C),
        .INIT_9(256'h7B7879756E6E7172737375757373797A75757778787574787977767878767575),
        .INIT_A(256'h8182828486868382828283837F7B7D7E7B7A77777C7D78787C7C7875777B7C7D),
        .INIT_B(256'h59646D78838B92979DA3A7A8AAAFB0A89E99948E8884827E7A797A7D81838380),
        .INIT_C(256'h494847505E6A737E89939A9E9E9C98908880786E5D4E43362C2727292D37444F),
        .INIT_D(256'h787A7A777C82807E7E7E807E7C7C7E7F7B75777C7E828684807A726A5F4E4A49),
        .INIT_E(256'h717175777675787D7E7B7A7B7B7A7C7E8084817D7F83817C7C7E7E7F807F7E7A),
        .INIT_F(256'h85848282838889827C7C7C7E807F7E7C79777777757275797775757474767675)
    ) ram0 (
        .RDATA(rom_rdata_lo), .RADDR(mem_addr_a[8:1]),
        .RCLK(clk), .RCLKE(1'b1), .RE(seq_layer_id == 0),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(9'd0), .WDATA(16'd0)
    );
    
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0)
    ) ram1 (
        .RDATA(rom_rdata_hi), .RADDR(mem_addr_a[8:1]),
        .RCLK(clk), .RCLKE(1'b1), .RE(seq_layer_id == 0),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(9'd0), .WDATA(16'd0)
    );
    
    // Final Selection for Read Port A (Input BRAM vs SPRAM Ping/Pong)
    wire [15:0] source_word_selected = (seq_layer_id == 0) ? (mem_addr_a[9] ? rom_rdata_hi : rom_rdata_lo) :
                                        (sel_ping ? mem_ping_rdata : mem_pong_rdata);

    // Byte-Mux for A: Provide the correct byte in [7:0]
    assign mem_rdata_a = mem_addr_a_lsb_r ? {8'd0, source_word_selected[15:8]} : {8'd0, source_word_selected[7:0]};
    
    // Systolic DSP cluster
    wire [191:0] cluster_res_flat;

    dsp_cluster u_compute_cluster (
        .clk(clk),
        .rst_n(rst_n),
        .en(cluster_en),
        .clr(cluster_clr),
        .shift_en(cluster_shift_en),
        .a_in_master(cluster_a_stream),
        .b_in_broadcast(cluster_b_stream),
        .bias_in(cluster_bias),
        .cluster_out(cluster_res_flat)
    );

    // Pooling and requantisation are integrated into mem_controller.

    // -------------------------------------------------------------------------
    // Layer sequencer (state: 0=idle, 1=running, 2=setup next, 3=done)
    // -------------------------------------------------------------------------
    reg       seq_start_pulse;
    wire      mem_ctrl_done;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seq_layer_id <= 0;
            seq_start_pulse <= 0;
            seq_state <= 0;
        end else begin
            seq_start_pulse <= 0; // Pulse default
            
            case (seq_state)
                0: begin // Idle, wait for system Trigger (Loader Done)
                    if (start_trigger) begin
                        seq_layer_id <= 0;
                        seq_start_pulse <= 1;
                        seq_state <= 1;
                    end
                end
                
                1: begin // Waiting for Layer to Finish
                    if (mem_ctrl_done) begin
                        if (seq_layer_id == 4) begin
                            // All Layers Done
                            seq_state <= 3; // Done State
                        end else begin
                            seq_layer_id <= seq_layer_id + 1;
                            seq_state <= 2; // Setup delay
                        end
                    end
                end
                
                2: begin // Setup Next Layer
                    seq_start_pulse <= 1;
                    seq_state <= 1;
                end
                
                3: begin
                    // Global Done. Wait for next Trigger.
                    if (start_trigger) begin
                        seq_layer_id <= 0;
                        seq_start_pulse <= 1;
                        seq_state <= 1;
                    end
                end
            endcase
        end
    end

    wire signed [63:0] final_class_0, final_class_1, final_class_2;

    // -------------------------------------------------------------------------
    // Bias and scale ROMs (external to mem_controller)
    // ==========================================

    wire [8:0] rom_addr_out; // Connected to MemController
    wire [15:0] sc_lo_0, sc_lo_1, sc_hi_0, sc_hi_1;
    wire [15:0] sc_lo_mux, sc_hi_mux;
    
    wire [15:0] bias_lo_0, bias_lo_1, bias_hi_0, bias_hi_1;
    wire [15:0] bias_lo_mux, bias_hi_mux;
    
    wire [31:0] rom_bias_in;
    wire [31:0] rom_scale_in;
    wire [4:0]  rom_shift_in;
    
    assign rom_shift_in = 5'd2; // Hardcoded default
    
    wire [7:0] sc_addr = rom_addr_out[7:0];
    wire       sc_bank = rom_addr_out[8];

    // Scale ROMs
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'h00000000000000000000000000000000000000000000C63D6C3D083D693D803D),
        .INIT_1(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_2(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_3(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_4(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_5(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_6(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_7(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_8(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_9(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_A(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_B(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_C(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_D(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_E(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_F(256'h0000000000000000000000000000000000000000000000000000000000000000)
    ) ram_sc_lo_0 (
        .RDATA(sc_lo_0), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    // Low Word - Bank 1
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'h4C001D00C500540055009100A20016005400C100B20097004400790071006000),
        .INIT_1(256'h3A000F005D001000C600C6008B003F0072006E00AC00C20027002200A800AE00),
        .INIT_2(256'h4E0097007F0044004300BA00AD000A004F001B00890097001E00550069004500),
        .INIT_3(256'hA9003E003F001B001F00A000B200C40018001E00890082008B0013005E009200),
        .INIT_4(256'hB7001500A2001A009900BF00C7008F0067006B0066004D002200680064003E00),
        .INIT_5(256'hBA00A4004800580015004300790063008D0010007B00B9007900A100A8006600),
        .INIT_6(256'h19000F001D00610047005300A20098007000880094002500920062003A008200),
        .INIT_7(256'h670074002C00650029007A004A00B4002E00420082004F00C800720088005800),
        .INIT_8(256'h0F0038000D006F00310061001D00A00013009600C7005900C10063007A006000),
        .INIT_9(256'h1C009100C2004B00A5003B004E001700530065006C006B004300AB005100BF00),
        .INIT_A(256'h5800360054008C009200380070005A00A900BE006000A50052005500A000C700),
        .INIT_B(256'h800047003F00800086003A00C60016007E006700B7005D00C200480018009D00),
        .INIT_C(256'h3400B9008B00BD0096007E001A00C4005E00A2005300AE008100B2002F003D00),
        .INIT_D(256'hB30047008A00AA007E00BB0036008A007B00C1009400BF007B00C8005E00C000),
        .INIT_E(256'h3900120083002F001A005400C3003F007C009B00A20055006F009E009D007700),
        .INIT_F(256'h1900AA0028005300BC004F00B40056001A0075001D00AA00B1002D0080002900)
    ) ram_sc_lo_1 (
        .RDATA(sc_lo_1), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    
    // High Word (Bits 16-31) - Bank 0
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'h000000000000000000000000000000000000000000003EC4F32F04850910158B),
        .INIT_1(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_2(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_3(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_4(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_5(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_6(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_7(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_8(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_9(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_A(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_B(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_C(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_D(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_E(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_F(256'h0000000000000000000000000000000000000000000000000000000000000000)
    ) ram_sc_hi_0 (
        .RDATA(sc_hi_0), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    // High Word - Bank 1
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'hFFFF0000FFFFFFFF0000FFFFFFFFFFFF0000FFFFFFFFFFFF0000FFFF00000000),
        .INIT_1(256'h0000FFFF0000FFFFFFFFFFFF00000000FFFFFFFF00000000000000000000FFFF),
        .INIT_2(256'h0000FFFFFFFF00000000FFFFFFFFFFFFFFFF0000FFFFFFFFFFFFFFFFFFFF0000),
        .INIT_3(256'h0000FFFF0000FFFF0000FFFF00000000FFFFFFFF0000FFFFFFFFFFFFFFFF0000),
        .INIT_4(256'hFFFF0000FFFF00000000FFFFFFFFFFFFFFFF0000000000000000FFFF0000FFFF),
        .INIT_5(256'hFFFFFFFFFFFF000000000000FFFF00000000FFFFFFFFFFFF0000000000000000),
        .INIT_6(256'hFFFFFFFFFFFFFFFF0000FFFFFFFF0000000000000000FFFF0000FFFFFFFFFFFF),
        .INIT_7(256'h00000000FFFF0000FFFFFFFF0000FFFF0000FFFFFFFFFFFFFFFFFFFF0000FFFF),
        .INIT_8(256'h00000000FFFF0000FFFFFFFF0000FFFFFFFFFFFFFFFF0000FFFFFFFFFFFF0000),
        .INIT_9(256'h0000FFFFFFFF0000FFFF00000000FFFFFFFF0000FFFFFFFFFFFFFFFFFFFF0000),
        .INIT_A(256'h0000FFFFFFFF00000000FFFF0000FFFF00000000000000000000FFFFFFFF0000),
        .INIT_B(256'h0000FFFFFFFF000000000000FFFFFFFF00000000FFFF0000FFFFFFFFFFFF0000),
        .INIT_C(256'h0000FFFF0000FFFFFFFF00000000FFFF0000FFFFFFFF00000000000000000000),
        .INIT_D(256'hFFFFFFFFFFFF000000000000FFFFFFFFFFFF0000000000000000FFFF00000000),
        .INIT_E(256'hFFFF0000000000000000FFFF0000FFFF00000000FFFFFFFF0000FFFF00000000),
        .INIT_F(256'h00000000FFFFFFFFFFFF000000000000FFFF0000FFFFFFFFFFFFFFFF00000000)
    ) ram_sc_hi_1 (
        .RDATA(sc_hi_1), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    
    // Bias ROMs (Merged)
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'h113E673F55BC1CBB87BE82BE6D3C0F3DB83D3E3ECC3D8ABE34BE033FD43E023F),
        .INIT_1(256'h443F8E3F543F823F9CBFD33EBF3D89BF0BBF413F3E3FFF3F34BF723F813F95BC),
        .INIT_2(256'h3EBD79409BBE63BF2B3F443FB0BF243E893F8F3E0ABE0C3E703FEB3FF23DBA3F),
        .INIT_3(256'hB93EF73CDF3FBE3F603F373F863F413FE93EE23DB03FFA3E823F3E3F7B3F4B3F),
        .INIT_4(256'h173FC9BE09BF823F8F3FFF3E7C3FE73E3FBF2F3F76BF14BFBE3E3B3FB63F0B3F),
        .INIT_5(256'hF4BC2E3F6CBE4D3E0740703F583F153F6B3FABBE6DBEAE3FBA3F30BED23FA63D),
        .INIT_6(256'h01BF4A3E463E833E7ABF0E3FE73F7D3F6ABF223FEE3E353E073FCABD9E3F4D3F),
        .INIT_7(256'hF63FDB3FA43E0740A13F193FEE3E193FF43FDB3EFF3E283FA73F333EF8BE653F),
        .INIT_8(256'h1F3F813FE23F463FAB3D4C3F343FD83EA53F663ECE3E6A3F98BD29BEEA3EB23F),
        .INIT_9(256'h19400D3F823F113FC53FAF3F0D3FBF3C9E3F3DBF983E9B3F323E8A3C0F3F673F),
        .INIT_A(256'h813FA53F8F3FB73F283F433FB73F2D3F26BE143F543EFE3E483FCA3E1140CB3E),
        .INIT_B(256'h643FAB3FAA3FF73F0C3FD23ED23F393F873FBF3FE83EBE3FA43F09BD4E3E283F),
        .INIT_C(256'h3A3FCE3F1F3FC63D413FD33F45BF063F0D40963F0F3F723B993F813FB63F1A3F),
        .INIT_D(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_E(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_F(256'h0000000000000000000000000000000000000000000000000000000000000000)
    ) ram_bias_lo_0 (
        .RDATA(bias_lo_0), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    // Low Word - Bank 1
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'hFF1D0343FFB7FC890255FD25FCB4FDE402D5FD08FE86FD4D001AFC8102AE016E),
        .INIT_1(256'h0299FCF20388FEC7FDE2FEBF013A02CDFDF8FDF1010C03CC00A80167007AFC31),
        .INIT_2(256'h023FFDB4FD3203160061FFD7FCD4FCC0FFC40271FDB9FDD5FC86FDA4FD120306),
        .INIT_3(256'h003EFDB4033BFD8A03B0FF66038D016DFE09FC860283FE6FFD0BFFE6FC6A009D),
        .INIT_4(256'hFF48004EFF1F01100084FDB1FC55FF1DFFA902540110008600E3FEBD0283FDD8),
        .INIT_5(256'hFDE3FCC2FE3301FB03D600B2FF4803DE023FFEAFFF04FF6401AF03AB029A0372),
        .INIT_6(256'hFDA9FD77FFE0FD590209FC77FDDC02BA01D502AB03C4FD5001B2FE44FD20FEF9),
        .INIT_7(256'h00C00104FC6E02A4FDEDFDB80300FF310131FE59FF7AFD20FCB4FD240231FC45),
        .INIT_8(256'h00160310FDB2006DFE27FFB4039BFE16FCC3FFF5FDFE0242FDDEFEFDFF2F005E),
        .INIT_9(256'h02D1FD99FDA503A0FF8A01C700D7FE21FC870221FED4FDF3FD42FDB0FE0D03DC),
        .INIT_A(256'h0099FF1FFDBD02BE02E4FCA00233FF3101C3008F00BB000E0279FCBFFE17017A),
        .INIT_B(256'h0309FDF7FCE3013403BE0033FFF3FCD0017E0343FEB70056FC45FF7AFCD401C8),
        .INIT_C(256'h0020FEDD0355FF42FCAB02E90207FE2F0034FF82FEF703A302860103001B00B9),
        .INIT_D(256'hFCDFFDC0FC2202B102B2016CFE6FFD30FDCE013500FB00E0007AFF3700DF0151),
        .INIT_E(256'hFF0300AC00BC00350211FFCA030CFC1C00120356FE14FE41036AFC9301B50023),
        .INIT_F(256'h03190397FF15FFF1FC9002D002DB000CFFCB005FFDB4FEDEFDCAFD2B03900329)
    ) ram_bias_lo_1 (
        .RDATA(bias_lo_1), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    // High Word - Bank 0
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'hF30450FA09C2C3A8521A561F886C055B0B9E367DB629804EF097F6A2AD506213),
        .INIT_1(256'h54DCCFC0C2A4061ECD1A7D77A274C551E53698F59E42308A01E8E8EA8A43D84B),
        .INIT_2(256'h6A502F3B501FE3211C1602FB1F800071C38AA91B27B70CBA317F0357D9B7F37E),
        .INIT_3(256'hA5787CC86AED16B21A33C4FA67A979A386C2B619F7402EFB4CE46365410D9183),
        .INIT_4(256'h153DCA1E01F294FEF781E5B33355421906C400F9A8D2A06B30323FE7194A7835),
        .INIT_5(256'h3FE7E2C78611D06B6836F2D48FFDC89A5B6703EF10F2B6C66BD48803E1FA6DAC),
        .INIT_6(256'hE3A6C0915EB6553FC47F3A2F507CA9406A405CE241FCB11311B5A74F1073AA2F),
        .INIT_7(256'h7EE05E3FBBD4D92960B6B057EA91A6B7E80FE22345AC8E3688B001DC80C471DE),
        .INIT_8(256'h1F4BD3B1F8B246942680B74BCDD39F7C17D7103F46ADA34E9FB28AC61B16DB21),
        .INIT_9(256'hCA39D01B0BF4F4B37FA195CC60BE78BBA727FBEF591291CA41901F983251AD76),
        .INIT_A(256'h1AA025E9884315DB0B9BA748FCB687299961574469A6A6797D1624CECBCC24FA),
        .INIT_B(256'h4DC1F8E7FAC040D9EBE8631D071DFC055901609F8B63A97D2E4B2F36414F67B6),
        .INIT_C(256'hADF56BE8F068B30D3666CEBBF5B24D0642BB269A01CA826786D12F689B214645),
        .INIT_D(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_E(256'h0000000000000000000000000000000000000000000000000000000000000000),
        .INIT_F(256'h0000000000000000000000000000000000000000000000000000000000000000)
    ) ram_bias_hi_0 (
        .RDATA(bias_hi_0), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    // High Word - Bank 1
    SB_RAM40_4K #(
        .READ_MODE(0), .WRITE_MODE(0),
        .INIT_0(256'hFFFF0000FFFFFFFF0000FFFFFFFFFFFF0000FFFFFFFFFFFF0000FFFF00000000),
        .INIT_1(256'h0000FFFF0000FFFFFFFFFFFF00000000FFFFFFFF00000000000000000000FFFF),
        .INIT_2(256'h0000FFFFFFFF00000000FFFFFFFFFFFFFFFF0000FFFFFFFFFFFFFFFFFFFF0000),
        .INIT_3(256'h0000FFFF0000FFFF0000FFFF00000000FFFFFFFF0000FFFFFFFFFFFFFFFF0000),
        .INIT_4(256'hFFFF0000FFFF00000000FFFFFFFFFFFFFFFF0000000000000000FFFF0000FFFF),
        .INIT_5(256'hFFFFFFFFFFFF000000000000FFFF00000000FFFFFFFFFFFF0000000000000000),
        .INIT_6(256'hFFFFFFFFFFFFFFFF0000FFFFFFFF0000000000000000FFFF0000FFFFFFFFFFFF),
        .INIT_7(256'h00000000FFFF0000FFFFFFFF0000FFFF0000FFFFFFFFFFFFFFFFFFFF0000FFFF),
        .INIT_8(256'h00000000FFFF0000FFFFFFFF0000FFFFFFFFFFFFFFFF0000FFFFFFFFFFFF0000),
        .INIT_9(256'h0000FFFFFFFF0000FFFF00000000FFFFFFFF0000FFFFFFFFFFFFFFFFFFFF0000),
        .INIT_A(256'h0000FFFFFFFF00000000FFFF0000FFFF00000000000000000000FFFFFFFF0000),
        .INIT_B(256'h0000FFFFFFFF000000000000FFFFFFFF00000000FFFF0000FFFFFFFFFFFF0000),
        .INIT_C(256'h0000FFFF0000FFFFFFFF00000000FFFF0000FFFFFFFF00000000000000000000),
        .INIT_D(256'hFFFFFFFFFFFF000000000000FFFFFFFFFFFF0000000000000000FFFF00000000),
        .INIT_E(256'hFFFF0000000000000000FFFF0000FFFF00000000FFFFFFFF0000FFFF00000000),
        .INIT_F(256'h00000000FFFFFFFFFFFF000000000000FFFF0000FFFFFFFFFFFFFFFF00000000)
    ) ram_bias_hi_1 (
        .RDATA(bias_hi_1), .RADDR(sc_addr), .RCLK(clk), .RCLKE(1'b1), .RE(1'b1),
        .WCLK(clk), .WCLKE(1'b0), .WE(1'b0), .WADDR(8'd0), .WDATA(16'd0)
    );
    
    assign sc_lo_mux = (sc_bank) ? sc_lo_1 : sc_lo_0;
    assign sc_hi_mux = (sc_bank) ? sc_hi_1 : sc_hi_0;
    
    assign bias_lo_mux = (sc_bank) ? bias_lo_1 : bias_lo_0;
    assign bias_hi_mux = (sc_bank) ? bias_hi_1 : bias_hi_0;
    
    assign rom_bias_in = {bias_hi_mux, bias_lo_mux};
    assign rom_scale_in = {sc_hi_mux, sc_lo_mux};

    mem_controller u_mem_ctrl (
        .clk(clk),
        .rst_n(rst_n),
        .layer_id(seq_layer_id),
        .start_layer(seq_start_pulse), 
        .layer_done(mem_ctrl_done),
        
        .read_addr_a(mem_addr_a),
        .read_addr_b(mem_addr_b),
        .rdata_a(mem_rdata_a), 
        .rdata_b(mem_rdata_b), 
        
        .dsp_a_out(cluster_a_stream),
        .dsp_b_out(cluster_b_stream),
        .dsp_bias_out(cluster_bias), 
        .cluster_en(cluster_en),
        .cluster_clr(cluster_clr),
        .cluster_shift_en(cluster_shift_en),
        .cluster_res_in(cluster_res_flat),
        
        .mem_we(ctrl_mem_we),
        .write_addr(ctrl_write_addr),
        .write_data(ctrl_write_data),
        .sel_ping_read(sel_ping),

        .final_out_0(final_class_0),
        .final_out_1(final_class_1),
        .final_out_2(final_class_2),
        
        .rom_addr_out(rom_addr_out),
        .rom_bias_in(rom_bias_in),
        .rom_scale_in(rom_scale_in),
        .rom_shift_in(rom_shift_in)
    );

    // -------------------------------------------------------------------------
    // Final result capture and readout (sequential RAM)
    // -------------------------------------------------------------------------
    reg [15:0] result_ram [0:15]; // 12 words in use (0..11)

    reg [3:0]  capture_cnt;
    reg        capture_active;
    reg [15:0] capture_wdata;

    reg [3:0]  readout_idx;

    // RAM Signals
    wire [3:0] ram_addr;
    wire       ram_we;
    wire [15:0] ram_wdata;
    reg [15:0] ram_rdata;
    
    // 1. Capture FSM (Triggered by L5 Done)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            capture_active <= 0;
            capture_cnt <= 0;
        end else begin
            if (mem_ctrl_done && (seq_layer_id == 4)) begin
                capture_active <= 1;
                capture_cnt <= 0;
            end else if (capture_active) begin
                if (capture_cnt == 11) capture_active <= 0;
                else capture_cnt <= capture_cnt + 1;
            end
        end
    end
    
    // 2. Data Mux for Writing
    always @(*) begin
        case (capture_cnt)
            0: capture_wdata = final_class_0[15:0];
            1: capture_wdata = final_class_0[31:16];
            2: capture_wdata = final_class_0[47:32];
            3: capture_wdata = final_class_0[63:48];
            
            4: capture_wdata = final_class_1[15:0];
            5: capture_wdata = final_class_1[31:16];
            6: capture_wdata = final_class_1[47:32];
            7: capture_wdata = final_class_1[63:48];
            
            8: capture_wdata = final_class_2[15:0];
            9: capture_wdata = final_class_2[31:16];
            10: capture_wdata = final_class_2[47:32];
            11: capture_wdata = final_class_2[63:48];
            default: capture_wdata = 0;
        endcase
    end

    // 3. RAM Access Control (Priority: Capture > Readout)
    // If Capturing, Write. If Done (Readout), Read.
    assign ram_we = capture_active;
    assign ram_addr  = (capture_active) ? capture_cnt : readout_idx;
    assign ram_wdata = capture_wdata;
    
    // 4. Infer Register/RAM Block
    always @(posedge clk) begin
        if (ram_we) result_ram[ram_addr] <= ram_wdata;
        ram_rdata <= result_ram[ram_addr];
    end
    
    // Readout: cycle through the result RAM (0..11) once inference is done.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            readout_idx <= 0;
        end else if (seq_state == 3 && !capture_active) begin
            if (readout_idx == 11) readout_idx <= 0;
            else readout_idx <= readout_idx + 1;
        end else if (!capture_active && seq_state != 3) begin
            readout_idx <= 0;
        end
    end

    // -------------------------------------------------------------------------
    // Debug / status outputs
    // -------------------------------------------------------------------------
    assign debug_bus1[0] = ping_we;
    assign debug_bus1[1] = pong_we;
    assign debug_bus1[2] = (system_run_mode && (seq_layer_id == 2) && (seq_state == 1));
    assign debug_bus1[3] = (system_run_mode && (seq_layer_id == 3) && (seq_state == 1));
    assign debug_bus1[4] = (system_run_mode && (seq_layer_id == 4) && (seq_state == 1));
    assign debug_bus1[5] = cluster_en;
    assign debug_bus1[6] = cluster_clr;

    assign debug_bus3 = rom_rdata_lo[15:8];
    assign debug_bus2 = rom_rdata_lo[7:0];

    // Keep-alive: fold all memory read ports into the LEDs so synthesis does
    // not prune the read paths.
    wire ka_ram = ^mem_rdata_a ^ ^mem_rdata_b ^ ^rom_bias_in ^ ^rom_scale_in;
    wire [2:0] obs_result = final_class_0[2:0] ^ final_class_1[2:0] ^ final_class_2[2:0];

    assign led_green = seq_layer_id[0] ^ obs_result[1] ^ ka_ram;
    assign led_blue  = seq_layer_id[1] ^ obs_result[2];
    assign led_red   = seq_layer_id[2];

endmodule
