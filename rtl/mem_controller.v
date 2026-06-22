`default_nettype none

// -----------------------------------------------------------------------------
// mem_controller
//
// Per-layer convolution sequencer and datapath controller. For the active
// layer it generates feature/weight read addresses, drives the systolic DSP
// cluster, pools the results, requantises them (scale + shift + clamp to int8),
// packs two int8 results per 16-bit word, and writes them back to memory.
//
// Loop nest (output-channel-major):
//   for Cout:
//     for X (spatial, batched by 6):
//       for Cin:
//         for K (kernel)
//
// Layer 4 is the fully-connected head: its 64-bit results are exposed on the
// final_out_* ports instead of being written back.
// -----------------------------------------------------------------------------
module mem_controller (
    input  wire        clk,
    input  wire        rst_n,

    // System config
    input  wire [2:0]  layer_id,
    input  wire        start_layer,
    output reg         layer_done,

    // Memory read interfaces
    output reg  [15:0] read_addr_a, // features (byte address)
    output reg  [15:0] read_addr_b, // weights  (byte address)
    input  wire [15:0] rdata_a,
    input  wire [15:0] rdata_b,

    // DSP cluster interface
    output reg  [15:0] dsp_a_out,
    output reg  [15:0] dsp_b_out,
    output wire [31:0] dsp_bias_out,
    output reg         cluster_en,
    output reg         cluster_clr,
    output wire        cluster_shift_en,
    input  wire [191:0] cluster_res_in,

    // Memory write interface
    output reg         mem_we,
    output reg  [13:0] write_addr,
    output reg  [15:0] write_data,

    output wire        sel_ping_read,

    // Final layer outputs (FC head)
    output reg signed [63:0] final_out_0,
    output reg signed [63:0] final_out_1,
    output reg signed [63:0] final_out_2,

    // External ROM interface (bias / scale / shift)
    output wire [8:0]  rom_addr_out,
    input  wire [31:0] rom_bias_in,
    input  wire [31:0] rom_scale_in,
    input  wire [4:0]  rom_shift_in
);

    // -------------------------------------------------------------------------
    // Requantisation multiplier (Acc * Scale)
    // -------------------------------------------------------------------------
    reg         mul_trigger;
    reg  [31:0] mul_a;
    wire        mul_done;
    wire signed [63:0] mul_result;

    mul64signed u_scaler (
        .clk(clk),
        .rst_n(rst_n),
        .in_valid(mul_trigger),
        .A32(mul_a),
        .B32(rom_scale_in),
        .busy(),
        .valid_out(mul_done),
        .MUL64(mul_result)
    );

    // -------------------------------------------------------------------------
    // Per-layer configuration
    // -------------------------------------------------------------------------
    reg [9:0]  cfg_in_width;
    reg [7:0]  cfg_kernel_sz;
    reg [3:0]  cfg_padding;
    reg [1:0]  cfg_pool_mode; // 0=Max, 1=GAP, 2=Bypass
    reg [9:0]  cfg_out_ch;
    reg [7:0]  cfg_in_ch;

    always @* begin
        cfg_in_width  = 512;
        cfg_kernel_sz = 9;
        cfg_padding   = 4;
        cfg_out_ch    = 16;
        cfg_in_ch     = 1;
        cfg_pool_mode = 0;

        case (layer_id)
            0: begin cfg_in_width=512; cfg_kernel_sz=9; cfg_padding=4; cfg_out_ch=16;  cfg_in_ch=1;   cfg_pool_mode=0; end
            1: begin cfg_in_width=256; cfg_kernel_sz=9; cfg_padding=4; cfg_out_ch=32;  cfg_in_ch=16;  cfg_pool_mode=0; end
            2: begin cfg_in_width=128; cfg_kernel_sz=9; cfg_padding=4; cfg_out_ch=64;  cfg_in_ch=32;  cfg_pool_mode=0; end
            3: begin cfg_in_width=64;  cfg_kernel_sz=5; cfg_padding=2; cfg_out_ch=128; cfg_in_ch=64;  cfg_pool_mode=1; end
            4: begin cfg_in_width=1;   cfg_kernel_sz=1; cfg_padding=0; cfg_out_ch=3;   cfg_in_ch=128; cfg_pool_mode=2; end
        endcase
    end

    assign cluster_shift_en = 1'b1;

    // ROM and ping-pong mappings.
    assign rom_addr_out  = cnt_cout[8:0];
    assign dsp_bias_out  = rom_bias_in;
    assign sel_ping_read = (layer_id[0] == 0);

    // -------------------------------------------------------------------------
    // FSM state and loop counters
    // -------------------------------------------------------------------------
    localparam S_IDLE    = 0;
    localparam S_INIT    = 1;
    localparam S_PRIME   = 2;
    localparam S_COMPUTE = 3;
    localparam S_POOLING = 4;
    localparam S_SCALE   = 5;
    localparam S_PACK    = 6;
    localparam S_DONE    = 7;

    reg [3:0] state;
    reg [8:0] cnt_cout; // outer: output channel
    reg [9:0] cnt_x;    // middle: spatial batch
    reg [7:0] cnt_k;    // inner: kernel position
    reg [7:0] cnt_cin;  // innermost: input channel
    reg [3:0] prime_ctr;

    // Pooling registers
    reg signed [31:0] v0, v1, v2, v3, v4, v5;
    reg signed [31:0] gap_acc;

    // Scaling / packing registers
    reg [1:0] pack_cnt;
    reg [1:0] pack_limit;
    reg [7:0] pack_buf;
    reg       pack_has_byte;

    // Address logic
    reg signed [13:0] logic_x_addr;

    // Weight base address: Base + (k * Cin) + cin.
    wire [15:0] base_weight_byte_addr = (layer_id == 4) ? (cnt_cout * 128) :
                                        (layer_id == 3) ? (cnt_cout * (5*64)) :
                                        (layer_id == 2) ? (cnt_cout * (9*32)) :
                                        (layer_id == 1) ? (cnt_cout * (9*16)) :
                                                          (cnt_cout * 9);

    // Requantised output: sign -> 0, saturate high -> 255, else take byte.
    reg [7:0] clamped;
    assign clamped = mul_result[63]          ? 8'd0   :
                     |mul_result[62:40]      ? 8'd255 : mul_result[39:32];

    // -------------------------------------------------------------------------
    // Main FSM
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            layer_done    <= 0;
            read_addr_a   <= 0;
            read_addr_b   <= 0;
            cluster_en    <= 0;
            cluster_clr   <= 1;
            dsp_a_out     <= 0;
            dsp_b_out     <= 0;
            cnt_cout      <= 0;
            cnt_x         <= 0;
            cnt_k         <= 0;
            cnt_cin       <= 0;
            prime_ctr     <= 0;
            gap_acc       <= 0;
            mul_trigger   <= 0;
            mul_a         <= 0;
            mem_we        <= 0;
            write_addr    <= 0;
            write_data    <= 0;
            pack_cnt      <= 0;
            pack_has_byte <= 0;
            pack_buf      <= 0;
            final_out_0   <= 0;
            final_out_1   <= 0;
            final_out_2   <= 0;
        end else begin
            cluster_clr <= 0;
            mul_trigger <= 0;
            mem_we      <= 0;

            case (state)
                S_IDLE: begin
                    layer_done <= 0;
                    if (start_layer) begin
                        state         <= S_INIT;
                        cnt_cout      <= 0;
                        cnt_x         <= 0;
                        write_addr    <= 0;
                        pack_has_byte <= 0;
                    end
                end

                S_INIT: begin
                    state       <= S_PRIME;
                    prime_ctr   <= 0;
                    cnt_cin     <= 0;
                    cluster_clr <= 1; // clear accumulators
                    cluster_en  <= 1;
                    gap_acc     <= 0;
                end

                S_PRIME: begin
                    logic_x_addr = $signed({1'b0, cnt_x}) - $signed({8'b0, cfg_padding}) + $signed({8'b0, prime_ctr});

                    if (logic_x_addr < 0 || logic_x_addr >= cfg_in_width) begin
                        read_addr_a <= 0;
                        dsp_a_out   <= 0;
                    end else begin
                        read_addr_a <= (logic_x_addr * cfg_in_ch) + cnt_cin;
                        if (prime_ctr > 0) dsp_a_out <= {{8{rdata_a[7]}}, rdata_a[7:0]};
                    end

                    if (prime_ctr == 6) begin // pipeline fill complete
                        state <= S_COMPUTE;
                        cnt_k <= 0;
                    end else begin
                        prime_ctr <= prime_ctr + 1;
                    end
                end

                S_COMPUTE: begin
                    cluster_en <= 1;

                    logic_x_addr = $signed({1'b0, cnt_x}) - $signed({8'b0, cfg_padding}) + 6 + $signed({8'b0, cnt_k});

                    if (logic_x_addr < 0 || logic_x_addr >= cfg_in_width) begin
                        read_addr_a <= 0;
                    end else begin
                        read_addr_a <= (logic_x_addr * cfg_in_ch) + cnt_cin;
                    end

                    read_addr_b <= base_weight_byte_addr + (cnt_k * cfg_in_ch) + cnt_cin;

                    if (logic_x_addr < 0 || logic_x_addr >= cfg_in_width) dsp_a_out <= 0;
                    else dsp_a_out <= {{8{rdata_a[7]}}, rdata_a[7:0]};

                    dsp_b_out <= {{8{rdata_b[7]}}, rdata_b[7:0]};

                    if (cnt_k + 1 == cfg_kernel_sz) begin
                        if (cnt_cin + 1 == cfg_in_ch) begin
                            // Output channel complete for this batch.
                            state      <= S_POOLING;
                            cluster_en <= 0;
                            v0 <= cluster_res_in[31:0];
                            v1 <= cluster_res_in[63:32];
                            v2 <= cluster_res_in[95:64];
                            v3 <= cluster_res_in[127:96];
                            v4 <= cluster_res_in[159:128];
                            v5 <= cluster_res_in[191:160];
                        end else begin
                            cnt_cin   <= cnt_cin + 1;
                            state     <= S_PRIME;
                            prime_ctr <= 0;
                        end
                    end else begin
                        cnt_k <= cnt_k + 1;
                    end
                end

                S_POOLING: begin
                    case (cfg_pool_mode)
                        0: begin // Max pool
                            v0 <= (v0 > v1) ? v0 : v1;
                            v1 <= (v2 > v3) ? v2 : v3;
                            v2 <= (v4 > v5) ? v4 : v5;
                            pack_limit <= 3;
                            state      <= S_SCALE;
                            pack_cnt   <= 0;
                        end
                        1: begin // Global average pool
                            gap_acc <= gap_acc + v0 + v1 + v2 + v3 + v4 + v5;
                            cnt_x   <= cnt_x + 6;
                            if (cnt_x + 6 >= cfg_in_width) begin
                                mul_a       <= gap_acc;
                                mul_trigger <= 1;
                                pack_limit  <= 1;
                                pack_cnt    <= 0;
                                state       <= S_SCALE;
                            end else begin
                                state <= S_INIT; // next spatial batch
                            end
                        end
                        2: begin // Bypass
                            pack_limit <= 1;
                            state      <= S_SCALE;
                            pack_cnt   <= 0;
                        end
                    endcase
                end

                S_SCALE: begin
                    if (!mul_trigger && !mul_done) begin
                        case (pack_cnt)
                            0: mul_a <= v0;
                            1: mul_a <= v1;
                            2: mul_a <= v2;
                        endcase
                        mul_trigger <= 1;
                    end

                    if (mul_done) begin
                        state <= S_PACK;
                    end
                end

                S_PACK: begin
                    if (layer_id == 4) begin
                        case (pack_cnt)
                            0: final_out_0 <= mul_result;
                            1: final_out_1 <= mul_result;
                            2: final_out_2 <= mul_result;
                        endcase
                    end else if (pack_has_byte) begin
                        write_data    <= {clamped, pack_buf};
                        mem_we        <= 1;
                        write_addr    <= write_addr + 1;
                        pack_has_byte <= 0;
                    end else begin
                        pack_buf      <= clamped;
                        pack_has_byte <= 1;
                    end

                    if (pack_cnt + 1 == pack_limit) begin
                        if (cfg_pool_mode == 1) begin // GAP done
                            cnt_cout <= cnt_cout + 1;
                            cnt_x    <= 0;
                            if (cnt_cout + 1 == cfg_out_ch) state <= S_DONE;
                            else                            state <= S_INIT;
                        end else begin
                            cnt_x <= cnt_x + 6;
                            if (cnt_x + 6 >= cfg_in_width) begin
                                // Spatial scan complete for this output channel.
                                cnt_cout <= cnt_cout + 1;
                                cnt_x    <= 0;
                                if (cnt_cout + 1 == cfg_out_ch) state <= S_DONE;
                                else                            state <= S_INIT;
                            end else begin
                                state <= S_INIT; // next spatial batch
                            end
                        end
                    end else begin
                        pack_cnt <= pack_cnt + 1;
                        state    <= S_SCALE;
                    end
                end

                S_DONE: begin
                    // Flush a lingering unpaired byte before signalling done.
                    if (pack_has_byte) begin
                        write_data    <= {8'd0, pack_buf};
                        mem_we        <= 1;
                        write_addr    <= write_addr + 1;
                        pack_has_byte <= 0;
                    end else begin
                        layer_done <= 1;
                        state      <= S_IDLE;
                    end
                end
            endcase
        end
    end

endmodule
