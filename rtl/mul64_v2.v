`default_nettype none

// -----------------------------------------------------------------------------
// mul64signed
//
// Time-multiplexed signed 32x32 -> 64-bit multiplier built on a single
// SB_MAC16 (16x16 signed). The product is formed from four 16x16 partial
// products (LL, HL, LH, HH) accumulated over successive cycles, with sign
// corrections applied because the low halves are treated as unsigned values
// fed through a signed multiplier.
//
// Protocol: pulse `in_valid` with operands on A32/B32. `busy` is high while
// the FSM runs; `valid_out` pulses for one cycle when MUL64 is ready.
// -----------------------------------------------------------------------------
module mul64signed (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        in_valid,
    input  wire signed [31:0] A32,
    input  wire signed [31:0] B32,

    output reg         busy,
    output reg         valid_out,
    output reg  signed [63:0] MUL64
);

    reg signed [15:0] round_zero_scale = 16'd0;

    localparam S_IDLE  = 3'd0;
    localparam S_LL    = 3'd1;
    localparam S_HL    = 3'd2;
    localparam S_LH    = 3'd3;
    localparam S_HH    = 3'd4;
    localparam S_ROUND = 3'd5;
    localparam S_DONE  = 3'd6;
    reg [2:0] state;

    reg signed [31:0] reg_a, reg_b;
    reg signed [63:0] accumulator;

    reg  signed [15:0] dsp_a, dsp_b;
    wire signed [31:0] dsp_out;
    reg  signed [31:0] dsp_out_r; // pipeline register (1-cycle DSP latency)
    reg [63:0] correction;

    // Lower halves are unsigned magnitudes, zero-extended into a signed port.
    wire signed [15:0] a_lo = {1'b0, reg_a[15:0]};
    wire signed [15:0] b_lo = {1'b0, reg_b[15:0]};
    // Upper halves are signed.
    wire signed [15:0] a_hi = reg_a[31:16];
    wire signed [15:0] b_hi = reg_b[31:16];

    SB_MAC16 #(
        .A_REG(0),
        .B_REG(0),
        .C_REG(0),
        .D_REG(0),
        .TOP_8x8_MULT_REG(0),
        .BOT_8x8_MULT_REG(0),
        .MODE_8x8(1'b0),   // 16x16 mode
        .A_SIGNED(1'b1),
        .B_SIGNED(1'b1)
    ) mac16 (
        .CLK(clk),
        .CE(1'b1),
        .A(dsp_a),
        .B(dsp_b),
        .C(16'd0),
        .D(16'd0),
        .O(dsp_out),

        .AHOLD(1'b0), .BHOLD(1'b0), .CHOLD(1'b0), .DHOLD(1'b0),
        .IRSTTOP(1'b0), .IRSTBOT(1'b0),
        .ORSTTOP(1'b0), .ORSTBOT(1'b0),
        .OLOADTOP(1'b0), .OLOADBOT(1'b0),
        .ADDSUBTOP(1'b0), .ADDSUBBOT(1'b0),
        .CI(1'b0), .ACCUMCI(1'b0), .SIGNEXTIN(1'b0),
        .CO(), .ACCUMCO(), .SIGNEXTOUT()
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            busy        <= 1'b0;
            valid_out   <= 1'b0;
            MUL64       <= 64'sd0;
            reg_a       <= 32'sd0;
            reg_b       <= 32'sd0;
            accumulator <= 64'sd0;
            dsp_a       <= 16'sd0;
            dsp_b       <= 16'sd0;
            dsp_out_r   <= 32'sd0;
        end else begin
            valid_out <= 1'b0;

            // Capture DSP result (1-cycle latency).
            dsp_out_r <= dsp_out;

            case (state)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (in_valid) begin
                        busy        <= 1'b1;
                        reg_a       <= A32;
                        reg_b       <= B32;
                        accumulator <= 64'sd0;

                        // Issue LL: A_lo * B_lo
                        dsp_a <= {1'b0, A32[15:0]};
                        dsp_b <= {1'b0, B32[15:0]};

                        state <= S_LL;
                    end
                end

                // Accumulate A_lo * B_lo with sign correction for unsigned lows.
                S_LL: begin
                    correction = 0;
                    if (reg_a[15]) correction = correction + ({32'b0, reg_b[15:0]} << 16);
                    if (reg_b[15]) correction = correction + ({32'b0, reg_a[15:0]} << 16);

                    accumulator <= accumulator + {{32{dsp_out_r[31]}}, dsp_out_r} + correction;

                    // Issue HL: A_hi * B_lo
                    dsp_a <= a_hi;
                    dsp_b <= b_lo;
                    state <= S_HL;
                end

                // Accumulate (A_hi * B_lo) << 16.
                S_HL: begin
                    correction = 0;
                    if (reg_b[15]) correction = $signed({{16{reg_a[31]}}, reg_a[31:16]}) << 32;

                    accumulator <= accumulator + ({{32{dsp_out_r[31]}}, dsp_out_r} <<< 16) + correction;

                    // Issue LH: A_lo * B_hi
                    dsp_a <= a_lo;
                    dsp_b <= b_hi;
                    state <= S_LH;
                end

                // Accumulate (A_lo * B_hi) << 16.
                S_LH: begin
                    correction = 0;
                    if (reg_a[15]) correction = $signed({{16{reg_b[31]}}, reg_b[31:16]}) << 32;

                    accumulator <= accumulator + ({{32{dsp_out_r[31]}}, dsp_out_r} <<< 16) + correction;

                    // Issue HH: A_hi * B_hi
                    dsp_a <= a_hi;
                    dsp_b <= b_hi;
                    state <= S_HH;
                end

                // Accumulate (A_hi * B_hi) << 32.
                S_HH: begin
                    accumulator <= accumulator +
                        ({{32{dsp_out_r[31]}}, dsp_out_r} <<< 32);

                    state <= S_ROUND;
                end

                S_ROUND: begin
                    accumulator <= ($signed(accumulator) <<< 31) + $signed(round_zero_scale);
                    state <= S_DONE;
                end

                S_DONE: begin
                    MUL64     <= accumulator;
                    valid_out <= 1'b1;
                    busy      <= 1'b0;
                    state     <= S_IDLE;
                end
            endcase
        end
    end

endmodule
