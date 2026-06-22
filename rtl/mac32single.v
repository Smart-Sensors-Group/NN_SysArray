`default_nettype none

// -----------------------------------------------------------------------------
// mac32single
//
// One multiply-accumulate compute unit built on a single iCE40 SB_MAC16 hard
// block, configured in dual-8x8 signed mode. Each cycle it computes two signed
// 8x8 products and accumulates them. Asserting `clr` preloads the accumulator
// with the 32-bit bias (via the C/D ports), starting a fresh dot product.
//
//   en  = 0 : hold accumulator
//   clr = 1 : accumulator <= bias  (load)
//   else    : accumulator <= accumulator + A*B
// -----------------------------------------------------------------------------
module mac32single (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        en,   // enable MAC
    input  wire        clr,  // clear/preload accumulator with bias

    input  wire [15:0] a_in, // { A2[7:0], A1[7:0] }
    input  wire [15:0] b_in, // { B2[7:0], B1[7:0] }

    input  wire signed [31:0] c_bias, // bias, preloaded on clr

    output wire signed [31:0] y_out
);

    wire signed [31:0] mac_result;

    wire [15:0] dsp_a = a_in;
    wire [15:0] dsp_b = b_in;

    // Bias is split across the C (high) and D (low) ports for preload.
    wire [15:0] dsp_c = c_bias[31:16];
    wire [15:0] dsp_d = c_bias[15:0];

    SB_MAC16 #(
        .A_REG(0), .B_REG(0), .C_REG(0), .D_REG(0),
        .TOP_8x8_MULT_REG(0), .BOT_8x8_MULT_REG(0),

        .TOPOUTPUT_SELECT(2'b11),     // add/sub output (accumulator)

        // Bottom half: A_lo * B_lo + accumulator feedback
        .BOTADDSUB_LOWERINPUT(2'b00),
        .BOTADDSUB_UPPERINPUT(1'b1),  // accumulator feedback
        .BOTADDSUB_CARRYSELECT(2'b00),

        // Top half: A_hi * B_hi + bottom result
        .TOPADDSUB_LOWERINPUT(2'b00),
        .TOPADDSUB_UPPERINPUT(1'b1),  // bottom output feedback
        .TOPADDSUB_CARRYSELECT(2'b00),

        .BOTOUTPUT_SELECT(2'b11),     // add/sub output (passed to top)

        .MODE_8x8(1),                 // dual 8x8 mode
        .A_SIGNED(1),
        .B_SIGNED(1)
    ) u_dsp (
        .CLK(clk),
        .CE(en),
        .A(dsp_a), .B(dsp_b),
        .C(dsp_c), .D(dsp_d),

        .IRSTTOP(1'b0), .IRSTBOT(1'b0),
        .ORSTTOP(1'b0), .ORSTBOT(1'b0),

        .AHOLD(1'b0), .BHOLD(1'b0), .CHOLD(1'b0), .DHOLD(1'b0),
        .OLOADTOP(clr), .OLOADBOT(clr), // load bias when clr is high

        .ADDSUBTOP(1'b0), .ADDSUBBOT(1'b0), // 0 = add
        .OHOLDTOP(1'b0), .OHOLDBOT(1'b0),
        .CI(1'b0), .ACCUMCI(1'b0), .SIGNEXTIN(1'b0),
        .O(mac_result),
        .CO(), .ACCUMCO(), .SIGNEXTOUT()
    );

    // Bias is already folded into the accumulator; output is the raw result.
    assign y_out = mac_result;

endmodule
