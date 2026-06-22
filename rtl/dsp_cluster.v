`default_nettype none

// -----------------------------------------------------------------------------
// dsp_cluster
//
// Systolic array of 6 mac32single compute cores producing 6 spatial output
// pixels in parallel.
//
//   - Weights (B) are broadcast: every core sees the same weight word.
//   - Inputs (A) are systolic: core 0 receives the live stream, while cores
//     1..5 receive progressively delayed copies via a shift-register chain.
//   - Bias (C) is broadcast to every core.
//
// Results are concatenated into a flat 192-bit bus (6 x 32-bit).
// -----------------------------------------------------------------------------
module dsp_cluster (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        en,       // enable all MACs
    input  wire        clr,      // clear/preload all accumulators
    input  wire        shift_en, // advance the systolic A chain

    input  wire [15:0] a_in_master,    // input stream feeding core 0
    input  wire [15:0] b_in_broadcast, // weight word, shared by all cores
    input  wire [31:0] bias_in,        // bias word, shared by all cores

    output wire [191:0] cluster_out     // 6 x 32-bit results
);

    // Systolic delay chain for the A operand: a_pipeline[i] is A delayed by i+1.
    reg [15:0] a_pipeline [5:0];

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 6; i = i + 1) a_pipeline[i] <= 0;
        end else if (en && shift_en) begin
            a_pipeline[0] <= a_in_master;
            for (i = 1; i < 6; i = i + 1) begin
                a_pipeline[i] <= a_pipeline[i-1];
            end
        end
    end

    // Per-core A taps: core 0 gets the live stream, core g gets delay g.
    wire [15:0] core_a_inputs [5:0];
    assign core_a_inputs[0] = a_in_master;

    genvar g;
    generate
        for (g = 1; g < 6; g = g + 1) begin : tap_assignment
            assign core_a_inputs[g] = a_pipeline[g-1];
        end
    endgenerate

    wire signed [31:0] core_results [5:0];

    generate
        for (g = 0; g < 6; g = g + 1) begin : cluster_cores
            mac32single u_core (
                .clk(clk),
                .rst_n(rst_n),
                .en(en),
                .clr(clr),
                .a_in(core_a_inputs[g]),
                .b_in(b_in_broadcast),
                .c_bias(bias_in),
                .y_out(core_results[g])
            );

            assign cluster_out[(g*32) +: 32] = core_results[g];
        end
    endgenerate

endmodule
