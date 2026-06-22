`default_nettype none

// -----------------------------------------------------------------------------
// uart_rx
//
// 8-N-1 UART receiver. Samples the RX line at the middle of each bit period
// (LSB first) and pulses `valid` for one clock when a full byte is available.
// The input is double-registered to remove metastability.
// -----------------------------------------------------------------------------
module uart_rx #(
    parameter CLK_FREQ  = 24000000,
    parameter BAUD_RATE = 115200
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output reg  [7:0] data,
    output reg        valid
);
    // Clocks per bit, and half-bit offset used to sample mid-period.
    localparam CPB      = CLK_FREQ / BAUD_RATE;
    localparam CPB_HALF = CPB / 2;

    localparam S_IDLE  = 0;
    localparam S_START = 1;
    localparam S_DATA  = 2;
    localparam S_STOP  = 3;
    reg [1:0] state;

    reg [15:0] clk_cnt;
    reg [2:0]  bit_cnt;
    reg [7:0]  shift_reg;

    // Two-stage synchroniser for the asynchronous RX input.
    reg rx_dl, rx_sync;
    always @(posedge clk) begin
        rx_sync <= rx;
        rx_dl   <= rx_sync;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state   <= S_IDLE;
            clk_cnt <= 0;
            bit_cnt <= 0;
            valid   <= 0;
            data    <= 0;
        end else begin
            valid <= 0;

            case (state)
                S_IDLE: begin
                    if (rx_dl == 0) begin // start-bit falling edge
                        state   <= S_START;
                        clk_cnt <= 0;
                    end
                end

                S_START: begin
                    // Sample at mid-bit to confirm a valid start bit.
                    if (clk_cnt == CPB_HALF - 1) begin
                        if (rx_dl == 0) begin
                            state   <= S_DATA;
                            clk_cnt <= 0;
                            bit_cnt <= 0;
                        end else begin
                            state <= S_IDLE; // false start
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end

                S_DATA: begin
                    if (clk_cnt == CPB - 1) begin
                        clk_cnt            <= 0;
                        shift_reg[bit_cnt] <= rx_dl; // LSB first
                        if (bit_cnt == 7) state <= S_STOP;
                        else              bit_cnt <= bit_cnt + 1;
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end

                S_STOP: begin
                    if (clk_cnt == CPB - 1) begin
                        state   <= S_IDLE;
                        clk_cnt <= 0;
                        data    <= shift_reg;
                        valid   <= 1;
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end
            endcase
        end
    end

endmodule
