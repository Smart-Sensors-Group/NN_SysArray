`default_nettype none

// -----------------------------------------------------------------------------
// uart_tx
//
// 8-N-1 UART transmitter. Accepts a byte on `data` when `valid` is asserted
// while `ready` is high, then shifts it out LSB first at the configured baud
// rate. `ready` is de-asserted for the duration of the transfer.
// -----------------------------------------------------------------------------
module uart_tx #(
    parameter CLK_FREQ  = 24000000,
    parameter BAUD_RATE = 115200
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire       valid,
    input  wire [7:0] data,
    output reg        tx,
    output reg        ready
);

    localparam CLK_PER_BIT = CLK_FREQ / BAUD_RATE;
    localparam CNT_WIDTH   = $clog2(CLK_PER_BIT);

    localparam S_IDLE  = 0;
    localparam S_START = 1;
    localparam S_DATA  = 2;
    localparam S_STOP  = 3;

    reg [1:0]           state;
    reg [CNT_WIDTH-1:0] clk_cnt;
    reg [2:0]           bit_cnt;
    reg [7:0]           tx_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state   <= S_IDLE;
            tx      <= 1'b1;
            ready   <= 1'b1;
            clk_cnt <= 0;
            bit_cnt <= 0;
            tx_data <= 0;
        end else begin
            case (state)
                S_IDLE: begin
                    tx <= 1'b1;
                    if (valid) begin
                        state   <= S_START;
                        tx_data <= data;
                        ready   <= 1'b0;
                        clk_cnt <= 0;
                    end else begin
                        ready <= 1'b1;
                    end
                end

                S_START: begin
                    tx <= 1'b0;
                    if (clk_cnt == CLK_PER_BIT - 1) begin
                        state   <= S_DATA;
                        clk_cnt <= 0;
                        bit_cnt <= 0;
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end

                S_DATA: begin
                    tx <= tx_data[bit_cnt];
                    if (clk_cnt == CLK_PER_BIT - 1) begin
                        clk_cnt <= 0;
                        if (bit_cnt == 7) state <= S_STOP;
                        else              bit_cnt <= bit_cnt + 1;
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end

                S_STOP: begin
                    tx <= 1'b1;
                    if (clk_cnt == CLK_PER_BIT - 1) begin
                        state   <= S_IDLE;
                        clk_cnt <= 0;
                        ready   <= 1'b1;
                    end else begin
                        clk_cnt <= clk_cnt + 1;
                    end
                end
            endcase
        end
    end
endmodule
