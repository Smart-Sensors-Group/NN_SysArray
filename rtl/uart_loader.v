`default_nettype none

// -----------------------------------------------------------------------------
// uart_loader
//
// Standalone UART-to-memory loader. Receives a framed binary stream and writes
// it into a 16-bit-wide memory. Frame format:
//
//   magic   : 0x55 0xAA 0x55 0xAA
//   size     : 4 bytes, big-endian  (total payload byte count)
//   address  : 2 bytes, little-endian (start word address)
//   payload  : size bytes, grouped as 16-bit words {high byte, low byte}
//
// Each word write asserts o_we for several cycles for robust capture.
// -----------------------------------------------------------------------------
module uart_loader (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,  // enable loader mode
    input  wire        rx,  // UART RX line

    output reg  [15:0] o_addr,
    output reg  [15:0] o_wdata,
    output reg         o_we,
    output reg         o_done,
    output wire [3:0]  o_state
);

    wire [7:0] rx_byte;
    wire       rx_valid;

    uart_rx #(
        .CLK_FREQ(24000000),
        .BAUD_RATE(38400)
    ) u_rx (
        .clk(clk),
        .rst_n(rst_n),
        .rx(rx),
        .data(rx_byte),
        .valid(rx_valid)
    );

    localparam S_IDLE     = 0;
    localparam S_MAGIC_0  = 1;
    localparam S_MAGIC_1  = 2;
    localparam S_MAGIC_2  = 3;
    localparam S_MAGIC_3  = 4;
    localparam S_SIZE_0   = 5;
    localparam S_INC_ADDR = 6;
    localparam S_SIZE_1   = 7;
    localparam S_SIZE_2   = 8;
    localparam S_SIZE_3   = 9;
    localparam S_ADDR_LO  = 10;
    localparam S_ADDR_HI  = 11;
    localparam S_DATA_HI  = 12;
    localparam S_DATA_LO  = 13;
    localparam S_WRITE    = 14;
    localparam S_DONE     = 15;

    reg [3:0] state;
    assign o_state = state;

    reg [31:0] expected_bytes;
    reg [31:0] received_bytes;
    reg [3:0]  write_timer;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            o_done         <= 0;
            o_we           <= 0;
            o_addr         <= 0;
            o_wdata        <= 0;
            expected_bytes <= 0;
            received_bytes <= 0;
            write_timer    <= 0;
        end else begin
            o_we <= 0;

            if (en) begin
                case (state)
                    S_IDLE: begin
                        o_done <= 0;
                        if (rx_valid) begin
                            if (rx_byte == 8'h55) state <= S_MAGIC_1;
                        end
                    end

                    S_MAGIC_1: begin
                        if (rx_valid) begin
                            if      (rx_byte == 8'hAA) state <= S_MAGIC_2;
                            else if (rx_byte == 8'h55) state <= S_MAGIC_1;
                            else                       state <= S_IDLE;
                        end
                    end

                    S_MAGIC_2: begin
                        if (rx_valid) begin
                            if (rx_byte == 8'h55) state <= S_MAGIC_3;
                            else                  state <= S_IDLE;
                        end
                    end

                    S_MAGIC_3: begin
                        if (rx_valid) begin
                            if (rx_byte == 8'hAA) state <= S_SIZE_0;
                            else                  state <= S_IDLE;
                        end
                    end

                    // Size: 4 bytes, big-endian.
                    S_SIZE_0: if (rx_valid) begin expected_bytes[31:24] <= rx_byte; state <= S_SIZE_1; end
                    S_SIZE_1: if (rx_valid) begin expected_bytes[23:16] <= rx_byte; state <= S_SIZE_2; end
                    S_SIZE_2: if (rx_valid) begin expected_bytes[15:8]  <= rx_byte; state <= S_SIZE_3; end
                    S_SIZE_3: if (rx_valid) begin
                        expected_bytes[7:0] <= rx_byte;
                        received_bytes      <= 0;
                        state               <= S_ADDR_LO;
                    end

                    // Start address: 2 bytes, little-endian (low, high).
                    S_ADDR_LO: if (rx_valid) begin
                        o_addr[7:0] <= rx_byte;
                        state       <= S_ADDR_HI;
                    end

                    S_ADDR_HI: if (rx_valid) begin
                        o_addr[15:8] <= rx_byte;
                        state        <= S_DATA_HI;
                    end

                    // Payload words: high byte then low byte.
                    S_DATA_HI: begin
                        if (rx_valid) begin
                            o_wdata[15:8]  <= rx_byte;
                            received_bytes <= received_bytes + 1;
                            state          <= S_DATA_LO;
                        end
                    end

                    S_DATA_LO: begin
                        if (rx_valid) begin
                            o_wdata[7:0]   <= rx_byte;
                            received_bytes <= received_bytes + 1;
                            state          <= S_WRITE;
                        end
                    end

                    S_WRITE: begin
                        // Hold write-enable for 16 cycles for robust capture.
                        o_we <= 1;
                        if (write_timer == 15) begin
                            state       <= S_INC_ADDR;
                            write_timer <= 0;
                        end else begin
                            write_timer <= write_timer + 1;
                        end
                    end

                    S_INC_ADDR: begin
                        o_we   <= 0;
                        o_addr <= o_addr + 1;
                        if (received_bytes >= expected_bytes) begin
                            state  <= S_DONE;
                            o_done <= 1;
                        end else begin
                            state <= S_DATA_HI;
                        end
                    end

                    S_DONE: begin
                        o_done <= 0;
                        state  <= S_IDLE;
                    end
                endcase
            end
        end
    end

endmodule
