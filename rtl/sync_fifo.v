`default_nettype none

// -----------------------------------------------------------------------------
// sync_fifo
//
// Single-clock synchronous FIFO with first-word-fall-through-style latched
// read. Parameterisable data width and depth. Read data is registered, so it
// appears one cycle after r_en is asserted.
// -----------------------------------------------------------------------------
module sync_fifo #(
    parameter DATA_WIDTH = 8,
    parameter DEPTH      = 256
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Write interface
    input  wire                  w_en,
    input  wire [DATA_WIDTH-1:0] w_data,
    output wire                  full,

    // Read interface
    input  wire                  r_en,
    output reg  [DATA_WIDTH-1:0] r_data,
    output wire                  empty,

    // Occupancy
    output reg [$clog2(DEPTH):0] count
);

    reg [DATA_WIDTH-1:0]    mem [0:DEPTH-1];
    reg [$clog2(DEPTH)-1:0] w_ptr, r_ptr;

    assign full  = (count == DEPTH);
    assign empty = (count == 0);

    always @(posedge clk) begin
        if (w_en && !full) begin
            mem[w_ptr] <= w_data;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_ptr  <= 0;
            r_ptr  <= 0;
            count  <= 0;
            r_data <= 0;
        end else begin
            if (w_en && !full) begin
                w_ptr <= (w_ptr == DEPTH-1) ? 0 : w_ptr + 1;
                if (!r_en || empty) begin
                    count <= count + 1;
                end
            end

            if (r_en && !empty) begin
                r_data <= mem[r_ptr];
                r_ptr  <= (r_ptr == DEPTH-1) ? 0 : r_ptr + 1;
                if (!w_en || full) begin
                    count <= count - 1;
                end
            end
        end
    end

endmodule
