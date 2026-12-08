`timescale 1ns/1ps
// 8N1 UART. CLKS_PER_BIT=109 gives 917431 baud to roughly match 921600.
module bench_uart_rx #(parameter integer CLKS_PER_BIT=109)(
    input wire clk, rst, rx,
    output reg [7:0] data,
    output reg valid
);
    (* ASYNC_REG="TRUE" *) reg rx_meta=1'b1, rx_sync=1'b1;
    reg [15:0] timer;
    reg [2:0] bitno;
    reg [7:0] shift;
    reg [1:0] state;
    always @(posedge clk) begin
        rx_meta <= rx;
        rx_sync <= rx_meta;
        valid <= 0;
        if (rst) begin
            state <= 0;
            timer <= 0;
            bitno <= 0;
            shift <= 0;
            data <= 0;
        end else case(state)
            0: if(!rx_sync) begin
                state <= 1;
                timer <= CLKS_PER_BIT/2;
            end
            1: if(timer!=0) 
                    timer <= timer - 1'b1;
                else if(!rx_sync) begin
                    state <= 2;
                    timer <= CLKS_PER_BIT - 1;
                    bitno <= 0;
                end else
                    state <= 0;
            2: if(timer!=0) 
                    timer <= timer - 1'b1;
                else begin
                    shift[bitno] <= rx_sync;
                    timer <= CLKS_PER_BIT - 1;
                    if(bitno == 7)
                        state <= 3;
                    else
                        bitno <= bitno + 1'b1;
                end
            3: if(timer!=0)
                    timer <= timer - 1'b1;
               else begin
                    if(rx_sync) begin
                        data <= shift;
                        valid <= 1;
                    end
                    state<=0;
               end
        endcase
    end
endmodule

module bench_uart_tx #(parameter integer CLKS_PER_BIT=109)(
    input wire clk, rst, start,
    input wire [7:0] data,
    output reg tx,
    output reg busy,
    output reg done
);
    reg [15:0] timer;
    reg [3:0] bitno;
    reg [9:0] shift;
    always @(posedge clk) begin
        done<=0;
        if(rst) begin
            tx <= 1;
            busy <= 0;
            timer <= 0;
            bitno <= 0;
            shift <= 10'h3ff;
        end
        else if(!busy) begin
            tx <= 1;
            if(start) begin
                shift <= {1'b1,data,1'b0};
                tx <= 0;
                busy <= 1;
                timer <= CLKS_PER_BIT - 1;
                bitno <= 0;
            end
        end else if(timer!=0)
            timer <= timer - 1'b1;
        else if(bitno==9) begin
            tx <= 1;
            busy <= 0;
            done <= 1;
        end
        else begin
            bitno <= bitno + 1'b1;
            shift <= {1'b1,shift[9:1]};
            tx <= shift[1];
            timer <= CLKS_PER_BIT - 1;
        end
    end
endmodule

