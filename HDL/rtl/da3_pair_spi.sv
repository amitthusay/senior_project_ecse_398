`timescale 1ns/1ps
module da3_pair_spi #(parameter integer HALF_CYCLES=5)(
    input wire clk,rst,start,mute,
    input wire [15:0] x_code,y_code,
    output wire ready,
    output reg accepted=0,completed=0,zero_completed=0,
    output reg sclk=0,cs_n=1,ldac_n=1,din_x=0,din_y=0,
    output reg muted=0
);
    localparam IDLE=0,SHIFT=1,CS_HOLD=2,LDAC_WAIT=3,LDAC_LOW=4,FINISH=5;
    reg [2:0] state=IDLE;
    reg [15:0] sx=0,sy=0;
    reg [5:0] phase=0;
    reg [4:0] half_count=0;
    reg [2:0] guard_count=0;
    reg zero_pending=1,zero_word=0;
    assign ready = (state==IDLE) && !zero_pending && !mute;
    always @(posedge clk) begin
        accepted <= 0;
        completed <= 0;
        zero_completed <= 0;
        if(rst) begin
            state <= IDLE;
            sx <= 0;
            sy <= 0;
            phase <= 0;
            half_count <= 0;
            guard_count <= 0;
            zero_pending <= 1;
            zero_word <= 0;
            muted <= 0;
            sclk <= 0;
            cs_n <= 1;
            ldac_n <= 1;
            din_x <= 0;
            din_y <= 0;
        end else begin
            if(mute) begin
                zero_pending <= 1;
                muted <= 0;
            end
            case(state)
                IDLE: begin
                    sclk <= 0;
                    cs_n <= 1;
                    ldac_n <= 1;
                    din_x <= 0;
                    din_y <= 0;
                    if(zero_pending || mute) begin
                        zero_pending <= 0;
                        zero_word <= 1;
                        sx <= 0;
                        sy <= 0;
                        cs_n <= 0;
                        phase <= 1;
                        half_count <= HALF_CYCLES - 1;
                        state <= SHIFT;
                    end else if(start) begin
                        zero_word <= 0;
                        sx <= x_code;
                        sy <= y_code;
                        din_x <= x_code[15];
                        din_y <= y_code[15];
                        cs_n <= 0;
                        phase <= 1;
                        half_count <= HALF_CYCLES - 1;
                        state <= SHIFT;
                        muted <= 0;
                        accepted <= 1;
                    end
                end
                SHIFT: if(half_count!=0)
                        half_count <= half_count - 1'b1;
                    else begin
                        half_count <= HALF_CYCLES - 1;
                        if(phase[0])
                            sclk <= 1;
                        else begin
                            sclk <= 0;
                            if(phase!=32) begin
                                sx <= {sx[14:0],1'b0};
                                sy <= {sy[14:0],1'b0};
                                din_x <= sx[14];
                                din_y <= sy[14];
                            end
                        end
                        if(phase==32) begin
                            state <= CS_HOLD;
                            guard_count <= 3;
                        end
                        else
                            phase <= phase + 1'b1;
                    end
                CS_HOLD: if(guard_count!=0)
                        guard_count <= guard_count - 1'b1;
                    else begin
                        cs_n <= 1;
                        din_x <= 0;
                        din_y <= 0;
                        guard_count <= 3;
                        state <= LDAC_WAIT;
                    end
                LDAC_WAIT: if(guard_count!=0)
                        guard_count <= guard_count - 1'b1;
                    else begin
                        ldac_n <= 0;
                        guard_count <= 3;
                        state <= LDAC_LOW;
                    end
                LDAC_LOW: if(guard_count!=0)
                        guard_count <= guard_count - 1'b1;
                    else begin 
                        ldac_n <= 1;
                        state <= FINISH;
                    end
                FINISH: begin
                    if(zero_word) begin
                        zero_completed <= 1;
                        muted <= 1;
                    end
                    else
                        completed <= 1;
                    state <= IDLE;
                end
                default: begin
                    state <= IDLE;
                    zero_pending <= 1;
                    muted <= 0;
                    sclk <= 0;
                    cs_n <= 1;
                    ldac_n <= 1;
                    din_x <= 0;
                    din_y <= 0;
                end
            endcase
        end
    end
endmodule
