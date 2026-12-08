`timescale 1ns/1ps
// Waveforms produced from image in order pixels are received over UART (i.e. left-right, top-bottom)
// Edge coordinates based on generated Sobel

module basys3_still_scope #(
  parameter integer UART_CLKS_PER_BIT=109, INTERBYTE_TIMEOUT=10000000,
  parameter integer SAMPLE_CYCLES=1000, DWELL_PAIRS=4
)(input wire clk, RsRx, output wire RsTx, output wire [7:0] JB, JC, output wire [3:0] led);
  reg [7:0] power_on_count = 0;
  reg rst = 1;

  // hold rst high for 25(6) cycles after startup, to ensure everything stabilizes
  always @(posedge clk) begin
    if(power_on_count != 255)
      power_on_count <= power_on_count + 1'b1;
    else rst <= 0;
  end

  // initialize wires and connect to ainstance of runtime module
  wire uart_tx, mute_request, arm_request, busy, last_ok;
  wire [31:0] frame_id, valid_pixels, edge_count, edge_crc, ignored_busy_bytes;
  wire frame_start, frame_commit, frame_fail, edge_valid;
  wire [6:0] edge_x, edge_y;
  wire playback_armed,playback_valid,playback_muted,playback_fault,playback_ready;
  native_still_scope_runtime #(.CLKS_PER_BIT(UART_CLKS_PER_BIT),.INTERBYTE_TIMEOUT(INTERBYTE_TIMEOUT)) runtime(
    .clk(clk),.rst(rst),.rx(RsRx),.tx(uart_tx),.mute_request(mute_request),.arm_request(arm_request),
    .playback_armed(playback_armed),.playback_valid(playback_valid),
    .playback_muted(playback_muted),.playback_fault(playback_fault),.playback_ready(playback_ready),
    .busy(busy),.last_ok(last_ok),.frame_id(frame_id),.valid_pixels(valid_pixels),.edge_count(edge_count),
    .edge_crc(edge_crc),.ignored_busy_bytes(ignored_busy_bytes),.frame_start(frame_start),
    .frame_commit(frame_commit),.frame_fail(frame_fail),.edge_valid(edge_valid),.edge_x(edge_x),.edge_y(edge_y));

  // two blocks of ram to store edge coordinates (one for current output, one for parallel input if needed)
  (* ram_style="block" *) reg [13:0] coordinate0[0:16383]; // 14 bits for every pixel in 128x128 image
  (* ram_style="block" *) reg [13:0] coordinate1[0:16383]; // 7 bits to x-cordinate, 7 to y
  reg active_bank=0, active_valid=0, pending_bank=1, pending_valid=0; // start with first block active and second pending
  reg capture_bank=1, capture_busy=0, armed=0; // 
  reg [14:0] capture_count=0, active_count=0, pending_count=0, point_index=0;
  reg [31:0] committed_frames=0, displayed_frames=0, replaced_pending=0, ownership_faults=0, completed_pairs=0, sample_countdown=3;
  reg [13:0] coordinate_read0=0, coordinate_read1=0;
  wire [13:0] coordinate_read = active_bank ? coordinate_read1 : coordinate_read0;
  localparam LOAD=0, MAP=1, SEND=2;
  reg [1:0] playback_state = LOAD;
  reg [7:0] repeat_index = 0;
  reg [15:0] x_code=0, y_code=0;
  wire spi_ready, accepted, completed, zero_completed, muted, sclk, cs_n, ldac_n, din_x, din_y;
  reg spi_mute = 0;
  wire send_point = (playback_state==SEND) && armed && active_valid && (active_count!=0) && (sample_countdown==0) && spi_ready && !mute_request && !spi_mute;
  wire last_repeat = (repeat_index == DWELL_PAIRS-1'b1);
  wire drawing_boundary = send_point && last_repeat && (point_index==active_count-1'b1);
  wire may_swap = !active_valid || (active_count==0) || !armed || drawing_boundary;
  wire do_swap = pending_valid && !capture_busy && !frame_start && may_swap;
  wire load_coordinate = (playback_state==LOAD) && active_valid && (active_count!=0);

  // Dedicated enabled synchronous read registers are required for true BRAM inference.
  // The bank-select mux follows those registers, never the RAM data.
  always @(posedge clk) begin
    if(edge_valid && capture_busy && (capture_count<16384) && !capture_bank)
      coordinate0[capture_count[13:0]] <= {edge_y, edge_x};
    if(load_coordinate && !active_bank)
      coordinate_read0 <= coordinate0[point_index[13:0]];
  end
  always @(posedge clk) begin
    if(edge_valid && capture_busy && (capture_count<16384) && capture_bank)
      coordinate1[capture_count[13:0]] <= {edge_y, edge_x};
    if(load_coordinate && active_bank)
    coordinate_read1 <= coordinate1[point_index[13:0]];
  end
 
  da3_pair_spi spi(.clk(clk),.rst(rst),.start(send_point),.mute(spi_mute || mute_request),
    .x_code(x_code),.y_code(y_code),.ready(spi_ready),.accepted(accepted),.completed(completed),
    .zero_completed(zero_completed),.sclk(sclk),.cs_n(cs_n),.ldac_n(ldac_n),.din_x(din_x),.din_y(din_y),.muted(muted));

  always @(posedge clk) begin
    spi_mute <= 0;
    if(rst) begin
      active_bank <= 0;
      active_valid <= 0;
      pending_bank <= 1;
      pending_valid <= 0;
      capture_bank <= 1;
      capture_busy <= 0;
      armed <= 0;
      capture_count <= 0;
      active_count <= 0;
      pending_count <= 0;
      point_index <= 0;
      playback_state <= LOAD;
      sample_countdown <= 3;
      repeat_index <= 0;
      x_code <= 0;
      y_code <= 0;
      committed_frames <= 0;
      displayed_frames <= 0;
      replaced_pending <= 0;
      ownership_faults <= 0;
      completed_pairs <= 0;
    end else begin
      if(sample_countdown != 0)
        sample_countdown <= sample_countdown - 1'b1;
      if(completed)
        completed_pairs <= completed_pairs + 1'b1;
      if(arm_request && (ownership_faults==0))
        armed <= 1;
      if(mute_request)
        armed <= 0;
      if(frame_start )begin
        capture_bank <= !active_bank;
        capture_busy <= 1;
        capture_count <= 0;
        if(pending_valid)
          replaced_pending <= replaced_pending + 1'b1;
        pending_valid <= 0;
      end
      if(edge_valid && capture_busy) begin
        if((capture_bank==active_bank) || (capture_count>=16384)) begin
          ownership_faults <= ownership_faults + 1'b1;
          armed <= 0;
          spi_mute <= 1;
        end else capture_count <= capture_count + 1'b1;
      end
      if(frame_fail)
        capture_busy <= 0;
      if(frame_commit && capture_busy) begin
        pending_bank <= capture_bank;
        pending_count <= capture_count;
        pending_valid <= 1;
        capture_busy <= 0;
        committed_frames <= committed_frames + 1'b1;
      end

      case(playback_state)
        LOAD: if(load_coordinate)
                playback_state <= MAP;
        MAP: begin
          // 0.75 to 1.75 V, y inverted so the image's top row is at the top of the XY display.
          x_code <= 16'd19661 + {9'b0,coordinate_read[6:0]}*16'd206;
          y_code <= 16'd45875 - {9'b0,coordinate_read[13:7]}*16'd206;
          playback_state <= SEND;
        end
        SEND: if(send_point) begin
                sample_countdown <= SAMPLE_CYCLES - 1;
                if(last_repeat) begin
                  repeat_index <= 0;
                  if(drawing_boundary) begin
                    point_index <= 0;
                    displayed_frames <= displayed_frames + 1'b1;
                  end else
                    point_index <= point_index + 1'b1;
                  playback_state <= LOAD;
                end else
                  repeat_index <= repeat_index + 1'b1;
              end
        default: begin
          playback_state <= LOAD;
          armed <= 0;
          spi_mute <= 1;
        end
      endcase
      if(do_swap) begin
        active_bank <= pending_bank;
        active_count <= pending_count;
        active_valid <= 1;
        pending_valid <= 0;
        point_index <= 0;
        repeat_index <= 0;
        playback_state <= LOAD;
        if(pending_count == 0)
          spi_mute <= 1;
      end
    end
  end

  (* IOB="TRUE" *) reg [3:0] jb_pin=4'b0101, jc_pin=4'b0101;
  (* IOB="TRUE" *) reg uart_tx_pin = 1;
  always @(posedge clk) begin
    jb_pin <= {sclk,ldac_n,din_y,cs_n};
    jc_pin <= {sclk,ldac_n,din_x,cs_n};
    uart_tx_pin <= rst ? 1'b1 : uart_tx;
  end
  assign JB = {4'bzzzz,jb_pin};
  assign JC = {4'bzzzz,jc_pin};
  assign RsTx = uart_tx_pin;
  reg [25:0] heartbeat = 0;
  always @(posedge clk)
    heartbeat <= heartbeat + 1'b1;
  assign led = {armed,active_valid,last_ok,heartbeat[25]};
endmodule
