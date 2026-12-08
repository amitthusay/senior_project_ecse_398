`timescale 1ns/1ps
module native_still_scope_runtime #(
  parameter integer CLKS_PER_BIT=868, INTERBYTE_TIMEOUT=10000000
)(
  input wire clk, rst, rx,
  input wire playback_armed, playback_valid, playback_muted, playback_fault, playback_ready,
  output wire tx,
  output reg mute_request=0,
  output wire busy,
  output reg last_ok=0,
  output reg [31:0] frame_id=0, valid_pixels=0, edge_count=0, edge_crc=0,
  output reg [31:0] ignored_busy_bytes=0,
  output reg frame_start=0, frame_commit=0, frame_fail=0, arm_request=0,
  output wire edge_valid,
  output wire [6:0] edge_x, edge_y
);

  localparam IDLE=0, HEADER=1, HEADER_CHECK=2, PAYLOAD=3, RESET_CORE=4,
             FEED=5, CHECK=6, PREP_START=7, PREP_HEADER=8, SEND_HEADER=9,
             DATA_LOAD=10, SEND_DATA=11, CONTROL_WAIT=12;

  // Receiver and transmitter state
  reg [3:0] state=IDLE;
  reg control_mode=0;
  reg [7:0] control_command=0;
  reg [31:0] control_flags=0;
  reg [1:0] control_wait=0;
  wire [31:0] playback_flags={28'b0, playback_fault, playback_muted, playback_valid, playback_armed};
  assign busy = state!=IDLE;

  wire [7:0] rx_data;
  wire rx_valid;
  bench_uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) receiver(
    .clk(clk), .rst(rst), .rx(rx), .data(rx_data), .valid(rx_valid)
  );

  reg tx_start=0;
  reg [7:0] tx_data=0;
  wire tx_busy, tx_done;
  bench_uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) transmitter(
    .clk(clk), .rst(rst), .start(tx_start), .data(tx_data), .tx(tx), .busy(tx_busy), .done(tx_done)
  );

  reg [1:0] magic_position=0;
  reg [7:0] header[0:19];
  reg [4:0] header_position=0;
  reg [31:0] timeout_count=0, input_crc=32'hffffffff, expected_payload_crc=0;
  reg [13:0] payload_address=0;
  (* ram_style="block" *) reg [7:0] image_memory[0:16383];
  (* ram_style="block" *) reg [7:0] bitmap_memory[0:2047];
  reg [7:0] bitmap_shift=0, bitmap_read=0;
  reg [31:0] bitmap_crc_state=32'hffffffff, bitmap_crc=0, edge_crc_state=32'hffffffff;
  reg [31:0] status_code=0, packed_length=0, processing_cycles=0, response_crc=0, response_crc_state=32'hffffffff;
  reg [5:0] response_position=0;
  reg [10:0] bitmap_address=0;
  reg waiting=0;

  reg core_reset=1;
  reg [5:0] reset_count=0;
  reg [8:0] row=0;
  reg [7:0] column=0;
  reg feed_done=0, shape_fault=0;
  wire active = state==FEED && !feed_done && row>=8 && row<136 && column>=16 && column<144;
  wire [6:0] source_x = column-8'd16, source_y = row-9'd8;
  reg [7:0] pixel=0;
  reg hs=0, he=0, vs=0, ve=0, pixel_valid=0;

  always @(posedge clk)
    if(active)
      pixel <= image_memory[{source_y, source_x}];

  // Generated Sobel core outputs
  wire out_edge, out_valid, out_hs, out_he, out_vs, out_ve, unused_ce;
  wire [7:0] out_x, out_y;
  wire [15:0] unused_magnitude;
  wire signed [15:0] unused_gx, unused_gy;
  reg captured_edge=0, captured_valid=0, captured_hs=0, captured_he=0, captured_vs=0, captured_ve=0;
  reg [7:0] captured_x=0, captured_y=0;

  HDL_Sobel_L1 sobel(
    .clk(clk), .reset(core_reset), .clk_enable(state==FEED), .pixel_in(pixel),
    .ctrl_in_hStart(hs), .ctrl_in_hEnd(he), .ctrl_in_vStart(vs), .ctrl_in_vEnd(ve), .ctrl_in_valid(pixel_valid),
    .threshold(16'd128), .ce_out(unused_ce), .edge_rsvd(out_edge), .magnitude(unused_magnitude),
    .gx(unused_gx), .gy(unused_gy), .ctrl_out_hStart(out_hs), .ctrl_out_hEnd(out_he),
    .ctrl_out_vStart(out_vs), .ctrl_out_vEnd(out_ve), .ctrl_out_valid(out_valid), .x(out_x), .y(out_y)
  );

  always @(posedge clk) begin
    if(rst || core_reset) begin
      captured_edge<=0;
      captured_valid<=0;
      captured_hs<=0;
      captured_he<=0;
      captured_vs<=0;
      captured_ve<=0;
      captured_x<=0;
      captured_y<=0;
    end else if(state==FEED) begin
      captured_edge<=out_edge;
      captured_valid<=out_valid;
      captured_hs<=out_hs;
      captured_he<=out_he;
      captured_vs<=out_vs;
      captured_ve<=out_ve;
      captured_x<=out_x;
      captured_y<=out_y;
    end else begin
      captured_valid<=0;
      captured_edge<=0;
    end
  end

  assign edge_valid = state==FEED && captured_valid && captured_edge;
  assign edge_x = captured_x[6:0];
  assign edge_y = captured_y[6:0];

  function automatic [31:0] crc_byte(input [31:0] old, input [7:0] value);
    reg [31:0] v;
    integer k;
    begin
      v = old ^ {24'b0, value};
      for(k=0; k<8; k=k+1)
        v = v[0] ? (v>>1)^32'hedb88320 : v>>1;
      crc_byte = v;
    end
  endfunction

  wire [31:0] incoming_crc_next = crc_byte(input_crc, rx_data);
  wire [31:0] edge_crc_next = crc_byte(edge_crc_state, {7'b0, captured_edge});
  wire [7:0] packed_byte = {captured_edge, bitmap_shift[6:0]};
  wire [31:0] bitmap_crc_next = crc_byte(bitmap_crc_state, packed_byte);

  function automatic [7:0] response_byte(input [5:0] p);
    reg [31:0] v;
    begin
      v = 0;
      if(control_mode) begin
        case(p[5:2])
          0: v=32'h3353584e;
          1: v={24'b0, control_command};
          2: v=control_flags;
          3: v=response_crc;
        endcase
      end else begin
        case(p[5:2])
          0: v=32'h3145584e;
          1: v=frame_id;
          2: v=status_code;
          3: v=valid_pixels;
          4: v=edge_count;
          5: v=edge_crc;
          6: v=packed_length;
          7: v=bitmap_crc;
          8: v=processing_cycles;
          9: v=response_crc;
        endcase
      end
      case(p[1:0])
        0: response_byte=v[7:0];
        1: response_byte=v[15:8];
        2: response_byte=v[23:16];
        3: response_byte=v[31:24];
      endcase
    end
  endfunction

  // Main FSM
  always @(posedge clk) begin
    tx_start<=0;
    mute_request<=0;
    arm_request<=0;
    frame_start<=0;
    frame_commit<=0;
    frame_fail<=0;
    if(rst) begin
      state<=IDLE;
      magic_position<=0;
      header_position<=0;
      timeout_count<=0;
      input_crc<=32'hffffffff;
      control_mode<=0;
      control_command<=0;
      control_flags<=0;
      control_wait<=0;
      core_reset<=1;
      reset_count<=0;
      hs<=0;
      he<=0;
      vs<=0;
      ve<=0;
      pixel_valid<=0;
      row<=0;
      column<=0;
      feed_done<=0;
      shape_fault<=0;
      valid_pixels<=0;
      edge_count<=0;
      edge_crc<=0;
      frame_id<=0;
      status_code<=0;
      packed_length<=0;
      bitmap_crc<=0;
      processing_cycles<=0;
      last_ok<=0;
      bitmap_shift<=0;
      bitmap_address<=0;
      payload_address<=0;
      response_position<=0;
      waiting<=0;
      bitmap_crc_state<=32'hffffffff;
      edge_crc_state<=32'hffffffff;
      ignored_busy_bytes<=0;
    end else begin
      if(rx_valid && state!=IDLE && state!=HEADER && state!=PAYLOAD)
        ignored_busy_bytes<=ignored_busy_bytes+1'b1;

      case(state)
        IDLE: if(rx_valid) begin
          if(magic_position==0 && (rx_data=="?" || rx_data=="A" || rx_data=="S")) begin
            control_mode<=1;
            control_command<=rx_data;
            control_wait<=0;
            state<=CONTROL_WAIT;
            if(rx_data=="A" && playback_valid && !playback_fault)
              arm_request<=1;
            if(rx_data=="S")
              mute_request<=1;
          end else begin
            if(rx_data=="M")
              mute_request<=1;
            if(rx_data=="P")
              arm_request<=1;
            case(magic_position)
              0: magic_position<=rx_data=="N" ? 1 : 0;
              1: magic_position<=rx_data=="X" ? 2 : (rx_data=="N" ? 1 : 0);
              2: magic_position<=rx_data=="C" ? 3 : (rx_data=="N" ? 1 : 0);
              3: if(rx_data=="1") begin
                   header[0]<=8'h4e;
                   header[1]<=8'h58;
                   header[2]<=8'h43;
                   header[3]<=8'h31;
                   input_crc<=crc_byte(crc_byte(crc_byte(crc_byte(32'hffffffff,8'h4e),8'h58),8'h43),8'h31);
                   header_position<=4;
                   magic_position<=0;
                   timeout_count<=0;
                   state<=HEADER;
                   control_mode<=0;
                   frame_id<=0;
                   valid_pixels<=0;
                   edge_count<=0;
                   edge_crc<=0;
                   bitmap_crc<=0;
                   packed_length<=0;
                   processing_cycles<=0;
                   last_ok<=0;
                 end else magic_position<=rx_data=="N" ? 1 : 0;
            endcase
          end
        end

        CONTROL_WAIT: begin
          if(control_wait!=3)
            control_wait<=control_wait+1'b1;
          else if(control_command!="S" || (!playback_armed && playback_muted && playback_ready)) begin
            control_flags<=playback_flags;
            state<=PREP_START;
          end
        end

        HEADER: begin
          if(rx_valid) begin
            timeout_count<=0;
            header[header_position]<=rx_data;
            if(header_position<16)
              input_crc<=incoming_crc_next;
            if(header_position==7)
              frame_id<={rx_data, header[6], header[5], header[4]};
            if(header_position==19)
              state<=HEADER_CHECK;
            else
              header_position<=header_position+1'b1;
          end else if(timeout_count==INTERBYTE_TIMEOUT-1) begin
            status_code<=4;
            state<=PREP_START;
          end else
            timeout_count<=timeout_count+1'b1;
        end

        HEADER_CHECK: begin
          if((~input_crc)!={header[19], header[18], header[17], header[16]}) begin
            status_code<=3;
            state<=PREP_START;
          end else if({header[11], header[10], header[9], header[8]}!=32'd16384) begin
            status_code<=1;
            state<=PREP_START;
          end else begin
            expected_payload_crc<={header[15], header[14], header[13], header[12]};
            input_crc<=32'hffffffff;
            payload_address<=0;
            timeout_count<=0;
            state<=PAYLOAD;
          end
        end

        PAYLOAD: begin
          if(rx_valid) begin
            image_memory[payload_address]<=rx_data;
            input_crc<=incoming_crc_next;
            timeout_count<=0;
            if(payload_address==16383) begin
              if((~incoming_crc_next)!=expected_payload_crc) begin
                status_code<=2;
                state<=PREP_START;
              end else begin
                core_reset<=1;
                reset_count<=0;
                row<=0;
                column<=0;
                feed_done<=0;
                shape_fault<=0;
                hs<=0;
                he<=0;
                vs<=0;
                ve<=0;
                pixel_valid<=0;
                valid_pixels<=0;
                edge_count<=0;
                edge_crc<=0;
                edge_crc_state<=32'hffffffff;
                bitmap_shift<=0;
                bitmap_crc<=0;
                bitmap_crc_state<=32'hffffffff;
                processing_cycles<=0;
                frame_start<=1;
                state<=RESET_CORE;
              end
            end else
              payload_address<=payload_address+1'b1;
          end else if(timeout_count==INTERBYTE_TIMEOUT-1) begin
            status_code<=4;
            state<=PREP_START;
          end else
            timeout_count<=timeout_count+1'b1;
        end

        RESET_CORE: begin
          if(reset_count==31) begin
            core_reset<=0;
            state<=FEED;
          end else
            reset_count<=reset_count+1'b1;
        end

        FEED: begin
          processing_cycles<=processing_cycles+1'b1;
          pixel_valid<=active;
          hs<=active && column==16;
          he<=active && column==143;
          vs<=active && row==8 && column==16;
          ve<=active && row==135 && column==143;
          if(!feed_done) begin
            if(column==159) begin
              column<=0;
              if(row==319)
                feed_done<=1;
              else
                row<=row+1'b1;
            end else
              column<=column+1'b1;
          end
          if(captured_valid) begin
            if(valid_pixels>=16384 || captured_x!=valid_pixels[6:0] || captured_y!=valid_pixels[13:7] ||
               captured_hs!=(valid_pixels[6:0]==0) || captured_he!=(valid_pixels[6:0]==127) ||
               captured_vs!=(valid_pixels==0) || captured_ve!=(valid_pixels==16383))
              shape_fault<=1;
            valid_pixels<=valid_pixels+1'b1;
            edge_count<=edge_count+captured_edge;
            edge_crc_state<=edge_crc_next;
            edge_crc<=~edge_crc_next;
            bitmap_shift[valid_pixels[2:0]]<=captured_edge;
            if(valid_pixels[2:0]==7) begin
              bitmap_memory[valid_pixels[13:3]]<=packed_byte;
              bitmap_crc_state<=bitmap_crc_next;
              bitmap_crc<=~bitmap_crc_next;
            end
          end else if(captured_edge)
            shape_fault<=1;
          if(feed_done) begin
            core_reset<=1;
            state<=CHECK;
          end
        end

        CHECK: begin
          if(shape_fault || valid_pixels!=16384) begin
            status_code<=5;
            packed_length<=0;
            frame_fail<=1;
          end else begin
            status_code<=0;
            packed_length<=2048;
            last_ok<=1;
            frame_commit<=1;
          end
          state<=PREP_START;
        end

        PREP_START: begin
          response_position<=0;
          response_crc_state<=32'hffffffff;
          waiting<=0;
          state<=PREP_HEADER;
        end

        PREP_HEADER: begin
          response_crc_state<=crc_byte(response_crc_state, response_byte(response_position));
          if(response_position==(control_mode ? 11 : 35)) begin
            response_crc<=~crc_byte(response_crc_state, response_byte(response_position));
            response_position<=0;
            state<=SEND_HEADER;
          end else
            response_position<=response_position+1'b1;
        end

        SEND_HEADER: begin
          if(!waiting && !tx_busy && !tx_start) begin
            tx_data<=response_byte(response_position);
            tx_start<=1;
            waiting<=1;
          end
          if(waiting && tx_done) begin
            waiting<=0;
            if(response_position==(control_mode ? 15 : 39)) begin
              if(control_mode || packed_length==0)
                state<=IDLE;
              else begin
                bitmap_address<=0;
                state<=DATA_LOAD;
              end
            end else
              response_position<=response_position+1'b1;
          end
        end

        DATA_LOAD: begin
          bitmap_read<=bitmap_memory[bitmap_address];
          state<=SEND_DATA;
        end

        SEND_DATA: begin
          if(!waiting && !tx_busy && !tx_start) begin
            tx_data<=bitmap_read;
            tx_start<=1;
            waiting<=1;
          end
          if(waiting && tx_done) begin
            waiting<=0;
            if(bitmap_address==2047)
              state<=IDLE;
            else begin
              bitmap_address<=bitmap_address+1'b1;
              state<=DATA_LOAD;
            end
          end
        end

        default: begin
          state<=IDLE;
          core_reset<=1;
        end
      endcase
    end
  end

endmodule
