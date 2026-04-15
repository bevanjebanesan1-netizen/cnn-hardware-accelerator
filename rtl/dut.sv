module dut #(
  parameter int DRAM_ADDRESS_WIDTH = 32,
  parameter int SRAM_ADDRESS_WIDTH = 10,
  parameter int DRAM_DQ_WIDTH = 8,
  parameter int SRAM_DATA_WIDTH = 32,
  parameter int IMAGE_SIZE = 1024,
  parameter bit ENABLE_BG_STAGING = 1'b0,
  parameter bit RELAX_WAITING_STALL = 1'b0,
  parameter bit ENABLE_BG_TWO_ROW = 1'b0,
  parameter bit ENABLE_BG_THREE_ROW = 1'b0,
  parameter bit ENABLE_PROFILE = 1'b0
)(
  input  wire clk,
  input  wire reset_n,
  input  wire start,
  output wire ready,
  output wire [1:0] input_CMD,
  output wire [DRAM_ADDRESS_WIDTH-1:0] input_addr,
  input  wire [DRAM_DQ_WIDTH-1:0] input_dout,
  output wire [DRAM_DQ_WIDTH-1:0] input_din,
  output wire input_oe,
  output wire [1:0] output_CMD,
  output wire [DRAM_ADDRESS_WIDTH-1:0] output_addr,
  input  wire [DRAM_DQ_WIDTH-1:0] output_dout,
  output wire [DRAM_DQ_WIDTH-1:0] output_din,
  output wire output_oe,
  input  wire [SRAM_ADDRESS_WIDTH-1:0] read_address,
  output wire [SRAM_DATA_WIDTH-1:0] read_data,
  input  wire read_enable,
  input  wire [SRAM_ADDRESS_WIDTH-1:0] write_address,
  input  wire [SRAM_DATA_WIDTH-1:0] write_data,
  input  wire write_enable
);

  // ==========================================================================
  // FSM State Definitions
  // ==========================================================================
  typedef enum logic [3:0] {
    IDLE, READ_KERNEL, LOAD_ROWS, READ_CMD, READ_WAIT, READ_DATA, READ_IDLE,
    COMPUTE, WRITE_CMD, WRITE_WAIT, WRITE_DATA, WRITE_IDLE, DONE
  } state_t;

  state_t state, next_state;

  // ==========================================================================
  // Parameters and Counters
  // ==========================================================================
  localparam int CONV_SIZE = IMAGE_SIZE - 3;
  localparam int POOL_SIZE = (CONV_SIZE + 1) / 2;
  localparam int LB_ROWS = 5;  // For 1024x1024, always use 5-row sliding window
  localparam int LB_COLS = IMAGE_SIZE;

  // ==========================================================================
  // Memory and Data Buffers
  // ==========================================================================
  logic signed [7:0] KERNEL [0:3][0:3];
  (* ram_style = "block" *) logic signed [7:0] line_buffer [0:LB_ROWS-1][0:LB_COLS-1];

  logic [10:0] input_row, conv_row, conv_col;
  logic [10:0] pool_row, pool_col;
  logic [2:0]  buffer_write_idx;
  logic [10:0] read_col;
  logic [2:0]  beat_counter, read_latency, write_latency, idle_counter;
  logic [1:0]  pool_idx;
  logic [31:0] read_addr, write_addr;
  logic [7:0]  burst_counter;
  logic [5:0]  rows_to_load_count;

  logic signed [19:0] mac_result;
  logic signed [7:0]  pool_result;
  logic signed [19:0] relu_result;
  logic signed [21:0] pool_sum;
  logic [63:0] write_word, write_word_shadow;
  logic [2:0] write_byte_idx;
  logic write_in_progress, read_in_progress;
  logic waiting_for_rows, next_replace_idx, all_pools_done;
  logic [10:0] local_row, local_col;
  logic [1:0]  mac_phase;
  logic        mac_busy;
  logic        mac_result_valid;
  logic signed [19:0] mac_acc;

  // ==========================================================================
  // External Interface Registers
  // ==========================================================================
  logic [1:0]  in_cmd_reg;
  logic [31:0] in_addr_reg;
  logic        in_oe_reg;
  logic [1:0]  out_cmd_reg;
  logic [31:0] out_addr_reg;
  logic [7:0]  out_data_reg;
  logic        out_oe_reg;
  logic        ready_reg;

  assign input_CMD  = in_cmd_reg;
  assign input_addr = in_addr_reg;
  assign input_oe   = in_oe_reg;
  assign input_din  = 8'h0;
  assign output_CMD  = out_cmd_reg;
  assign output_addr = out_addr_reg;
  assign output_din  = out_data_reg;
  assign output_oe   = out_oe_reg;
  assign ready       = ready_reg;
  assign read_data   = 32'h0;

  // ==========================================================================
  // FSM Transitions (Combinational)
  // ==========================================================================
  always_comb begin
    next_state = state;
    case (state)
      IDLE: if (start) next_state = READ_KERNEL;
      READ_KERNEL: next_state = READ_CMD;
      LOAD_ROWS: next_state = READ_CMD;
      READ_CMD: next_state = READ_WAIT;
      READ_WAIT: if (read_latency >= 3'd5) next_state = READ_DATA;
      READ_DATA: if (beat_counter >= 3'd7)
                    next_state = (read_addr < 32'h10 && burst_counter >= 8'd1) ? READ_IDLE :
                                 (read_addr < 32'h10) ? READ_CMD :
                                 (burst_counter >= (IMAGE_SIZE/8 - 1)) ? READ_IDLE : READ_CMD;
      READ_IDLE: begin
        if (read_addr < 32'h10)
          next_state = LOAD_ROWS;
        else if (rows_to_load_count > 0)
          next_state = LOAD_ROWS;
        else
          next_state = COMPUTE;
      end
      COMPUTE: begin
        if (write_in_progress) begin
          next_state = WRITE_CMD;
        end else if (all_pools_done && !write_in_progress) begin
          next_state = DONE;
        end else if (rows_to_load_count > 0) begin
          next_state = LOAD_ROWS;
        end
      end
      WRITE_CMD: next_state = WRITE_WAIT;
      WRITE_WAIT: if (write_latency >= 3'd4) next_state = WRITE_DATA;
      WRITE_DATA: if (beat_counter >= 3'd7) next_state = WRITE_IDLE;
      WRITE_IDLE: if (idle_counter >= 3'd1)
                    if (all_pools_done && !write_in_progress)
                      next_state = DONE;
                    else if (rows_to_load_count > 0)
                      next_state = LOAD_ROWS;
                    else next_state = COMPUTE;
      DONE: next_state = IDLE;
      default: next_state = IDLE;
    endcase
  end

  // ==========================================================================
  // FSM Sequential Logic - 1024x1024 OPTIMIZED
  // ==========================================================================
  always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
      state <= IDLE;
      ready_reg <= 1;
      input_row <= 0; conv_row <= 0; conv_col <= 0;
      pool_row <= 0; pool_col <= 0; buffer_write_idx <= 0;
      read_col <= 0; beat_counter <= 0; read_latency <= 0;
      write_latency <= 0; idle_counter <= 0; pool_idx <= 0;
      read_addr <= 32'h10; write_addr <= 0; write_byte_idx <= 0;
      write_word <= 0; write_in_progress <= 0; read_in_progress <= 0;
      waiting_for_rows <= 0; next_replace_idx <= 0;
      all_pools_done <= 0; in_cmd_reg <= 0; in_addr_reg <= 0; in_oe_reg <= 0;
      out_cmd_reg <= 0; out_addr_reg <= 0; out_data_reg <= 0; out_oe_reg <= 0;
      pool_sum <= 0;
      mac_phase <= 0; mac_busy <= 0; mac_result_valid <= 0; mac_acc <= 0;
      rows_to_load_count <= 6'd5; burst_counter <= 0;

    end else begin
      state <= next_state;

      case (state)
        IDLE: begin
          if (start) begin
            ready_reg <= 0;
            input_row <= 0; conv_row <= 0; conv_col <= 0;
            pool_row <= 0; pool_col <= 0; buffer_write_idx <= 0;
            read_col <= 0; beat_counter <= 0; write_byte_idx <= 0;
            pool_sum <= 0; pool_idx <= 0; read_addr <= 32'h00;
            write_addr <= 0;
            read_in_progress <= 0; write_in_progress <= 0;
            next_replace_idx <= 0; all_pools_done <= 0;
            idle_counter <= 0; waiting_for_rows <= 0;
            mac_phase <= 0; mac_busy <= 0; mac_result_valid <= 0; mac_acc <= 0;
            rows_to_load_count <= 6'd5;
            burst_counter <= 0;
          end else ready_reg <= 1;
          in_cmd_reg <= 0; in_oe_reg <= 0; out_cmd_reg <= 0; out_oe_reg <= 0;
        end

        READ_KERNEL, LOAD_ROWS: begin
          burst_counter <= 0;
          read_col <= 0;
          in_cmd_reg <= 0;
        end

        READ_CMD: begin
          in_cmd_reg <= 2'b01;
          in_addr_reg <= read_addr + {24'h0, burst_counter, 3'h0};
          read_latency <= 0;
          beat_counter <= 0;
          read_in_progress <= 1;
          idle_counter <= 0;
        end

        READ_WAIT: begin
          in_cmd_reg <= 0;
          read_latency <= read_latency + 1;
        end
        
READ_DATA: begin
          in_cmd_reg <= 0; in_oe_reg <= 0;

          if (read_addr < 32'h10) begin
            // Kernel loading
            logic [3:0] kernel_col;
            kernel_col = (burst_counter * 8) + (7 - beat_counter);
            if (kernel_col < 16)
              KERNEL[kernel_col >> 2][kernel_col & 3'h3] <= $signed(input_dout);
            read_col <= read_col + 1;
            beat_counter <= beat_counter + 1;

            if (beat_counter >= 3'd7) begin
              beat_counter <= 0;
              burst_counter <= burst_counter + 1;

              if (burst_counter >= 8'd1) begin
                idle_counter <= 0;
                read_addr <= 32'h10;
                read_col <= 0;
                burst_counter <= 0;
                read_in_progress <= 0;
                input_row <= 0;
                buffer_write_idx <= 0;
              end
            end
          end else begin
            // Image row loading
            logic [2:0] target_buf_idx;
            logic [10:0] image_col;

            if (input_row < 11'd5)
              target_buf_idx = buffer_write_idx;
            else
              target_buf_idx = (next_replace_idx == 1'b0) ? 3'd3 : 3'd4;

            image_col = (burst_counter * 8) + (7 - beat_counter);
            if (image_col < IMAGE_SIZE) begin
              line_buffer[target_buf_idx][image_col] <= $signed(input_dout);
            end

            read_col <= read_col + 1;
            beat_counter <= beat_counter + 1;

            if (beat_counter >= 3'd7) begin
              beat_counter <= 0;
              burst_counter <= burst_counter + 1;

              if (burst_counter >= (IMAGE_SIZE/8 - 1)) begin
                idle_counter <= 0;
                read_addr <= read_addr + IMAGE_SIZE;
                read_col <= 0;
                burst_counter <= 0;
                input_row <= input_row + 1;

                if (input_row < 11'd5)
                  buffer_write_idx <= buffer_write_idx + 1;
                else
                  next_replace_idx <= ~next_replace_idx;

                read_in_progress <= 0;
                if (rows_to_load_count > 0) begin
                  rows_to_load_count <= rows_to_load_count - 1;
                  if (rows_to_load_count == 6'd1)
                    waiting_for_rows <= 0;
                end
              end
            end
          end
        end

        READ_IDLE: begin
          in_cmd_reg <= 0;
          idle_counter <= idle_counter + 1;
        end

        COMPUTE: begin
          in_cmd_reg <= 0;
          out_cmd_reg <= 0;

          // Wait for required rows to be loaded
          if (waiting_for_rows || (input_row <= (conv_row + 11'd3))) begin
            if (!waiting_for_rows && rows_to_load_count == 0 && (input_row < IMAGE_SIZE)) begin
              if (input_row + 11'd1 < IMAGE_SIZE)
                rows_to_load_count <= 6'd2;
              else
                rows_to_load_count <= 6'd1;
              next_replace_idx <= 0;
              waiting_for_rows <= 1;
            end
            idle_counter <= idle_counter + 1;
          end else begin
            // Compute convolution for current pool element
            local_row = conv_row + {10'd0, pool_idx[1]};
            local_col = conv_col + {10'd0, pool_idx[0]};
            
            if (mac_busy) begin
              // Multi-cycle MAC operation (4 cycles for 4x4 kernel)
              logic signed [19:0] partial;
              logic [2:0] buf_row_rel5;

              partial = mac_acc;
              buf_row_rel5 = (local_row - conv_row) + mac_phase;

              // Process one row of kernel per cycle
              partial += $signed(line_buffer[buf_row_rel5][local_col + 0]) * KERNEL[mac_phase][0];
              partial += $signed(line_buffer[buf_row_rel5][local_col + 1]) * KERNEL[mac_phase][1];
              partial += $signed(line_buffer[buf_row_rel5][local_col + 2]) * KERNEL[mac_phase][2];
              partial += $signed(line_buffer[buf_row_rel5][local_col + 3]) * KERNEL[mac_phase][3];

              mac_acc <= partial;

              if (mac_phase == 2'd3) begin
                mac_busy <= 1'b0;
                mac_phase <= 2'd0;
                mac_result <= partial;
                mac_result_valid <= 1'b1;
              end else begin
                mac_phase <= mac_phase + 2'd1;
              end
            end else begin
              if (mac_result_valid) begin
                // Apply leaky ReLU
                if (mac_result >= 20'sd0) begin
                  relu_result = mac_result;
                end else begin
                  relu_result = -((-mac_result) >>> 2);
                end

                // Accumulate 2x2 pooling window
                if (pool_idx == 2'd0) begin
                  pool_sum <= $signed(relu_result);
                  pool_idx <= 2'd1;
                end else if (pool_idx == 2'd1) begin
                  pool_sum <= pool_sum + $signed(relu_result);
                  pool_idx <= 2'd2;
                end else if (pool_idx == 2'd2) begin
                  pool_sum <= pool_sum + $signed(relu_result);
                  pool_idx <= 2'd3;
                end else begin
                  // Complete pooling: average 4 values
                  logic signed [21:0] pool_total;
                  logic signed [21:0] pool_avg;
                  
                  pool_total = pool_sum + $signed(relu_result);
                  if (pool_total >= 22'sd0)
                    pool_avg = pool_total >>> 2;
                  else
                    pool_avg = -((-pool_total) >>> 2);
                  
                  // Saturate to 8-bit signed
                  if (pool_avg > 22'sd127)
                    pool_result = 8'sd127;
                  else if (pool_avg < -22'sd128)
                    pool_result = -8'sd128;
                  else
                    pool_result = pool_avg[7:0];

                  write_word[write_byte_idx*8 +: 8] <= pool_result;

                  // Handle end of output row
                  if (pool_col == (POOL_SIZE - 1)) begin
                    logic [2:0] next_idx;
                    next_idx = write_byte_idx + 3'd1;
                    write_word[next_idx*8 +: 8] <= 8'h00;
                    write_byte_idx <= 3'd0;
                    pool_col <= 0;
                    
                    if (pool_row == (POOL_SIZE - 1)) begin
                      all_pools_done <= 1;
                      pool_row <= POOL_SIZE;
                      pool_col <= POOL_SIZE;
                    end else begin
                      pool_row <= pool_row + 1;
                    end
                    write_in_progress <= 1;
                  end else begin
                    pool_col <= pool_col + 1;
                    if (write_byte_idx == 3'd7) begin
                      write_byte_idx <= 3'd0;
                      write_in_progress <= 1;
                    end else begin
                      write_byte_idx <= write_byte_idx + 3'd1;
                    end
                  end

                  // Advance convolution position
                  if (!all_pools_done) begin
                    if (conv_col >= (CONV_SIZE - 1)) begin
                      conv_col <= 0;
                      if (conv_row < (CONV_SIZE - 1)) begin
                        logic [10:0] next_conv_row;
                        next_conv_row = conv_row + 11'd2;

                        // Check if we need to shift rows
                        if ((next_conv_row + 11'd4) >= input_row) begin
                          if (input_row < IMAGE_SIZE) begin
                            if (input_row + 11'd1 < IMAGE_SIZE)
                              rows_to_load_count <= 6'd2;
                            else
                              rows_to_load_count <= 6'd1;
                          end else begin
                            rows_to_load_count <= 6'd0;
                          end

                          // OPTIMIZED: Row shift with compile-time bounded loops
                          // Synthesis sees: outer loop of 128, inner loop of 8
                          for (int chunk = 0; chunk < (IMAGE_SIZE/8); chunk++) begin
                            for (int offset = 0; offset < 8; offset++) begin
                              automatic int col_idx = chunk * 8 + offset;
                              line_buffer[0][col_idx] <= line_buffer[2][col_idx];
                              line_buffer[1][col_idx] <= line_buffer[3][col_idx];
                              line_buffer[2][col_idx] <= line_buffer[4][col_idx];
                              
                              if (input_row >= IMAGE_SIZE) begin
                                line_buffer[3][col_idx] <= 8'sd0;
                                line_buffer[4][col_idx] <= 8'sd0;
                              end else if ((input_row + 11'd1) >= IMAGE_SIZE) begin
                                line_buffer[4][col_idx] <= 8'sd0;
                              end
                            end
                          end

                          if (input_row < IMAGE_SIZE)
                            waiting_for_rows <= 1;
                          else
                            waiting_for_rows <= 0;
                          next_replace_idx <= 0;
                        end

                        conv_row <= next_conv_row;
                      end
                    end else begin
                      conv_col <= conv_col + 2;
                    end
                  end
                  pool_idx <= 0;
                end

                mac_result_valid <= 1'b0;
              end else begin
                // Start new MAC operation
                if ((local_row < CONV_SIZE) && (local_col < CONV_SIZE)) begin
                  mac_busy <= 1'b1;
                  mac_phase <= 2'd0;
                  mac_acc <= 20'sd0;
                end else begin
                  mac_result <= 20'sd0;
                  mac_result_valid <= 1'b1;
                end
              end
            end
          end
        end

        WRITE_CMD: begin
          out_cmd_reg <= 2'b10;
          out_addr_reg <= write_addr;
          write_latency <= 0;
          beat_counter <= 0;
          write_in_progress <= 1;
          idle_counter <= 0;
          write_word_shadow <= write_word;
        end

        WRITE_WAIT: begin
          out_cmd_reg <= 0;
          if (write_latency >= 3'd4) begin
            out_oe_reg <= 1;
            out_data_reg <= write_word_shadow[(7-beat_counter)*8 +: 8];
            beat_counter <= beat_counter + 1;
          end
          write_latency <= write_latency + 1;
        end

        WRITE_DATA: begin
          out_cmd_reg <= 0;
          out_oe_reg <= 1;
          out_data_reg <= write_word_shadow[(7-beat_counter)*8 +: 8];
          beat_counter <= beat_counter + 1;
          if (beat_counter >= 3'd7) begin
            write_addr <= write_addr + 8;
            idle_counter <= 0;
            beat_counter <= 0;
          end
        end

        WRITE_IDLE: begin
          out_cmd_reg <= 0;
          out_oe_reg <= 0;
          idle_counter <= idle_counter + 1;
          if (idle_counter >= 3'd1) begin
            write_in_progress <= 0;
            write_byte_idx <= 0;
            write_word <= 0;
          end
        end

        DONE: begin
          ready_reg <= 1;
          in_cmd_reg <= 0;
          out_cmd_reg <= 0;
          out_oe_reg <= 0;
        end
      endcase
    end
  end
endmodule