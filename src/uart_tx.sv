`timescale 1ns/1ps
`default_nettype none
// uart_tx - 8N1 transmitter. Accepts a byte when i_valid && o_ready and
// serializes it LSB-first at CLKS_PER_BIT system clocks per bit.
module uart_tx #(
  parameter int unsigned CLKS_PER_BIT = 868 // 100 MHz / 115200
)(
  input  wire        clk,
  input  wire        rst_n,
  input  wire        i_valid,
  input  wire  [7:0] i_data,
  output wire        o_ready,
  output logic       o_tx
);
  typedef enum logic [1:0] {IDLE, START, DATA, STOP} state_e;
  state_e                            state;
  logic [$clog2(CLKS_PER_BIT+1)-1:0] baud_cnt;
  logic [2:0]                        bit_idx;
  logic [7:0]                        sh;

  wire baud = (baud_cnt == CLKS_PER_BIT[$clog2(CLKS_PER_BIT+1)-1:0] - 1'b1);
  assign o_ready = (state == IDLE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state    <= IDLE;
      o_tx     <= 1'b1;
      baud_cnt <= '0;
      bit_idx  <= '0;
      sh       <= '0;
    end else begin
      unique case (state)
        IDLE: begin
          o_tx     <= 1'b1;
          baud_cnt <= '0;
          bit_idx  <= '0;
          if (i_valid) begin
            sh    <= i_data;
            state <= START;
          end
        end
        START: begin
          o_tx     <= 1'b0;
          baud_cnt <= baud ? '0 : baud_cnt + 1'b1;
          if (baud) state <= DATA;
        end
        DATA: begin
          o_tx     <= sh[bit_idx];
          baud_cnt <= baud ? '0 : baud_cnt + 1'b1;
          if (baud) begin
            if (bit_idx == 3'd7) state <= STOP;
            else bit_idx <= bit_idx + 1'b1;
          end
        end
        STOP: begin
          o_tx     <= 1'b1;
          baud_cnt <= baud ? '0 : baud_cnt + 1'b1;
          if (baud) state <= IDLE;
        end
        default: state <= IDLE;
      endcase
    end
  end
endmodule
`default_nettype wire