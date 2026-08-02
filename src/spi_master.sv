`timescale 1ns/1ps
`default_nettype none

module spi_master #(
  parameter int unsigned CLK_DIV = 4,
  parameter bit          CPOL    = 1'b0,
  parameter bit          CPHA    = 1'b0
)(
  input  wire        clk,
  input  wire        rst_n,

  input  wire        i_valid,
  input  wire  [7:0] i_data,
  output wire        o_ready,
  output logic       o_valid,
  output logic [7:0] o_data,

  input  wire        i_cs_n,

  output logic       spi_sclk,
  output logic       spi_mosi,
  output logic       spi_cs_n,
  input  wire        spi_miso
);
  typedef enum logic [1:0] {IDLE, RUN, DONE} state_e;
  state_e                       state;
  logic [7:0]                   sh_tx, sh_rx;
  logic [2:0]                   bit_cnt;
  logic [$clog2(CLK_DIV+1)-1:0] div_cnt;
  logic                         phase;

  wire tick = (div_cnt == CLK_DIV[$clog2(CLK_DIV+1)-1:0] - 1'b1);
  assign o_ready = (state == IDLE);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state    <= IDLE;
      spi_sclk <= CPOL;
      spi_mosi <= 1'b0;
      spi_cs_n <= 1'b1;
      o_valid  <= 1'b0;
      o_data   <= '0;
      sh_tx    <= '0;
      sh_rx    <= '0;
      bit_cnt  <= '0;
      div_cnt  <= '0;
      phase    <= 1'b0;
    end else begin
      o_valid  <= 1'b0;
      spi_cs_n <= i_cs_n;
      unique case (state)
        IDLE: begin
          spi_sclk <= CPOL;
          div_cnt  <= '0;
          phase    <= 1'b0;
          bit_cnt  <= 3'd7;
          if (i_valid) begin
            sh_tx <= i_data;
            state <= RUN;
            if (!CPHA) spi_mosi <= i_data[7]; // mode 0/2: data valid before leading edge
          end
        end
        RUN: begin
          div_cnt <= tick ? '0 : div_cnt + 1'b1;
          if (tick) begin
            spi_sclk <= ~spi_sclk;
            if (!phase) begin // leading edge
              if (!CPHA) sh_rx <= {sh_rx[6:0], spi_miso}; // sample
              else begin // shift
                spi_mosi <= sh_tx[7];
                sh_tx    <= {sh_tx[6:0], 1'b0};
              end
              phase <= 1'b1;
            end else begin  // trailing edge
              if (!CPHA) begin // shift
                spi_mosi <= sh_tx[6];
                sh_tx    <= {sh_tx[6:0], 1'b0};
              end else sh_rx <= {sh_rx[6:0], spi_miso}; // sample
              phase <= 1'b0;
              if (bit_cnt == 0) state <= DONE;
              else bit_cnt <= bit_cnt - 1'b1;
            end
          end
        end
        DONE: begin
          o_valid  <= 1'b1;
          o_data   <= sh_rx;
          spi_sclk <= CPOL;
          state    <= IDLE;
        end
        default: state <= IDLE;
      endcase
    end
  end
endmodule
`default_nettype wire
