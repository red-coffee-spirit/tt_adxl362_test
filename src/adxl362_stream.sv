`timescale 1ns/1ps
`default_nettype none

//----------------------------------------------------------------------
// adxl362_stream - Reads an ADXL362 accelerometer over SPI and streams
// samples over UART as:
//
//     X=xxxx Y=yyyy Z=zzzz\r\n
//
// Uses SPI mode 0 with a three-byte command header, as required by the
// ADXL362. Samples are read as signed 12-bit values and sign-extended
// to 16 bits.
//
// On reset, the device ID (0xAD) is checked and reported on o_dev_ok to
// indicate successful SPI communication.
//----------------------------------------------------------------------

module adxl362_stream #(
  parameter int unsigned SPI_CLK_DIV       = 10,     // sclk half-period, clk cycles
  parameter int unsigned UART_CLKS_PER_BIT = 868,    // 100 MHz / 115200
  parameter int unsigned SAMPLE_DIV        = 100000  // pace between reads
)(
  input  wire logic clk,
  input  wire logic rst_n,

  output var  logic spi_sclk,
  output var  logic spi_mosi,
  output var  logic spi_cs_n,
  input  wire logic spi_miso,

  output var  logic uart_tx_o,

  output var  logic o_dev_ok

);
  // ---- ADXL362 protocol constants ----------------------------------------
  localparam logic [7:0] INS_WRITE   = 8'h0A;   // write register(s)
  localparam logic [7:0] INS_READ    = 8'h0B;   // read register(s)
  localparam logic [7:0] REG_DEVID   = 8'h00;   // DEVID_AD, reads 0xAD
  localparam logic [7:0] DEVID_AD    = 8'hAD;
  localparam logic [7:0] REG_XDATA_L = 8'h0E;   // XDATA_L..ZDATA_H, 6 bytes
  localparam logic [7:0] REG_POWER   = 8'h2D;   // POWER_CTL
  localparam logic [7:0] VAL_MEASURE = 8'h02;   // measurement mode
  localparam logic [4:0] LINE_LAST   = 5'd21;   // 22-char line, 0-indexed

  // Sampling freq
  localparam int unsigned PACE_CLOG = $clog2(SAMPLE_DIV + 1);
  localparam int unsigned PACE_W    = (PACE_CLOG < 5) ? 5 : PACE_CLOG;

  // IO ------------------------------------------------------------

  logic       spi_valid, spi_ready, spi_done;
  logic [7:0] spi_wdata, spi_rdata;
  logic       cs_n;

  // Mode 0. The ADXL362 idles sclk low and latches on the rising edge.
  spi_master #(.CLK_DIV(SPI_CLK_DIV), .CPOL(1'b0), .CPHA(1'b0)) u_spi (
    .clk(clk), .rst_n(rst_n),
    .i_valid(spi_valid), .i_data(spi_wdata), .o_ready(spi_ready),
    .o_valid(spi_done),  .o_data(spi_rdata),
    .i_cs_n(cs_n),
    .spi_sclk(spi_sclk), .spi_mosi(spi_mosi), .spi_cs_n(spi_cs_n),
    .spi_miso(spi_miso)
  );

  logic       uart_valid, uart_ready;
  logic [7:0] uart_data;

  uart_tx #(.CLKS_PER_BIT(UART_CLKS_PER_BIT)) u_uart (
    .clk(clk), .rst_n(rst_n),
    .i_valid(uart_valid), .i_data(uart_data), .o_ready(uart_ready),
    .o_tx(uart_tx_o)
  );

  logic [15:0] ax, ay, az;

  function automatic logic [7:0] hexchar(input logic [3:0] n);
    if (n < 4'd10) hexchar = 8'h30 + {4'b0, n};   // '0'..'9'
    else           hexchar = 8'h57 + {4'b0, n};   // 'a'..'f'
  endfunction

  function automatic logic [7:0] line_char(input logic [4:0] idx);
    unique case (idx)
      5'd0:  line_char = "X";  5'd1:  line_char = "=";
      5'd2:  line_char = hexchar(ax[15:12]); 5'd3:  line_char = hexchar(ax[11:8]);
      5'd4:  line_char = hexchar(ax[7:4]);   5'd5:  line_char = hexchar(ax[3:0]);
      5'd6:  line_char = " ";
      5'd7:  line_char = "Y";  5'd8:  line_char = "=";
      5'd9:  line_char = hexchar(ay[15:12]); 5'd10: line_char = hexchar(ay[11:8]);
      5'd11: line_char = hexchar(ay[7:4]);   5'd12: line_char = hexchar(ay[3:0]);
      5'd13: line_char = " ";
      5'd14: line_char = "Z";  5'd15: line_char = "=";
      5'd16: line_char = hexchar(az[15:12]); 5'd17: line_char = hexchar(az[11:8]);
      5'd18: line_char = hexchar(az[7:4]);   5'd19: line_char = hexchar(az[3:0]);
      5'd20: line_char = 8'h0D;              // \r
      default: line_char = 8'h0A;            // \n
    endcase
  endfunction

  function automatic logic [15:0] sx12(input logic [3:0] hi, input logic [7:0] lo);
    sx12 = {{4{hi[3]}}, hi, lo};
  endfunction

  // ---- control ------------------------------------------------------------
  typedef enum logic [3:0] {
    S_BOOT, S_ID, S_ID_GAP, S_INIT, S_INIT_GAP, S_READ, S_LINE, S_PACE
  } state_e;
  state_e state;

  logic [2:0]  byte_i;      // byte index within the SPI transaction
  logic        req_pend;    // a SPI byte is in flight
  logic [4:0]  char_i;      // char index within the UART line
  logic        char_sent;   // uart handshake issued, awaiting acceptance
  logic [PACE_W-1:0] pace;
  logic [3:0]  xh, yh;      // high nibbles, held until the pair completes

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= S_BOOT;  cs_n <= 1'b1;
      spi_valid <= 1'b0; spi_wdata <= '0; req_pend <= 1'b0; byte_i <= '0;
      uart_valid <= 1'b0; uart_data <= '0; char_i <= '0; char_sent <= 1'b0;
      ax <= '0; ay <= '0; az <= '0; xh <= '0; yh <= '0;
      pace <= '0; o_dev_ok <= 1'b0;
    end else begin
      spi_valid  <= 1'b0;
      uart_valid <= 1'b0;
      unique case (state)
        S_BOOT: begin                       // let the sensor's POR pass
          pace <= pace + 1'b1;
          if (pace == PACE_W'(15)) begin
            pace <= '0; byte_i <= '0; cs_n <= 1'b0; state <= S_ID;
          end
        end
        S_ID: begin                         // read DEVID_AD, expect 0xAD
          if (!req_pend && spi_ready) begin
            unique case (byte_i)
              3'd0:    spi_wdata <= INS_READ;
              3'd1:    spi_wdata <= REG_DEVID;
              default: spi_wdata <= 8'h00;
            endcase
            spi_valid <= 1'b1;  req_pend <= 1'b1;
          end
          if (spi_done) begin
            req_pend <= 1'b0;
            if (byte_i == 3'd2) begin
              o_dev_ok <= (spi_rdata == DEVID_AD);
              cs_n <= 1'b1; pace <= '0; state <= S_ID_GAP;
            end else byte_i <= byte_i + 1'b1;
          end
        end
        S_ID_GAP: begin
          pace <= pace + 1'b1;
          if (pace == PACE_W'(7)) begin
            pace <= '0; byte_i <= '0; cs_n <= 1'b0; state <= S_INIT;
          end
        end
        S_INIT: begin                       // POWER_CTL <= measurement mode
          if (!req_pend && spi_ready) begin
            unique case (byte_i)
              3'd0:    spi_wdata <= INS_WRITE;
              3'd1:    spi_wdata <= REG_POWER;
              default: spi_wdata <= VAL_MEASURE;
            endcase
            spi_valid <= 1'b1;  req_pend <= 1'b1;
          end
          if (spi_done) begin
            req_pend <= 1'b0;
            if (byte_i == 3'd2) begin
              cs_n <= 1'b1; pace <= '0; state <= S_INIT_GAP;
            end else byte_i <= byte_i + 1'b1;
          end
        end
        S_INIT_GAP: begin                   // cs high time between frames
          pace <= pace + 1'b1;
          if (pace == PACE_W'(7)) begin
            pace <= '0; byte_i <= '0; cs_n <= 1'b0; state <= S_READ;
          end
        end
        S_READ: begin                       // read 0x0E.. : 6 data bytes
          if (!req_pend && spi_ready) begin
            unique case (byte_i)
              3'd0:    spi_wdata <= INS_READ;
              3'd1:    spi_wdata <= REG_XDATA_L;
              default: spi_wdata <= 8'h00;
            endcase
            spi_valid <= 1'b1;  req_pend <= 1'b1;
          end
          if (spi_done) begin
            req_pend <= 1'b0;
            // byte_i 0,1 are the header; data starts at 2 and
            // auto-increments XDATA_L, XDATA_H, YDATA_L, ... in the part
            unique case (byte_i)
              3'd2: ax[7:0] <= spi_rdata;             // XDATA_L
              3'd3: xh      <= spi_rdata[3:0];        // XDATA_H
              3'd4: ay[7:0] <= spi_rdata;             // YDATA_L
              3'd5: yh      <= spi_rdata[3:0];        // YDATA_H
              3'd6: az[7:0] <= spi_rdata;             // ZDATA_L
              default: ;
            endcase
            if (byte_i == 3'd7) begin                 // ZDATA_H
              ax <= sx12(xh, ax[7:0]);
              ay <= sx12(yh, ay[7:0]);
              az <= sx12(spi_rdata[3:0], az[7:0]);
              cs_n <= 1'b1; char_i <= '0; char_sent <= 1'b0; state <= S_LINE;
            end else byte_i <= byte_i + 1'b1;
          end
        end
        S_LINE: begin                       // serialize the ASCII line
          if (!char_sent) begin
            if (uart_ready) begin
              uart_data  <= line_char(char_i);
              uart_valid <= 1'b1;
              char_sent  <= 1'b1;
            end
          end else if (!uart_ready) begin   // byte accepted
            char_sent <= 1'b0;
            if (char_i == LINE_LAST) begin pace <= '0; state <= S_PACE; end
            else char_i <= char_i + 1'b1;
          end
        end
        S_PACE: begin                       // sample pacing
          pace <= pace + 1'b1;
          if (pace >= PACE_W'(SAMPLE_DIV)) begin
            pace <= '0; byte_i <= '0; cs_n <= 1'b0; state <= S_READ;
          end
        end
        default: state <= S_BOOT;
      endcase
    end
  end
endmodule
`default_nettype wire
