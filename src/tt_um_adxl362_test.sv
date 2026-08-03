`timescale 1ns/1ps
`default_nettype none
// tt_adxl362_test - Tiny Tapeout wrapper for adxl362_stream.
//
// Interfaces an Analog Devices ADXL362 accelerometer over SPI and
// streams acceleration data over UART.
//
// Pin mapping:
//   uo[0] : UART TX
//   uo[1] : DEV_OK (sensor detected)
//   uio[0]: SPI CS_N   (out)
//   uio[1]: SPI MOSI   (out)
//   uio[2]: SPI MISO   (in)
//   uio[3]: SPI SCLK   (out)
//
// The uio order is Digilent Pmod Interface Type 2 (SPI): CS, MOSI,
// MISO, SCK on pins 1-4. A Pmod ACL2 for example, could be used.
//
// Configured for the Tiny Tapeout 50 MHz clock:
//   SPI: 1 MHz
//   UART: 115200 baud
//   Sample rate: 10 Hz
module tt_um_adxl362_test (
  input  wire [7:0] ui_in,
  output wire [7:0] uo_out,
  input  wire [7:0] uio_in,
  output wire [7:0] uio_out,
  output wire [7:0] uio_oe,
  input  wire       ena,
  input  wire       clk,
  input  wire       rst_n
);
  wire spi_sclk, spi_mosi, spi_cs_n, spi_miso, uart_line, dev_ok;

  adxl362_stream #(
    .SPI_CLK_DIV(25),
    .UART_CLKS_PER_BIT(434),
    .SAMPLE_DIV(5_000_000)
  ) u_core (
    .clk(clk),
    .rst_n(rst_n),
    .spi_sclk(spi_sclk),
    .spi_mosi(spi_mosi),
    .spi_cs_n(spi_cs_n),
    .spi_miso(spi_miso),
    .uart_tx_o(uart_line),
    .o_dev_ok(dev_ok)
  );
  
  assign spi_miso = uio_in[2];
  assign uo_out   = {6'b0, dev_ok, uart_line};
  assign uio_out  = {4'b0, spi_sclk, 1'b0, spi_mosi, spi_cs_n};
  assign uio_oe   = 8'b0000_1011;   // cs/mosi/sclk driven, miso input

  wire unused = &{1'b0, ena, ui_in, uio_in[7:3], uio_in[1:0], 1'b0};
endmodule
`default_nettype wire
