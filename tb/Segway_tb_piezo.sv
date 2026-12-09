`timescale 1ps/1ps
module Segway_tb();

localparam fast_sim = 1'b1;

localparam int UART_TIMEOUT = 60_000;
			
//// Interconnects to DUT/support defined as type wire /////
wire SS_n,SCLK,MOSI,MISO,INT;				// to inertial sensor
wire A2D_SS_n,A2D_SCLK,A2D_MOSI,A2D_MISO;	// to A2D converter
wire RX_TX;
wire PWM1_rght, PWM2_rght, PWM1_lft, PWM2_lft;
wire piezo,piezo_n;
wire cmd_sent;
wire rst_n;					// synchronized global reset

////// Stimulus is declared as type reg ///////
reg clk, RST_n;
reg [7:0] cmd;				// command host is sending to DUT
reg send_cmd;				// asserted to initiate sending of command
reg signed [15:0] rider_lean;
reg [11:0] ld_cell_lft, ld_cell_rght,steerPot,batt;	// A2D values
reg OVR_I_lft, OVR_I_rght;

///// Internal registers for testing purposes??? /////////


////////////////////////////////////////////////////////////////
// Instantiate Physical Model of Segway with Inertial sensor //
//////////////////////////////////////////////////////////////	
SegwayModel iPHYS(.clk(clk),.RST_n(RST_n),.SS_n(SS_n),.SCLK(SCLK),
                  .MISO(MISO),.MOSI(MOSI),.INT(INT),.PWM1_lft(PWM1_lft),
				  .PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
				  .PWM2_rght(PWM2_rght),.rider_lean(rider_lean));				  

/////////////////////////////////////////////////////////
// Instantiate Model of A2D for load cell and battery //
///////////////////////////////////////////////////////
ADC128S_FC iA2D(.clk(clk),.rst_n(RST_n),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
             .MISO(A2D_MISO),.MOSI(A2D_MOSI),.ld_cell_lft(ld_cell_lft),.ld_cell_rght(ld_cell_rght),
			 .steerPot(steerPot),.batt(batt));			
	 
////// Instantiate DUT ////////
Segway iDUT(.clk(clk),.RST_n(RST_n),.INERT_SS_n(SS_n),.INERT_MOSI(MOSI),
            .INERT_SCLK(SCLK),.INERT_MISO(MISO),.INERT_INT(INT),.A2D_SS_n(A2D_SS_n),
			.A2D_MOSI(A2D_MOSI),.A2D_SCLK(A2D_SCLK),.A2D_MISO(A2D_MISO),
			.PWM1_lft(PWM1_lft),.PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
			.PWM2_rght(PWM2_rght),.OVR_I_lft(OVR_I_lft),.OVR_I_rght(OVR_I_rght),
			.piezo_n(piezo_n),.piezo(piezo),.RX(RX_TX));

//// Instantiate UART_tx (mimics command from BLE module) //////
UART_tx iTX(.clk(clk),.rst_n(rst_n),.TX(RX_TX),.trmt(send_cmd),.tx_data(cmd),.tx_done(cmd_sent));

/////////////////////////////////////
// Instantiate reset synchronizer //
///////////////////////////////////
rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));


task automatic check(input logic condition, input string message);
  if (condition !== 1'b1) $fatal(1, "%0t: %s", $time, message);
endtask

task automatic send_command(input logic [7:0] value);
  @(negedge clk);
  cmd = value;
  send_cmd = 1'b1;
  @(negedge clk);
  send_cmd = 1'b0;
  check(cmd_sent === 1'b0, "Command transmitter did not start");
  // Use a timeout so a stuck sender fails the test.
  for (int cycle = 0; cycle < UART_TIMEOUT; cycle++) begin
    @(negedge clk);
    if (cmd_sent === 1'b1) return;
  end
  $fatal(1, "Command transmitter timed out on %02h", value);
endtask

initial begin
  
  /// Your magic goes here ///
  clk = 0;
  RST_n = 0;
  cmd = 0;
  send_cmd = 0;
  rider_lean = 0;
  ld_cell_lft = 0;
  ld_cell_rght = 0;
  steerPot = 12'h800;
  batt = 12'hc00;
  OVR_I_lft = 0;
  OVR_I_rght = 0;
  
  repeat(10) @(negedge clk);
  #1;
  RST_n = 1;

  repeat(1000000) @(negedge clk);

  //test 1 low battery
  batt = 12'h400;

  repeat(1000000)@(negedge clk);

  if(iDUT.batt_low !== 1'b1)begin
	  $display("ERROR: low batt error");
	  $stop;
  end else
    $display("PASS: low battery piezo");

  //test 2 too fast
  batt = 12'hc00;

  ld_cell_lft = 12'h800;
  ld_cell_rght = 12'h800;//stand
  steerPot = 12'h800;//no turn

  repeat(1000000)@(negedge clk);

  send_command(8'h47);

  repeat(fast_sim ? 600000 : 1350000000)@(negedge clk);

  rider_lean = 16'sh1FFF;

  force iDUT.iBAL.PID_cntrl = 12'sd2000;

  repeat(5000000)@(negedge clk);

  if(iDUT.too_fast !== 1'b1)begin
	  $display("ERROR: too fast error");
	  $stop;
  end else 
    $display("PASS: too fast piezo");

  release iDUT.iBAL.PID_cntrl;
  $finish;

end

always
  #10 clk = ~clk;

endmodule	
