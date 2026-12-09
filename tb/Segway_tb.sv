`timescale 1ns/1ps
module Segway_tb();
			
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

// Provisional stimulus and acceptance limits; tune against project spec/model.
localparam int MIN_PEAK = 1024;
localparam int THETA_TOL = 512;
localparam int RESIDUAL_PCT = 10;

localparam int STEP_CYCLES = 1000000;
localparam int TAIL_CYCLES = 100000;

// Return the absolute platform tilt from the Segway model.
function automatic int theta_abs();
  // use integer to avoid out of range
  int value;
  // get tilt of the platform from the Segway Model
  value = $signed(iPHYS.theta_platform);
  // abs
  return (value < 0) ? -value : value;
endfunction

task automatic Initialize();
  clk = 0;
  RST_n = 0;
  // Initialize UART inputs without requesting transmission.
  cmd = 0;
  send_cmd = 0;
  // Start with no rider-lean
  rider_lean = 0;
  // set rider balance
  ld_cell_lft = 12'h800;
  ld_cell_rght = 12'h800;
  // straight
  steerPot = 12'h800;
  // set battary enough energy
  batt = 12'hC00;

  OVR_I_lft = 0;
  OVR_I_rght = 0;
  // keep the 10 clk to rst
  repeat (10) @(negedge clk);
  RST_n = 1;
  // give 10 clk for sys to initialize
  repeat (10) @(negedge clk);
endtask

task automatic check(input logic condition, input string message);
  if (condition !== 1'b1) $fatal(1, "%0t: %s", $time, message);
endtask

localparam int UART_TIMEOUT = 60_000;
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

task automatic CheckStep(
    input logic signed [15:0] lean,
    input string phase
);
    // abs most tilt of the platform dur test
    int peak;
    // abs most tilt at end of test
    int tail_peak;
    // current magnitude of the platform tilt
    int magnitude;
    // compare different %
    real residual_ratio;

    peak = 0;
    tail_peak = 0;

    // set lean
    @(negedge clk);
    rider_lean = lean;

    // start recording the platform tilt
    for (int i = 0; i < STEP_CYCLES; i++) begin

        // wait negative edge of the clock
        @(negedge clk);

        // Check for unknown values
        if ($isunknown(iPHYS.theta_platform))
            $fatal(1, "%s: theta_platform contains X/Z",
                   phase);
        if (iDUT.pwr_up !== 1'b1)
            $fatal(1, "Segway lost power during step response");

        magnitude = theta_abs();

        // Record maximum deviation
        if (magnitude > peak)
            peak = magnitude;

        // Record deviation during the settling window
        if (i >= STEP_CYCLES - TAIL_CYCLES) begin
            if (magnitude > tail_peak)
                tail_peak = magnitude;
        end

    end

    // Verify that the step caused a disturbance
    if (peak < MIN_PEAK)
        $fatal(1, "%s: expected disturbance not observed",phase);

    // cal remain influence
    residual_ratio = 100.0 * tail_peak / peak;
    // Display the results of the step response test
    $display("----------------------------------------");
    $display("Phase: %s", phase);
    $display("Peak: %0d", peak);
    $display("Tail peak: %0d", tail_peak);
    $display("Final theta: %0d", $signed(iPHYS.theta_platform));
    $display("Residual ratio: %0.2f%%", residual_ratio);
    // eliminate how much peak
    $display("Convergence: %0.2f%%", 100.0 - residual_ratio);

    // Check absolute settling error (is closest to zero)
    if (tail_peak > THETA_TOL)
      $fatal(1, "%s: absolute settling error too large",phase);

    // Check relative settling error - reduce how much
    if (tail_peak * 100 > peak * RESIDUAL_PCT)
      $fatal(1, "%s: insufficient convergence",phase);

    $display("PASS: %s", phase);
    $display("----------------------------------------");

endtask

initial begin
  Initialize();
  send_command(8'h47);
  repeat (350000) @(negedge clk);
  if(iDUT.pwr_up !== 1'b1)
    $fatal(1, "Segway did not power up");
  // check if vaild value from theta and check if platform in steady place
  if ($isunknown(iPHYS.theta_platform) || theta_abs() > THETA_TOL)
    $fatal(1, "Platform not level before step");
  // test maximum lean
  CheckStep(16'sh0FFF, "Apply lean");
  // test when lean back to zero
  CheckStep(16'sh0000, "Remove lean");
  $display("PASS: step response test");
  $stop;
end

always
  #10 clk = ~clk;

endmodule	
