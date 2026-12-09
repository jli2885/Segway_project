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
localparam int TARGET_RESIDUAL_PCT = 5;

localparam int STEP_CYCLES = 1000000;
localparam int TAIL_CYCLES = 100000;

function automatic int theta_abs();
  int value;
  value = $signed(iPHYS.theta_platform);
  return (value < 0) ? -value : value;
endfunction

task automatic Initialize();
  clk = 0;
  RST_n = 0;
  cmd = 0;
  send_cmd = 0;
  rider_lean = 0;
  ld_cell_lft = 12'h800;
  ld_cell_rght = 12'h800;
  steerPot = 12'h800;
  batt = 12'hFFF;
  OVR_I_lft = 0;
  OVR_I_rght = 0;
  repeat (10) @(negedge clk);
  RST_n = 1;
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

    int peak;
    int tail_peak;
    int magnitude;
    real residual_ratio;

    peak = 0;
    tail_peak = 0;

    @(negedge clk);
    rider_lean = lean;

    for (int i = 0; i < STEP_CYCLES; i++) begin

        @(negedge clk);

        // Check for unknown values
        if ($isunknown(iPHYS.theta_platform))
            $fatal(1, "%s: theta_platform contains X/Z",
                   phase);

        check(iDUT.pwr_up === 1'b1,
              "Segway lost power during step response");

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
        $fatal(1, "%s: expected disturbance not observed",
               phase);

    residual_ratio = 100.0 * tail_peak / peak;
    // Display the results of the step response test
    $display("----------------------------------------");
    $display("Phase: %s", phase);
    $display("Peak: %0d", peak);
    $display("Tail peak: %0d", tail_peak);
    $display("Final theta: %0d",
             $signed(iPHYS.theta_platform));
    $display("Final omega: %0d",
             $signed(iPHYS.omega_platform));
    $display("Residual ratio: %0.2f%%", residual_ratio);
    $display("Convergence: %0.2f%%",
             100.0 - residual_ratio);

    // Check absolute settling error
    if (tail_peak > THETA_TOL)
        $fatal(1, "%s: absolute settling error too large",
               phase);

    // Check relative settling error
    if (tail_peak * 100 > peak * RESIDUAL_PCT)
        $fatal(1, "%s: insufficient convergence",
               phase);

    // A tighter performance target is informational, not a fatal condition.
    if (tail_peak * 100 > peak * TARGET_RESIDUAL_PCT)
        $warning("%s: residual ratio exceeds target 5%%", phase);

    $display("PASS: %s", phase);
    $display("----------------------------------------");

endtask

initial begin
  Initialize();
  send_command(8'h47);
  repeat (350000) @(negedge clk);
  check(iDUT.pwr_up === 1'b1, "Segway did not power up");
  if ($isunknown(iPHYS.theta_platform) || theta_abs() > THETA_TOL)
    $fatal(1, "Platform not level before step");
  CheckStep(16'sh0FFF, "Apply lean");
  CheckStep(16'sh0000, "Remove lean");
  $display("PASS: step response test");
  $stop;
end

always
  #10 clk = ~clk;

endmodule	
