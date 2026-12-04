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

localparam integer START_CYCLES = 400000;//time for rider_lean to begin after the command
localparam integer ADC_TIMEOUT = 1000000;//max time to wait ADC update
localparam integer UART_TIMEOUT = 1000000;//max time to wait UART UPDATE
localparam integer RESPONSE_CYCLES = 5000000;//time for system to respond and settle
localparam integer PWM_WINDOW = 32768;//time window to measure PWM

integer rider_load = 12'h800;//data for ADC
integer steer_center = 12'h800;//center
integer theta_tol = 256;//max angle error
integer steer_min = 8;//min change in different speed


// reset
task automatic Initialize();
  @(negedge clk);
  #1;
  
  RST_n = 0;
  cmd = 0; 
  send_cmd = 0;
  rider_lean = 0; 
  ld_cell_lft = 0; 
  ld_cell_rght = 0;
  steerPot = steer_center; 
  batt = 12'hC00;
  OVR_I_lft = 0; 
  OVR_I_rght = 0;
  repeat(10) @(negedge clk);
  #1;
  RST_n = 1;
  repeat(10) @(negedge clk);
endtask

// Send a UART command and verify transmission completion.
task automatic SendCmd(input logic [7:0] value);
  @(negedge clk);
  cmd = value;
  send_cmd = 1;
  @(negedge clk);
  send_cmd = 0;

  // Wait for UART to enter the busy state.
  repeat(UART_TIMEOUT) begin
    if (cmd_sent === 1'b0) break;
    @(negedge clk);
  end
  if (cmd_sent !== 1'b0) begin
    $display("ERROR: UART did not enter busy state (time=%0t)", $time);
    $stop;
  end

  // Wait for UART transmission to complete.
  repeat(UART_TIMEOUT) begin
    if (cmd_sent === 1'b1) break;
    @(negedge clk);
  end
  if (cmd_sent !== 1'b1) begin
    $display("ERROR: UART did not complete transmission (time=%0t)", $time);
    $stop;
  end
  repeat(100) @(negedge clk);
endtask

// Wait until all ADC readings match the applied inputs.
task automatic wait_adc();
  repeat(ADC_TIMEOUT) begin
    if ({iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} === {ld_cell_lft,ld_cell_rght,steerPot,batt}) 
      break;
    @(negedge clk);
  end
  if ({iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} !== {ld_cell_lft,ld_cell_rght,steerPot,batt}) begin
    $display("ERROR: ADC readings do not match inputs (time=%0t)", $time);
    $display("Left load: expected=%h, actual=%h", ld_cell_lft, iDUT.lft_ld);
    $display("Right load: expected=%h, actual=%h", ld_cell_rght, iDUT.rght_ld);
    $display("Steering: expected=%h, actual=%h", steerPot, iDUT.steer_pot);
    $display("Battery: expected=%h, actual=%h", batt, iDUT.batt);
    $stop;
  end
endtask

// Simulate a balanced rider and power up the system.
task automatic start_rider();
  Initialize();
  ld_cell_lft = rider_load;
  ld_cell_rght = rider_load;
  wait_adc();
  SendCmd(8'h47); // G
  repeat(START_CYCLES) @(negedge clk);
  if (iDUT.pwr_up !== 1'b1) begin
    $display("ERROR: G did not enable pwr_up (time=%0t)", $time);
    $stop;
  end
endtask

function automatic integer theta_abs();
  integer angle;
  angle = $signed(iPHYS.theta_platform);
  return (angle < 0) ? -angle : angle;
endfunction

// Check disturbance and recovery; tolerance is provisional model units.
task automatic Check_theta_platform(input logic signed [15:0] lean);
  integer peak, final_max, a, k;
  rider_lean = lean;
  peak = 0;
  final_max = 0;
  for (k=0; k<RESPONSE_CYCLES/100; k++) begin
    repeat(100) @(negedge clk);
    if ($isunknown(iPHYS.theta_platform)) begin
      $display("ERROR: theta_platform unknown during lean (time=%0t)", $time);
      $stop;
    end
    a = theta_abs();
    if (a > peak) peak = a;
    if (k >= RESPONSE_CYCLES/100-50 && a > final_max) final_max = a;//first 100 T of monitor, second 50 times of monitor
  end
  $display("lean=%0d peak=%0d final_max=%0d", lean, peak, final_max);
  if (peak <= theta_tol) begin
    $display("ERROR: Lean did not produce measurable disturbance (time=%0t)", $time);
    $stop;
  end
  if (final_max > theta_tol) begin
    $display("ERROR: Platform did not settle with lean applied (time=%0t)", $time);
    $stop;
  end

  // Remove rider lean and check recovery.
  rider_lean = 0;
  final_max = 0;
  for (k=0; k<RESPONSE_CYCLES/100; k++) begin
    repeat(100) @(negedge clk);
    if ($isunknown(iPHYS.theta_platform)) begin
      $display("ERROR: theta_platform unknown during recovery (time=%0t)", $time);
      $stop;
    end
    a = theta_abs();
    if (k >= RESPONSE_CYCLES/100-100 && a > final_max)
      final_max = a;
  end
  if (final_max > theta_tol) begin
    $display("ERROR: Platform did not recover after lean removal (time=%0t)", $time);
    $stop;
  end
endtask

// Measure differential PWM activity, not individual duty cycle.
task automatic pwm_measure(output integer left_active, right_active);
  left_active = 0;
  right_active = 0;
  repeat(PWM_WINDOW) begin
    @(negedge clk);
    if ($isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght})) begin
      $display("ERROR: PWM outputs contain X/Z (time=%0t)", $time);
      $stop;
    end
    if (PWM1_lft != PWM2_lft)
      left_active++;
    if (PWM1_rght != PWM2_rght)
      right_active++;
  end
endtask

// Check for piezo transitions, not the exact tone pattern.
task automatic piezo_activity();
  logic previous;
  bit activity;
  previous = piezo;
  activity = 0;
  repeat(250000) begin
    @(negedge clk);
    if ($isunknown({piezo,piezo_n})) begin
      $display("ERROR: Piezo outputs contain X/Z (time=%0t)", $time);
      $stop;
    end
    else if (piezo !== previous) activity = 1;
    previous = piezo;
  end
  if (!activity) begin
    $display("ERROR: No piezo transitions detected (time=%0t)", $time);
    $stop;
  end
endtask

// Test 1: Reset.
task automatic test_reset();
  Initialize();

  if (iDUT.rst_n !== 1'b1) begin
    $display("ERROR: Synchronized reset was not released (time=%0t)", $time);
    $stop;
  end
  if (iDUT.pwr_up !== 1'b0) begin
    $display("ERROR: Power enabled after reset (time=%0t)", $time);
    $stop;
  end

  RST_n = 0;

  repeat(10) @(negedge clk);
  if (iDUT.rst_n !== 1'b0) begin
    $display("ERROR: Internal reset was not asserted (time=%0t)", $time);
    $stop;
  end
  if (iDUT.pwr_up !== 1'b0) begin
    $display("ERROR: Power enabled during reset (time=%0t)", $time);
    $stop;
  end

  RST_n = 1;

  repeat(10) @(negedge clk);
endtask

// Test 2: Power up.
task automatic test_power_up();
  start_rider();

  if ($isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght})) begin
    $display("ERROR: PWM outputs not initialized (time=%0t)", $time);
    $stop;
  end
endtask

// Test 3: Power down.
task automatic test_power_down();
  start_rider();

  SendCmd(8'h53); // S

  repeat(START_CYCLES) @(negedge clk);

  // Some authentication implementations defer shutdown until rider_off.
  if (iDUT.pwr_up === 1'b1) begin
    ld_cell_lft = 0;
    ld_cell_rght = 0;
    wait_adc();
    repeat(ADC_TIMEOUT) @(negedge clk);
    if (iDUT.rider_off !== 1'b1) begin
      $display("ERROR: Rider removal not detected for deferred stop (time=%0t)", $time);
      $stop;
    end
  end
  if (iDUT.pwr_up !== 1'b0) begin
    $display("ERROR: System did not power down after S (time=%0t)", $time);
    $stop;
  end
endtask

// Test 4: Invalid UART command.
task automatic test_invalid_cmd();
  Initialize();

  SendCmd(8'h58); // X

  repeat(START_CYCLES) @(negedge clk);

  if (iDUT.pwr_up !== 1'b0) begin
    $display("ERROR: Invalid command enabled power (time=%0t)", $time);
    $stop;
  end

  start_rider();

  SendCmd(8'h58);

  repeat(START_CYCLES) @(negedge clk);

  if (iDUT.pwr_up !== 1'b1) begin
    $display("ERROR: Invalid command disabled active system (time=%0t)", $time);
    $stop;
  end
endtask

// Tests 5 and 6: Positive/negative lean and recovery.
task automatic test_lean(input logic signed [15:0] lean);
  start_rider();
  Check_theta_platform(lean);
endtask

function automatic integer speed_delta();
  integer l,r;
  l = $signed(iDUT.lft_spd);
  r = $signed(iDUT.rght_spd);
  return l-r;
endfunction

// Apply steering input and sample the motor speed difference.
task automatic steer_sample(input logic [11:0] pot, output integer delta);
  steerPot = pot;
  wait_adc();

  repeat(50000) @(negedge clk);

  if ($isunknown({iDUT.lft_spd,iDUT.rght_spd})) begin
    $display("ERROR: Motor speed commands contain X/Z (time=%0t)", $time);
    $stop;
  end
  delta = speed_delta();
endtask

// Tests 7 and 8: Low/high-pot steering.
task automatic test_steer(input bit high_side);
  integer center, target, opposite, d1, d2;
  start_rider();

  repeat(ADC_TIMEOUT) @(negedge clk);

  if (iDUT.en_steer !== 1'b1) begin
    $display("ERROR: Steering not enabled with balanced rider (time=%0t)", $time);
    $stop;
  end
  steer_sample(steer_center, center);
  steer_sample(high_side ? 12'hE00 : 12'h200, target);
  steer_sample(high_side ? 12'h200 : 12'hE00, opposite);

  d1 = target-center;
  d2 = opposite-center;

  if (!(d1 >= steer_min || d1 <= -steer_min)) begin
    $display("ERROR: Target steering change too small (time=%0t)", $time);
    $stop;
  end
  if (!((d1 >= steer_min && d2 <= -steer_min) || (d1 <= -steer_min && d2 >= steer_min))) begin
    $display("ERROR: Opposite steering did not reverse differential command (time=%0t)", $time);
    $stop; 
  end
  $display("center=%0d target=%0d opposite=%0d", center, target, opposite);
  // Absolute left/right direction depends on potentiometer polarity.
endtask

// Test 9: Steering disabled without a rider.
task automatic test_steer_disabled();
  integer center, target;

  Initialize();

  wait_adc();

  repeat(START_CYCLES) @(negedge clk);

  if (iDUT.en_steer !== 1'b0) begin
    $display("ERROR: Steering enabled with no rider (time=%0t)", $time);
    $stop;
  end

  steer_sample(steer_center, center);
  steer_sample(12'hE00, target);

  if (!((target-center < steer_min) && (target-center > -steer_min))) begin
    $display("ERROR: Steering changed differential drive while disabled (time=%0t)", $time);
    $stop;
  end
endtask

// Test 10: Rider removal.
task automatic test_rider_off();
  start_rider();
  if (iDUT.rider_off !== 1'b0) begin
    $display("ERROR: Rider not initially detected (time=%0t)", $time);
    $stop; $finish;
  end

  ld_cell_lft = 0;
  ld_cell_rght = 0;

  wait_adc();

  repeat(ADC_TIMEOUT) @(negedge clk);

  if (iDUT.rider_off !== 1'b1) begin
    $display("ERROR: Rider removal not detected (time=%0t)", $time);
    $stop;
  end
  if (iDUT.en_steer !== 1'b0) begin
    $display("ERROR: Steering still enabled after rider removal (time=%0t)", $time);
    $stop;
  end
endtask

// Test 11: Low battery boundary and warning.
task automatic test_low_battery();
  Initialize();

  batt = 12'h801;
  wait_adc();

  if (iDUT.batt_low !== 1'b0) begin
    $display("ERROR: Incorrect low battery flag at 0x801 (time=%0t)", $time);
    $stop;
  end

  batt = 12'h800;
  wait_adc();

  if (iDUT.batt_low !== 1'b0) begin
    $display("ERROR: Incorrect low battery flag at 0x800 (time=%0t)", $time);
    $stop; $finish;
  end

  batt = 12'h7FF;
  wait_adc();

  if (iDUT.batt_low !== 1'b1) begin
    $display("ERROR: Low battery not detected at 0x7FF (time=%0t)", $time);
    $stop;
  end

  piezo_activity();

  batt = 12'hC00;
  wait_adc();

  if (iDUT.batt_low !== 1'b0) begin
    $display("ERROR: Battery warning flag did not clear (time=%0t)", $time);
    $stop;
  end
endtask

// Tests 12 and 13: Left/right overcurrent protection.
task automatic test_overcurrent(input bit right_side);
  integer l0,r0,l1,r1,baseline,after_fault;
  
  start_rider();

  rider_lean = 16'sh0FFF;
  repeat(100000) @(negedge clk);

  pwm_measure(l0,r0);

  baseline = right_side ? r0 : l0;
  if (baseline < 32) begin
    // Previously inconclusive: insufficient drive to test protection.
    $display("ERROR: Insufficient baseline differential PWM (time=%0t)", $time);
    $stop;
  end
  // Repeated pulses: cadence/duration must be validated against mtr_drv.
  repeat(128) begin
    OVR_I_lft = !right_side;
    OVR_I_rght = right_side;
    repeat(64) @(negedge clk);

    OVR_I_lft = 0;
    OVR_I_rght = 0;
    repeat(4032) @(negedge clk);
  end

  OVR_I_lft = !right_side;
  OVR_I_rght = right_side;

  pwm_measure(l1,r1);

  after_fault = right_side ? r1 : l1;
  $display("differential drive baseline=%0d fault=%0d", baseline, after_fault);
  // Preliminary external check, not exact protection timing.
  if (after_fault != 0) begin
    $display("ERROR: Differential drive remains during sustained fault (time=%0t)", $time);
    $stop;
  end

  OVR_I_lft = 0;
  OVR_I_rght = 0;
  rider_lean = 0;
endtask

// Test 14: Overspeed and warning.
task automatic test_overspeed();

    start_rider();
    repeat(600000) @(negedge clk);

    if (iDUT.too_fast !== 1'b0) begin
        $display("ERROR: Overspeed flag asserted at rest");
        $stop;
        $finish;
    end

    // Apply a high PID control value
    force iDUT.iBAL.PID_cntrl = 12'sd2000;

    repeat(100) @(negedge clk);

    $display("lft_spd = %0d", $signed(iDUT.lft_spd));
    $display("rght_spd = %0d", $signed(iDUT.rght_spd));

    if (iDUT.too_fast !== 1'b1) begin
        $display("ERROR: Overspeed not detected");
        $stop;
    end

    piezo_activity();

    release iDUT.iBAL.PID_cntrl;

  rider_lean = 0;
  repeat(100) @(negedge clk);
endtask

initial begin : main_test
  clk = 0;
  RST_n = 0;
  cmd = 0;
  send_cmd = 0;
  rider_lean = 0;
  ld_cell_lft = 0;
  ld_cell_rght = 0;

  steerPot = 12'h800;
  batt = 12'hC00;
  OVR_I_lft = 0;
  OVR_I_rght = 0;

  $display("\n========== TEST 1: Reset ==========");
  test_reset();
  $display("TEST 1 PASS");
  $display("\n========== TEST 2: Power up G ==========");
  test_power_up();
  $display("TEST 2 PASS");
  $display("\n========== TEST 3: Power down S ==========");
  test_power_down();
  $display("TEST 3 PASS");
  $display("\n========== TEST 4: Invalid UART command ==========");
  test_invalid_cmd();
  $display("TEST 4 PASS");
  $display("\n========== TEST 5: Positive lean and recovery ==========");
  test_lean(16'sh0FFF);
  $display("TEST 5 PASS");
  $display("\n========== TEST 6: Negative lean and recovery ==========");
  test_lean(-16'sh0FFF);
  $display("TEST 6 PASS");
  $display("\n========== TEST 7: Low-pot steering ==========");
  test_steer(0);
  $display("TEST 7 PASS");
  $display("\n========== TEST 8: High-pot steering ==========");
  test_steer(1);
  $display("TEST 8 PASS");
  $display("\n========== TEST 9: Steering disabled ==========");
  test_steer_disabled();
  $display("TEST 9 PASS");
  $display("\n========== TEST 10: Rider off ==========");
  test_rider_off();
  $display("TEST 10 PASS");
  $display("\n========== TEST 11: Low battery boundary ==========");
  test_low_battery();
  $display("TEST 11 PASS");
  
  $display("\n========== TEST 12: Left overcurrent ==========");
  test_overcurrent(0);
  $display("TEST 12 PASS");
  
  $display("\n========== TEST 13: Right overcurrent ==========");
  test_overcurrent(1);
  $display("TEST 13 PASS");

  $display("\n========== TEST 14: Overspeed ==========");
  test_overspeed();
  $display("TEST 14 PASS");

  $display("\nALL TESTS PASSED");
  $finish;
end

always #10 clk = ~clk;

endmodule