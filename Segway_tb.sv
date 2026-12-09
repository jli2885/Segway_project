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

localparam fast_sim = 1;
// UART and ADC timeouts are in clock cycles.
localparam int UART_TIMEOUT = 60_000;
localparam int ADC_TIMEOUT = 1_000_000;
// One PWM period is 2,048 clock cycles.
localparam int PWM_PERIOD = 2_048;
localparam logic [7:0] GO = 8'h47, STOP = 8'h53;

// Provisional stimulus and acceptance limits; tune against project spec/model.
localparam int MIN_PEAK = 1024;
localparam int THETA_TOL = 512;
localparam int RESIDUAL_PCT = 10;

localparam int STEP_CYCLES = 1000000;
localparam int TAIL_CYCLES = 100000;

// Stop and report the time if a check fails or has an unknown value.
task automatic check(input logic condition, input string message);
  if (condition !== 1'b1) $fatal(1, "%0t: %s", $time, message);
endtask

// Send one byte. Check that TX starts, then wait for it to finish.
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

// Set the load inputs. Wait for the DUT to read both loads and the knob.
task automatic apply_loads(input logic [11:0] left, right);
  ld_cell_lft = left;
  ld_cell_rght = right;
  for (int cycle = 0; cycle < ADC_TIMEOUT; cycle++) begin
    @(negedge clk);
    if ({iDUT.lft_ld, iDUT.rght_ld, iDUT.steer_pot} ===
        {left, right, steerPot}) return;
  end
  $fatal(1, "ADC timed out waiting for loads %03h/%03h and steer pot %03h",
         left, right, steerPot);
endtask

// PWM can still toggle at zero drive. Subtract reverse from forward on-time.
task automatic measure_drive(output int left_net, right_net);
  left_net = 0;
  right_net = 0;
  // Give the new drive command one PWM period to take effect.
  repeat (PWM_PERIOD) @(negedge clk);
  // Count high samples on each output over two full PWM periods.
  repeat (2 * PWM_PERIOD) begin
    @(negedge clk);
    check(!$isunknown({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght}),
          "Unknown PWM output");
    left_net += int'(PWM1_lft) - int'(PWM2_lft);
    right_net += int'(PWM1_rght) - int'(PWM2_rght);
  end
endtask

// Test startup, a stop that waits for the rider, and canceling that stop.
task automatic test_power_lifecycle();
  int left_net, right_net;
  // Send an invalid command before sending G.
  send_command(8'hA6);
  check(iDUT.pwr_up === 1'b0, "An unrecognized command must leave the vehicle off");

  send_command(GO);
  check(iDUT.pwr_up === 1'b1, "G must power up an empty vehicle");
  // Add a rider before sending S. The rider must step off to finish the stop.
  apply_loads(12'h300, 12'h100);
  repeat (2) @(negedge clk);
  check(iDUT.rider_off === 1'b0, "Rider must be detected before requesting shutdown");
  send_command(STOP);
  check(iDUT.pwr_up === 1'b1, "An occupied vehicle must defer shutdown");
  apply_loads(0, 0);
  repeat (2) @(negedge clk);
  check({iDUT.rider_off, iDUT.pwr_up} === 2'b10,
        "A pending stop must shut down the vehicle when the rider steps off");
  measure_drive(left_net, right_net);
  check(left_net == 0 && right_net == 0, "Shutdown must remove net motor drive");

  // Repeat the stop, but send G before the rider steps off.
  apply_loads(12'h300, 12'h100);
  repeat (2) @(negedge clk);
  check(iDUT.rider_off === 1'b0, "Rider must be present for the cancellation test");
  send_command(GO);
  check(iDUT.pwr_up === 1'b1, "G must restore power");
  send_command(STOP);
  check(iDUT.pwr_up === 1'b1, "The second stop must also wait");
  send_command(GO);
  apply_loads(0, 0);
  repeat (2) @(negedge clk);
  check({iDUT.rider_off, iDUT.pwr_up} === 2'b11,
        "G must cancel the pending stop before the rider steps off");
  // A new S can now stop the empty vehicle right away.
  send_command(STOP);
  check(iDUT.pwr_up === 1'b0, "A new stop must shut down the empty vehicle");
  $display("PASS vehicle startup and rider-aware shutdown");
endtask

// Check steering stays off during the wait, then check the expected state.
task automatic wait_for_steering(input int clocks, input bit expected);
  repeat (clocks) begin
    check(iDUT.en_steer === 1'b0, "Steering enabled before the required wait");
    @(negedge clk);
  end
  check(iDUT.en_steer === expected, "Incorrect steering state at the end of the wait");
endtask

// Check when the rider can steer and what the motor outputs do.
task automatic test_steering_interlock();
  int qualify_clocks;
  int left_net, right_net;
  // Match the steering wait to the DUT's simulation mode.
  qualify_clocks = iDUT.fast_sim ? 32_768 : 67_108_864;

  send_command(GO);
  check(iDUT.pwr_up === 1'b1, "Vehicle must be powered for the steering scenario");
  // Keep the knob turned so a change in steering shows up in the PWM.
  steerPot = 12'hE00;
  apply_loads(0, 0);
  measure_drive(left_net, right_net);
  check(left_net == right_net,
        $sformatf("An empty platform must ignore the steering knob: PWM net drive left=%0d right=%0d",
                  left_net, right_net));

  // Keep the left load at 620. A right load of 371 blocks steering.
  // A right load of 372 meets the 1/4 limit and starts the wait.
  apply_loads(12'd620, 12'd371);
  wait_for_steering(qualify_clocks, 0);
  check(iDUT.rider_off === 1'b0, "An uneven rider must still be detected");
  measure_drive(left_net, right_net);
  check(left_net == right_net,
        $sformatf("An uneven rider must not be able to start steering: PWM net drive left=%0d right=%0d",
                  left_net, right_net));

  apply_loads(12'd620, 12'd372);
  wait_for_steering(qualify_clocks, 1);
  measure_drive(left_net, right_net);
  check(left_net > right_net,
        $sformatf("A balanced rider must be able to steer after the full delay: PWM net drive left=%0d right=%0d",
                  left_net, right_net));

  // While steering, right load 20 is at the 15/16 limit.
  // At 19, steering turns off while the rider is still on.
  apply_loads(12'd620, 12'd20);
  measure_drive(left_net, right_net);
  check(left_net > right_net,
        $sformatf("The vehicle must retain steering at the exit threshold: PWM net drive left=%0d right=%0d",
                  left_net, right_net));
  apply_loads(12'd620, 12'd19);
  repeat (2) @(negedge clk);
  check({iDUT.rider_off, iDUT.en_steer} === 2'b00,
        "Severe imbalance must block steering while still detecting the rider");
  measure_drive(left_net, right_net);
  check(left_net == right_net,
        $sformatf("Severe imbalance must remove the wheel drive difference: PWM net drive left=%0d right=%0d",
                  left_net, right_net));

  // Bring the rider back into balance and check the full wait again.
  apply_loads(12'd620, 12'd372);
  wait_for_steering(qualify_clocks, 1);
  measure_drive(left_net, right_net);
  check(left_net > right_net,
        $sformatf("Steering must return after a new full interval: PWM net drive left=%0d right=%0d",
                  left_net, right_net));

  // Stepping off turns steering off. Power stays on until S is sent.
  apply_loads(0, 0);
  repeat (2) @(negedge clk);
  check({iDUT.rider_off, iDUT.en_steer, iDUT.pwr_up} === 3'b101,
        "Stepping off without a stop request must disable steering and retain power");
  measure_drive(left_net, right_net);
  check(left_net == right_net,
        $sformatf("Stepping off must remove the wheel drive difference: PWM net drive left=%0d right=%0d",
                  left_net, right_net));
  send_command(STOP);
  check(iDUT.pwr_up === 1'b0, "The empty vehicle must accept the final stop");
  $display("PASS vehicle steering interlock (%0d-clock qualification)", qualify_clocks);
endtask

bit safety_monitor_ready = 0;

// Check that both motor bridges resume PWM activity.
task automatic expect_pwm_recovery();
  bit left_active, right_active;
  left_active = 0;
  right_active = 0;
  repeat (PWM_PERIOD) @(negedge clk);
  repeat (2 * PWM_PERIOD) begin
    @(negedge clk);
    left_active |= (PWM1_lft === 1'b1 || PWM2_lft === 1'b1);
    right_active |= (PWM1_rght === 1'b1 || PWM2_rght === 1'b1);
  end
  check(left_active && right_active, "Both motor bridges must resume PWM");
endtask

// Verify temporary protection, latched shutdown, and reset recovery.
task automatic test_motor_safety();
  bit protection_seen;
  $display("Starting motor safety test");
  rider_lean = 0;
  steerPot = 12'h7FF;
  OVR_I_lft = 0;
  OVR_I_rght = 0;
  apply_loads(0, 0);
  send_command(GO);
  check(iDUT.pwr_up === 1'b1, "Vehicle must be powered for motor safety test");
  expect_pwm_recovery();
  safety_monitor_ready = 1;

  // Inject a temporary fault on each motor independently.
  for (int motor = 0; motor < 2; motor++) begin
    @(negedge clk);
    OVR_I_lft = (motor == 0);
    OVR_I_rght = (motor == 1);
    // Allow one PWM period for blanking and synchronization.
    repeat (PWM_PERIOD) @(negedge clk);
    protection_seen = 0;
    repeat (PWM_PERIOD) begin
      @(negedge clk);
      // The synchronized fault may briefly clear during PWM blanking.
      // Whenever protection is active, all four outputs must be low.
      if (iDUT.iDRV.OVR_I_ff2 || !iDUT.iDRV.OVR_I_inc_blank_n) begin
        protection_seen = 1;
        check({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} === 4'b0000,
              "Temporary protection must disable both bridges");
      end
    end
    check(protection_seen,
          "Temporary overcurrent must activate protection");
    OVR_I_lft = 0;
    OVR_I_rght = 0;
    expect_pwm_recovery();
    check(iDUT.iDRV.OVR_I_shtdwn === 1'b0,
          "Temporary fault must not latch shutdown");
  end
  $display("PASS temporary overcurrent protection and recovery");

  // Repeated faults must accumulate despite periodic counter decay.
  for (int fault = 0; fault < 64; fault++) begin
    OVR_I_lft = 1;
    repeat (PWM_PERIOD) @(negedge clk);
    OVR_I_lft = 0;
    repeat (PWM_PERIOD) @(negedge clk);
    if (iDUT.iDRV.OVR_I_shtdwn === 1'b1) break;
  end
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b1,
        "Repeated overcurrent must latch shutdown");
  OVR_I_lft = 0;
  OVR_I_rght = 0;
  repeat (4 * PWM_PERIOD) begin
    @(negedge clk);
    check(iDUT.iDRV.OVR_I_shtdwn === 1'b1 &&
          {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} === 4'b0000,
          "Shutdown must persist after fault removal");
  end
  $display("PASS persistent overcurrent shutdown");

  @(negedge clk);
  safety_monitor_ready = 0;
  RST_n = 0;
  repeat (8) @(posedge clk);
  #1 RST_n = 1;
  repeat (4) @(negedge clk);
  check(rst_n === 1'b1 && iDUT.rst_n === 1'b1, "Reset did not release");
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b0, "Reset must clear shutdown");
  send_command(GO);
  check(iDUT.pwr_up === 1'b1, "Vehicle must restart after reset");
  expect_pwm_recovery();
  apply_loads(0, 0);
  send_command(STOP);
  check(iDUT.pwr_up === 1'b0, "Vehicle must stop after safety test");
  safety_monitor_ready = 1;
  $display("PASS motor safety and reset recovery");
endtask

// Check complementary PWM outputs throughout normal simulation.
always @(negedge clk) begin
  if (iDUT.rst_n === 1'b1 && safety_monitor_ready) begin
    check(!(PWM1_lft && PWM2_lft), "Left motor PWM overlap detected");
    check(!(PWM1_rght && PWM2_rght), "Right motor PWM overlap detected");
  end
end

// Verify simultaneous common-mode and differential PWM response.
// Thresholds are provisional model-unit acceptance criteria.
localparam int MOTION_CYCLES = 1_000_000;
localparam int ANGLE_TOL = 384;
localparam int DRIVE_TOL = 8;

task automatic combined_phase(input int lean_sign, turn_sign);
  int l, r, angle, peak, final_peak, hits;
  peak = 0; final_peak = 0; hits = 0;
  for (int k = 0; k < MOTION_CYCLES/(3*PWM_PERIOD); k++) begin
    measure_drive(l,r);
    check(iDUT.en_steer === 1'b1, "Steering lost during combined motion");
    check(!$isunknown(iPHYS.theta_platform), "Unknown platform angle");
    angle = int'($signed(iPHYS.theta_platform));
    if (angle < 0) angle = -angle;
    if (angle > peak) peak = angle;
    if (k >= MOTION_CYCLES/(3*PWM_PERIOD)-8 && angle > final_peak)
      final_peak = angle;
    if (lean_sign*(l+r) > DRIVE_TOL && turn_sign*(l-r) > DRIVE_TOL)
      hits++;
  end
  check(hits > 0, "No simultaneous balance and steering PWM response");
  check(final_peak <= ANGLE_TOL, "Platform did not settle during steering");
  $display("Combined motion lean=%0d turn=%0d hits=%0d peak=%0d final=%0d",
           lean_sign,turn_sign,hits,peak,final_peak);
endtask

task automatic test_combined_motion();
  int l,r,angle;
  steerPot = 12'h7FF;
  rider_lean = 0;
  send_command(GO);
  apply_loads(12'd620,12'd620);
  for (int k=0; k < (iDUT.fast_sim ? 32_768 : 67_108_864)+ADC_TIMEOUT; k++) begin
    @(negedge clk);
    if (iDUT.en_steer === 1'b1) break;
  end
  check(iDUT.en_steer === 1'b1, "Combined motion steering qualification timed out");
  for (int a=0; a<2; a++) begin
    for (int b=0; b<2; b++) begin
      steerPot = b==0 ? 12'hE00 : 12'h200;
      apply_loads(12'd620,12'd620);
      rider_lean = a==0 ? 16'sh0400 : -16'sh0400;
      combined_phase(a==0 ? 1 : -1,b==0 ? 1 : -1);
      rider_lean = 0;
      steerPot = 12'h7FF;
      apply_loads(12'd620,12'd620);
      repeat (MOTION_CYCLES) @(negedge clk);
      measure_drive(l,r);
      check(!$isunknown(iPHYS.theta_platform), "Unknown recovery angle");
      angle = int'($signed(iPHYS.theta_platform));
      check(angle >= -ANGLE_TOL && angle <= ANGLE_TOL, "Platform recovery failed");
      check(l-r >= -DRIVE_TOL && l-r <= DRIVE_TOL, "Steering recovery failed");
    end
  end
  apply_loads(0,0);
  send_command(STOP);
  check(iDUT.pwr_up === 1'b0, "Combined motion final stop failed");
  $display("PASS combined balancing and steering");
endtask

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

// Return the absolute platform tilt from the Segway model.
function automatic int theta_abs();
  // use integer to avoid out of range
  int value;
  // get tilt of the platform from the Segway Model
  value = $signed(iPHYS.theta_platform);
  // abs
  return (value < 0) ? -value : value;
endfunction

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
            $fatal(1, "%s: theta_platform contains X/Z", phase);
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

// Start with an empty platform, a centered knob, and no faults.
initial begin
  clk = 0;
  RST_n = 0;
  cmd = 0;
  send_cmd = 0;
  rider_lean = 0;
  ld_cell_lft = 0;
  ld_cell_rght = 0;
  steerPot = 12'h7FF;
  batt = 12'hC00;
  OVR_I_lft = 0;
  OVR_I_rght = 0;

  // Hold reset, then release it just after a rising edge.
  repeat (8) @(posedge clk);
  #1 RST_n = 1;
  repeat (4) @(negedge clk);
  check(rst_n === 1'b1 && iDUT.rst_n === 1'b1, "Reset did not release");
  check({iDUT.pwr_up, iDUT.rider_off, iDUT.en_steer} === 3'b010,
        "The vehicle must start off with an empty platform and steering disabled");

  // Run the startup and stop test first, then test steering.
  begin : select_tests
    int selected;
    selected = 0;
    if ($value$plusargs("TEST=%d",selected)) begin end
    check(selected >= 0 && selected <= 4, "Invalid TEST selection");
    repeat (2*PWM_PERIOD) @(negedge clk);
    safety_monitor_ready = 1;
    if (selected == 0 || selected == 1) test_power_lifecycle();
    if (selected == 0 || selected == 2) test_steering_interlock();
    if (selected == 0 || selected == 4) test_combined_motion();
    if (selected == 0 || selected == 3) test_motor_safety();
  end
  $display("PASS selected vehicle tests");

  // step response test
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

  //test low batt and too fast
  //rst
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
	  $display("ERROR");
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
  safety_monitor_ready = 0;
  rider_lean = 16'sh1FFF;

  force iDUT.iBAL.PID_cntrl = 12'sd2000;

  repeat(5000000)@(negedge clk);

  if(iDUT.too_fast !== 1'b1)begin
	  $display("ERROR");
	  $stop;
  end else
    $display("PASS: too fast piezo");

  release iDUT.iBAL.PID_cntrl;
  safety_monitor_ready = 1;


  $finish;
end

// Toggle every 10 ns for a 50 MHz clock.
always #10 clk = ~clk;

endmodule
