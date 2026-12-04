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

// Test settings: provisional except for BATT threshold and lean limit.
// Override via plusargs if your module specifications use different values.
localparam integer START_CYCLES = 400000;
localparam integer ADC_TIMEOUT = 1000000;
localparam integer UART_TIMEOUT = 1000000;
localparam integer RESPONSE_CYCLES = 1000000;
localparam integer PWM_WINDOW = 32768;
integer rider_load = 12'h800;
integer steer_center = 12'h800;
integer theta_tol = 256;
integer steer_min = 8;
// Match the steering timer to fast_sim; override when testing a different build.
integer steer_qual_cycles = iDUT.iSTR.fast_sim ? 32768 : 67108864;
integer selected = 0;
integer failures = 0, skips = 0, passed = 0, run_count = 0;
integer test_errors, test_skips;

// Sample on falling edges to avoid racing DUT posedge updates.
task automatic cycles(input integer n);
  repeat(n) @(negedge clk);
endtask

task automatic check(input logic condition, input string msg);
  if (condition !== 1'b1) begin
    test_errors = test_errors + 1;
    $display("  FAIL: %s (time=%0t)", msg, $time);
  end else $display("  OK: %s", msg);
endtask

task automatic inconclusive(input string msg);
  test_skips = test_skips + 1;
  $display("  INCONCLUSIVE: %s", msg);
endtask

task automatic Initialize();
  RST_n = 0; cmd = 0; send_cmd = 0;
  rider_lean = 0; ld_cell_lft = 0; ld_cell_rght = 0;
  steerPot = steer_center; batt = 12'hC00;
  OVR_I_lft = 0; OVR_I_rght = 0;
  cycles(10);
  RST_n = 1;
  cycles(10);
endtask

task automatic SendCmd(input logic [7:0] value, output bit ok);
  integer k;
  ok = 0;
  @(negedge clk); cmd = value; send_cmd = 1;
  @(negedge clk); send_cmd = 0;
  // tx_done may stay high while idle; require a busy interval first.
  k = 0;
  while ((cmd_sent !== 1'b0) && k < UART_TIMEOUT) begin
    cycles(1); k++;
  end
  if (cmd_sent !== 1'b0) begin
    check(0,"UART did not enter busy state"); return;
  end
  k = 0;
  while ((cmd_sent !== 1'b1) && k < UART_TIMEOUT) begin
    cycles(1); k++;
  end
  ok = (cmd_sent === 1'b1);
  check(ok,"UART transmission completed");
  cycles(100);
endtask

task automatic wait_adc(output bit ok);
  integer k;
  k = 0;
  while (({iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} !==
          {ld_cell_lft,ld_cell_rght,steerPot,batt}) && k < ADC_TIMEOUT) begin
    cycles(1); k++;
  end
  ok = ({iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} ===
        {ld_cell_lft,ld_cell_rght,steerPot,batt});
  check(ok,"ADC readings match applied inputs");
endtask

task automatic start_rider(output bit ok);
  bit tx_ok, adc_ok;
  Initialize();
  ld_cell_lft = rider_load; ld_cell_rght = rider_load;
  wait_adc(adc_ok);
  if (!adc_ok) begin ok = 0; return; end
  SendCmd(8'h47,tx_ok); // G
  if (!tx_ok) begin ok = 0; return; end
  cycles(START_CYCLES);
  ok = (iDUT.pwr_up === 1'b1);
  check(ok,"G enabled pwr_up");
endtask

function automatic integer theta_abs();
  integer angle;
  angle = $signed(iPHYS.theta_platform);
  return (angle < 0) ? -angle : angle;
endfunction

// Check disturbance and recovery; tolerance is provisional model units.
task automatic Check_theta_platform(input logic signed [15:0] lean);
  integer peak, final_max, a, k;
  bit known;
  rider_lean = lean;
  peak = 0; final_max = 0; known = 1;
  for (k=0; k<RESPONSE_CYCLES/100; k++) begin
    cycles(100);
    if ($isunknown(iPHYS.theta_platform)) known = 0;
    else begin
      a = theta_abs();
      if (a > peak) peak = a;
      if (k >= RESPONSE_CYCLES/100-100 && a > final_max) final_max = a;
    end
  end
  check(known,"theta_platform remains known during lean");
  check(peak > theta_tol,"lean produces measurable disturbance");
  $display("  lean=%0d peak=%0d final_max=%0d",lean,peak,final_max);
  check(final_max <= theta_tol,"platform settles near zero with lean applied");
  rider_lean = 0;
  final_max = 0; known = 1;
  for (k=0; k<RESPONSE_CYCLES/100; k++) begin
    cycles(100);
    if ($isunknown(iPHYS.theta_platform)) known = 0;
    else if (k >= RESPONSE_CYCLES/100-100 && theta_abs() > final_max)
      final_max = theta_abs();
  end
  check(known && final_max <= theta_tol,"platform recovers after lean removed");
endtask

// PWM activity measured by differential bridge drive (not individual duty).
task automatic pwm_measure(output integer left_active, right_active,
                           output bit known);
  left_active = 0; right_active = 0; known = 1;
  repeat(PWM_WINDOW) begin
    cycles(1);
    if ($isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght})) known = 0;
    else begin
      if (PWM1_lft != PWM2_lft) left_active++;
      if (PWM1_rght != PWM2_rght) right_active++;
    end
  end
endtask

task automatic piezo_activity();
  logic previous;
  bit known;
  integer edges;
  previous = piezo; edges = 0; known = 1;
  repeat(250000) begin
    cycles(1);
    if ($isunknown({piezo,piezo_n})) known = 0;
    else if (piezo !== previous) edges++;
    previous = piezo;
  end
  check(known,"piezo outputs are known");
  check(edges > 0,"piezo produces transitions (not tone-pattern verification)");
endtask

task automatic test_reset();
  Initialize();
  check(iDUT.rst_n === 1'b1,"synchronized reset released");
  check(iDUT.pwr_up === 1'b0,"power disabled after reset");
  RST_n = 0; cycles(10);
  check(iDUT.rst_n === 1'b0,"reset asserted internally");
  check(iDUT.pwr_up === 1'b0,"power disabled during reset");
  RST_n = 1; cycles(10);
endtask

task automatic test_power_up();
  bit ok;
  start_rider(ok);
  if (ok) check(!$isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght}),
                "PWM outputs initialized");
endtask

// Test 3 checks that S waits for rider_off and also shuts down when already empty.
// Load changes go through the ADC model to exercise the steer_en to Auth_blk path.
task automatic test_power_down();
  bit ok, tx_ok, adc_ok;
  start_rider(ok); if (!ok) return;
  // Confirm the occupied case reaches Auth_blk before sending the stop command.
  check(iDUT.rider_off === 1'b0,"rider detected before S");
  if (iDUT.rider_off !== 1'b0) return;
  SendCmd(8'h53,tx_ok); if (!tx_ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b1,"S keeps power on while the rider is still on");

  // Unload both cells through the ADC model to exercise the rider_off path
  // through steer_en. The two clocks after wait_adc let the state machines
  // react before pwr_up is sampled.
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(adc_ok); if (!adc_ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b1,"rider removal reaches Auth_blk");
  check(iDUT.pwr_up === 1'b0,"pending S powers down after rider removal");

  // Power up with the platform still empty so the next S exercises the
  // immediate shutdown path with rider_off already asserted.
  SendCmd(8'h47,tx_ok); if (!tx_ok) return;
  check(iDUT.pwr_up === 1'b1,"G powers up with no rider");
  SendCmd(8'h53,tx_ok); if (!tx_ok) return;
  check(iDUT.pwr_up === 1'b0,"S powers down when the rider is already off");
endtask

// Test 15 removes the rider after S then G. If G canceled the pending stop,
// power remains on; a fresh S must still shut it down.
task automatic test_cancel_stop();
  bit ok;
  start_rider(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"rider detected before the S/G sequence");
  if (iDUT.rider_off !== 1'b0) return;
  SendCmd(8'h53,ok); if (!ok) return;
  check(iDUT.pwr_up === 1'b1,"S is deferred while the rider stays on");
  SendCmd(8'h47,ok); if (!ok) return;
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b1,"rider is off after the S/G sequence");
  check(iDUT.pwr_up === 1'b1,"G cancels the pending shutdown");
  // A fresh S checks that canceling one request did not disable future stops.
  SendCmd(8'h53,ok); if (!ok) return;
  check(iDUT.pwr_up === 1'b0,"a fresh S still powers down");
endtask

task automatic test_invalid_cmd();
  bit ok;
  Initialize();
  SendCmd(8'h58,ok); // X
  if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b0,"invalid command cannot enable power");
  start_rider(ok); if (!ok) return;
  SendCmd(8'h58,ok); if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b1,"invalid command does not disable active system");
endtask

task automatic test_lean(input logic signed [15:0] lean);
  bit ok;
  start_rider(ok); if (!ok) return;
  Check_theta_platform(lean);
endtask

function automatic integer speed_delta();
  integer l,r;
  l = $signed(iDUT.lft_spd); r = $signed(iDUT.rght_spd);
  return l-r;
endfunction

task automatic steer_sample(input logic [11:0] pot, output integer delta,
                            output bit ok);
  steerPot = pot;
  wait_adc(ok); if (!ok) return;
  cycles(50000);
  ok = !$isunknown({iDUT.lft_spd,iDUT.rght_spd});
  check(ok,"motor speed commands known");
  if (ok) delta = speed_delta();
endtask

task automatic test_steer(input bit high_side);
  bit ok;
  integer center, target, opposite, d1, d2;
  start_rider(ok); if (!ok) return;
  cycles(ADC_TIMEOUT);
  check(iDUT.en_steer === 1'b1,"steering enabled with balanced rider");
  if (iDUT.en_steer !== 1'b1) return;
  steer_sample(steer_center,center,ok); if (!ok) return;
  steer_sample(high_side ? 12'hE00 : 12'h200,target,ok); if (!ok) return;
  steer_sample(high_side ? 12'h200 : 12'hE00,opposite,ok); if (!ok) return;
  d1 = target-center; d2 = opposite-center;
  check((d1 >= steer_min || d1 <= -steer_min),"target steering changes wheel speed difference");
  check((d1 >= steer_min && d2 <= -steer_min) ||
        (d1 <= -steer_min && d2 >= steer_min),"opposite steering reverses differential command");
  $display("  center=%0d target=%0d opposite=%0d",center,target,opposite);
  // Absolute left/right direction depends on potentiometer polarity specification.
endtask

task automatic test_steer_disabled();
  bit ok;
  integer center, target;
  Initialize();
  wait_adc(ok); if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.en_steer === 1'b0,"steering disabled with no rider");
  steer_sample(steer_center,center,ok); if (!ok) return;
  steer_sample(12'hE00,target,ok); if (!ok) return;
  check((target-center < steer_min) && (target-center > -steer_min),
        "pot change does not create differential drive while disabled");
  // This is the no-rider case, not an exhaustive steering interlock test.
endtask

task automatic test_rider_off();
  bit ok;
  start_rider(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"rider initially detected");
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(ADC_TIMEOUT);
  check(iDUT.rider_off === 1'b1,"rider removal detected");
  check(iDUT.en_steer === 1'b0,"steering disabled after rider removal");
endtask

// Check every cycle so a short early enable cannot escape detection.
task automatic check_steering_stays_off(input integer n, input string msg,
                                         output bit ok);
  ok = (iDUT.en_steer === 1'b0);
  for (integer k = 0; ok && k < n; k++) begin
    cycles(1);
    ok = (iDUT.en_steer === 1'b0);
  end
  check(ok,msg);
endtask

// Test 16 checks the 1/4 entry and 15/16 exit limits and timer restart.
// The same middle imbalance blocks entry but is allowed after enabling.
task automatic test_steer_balance();
  bit ok;
  Initialize();
  // The difference is half the total load (512 of 1024), between the 1/4
  // entry and 15/16 exit limits. There is enough total load to detect a rider.
  ld_cell_lft = 12'h300; ld_cell_rght = 12'h100;
  wait_adc(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"uneven load still counts as an occupied platform");
  check_steering_stays_off(steer_qual_cycles,
                         "1/4 entry limit blocks steering for a full interval",ok);
  if (!ok) return;

  // Update one channel so the ADC readback marks when the load becomes
  // balanced. Check each cycle before the expected enable edge so an early
  // or brief assertion cannot pass the test.
  ld_cell_rght = 12'h200;
  wait_adc(ok); if (!ok) return;
  check_steering_stays_off(steer_qual_cycles-1,
                         "steering stays off until the balanced interval completes",ok);
  if (!ok) return;
  cycles(1);
  check(iDUT.en_steer === 1'b1,"steering enables after a full balanced interval");
  if (iDUT.en_steer !== 1'b1) return;

  // Reapply the original imbalance after enabling to check the exit limit
  // separately from the tighter entry limit.
  ld_cell_rght = 12'h100;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.en_steer === 1'b1,"the same imbalance is allowed after steering enables");

  // With all weight on one cell, the imbalance exceeds 15/16 while the rider
  // is still detected. This isolates the imbalance from the rider-off path.
  ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b0,"one-sided load is still detected as a rider");
  check(iDUT.en_steer === 1'b0,"15/16 exit limit disables steering");
  if (iDUT.en_steer !== 1'b0) return;

  // Restoring balance should start a new full interval before re-enabling.
  ld_cell_rght = 12'h200;
  wait_adc(ok); if (!ok) return;
  check_steering_stays_off(steer_qual_cycles-1,
                         "extreme imbalance restarts the qualification timer",ok);
  if (!ok) return;
  cycles(1);
  check(iDUT.en_steer === 1'b1,"steering re-enables after balance is restored");
endtask

task automatic test_low_battery();
  bit ok;
  Initialize();
  batt = 12'h801; wait_adc(ok); if (!ok) return;
  check(iDUT.batt_low === 1'b0,"0x801 above threshold");
  batt = 12'h800; wait_adc(ok); if (!ok) return;
  check(iDUT.batt_low === 1'b0,"0x800 at threshold is not low");
  batt = 12'h7FF; wait_adc(ok); if (!ok) return;
  check(iDUT.batt_low === 1'b1,"0x7FF below threshold");
  piezo_activity();
  batt = 12'hC00; wait_adc(ok); if (!ok) return;
  check(iDUT.batt_low === 1'b0,"battery warning flag clears");
endtask

task automatic test_overspeed();
  bit ok;
  integer k;
  start_rider(ok); if (!ok) return;
  check(iDUT.too_fast === 1'b0,"no overspeed at rest");
  rider_lean = 16'sh0FFF;
  k = 0;
  while (iDUT.too_fast !== 1'b1 && k < 2000000) begin
    cycles(1); k++;
  end
  if (iDUT.too_fast !== 1'b1) begin
    inconclusive("legal lean did not reach overspeed; adjust stimulus using model/spec");
    rider_lean = 0; return;
  end
  check(iDUT.too_fast === 1'b1,"overspeed flag observed");
  piezo_activity();
  rider_lean = 0;
endtask

task automatic test_overcurrent(input bit right_side);
  bit ok, known;
  integer l0,r0,l1,r1,baseline,after_fault;
  start_rider(ok); if (!ok) return;
  rider_lean = 16'sh0FFF;
  cycles(100000);
  pwm_measure(l0,r0,known);
  check(known,"baseline PWM known");
  baseline = right_side ? r0 : l0;
  if (!known) return;
  if (baseline < 32) begin
    inconclusive("insufficient baseline differential PWM to test protection"); return;
  end
  // Repeated overcurrent pulses: cadence/duration must be validated against mtr_drv.
  repeat(128) begin
    OVR_I_lft = !right_side; OVR_I_rght = right_side;
    cycles(64);
    OVR_I_lft = 0; OVR_I_rght = 0;
    cycles(4032);
  end
  OVR_I_lft = !right_side; OVR_I_rght = right_side;
  pwm_measure(l1,r1,known);
  after_fault = right_side ? r1 : l1;
  $display("  differential drive baseline=%0d fault=%0d",baseline,after_fault);
  check(known,"PWM known during overcurrent");
  // Conservative preliminary external check, not exact protection timing.
  check(after_fault == 0,"affected bridge has no differential drive during sustained fault");
  OVR_I_lft = 0; OVR_I_rght = 0; rider_lean = 0;
endtask

task automatic run_case(input integer id, input string name);
  if (selected != 0 && selected != id) return;
  test_errors = 0; test_skips = 0; run_count++;
  $display("\n========== TEST %0d: %s ==========",id,name);
  case(id)
    1: test_reset();
    2: test_power_up();
    3: test_power_down();
    4: test_invalid_cmd();
    5: test_lean(16'sh0FFF);
    6: test_lean(-16'sh0FFF);
    7: test_steer(0);
    8: test_steer(1);
    9: test_steer_disabled();
    10: test_rider_off();
    11: test_low_battery();
    12: test_overspeed();
    13: test_overcurrent(0);
    14: test_overcurrent(1);
    15: test_cancel_stop();
    16: test_steer_balance();
  endcase
  if (test_errors != 0) begin failures++; $display("TEST %0d FAIL (%0d checks)",id,test_errors); end
  else if (test_skips != 0) begin skips++; $display("TEST %0d INCONCLUSIVE",id); end
  else begin passed++; $display("TEST %0d PASS",id); end
endtask

initial begin : main_test
  clk = 0; RST_n = 0; cmd = 0; send_cmd = 0;
  rider_lean = 0; ld_cell_lft = 0; ld_cell_rght = 0;
  steerPot = 12'h800; batt = 12'hC00; OVR_I_lft = 0; OVR_I_rght = 0;
  if ($value$plusargs("TEST=%d",selected)) begin end
  if ($value$plusargs("RIDER_LOAD=%h",rider_load)) begin end
  if ($value$plusargs("STEER_CENTER=%h",steer_center)) begin end
  if ($value$plusargs("THETA_TOL=%d",theta_tol)) begin end
  if ($value$plusargs("STEER_MIN=%d",steer_min)) begin end
  if ($value$plusargs("STEER_QUAL_CYCLES=%d",steer_qual_cycles)) begin end
  if (selected < 0 || selected > 16 || steer_qual_cycles < 2 || rider_load < 0 || rider_load > 4095 ||
      steer_center < 0 || steer_center > 4095 || theta_tol < 0 || steer_min < 1) begin
    $display("FAIL: invalid test configuration"); $stop; disable main_test;
  end
  begin : run_all
    run_case(1,"Reset");
    run_case(2,"Power up G");
    run_case(3,"Power down S");
    run_case(4,"Invalid UART command");
    run_case(5,"Positive lean and recovery");
    run_case(6,"Negative lean and recovery");
    run_case(7,"Low-pot steering");
    run_case(8,"High-pot steering");
    run_case(9,"Steering disabled");
    run_case(10,"Rider off");
    run_case(11,"Low battery boundary");
    run_case(12,"Overspeed");
    run_case(13,"Left overcurrent");
    run_case(14,"Right overcurrent");
    run_case(15,"Cancel pending stop with G");
    run_case(16,"Steering balance limits and timer restart");
    $display("\nSUMMARY: RUN=%0d PASS=%0d FAIL=%0d INCONCLUSIVE=%0d",run_count,passed,failures,skips);
    if (failures==0 && skips==0 && run_count>0) $display("ALL SELECTED TESTS PASSED");
    else $display("TEST SUITE NOT FULLY PASSED");
    $stop;
  end
end

always #10 clk = ~clk;

endmodule
