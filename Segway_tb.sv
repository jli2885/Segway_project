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

// Send real UART frames through RX so the test covers the receiver and command decoder.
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
localparam integer THETA_SAMPLE_CYCLES = 100;
localparam integer THETA_WINDOW_CYCLES = 10000;
localparam integer PWM_WINDOW = 32768;
localparam integer OVERSPEED_LIMIT = 1536;
localparam logic [7:0] CMD_GO = 8'h47, CMD_STOP = 8'h53, CMD_INVALID = 8'h58;
// Default to the 26-bit hardware timer. Use +STEER_QUAL_CYCLES=32768 with fast_sim=1.
integer steer_qual_cycles = 67108864;
integer rider_load = 12'h800;
integer steer_center = 12'h800;
integer theta_tol = 256;
integer steer_min = 8;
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
  // Require busy before done so an old tx_done level cannot pass this transmission.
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

// The ADC channels update over SPI at different times. Wait for the complete input set.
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

task automatic start_rider(output bit ok, input integer settle_cycles = START_CYCLES);
  bit tx_ok, adc_ok;
  Initialize();
  ld_cell_lft = rider_load; ld_cell_rght = rider_load;
  wait_adc(adc_ok);
  if (!adc_ok) begin ok = 0; return; end
  SendCmd(CMD_GO,tx_ok);
  if (!tx_ok) begin ok = 0; return; end
  // Let the balance controller start up before the caller applies a disturbance.
  cycles(settle_cycles);
  ok = (iDUT.pwr_up === 1'b1);
  check(ok,"G enabled pwr_up");
endtask

function automatic integer theta_abs(input integer angle);
  return (angle < 0) ? -angle : angle;
endfunction

// Record the transient peak and the signed range in the final sample window.
task automatic measure_theta(input integer duration,
                             output integer peak, tail_min, tail_max, tail_abs,
                             output bit known);
  integer angle, magnitude;
  peak = 0; tail_abs = 0; known = 1;
  tail_min = 32767; tail_max = -32768;
  for (integer elapsed = THETA_SAMPLE_CYCLES;
       elapsed <= duration; elapsed += THETA_SAMPLE_CYCLES) begin
    cycles(THETA_SAMPLE_CYCLES);
    if ($isunknown(iPHYS.theta_platform)) known = 0;
    else begin
      angle = int'($signed(iPHYS.theta_platform));
      magnitude = theta_abs(angle);
      if (magnitude > peak) peak = magnitude;
      if (elapsed > duration - THETA_WINDOW_CYCLES) begin
        if (angle < tail_min) tail_min = angle;
        if (angle > tail_max) tail_max = angle;
        if (magnitude > tail_abs) tail_abs = magnitude;
      end
    end
  end
endtask

// Keep the existing near-zero limit in model counts for both settling windows.
task automatic Check_theta_platform(input logic signed [15:0] lean);
  integer peak, tail_min, tail_max, tail_abs;
  bit known;
  // Use the last part of the existing startup wait for the zero-lean baseline.
  measure_theta(THETA_WINDOW_CYCLES,peak,tail_min,tail_max,tail_abs,known);
  $display("  before lean: min=%0d max=%0d max_abs=%0d known=%0b",
           tail_min,tail_max,tail_abs,known);
  check(known,"theta_platform remains known before lean");

  rider_lean = lean;
  measure_theta(RESPONSE_CYCLES,peak,tail_min,tail_max,tail_abs,known);
  check(known,"theta_platform remains known during lean");
  check(peak > theta_tol,"lean produces measurable disturbance");
  $display("  lean=%0d peak=%0d tail_min=%0d tail_max=%0d max_abs=%0d limit=%0d",
           lean,peak,tail_min,tail_max,tail_abs,theta_tol);
  check(tail_abs <= theta_tol,"platform settles near zero with lean applied");

  rider_lean = 0;
  measure_theta(RESPONSE_CYCLES,peak,tail_min,tail_max,tail_abs,known);
  $display("  recovery: tail_min=%0d tail_max=%0d max_abs=%0d end_theta=%0d limit=%0d known=%0b",
           tail_min,tail_max,tail_abs,$signed(iPHYS.theta_platform),theta_tol,known);
  check(known && tail_abs <= theta_tol,"platform recovers after lean removed");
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

task automatic piezo_activity(input integer observe_cycles = 250000);
  logic previous;
  bit known;
  integer edges;
  previous = piezo; edges = 0; known = 1;
  repeat(observe_cycles) begin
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

// A stop request must wait for the rider to leave if the platform is occupied.
task automatic test_power_down();
  bit ok, tx_ok, adc_ok;
  start_rider(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"rider detected before S");
  if (iDUT.rider_off !== 1'b0) return;
  SendCmd(CMD_STOP,tx_ok); if (!tx_ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b1,"S keeps power on while the rider is still on");

  // Unload through the ADC model so rider_off reaches Auth_blk through steer_en.
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(adc_ok); if (!adc_ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b1,"rider removal reaches Auth_blk");
  check(iDUT.pwr_up === 1'b0,"pending S powers down after rider removal");

  // With nobody on the platform, S can take effect as soon as it is received.
  SendCmd(CMD_GO,tx_ok); if (!tx_ok) return;
  check(iDUT.pwr_up === 1'b1,"G powers up with no rider");
  SendCmd(CMD_STOP,tx_ok); if (!tx_ok) return;
  check(iDUT.pwr_up === 1'b0,"S powers down when the rider is already off");
endtask

// A new G must clear the pending stop, which is observable when the rider leaves.
task automatic test_cancel_stop();
  bit ok;
  start_rider(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"rider detected before the S/G sequence");
  if (iDUT.rider_off !== 1'b0) return;
  SendCmd(CMD_STOP,ok); if (!ok) return;
  check(iDUT.pwr_up === 1'b1,"S is deferred while the rider stays on");
  SendCmd(CMD_GO,ok); if (!ok) return;
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b1,"rider is off after the S/G sequence");
  check(iDUT.pwr_up === 1'b1,"G cancels the pending shutdown");
  SendCmd(CMD_STOP,ok); if (!ok) return;
  check(iDUT.pwr_up === 1'b0,"a fresh S still powers down");
endtask

task automatic test_invalid_cmd();
  bit ok;
  Initialize();
  // Check both power states because an unknown byte must leave each state alone.
  SendCmd(CMD_INVALID,ok);
  if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b0,"invalid command cannot enable power");
  start_rider(ok); if (!ok) return;
  SendCmd(CMD_INVALID,ok); if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b1,"invalid command does not disable active system");
endtask

task automatic test_lean(input logic signed [15:0] lean);
  bit ok;
  start_rider(ok,START_CYCLES - THETA_WINDOW_CYCLES); if (!ok) return;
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

// Use the qualification interval for the loaded DUT build, plus an observation cycle.
task automatic wait_steering_enabled(output bit ok);
  integer k;
  k = 0;
  while ((iDUT.en_steer !== 1'b1) && k <= steer_qual_cycles) begin
    cycles(1); k++;
  end
  ok = (iDUT.en_steer === 1'b1);
  check(ok,"steering enabled within the balance qualification interval");
endtask

// Observe every cycle so an early or brief steering enable is a failure.
task automatic check_steering_stays_off(input integer n, input string msg,
                                         output bit ok);
  ok = (iDUT.en_steer === 1'b0);
  for (integer k = 0; ok && k < n; k++) begin
    cycles(1);
    ok = (iDUT.en_steer === 1'b0);
  end
  check(ok,msg);
endtask

// Verify the relative wheel response after steer_en admits a balanced rider.
task automatic test_steer(input bit high_side);
  bit ok;
  integer center, target, opposite, d1, d2;
  start_rider(ok); if (!ok) return;
  wait_steering_enabled(ok); if (!ok) return;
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
  // Keep the platform empty to isolate the steering interlock from pot movement.
  check(iDUT.en_steer === 1'b0,"steering disabled with no rider");
  steer_sample(steer_center,center,ok); if (!ok) return;
  steer_sample(12'hE00,target,ok); if (!ok) return;
  check((target-center < steer_min) && (target-center > -steer_min),
        "pot change does not create differential drive while disabled");
endtask

// Start with steering active so unloading proves an actual enabled-to-disabled transition.
task automatic test_rider_off();
  bit ok;
  start_rider(ok); if (!ok) return;
  wait_steering_enabled(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"rider initially detected");
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b1,"rider removal detected");
  check(iDUT.en_steer === 1'b0,"steering disabled after rider removal");
  check(iDUT.pwr_up === 1'b1,"rider removal alone does not request power down");
endtask

// The same mid-range imbalance should block entry and allow already-enabled steering.
task automatic test_steer_balance();
  bit ok;
  Initialize();
  // Total 1024 and difference 512 place the load between the 1/4 and 15/16 limits.
  ld_cell_lft = 12'h300; ld_cell_rght = 12'h100;
  wait_adc(ok); if (!ok) return;
  check(iDUT.rider_off === 1'b0,"uneven load still counts as an occupied platform");
  check_steering_stays_off(steer_qual_cycles,
                         "1/4 entry limit blocks steering for a full interval",ok);
  if (!ok) return;

  // Change one channel so the ADC update marks the start of the balanced interval.
  ld_cell_rght = 12'h200;
  wait_adc(ok); if (!ok) return;
  check_steering_stays_off(steer_qual_cycles-1,
                         "steering stays off until the balanced interval completes",ok);
  if (!ok) return;
  cycles(1);
  check(iDUT.en_steer === 1'b1,"steering enables after a full balanced interval");
  if (iDUT.en_steer !== 1'b1) return;

  ld_cell_rght = 12'h100;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.en_steer === 1'b1,"the same imbalance is allowed after steering enables");

  // A one-sided load exceeds the 15/16 exit limit while keeping total weight high.
  ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(2);
  check(iDUT.rider_off === 1'b0,"one-sided load is still detected as a rider");
  check(iDUT.en_steer === 1'b0,"15/16 exit limit disables steering");
  if (iDUT.en_steer !== 1'b0) return;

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

// Optional physical coverage run: +TEST=12 +PHYSICAL_OVERSPEED.
task automatic test_physical_overspeed();
  bit ok;
  integer k;
  $display("  using physical lean stimulus");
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

task automatic test_overspeed();
  bit ok;
  integer elapsed, timeout_cycles;
  if ($test$plusargs("PHYSICAL_OVERSPEED")) begin
    test_physical_overspeed();
    return;
  end

  start_rider(ok); if (!ok) return;
  elapsed = 0;
  timeout_cycles = iDUT.fast_sim ? 600000 : 134217728;
  while (iDUT.iBAL.ss_tmr_pipe !== 8'hFF && elapsed < timeout_cycles) begin
    cycles(1);
    elapsed++;
  end
  check(iDUT.iBAL.ss_tmr_pipe === 8'hFF,"soft start complete");
  if (iDUT.iBAL.ss_tmr_pipe !== 8'hFF) return;
  check(iDUT.too_fast === 1'b0,"no overspeed at rest");

  // Drive a controller command so the motor path and warning logic decide when to alarm.
  force iDUT.iBAL.PID_cntrl_pipe = 12'sd1800;
  cycles(8);
  $display("  directed overspeed: left=%0d right=%0d threshold=%0d",
           $signed(iDUT.lft_spd),$signed(iDUT.rght_spd),OVERSPEED_LIMIT);
  check(($signed(iDUT.lft_spd) > OVERSPEED_LIMIT) ||
        ($signed(iDUT.rght_spd) > OVERSPEED_LIMIT),"motor command crosses overspeed threshold");
  check(iDUT.too_fast === 1'b1,"overspeed flag asserted");
  check(iDUT.iBUZZ.state === iDUT.iBUZZ.PLAY_FAST,"overspeed warning mode selected");
  piezo_activity(iDUT.fast_sim ? 1000 : 64000);

  force iDUT.iBAL.PID_cntrl_pipe = 12'sd0;
  cycles(8);
  check(iDUT.too_fast === 1'b0,"overspeed flag clears with a normal command");
  release iDUT.iBAL.PID_cntrl_pipe;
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
  if (selected < 0 || selected > 16 || steer_qual_cycles < 2 ||
      rider_load < 0 || rider_load > 4095 ||
      steer_center < 0 || steer_center > 4095 || theta_tol < 0 || steer_min < 1) begin
    $display("FAIL: invalid test configuration"); $stop; disable main_test;
  end
  // SegwayModel initializes the platform angle and velocity at time zero.
  if (selected == 0)
    $display("NOTE: Tests share one physics model. Use run_segway_tests.sh for isolated regression.");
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
