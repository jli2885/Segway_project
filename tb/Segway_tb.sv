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
integer RESPONSE_CYCLES = 1000000;
localparam integer PWM_WINDOW = 32768;
integer rider_load = 12'h800;
integer steer_center = 12'h800;
integer theta_tol = 384;
integer convergence_pct = 90; // minimum peak-to-final error reduction (%)
integer steer_min = 8;
integer selected = 0;
integer pwm_violations = 0;
bit monitor_enabled = 0;
localparam integer NUM_TESTS = 15;
localparam integer RESET_CYCLES = 32;
integer adc_vld_count, adc_frames, inert_frames, int_edges;
// Set these from the original module specifications, not observed DUT behavior.
localparam integer stop_deferred = 1; // Auth_blk WAIT_OFF behavior
localparam integer high_pot_sign = 1; // SegwayMath polarity
integer disturb_min = 0; // optional minimum peak in model units
integer unbalanced_load = 12'h100; // candidate; verify interlock preconditions
integer settle_window = 50000;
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

// Testbench-only cold reset of the supplied inertial sensor model.
// Its POR_n is otherwise pulsed only by the time-zero initial block.
// Do not modify the reference model source or force any DUT signal.
task automatic Initialize();
  monitor_enabled = 0;
  @(posedge clk); #1;
  RST_n = 0; cmd = 0; send_cmd = 0;
  rider_lean = 0; ld_cell_lft = 0; ld_cell_rght = 0;
  steerPot = steer_center; batt = 12'hC00;
  OVR_I_lft = 0; OVR_I_rght = 0;
  force iPHYS.POR_n = 1'b0;
  force iPHYS.clr_INT = 1'b0;
  cycles(RESET_CYCLES);
  @(posedge clk); #1;
  // POR_n is a procedural reg: release alone can leave its forced value.
  release iPHYS.POR_n;
  iPHYS.POR_n = 1'b1;
  release iPHYS.clr_INT;
  iPHYS.clr_INT = 1'b0;
  RST_n = 1;
  cycles(RESET_CYCLES);
  check(iDUT.rst_n === 1'b1,"DUT reset released");
  monitor_enabled = 1;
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
  bit prev_int, prev_adc_ss, prev_inert_ss;
  k = 0;
  adc_vld_count=0; adc_frames=0; inert_frames=0; int_edges=0;
  prev_int = (INT === 1'b1);
  prev_adc_ss = (A2D_SS_n === 1'b1);
  prev_inert_ss = (SS_n === 1'b1);
  // Require a new ADC transaction as well as matching data.
  while (k < ADC_TIMEOUT) begin
    cycles(1); k++;
    if (iDUT.vld === 1'b1) adc_vld_count++;
    if (INT === 1'b1 && !prev_int) int_edges++;
    if (A2D_SS_n === 1'b0 && prev_adc_ss) adc_frames++;
    if (SS_n === 1'b0 && prev_inert_ss) inert_frames++;
    prev_int = (INT === 1'b1);
    prev_adc_ss = (A2D_SS_n === 1'b1);
    prev_inert_ss = (SS_n === 1'b1);
    if (adc_frames > 0 && A2D_SS_n === 1'b1 &&
        {iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} ===
        {ld_cell_lft,ld_cell_rght,steerPot,batt}) break;
  end
  ok = (adc_frames > 0 && A2D_SS_n === 1'b1 &&
        {iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt} ===
        {ld_cell_lft,ld_cell_rght,steerPot,batt});
  if (!ok) begin
    $display("  ADC timeout: cycles=%0d vld_samples=%0d INT_edges=%0d inert_frames=%0d ADC_frames=%0d",k,adc_vld_count,int_edges,inert_frames,adc_frames);
    $display("  expected L=%h R=%h pot=%h batt=%h",ld_cell_lft,ld_cell_rght,steerPot,batt);
    $display("  actual   L=%h R=%h pot=%h batt=%h",iDUT.lft_ld,iDUT.rght_ld,iDUT.steer_pot,iDUT.batt);
    $display("  reset=%b POR=%b NEMO_setup=%b clr_INT=%b INT=%b vld=%b inert_SS=%b ADC_SS=%b",iDUT.rst_n,iPHYS.POR_n,iPHYS.NEMO_setup,iPHYS.clr_INT,INT,iDUT.vld,SS_n,A2D_SS_n);
  end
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
  ok = (iDUT.pwr_up === 1'b1 && iDUT.rider_off === 1'b0);
  check(ok,"G enabled power and rider detected");
endtask

function automatic integer theta_abs();
  integer angle;
  angle = $signed(iPHYS.theta_platform);
  return (angle < 0) ? -angle : angle;
endfunction

// Project step response: near-zero settling, not exact zero.
// Values are model units; sampled checks complement waveform inspection.
task automatic check_convergence(input integer peak, final_max,
                                 input string phase);
  real reduction;
  check(final_max <= theta_tol,
        $sformatf("%s: final angle within tolerance", phase));
  if (peak > theta_tol) begin
    reduction = 100.0 * (peak - final_max) / peak;
    $display("  %s: convergence=%0.2f%% (required=%0d%%)",
             phase, reduction, convergence_pct);
    // Integer comparison avoids rounding at the pass/fail boundary.
    check(100 * (peak - final_max) >= convergence_pct * peak,
          $sformatf("%s: sufficient error convergence", phase));
  end else begin
    $display("  %s: peak already within tolerance; relative reduction not required", phase);
  end
endtask

task automatic monitor_theta_phase(input string phase,
                                    input bit require_disturbance);
  integer peak, final_max, a, k, n, q;
  integer quarter_peak [0:3];
  bit known, drive_seen;
  drive_seen = 0;
  peak = 0; final_max = 0; known = 1;
  n = RESPONSE_CYCLES / 100;
  for (q=0; q<4; q++) quarter_peak[q] = 0;
  // Include the angle at the start of each phase in the peak.
  if ($isunknown(iPHYS.theta_platform)) known = 0;
  else begin
    peak = theta_abs();
    quarter_peak[0] = peak;
  end
  for (k=0; k<n; k++) begin
    cycles(100);
    if ($isunknown({iDUT.lft_spd,iDUT.rght_spd})) known = 0;
    else if (iDUT.lft_spd != 0 || iDUT.rght_spd != 0) drive_seen = 1;
    if ($isunknown(iPHYS.theta_platform)) known = 0;
    else begin
      a = theta_abs();
      if (a > peak) peak = a;
      q = (4*k)/n;
      if (a > quarter_peak[q]) quarter_peak[q] = a;
      if (k >= n-settle_window/100 && a > final_max) final_max = a;
    end
  end
  check(known,$sformatf("%s: theta_platform and motor commands remain known", phase));
  $display("  %s: lean=%0d peak=%0d final_max=%0d tolerance=%0d",
           phase, $signed(rider_lean), peak, final_max, theta_tol);
  $display("  %s: quarter peaks=%0d, %0d, %0d, %0d",
           phase, quarter_peak[0], quarter_peak[1], quarter_peak[2], quarter_peak[3]);
  if (known) begin
    if (require_disturbance) begin
      check(drive_seen,"controller responds to nonzero lean");
      check(peak > 0 && peak >= disturb_min,"physical model responds to lean");
    end
    check_convergence(peak, final_max, phase);
  end
endtask

task automatic Check_theta_platform(input logic signed [15:0] lean);
  check(!$isunknown(iPHYS.theta_platform) && theta_abs() <= theta_tol,
        "platform initially balanced");
  rider_lean = lean;
  monitor_theta_phase("Applied lean", 1'b1);
  rider_lean = 0;
  monitor_theta_phase("Recovery", 1'b0);
endtask

// Signed net bridge duty, not XOR activity.
task automatic pwm_measure(output integer left_active, right_active,
                           output bit known);
  // Net differential duty over an integer number of 2048-clock periods.
  left_active = 0; right_active = 0; known = 1;
  repeat(PWM_WINDOW) begin
    cycles(1);
    if ($isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght})) known = 0;
    else begin
      if (PWM1_lft && PWM2_lft || PWM1_rght && PWM2_rght) known = 0;
      left_active += int'(PWM1_lft) - int'(PWM2_lft);
      right_active += int'(PWM1_rght) - int'(PWM2_rght);
    end
  end
endtask


// Wait for actual forward net torque during the transient, rather than XOR activity.
task automatic forward_drive(output bit ok);
  integer l,r,k;
  bit known;
  ok=0;
  for(k=0;k<8;k++) begin
    pwm_measure(l,r,known);
    if(!known) begin check(0,"PWM unknown or overlapping"); return; end
    if(l>32 && r>32) begin ok=1; return; end
  end
  $display("  last net PWM left=%0d right=%0d",l,r);
endtask

task automatic piezo_note(input integer half_period, duration);
  integer k, last_edge, edges, bad;
  logic prev;
  prev = piezo; last_edge = -1; edges = 0; bad = 0;
  for (k=0;k<duration;k++) begin
    if ($isunknown({piezo,piezo_n}) || (piezo_n !== ~piezo)) bad++;
    if (piezo !== prev) begin
      // Ignore boundary transitions caused by note restart.
      if (last_edge >= 0 && k < duration-1 && k-last_edge != half_period) bad++;
      last_edge = k; edges++;
    end
    prev = piezo;
    if (k < duration-1) cycles(1);
  end
  check(bad == 0 && edges >= duration/half_period-2,"piezo note half-period and differential output");
  $display("  note half=%0d duration=%0d edges=%0d bad=%0d",half_period,duration,edges,bad);
  cycles(1);
endtask

// Synchronize to a fresh playback start; output timing checked against fixed score.
task automatic piezo_score(input bit low_mode, input bit fast_mode);
  integer k, n, idx, half_period, duration;
  // Wait for the next complete tune, using note counter only as a trigger.
  k=0;
  while (!(iDUT.iBUZZ.playing === 1'b1 && iDUT.iBUZZ.note_idx === 3'd0 && iDUT.iBUZZ.note_count === 0) && k<3000000) begin
    cycles(1); k++;
  end
  check(k<3000000,"fresh piezo tune observed");
  if (k>=3000000) return;
  for(n=0;n<(fast_mode?3:6);n++) begin
    idx=low_mode ? 5-n : n;
    case(idx)
      0: begin half_period=249; duration=131072; end
      1: begin half_period=187; duration=131072; end
      2: begin half_period=148; duration=131072; end
      3: begin half_period=125; duration=196608; end
      4: begin half_period=148; duration=65536; end
      5: begin half_period=125; duration=262144; end
    endcase
    check(iDUT.iBUZZ.note_idx === 3'(n) && iDUT.iBUZZ.note_count === 0,"note starts at expected boundary");
    piezo_note(half_period,duration);
  end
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
  bit ok, driven;
  start_rider(ok); if(!ok) return;
  rider_lean=16'sh0FFF;
  forward_drive(driven);
  check(driven,"both bridges produce positive net drive after G");
  rider_lean=0;
endtask

task automatic test_power_down();
  bit ok, known;
  integer l,r;
  start_rider(ok); if (!ok) return;
  SendCmd(8'h53,ok); if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.rider_off === 1'b0,"rider remains on during S");
  if (stop_deferred == 1)
    check(iDUT.pwr_up === 1'b1,"S defers shutdown while rider remains on");
  else if (stop_deferred == 0)
    check(iDUT.pwr_up === 1'b0,"S shuts down immediately");
  else inconclusive("Specify STOP_DEFERRED=0 or 1 from Auth_blk specification");
  ld_cell_lft = 0; ld_cell_rght = 0;
  wait_adc(ok); if (!ok) return;
  cycles(ADC_TIMEOUT);
  check(iDUT.rider_off === 1'b1,"rider removal detected");
  check(iDUT.pwr_up === 1'b0,"power disabled after S and rider removal");
  check({iDUT.lft_spd,iDUT.rght_spd} === 24'h0,"zero commands after shutdown");
  cycles(4096);
  pwm_measure(l,r,known);
  $display("  shutdown net PWM left=%0d right=%0d",l,r);
  check(known && l == 0 && r == 0,"zero net drive after shutdown");
endtask

task automatic test_invalid_cmd();
  bit ok;
  Initialize();
  SendCmd(8'h58,ok); // X
  if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b0,"invalid command cannot enable power");
  ld_cell_lft = rider_load; ld_cell_rght = rider_load;
  wait_adc(ok); if (!ok) return;
  SendCmd(8'h47,ok); if (!ok) return;
  cycles(START_CYCLES);
  check(iDUT.pwr_up === 1'b1 && iDUT.rider_off === 1'b0,
        "G enabled power and rider detected");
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
  check(center >= -steer_min && center <= steer_min,"center pot has near-zero differential command");
  d1 = target-center; d2 = opposite-center;
  check((d1 >= steer_min || d1 <= -steer_min),"target steering changes wheel speed difference");
  check((d1 >= steer_min && d2 <= -steer_min) ||
        (d1 <= -steer_min && d2 >= steer_min),"opposite steering reverses differential command");
  $display("  center=%0d target=%0d opposite=%0d",center,target,opposite);
  if (high_pot_sign == 0)
    inconclusive("Set HIGH_POT_SIGN from SegwayMath specification");
  else begin
    check((high_side ? high_pot_sign : -high_pot_sign)*d1 >= steer_min,
          "target steering has correct polarity");
    check((high_side ? -high_pot_sign : high_pot_sign)*d2 >= steer_min,
          "opposite steering has correct polarity");
  end
endtask

task automatic test_steer_disabled();
  bit ok;
  integer center, target, opposite;
  // Independent powered/no-rider check; then test unbalanced rider from reset.
  Initialize();
  wait_adc(ok); if(!ok) return;
  SendCmd(8'h47,ok); if(!ok) return;
  cycles(START_CYCLES);
  check({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} === 3'b110,
        "powered without rider: steering disabled");
  steer_sample(12'hE00,target,ok); if(!ok) return;
  steer_sample(12'h200,opposite,ok); if(!ok) return;
  check(target==0 && opposite==0,"no-rider interlock rejects steering");
  // Start with unequal weight; do not first latch steering enabled.
  Initialize();
  ld_cell_lft = rider_load; ld_cell_rght = unbalanced_load;
  wait_adc(ok); if (!ok) return;
  SendCmd(8'h47,ok); if (!ok) return;
  cycles(START_CYCLES);
  $display("  interlock state pwr=%b off=%b steer=%b",iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer);
  if ({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} !== 3'b100) begin
    inconclusive("unbalanced initial state not reached; inspect steer_en_SM transitions");
    return;
  end
  check(1,"powered rider present with steering disabled");
  steer_sample(steer_center,center,ok); if (!ok) return;
  check(center == 0,"equal motor commands at center");
  steer_sample(12'hE00,target,ok); if (!ok) return;
  check({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} === 3'b100,"interlock at high pot");
  steer_sample(12'h200,opposite,ok); if (!ok) return;
  check({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} === 3'b100,"interlock at low pot");
  check(target == 0 && opposite == 0,"disabled steering produces equal commands at both extremes");
  ld_cell_rght = rider_load;
  wait_adc(ok); if (!ok) return;
  cycles(ADC_TIMEOUT);
  check(iDUT.en_steer === 1'b1,"balanced rider enables steering");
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
  ld_cell_lft=rider_load; ld_cell_rght=rider_load;
  wait_adc(ok); if(!ok) return;
  cycles(START_CYCLES);
  check({iDUT.rider_off,iDUT.en_steer} === 2'b01,"rider re-entry restores steering");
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
  check(iDUT.en_steer === 1'b0,"no normal steering tune request");
  piezo_score(1,0);
  check({piezo,piezo_n} === 2'b00,"low battery tune ends");
  batt = 12'hC00; wait_adc(ok); if (!ok) return;
  check(iDUT.batt_low === 1'b0,"battery warning flag clears");
  cycles(10);
  check({piezo,piezo_n} === 2'b00,"piezo silent after battery recovery");
endtask

task automatic test_overspeed();
  bit ok, natural_hit, consistent;
  integer k, max_l, max_r, l, r;
  start_rider(ok); if (!ok) return;
  check(iDUT.too_fast === 1'b0,"no overspeed at rest");
  rider_lean = 16'sh0FFF; steerPot = 12'hE00;
  natural_hit=0; consistent=1; max_l=-2048; max_r=-2048;
  repeat(1000000) begin
    cycles(1);
    if ($isunknown({iDUT.lft_spd,iDUT.rght_spd,iDUT.too_fast})) consistent=0;
    else begin
      l=$signed(iDUT.lft_spd); r=$signed(iDUT.rght_spd);
      if(l>max_l) max_l=l; if(r>max_r) max_r=r;
      if(iDUT.too_fast !== ((l>1536)||(r>1536))) consistent=0;
      if(iDUT.too_fast) natural_hit=1;
    end
  end
  check(consistent,"overspeed flag matches signed speed threshold during physical stimulus");
  $display("  natural overspeed=%b max left=%0d right=%0d",natural_hit,max_l,max_r);
  rider_lean=0;
  steerPot=12'h7FF; wait_adc(ok); if(!ok) return;
  cycles(RESPONSE_CYCLES);
  check(iDUT.too_fast === 1'b0,"natural overspeed flag clears after recovery");
  if(!natural_hit) inconclusive("legal closed-loop stimulus did not reach threshold; natural coverage not achieved");
endtask


// At zero command the stiff-mode bridge is active, which makes blanking observable.
// Qualified pulses at phase 256 lie outside the neutral PWM blanking windows.
task automatic pwm_sync(output bit ok);
  integer k;
  cycles(1); k=0;
  while(iDUT.iDRV.PWM_synch !== 1'b1 && k<4096) begin cycles(1); k++; end
  ok=(iDUT.iDRV.PWM_synch === 1'b1);
  check(ok,"PWM synchronization observed");
endtask

task automatic fault_pulse(input bit right_side,input integer phase, output bit ok);
  pwm_sync(ok); if(!ok) return;
  cycles(phase);
  OVR_I_lft=!right_side; OVR_I_rght=right_side;
  cycles(16);
  OVR_I_lft=0; OVR_I_rght=0;
  cycles(8);
endtask

task automatic test_overcurrent(input bit right_side);
  bit ok, all_off, driven;
  integer k;
  Initialize(); cycles(4096);
  begin : neutral_activity
    bit left_seen,right_seen;
    left_seen=0; right_seen=0;
    repeat(2048) begin
      cycles(1);
      if(PWM1_lft || PWM2_lft) left_seen=1;
      if(PWM1_rght || PWM2_rght) right_seen=1;
    end
    check(left_seen && right_seen,"both neutral PWM bridges active before fault");
  end
  check({iDUT.lft_spd,iDUT.rght_spd} === 24'b0,"neutral command for deterministic PWM phase");
  fault_pulse(right_side,96,ok); if(!ok) return;
  check(iDUT.iDRV.OVR_I_cnt === 5'd0,"pulse inside blanking ignored");
  fault_pulse(right_side,256,ok); if(!ok) return;
  check(iDUT.iDRV.OVR_I_cnt === 5'd1,"qualified pulse counted once");
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b0,"single pulse does not latch shutdown");
  check({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght} === 4'b0,"both bridges temporarily blanked");
  // Second pulse within same period cannot increment again.
  cycles(64);
  OVR_I_lft=!right_side; OVR_I_rght=right_side;
  cycles(16); OVR_I_lft=0; OVR_I_rght=0; cycles(8);
  check(iDUT.iDRV.OVR_I_cnt === 5'd1,"at most one count per PWM period");
  cycles(16*2048+8);
  check(iDUT.iDRV.OVR_I_cnt === 5'd0,"isolated fault count decays");
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b0,"isolated fault does not lock out");
  for(k=0;k<40 && iDUT.iDRV.OVR_I_shtdwn !== 1'b1;k++) begin
    fault_pulse(right_side,256,ok); if(!ok) return;
  end
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b1,"repeated qualified faults latch shutdown");
  check(iDUT.iDRV.OVR_I_cnt === 5'd31,"trip at count 31");
  all_off=1;
  repeat(65536) begin
    cycles(1);
    if({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght} !== 4'b0) all_off=0;
  end
  check(all_off && iDUT.iDRV.OVR_I_shtdwn === 1'b1,"both bridges remain off after fault release");
  start_rider(ok); if(!ok) return;
  check(iDUT.iDRV.OVR_I_shtdwn === 1'b0,"reset clears shutdown latch");
  rider_lean=16'sh0FFF; forward_drive(driven);
  check(driven,"actual forward drive restored after reset and G");
  rider_lean=0;
endtask


// Test 15: simultaneous balance and steering, four independent scenarios.
// Use the existing suite's polarity and convergence settings.
task automatic combined_case(input logic signed [15:0] lean,
                             input logic [11:0] pot);
  bit ok, known, steer_ok, active_seen, pwm_known;
  integer k, n, l, r, common_sum, delta, expected_sign;
  integer peak, final_max, angle, pwm_l, pwm_r;
  integer common_hits, simultaneous_hits;
  $display("  Combined case: lean=%0d pot=%h", $signed(lean), pot);
  start_rider(ok); if (!ok) return;
  cycles(ADC_TIMEOUT);
  check(iDUT.en_steer === 1'b1,"combined: steering enabled");
  if (iDUT.en_steer !== 1'b1) return;
  check(!$isunknown(iPHYS.theta_platform) && theta_abs() <= theta_tol,
        "combined: initially balanced");

  // Establish steering before applying lean so ADC latency cannot mask overlap.
  steerPot = pot;
  wait_adc(ok); if (!ok) return;
  cycles(50000);
  expected_sign = (pot == 12'hE00) ? high_pot_sign : -high_pot_sign;
  rider_lean = lean;
  n = RESPONSE_CYCLES / 100;
  peak=0; final_max=0; known=1; steer_ok=1; active_seen=0;
  common_hits=0; simultaneous_hits=0;
  if ($isunknown(iPHYS.theta_platform)) known=0;
  else peak=theta_abs();
  for (k=0; k<n; k++) begin
    cycles(100);
    if ($isunknown({iDUT.lft_spd,iDUT.rght_spd,iPHYS.theta_platform}))
      known=0;
    else begin
      l=$signed(iDUT.lft_spd); r=$signed(iDUT.rght_spd);
      common_sum=l+r; delta=l-r;
      // Do not demand a fixed common-mode sign on every PID sample.
      if ((lean>0 && common_sum>steer_min) ||
          (lean<0 && common_sum< -steer_min)) begin
        common_hits++;
        if (expected_sign*delta >= steer_min) simultaneous_hits++;
      end
      if (expected_sign*delta >= steer_min) active_seen=1;
      // Allow zero differential under saturation, but not reversed steering.
      if (expected_sign*delta < -steer_min) steer_ok=0;
      angle=theta_abs();
      if (angle>peak) peak=angle;
      if (k>=n-settle_window/100 && angle>final_max) final_max=angle;
    end
    if ({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} !== 3'b101)
      steer_ok=0;
  end
  check(known,"combined: motor commands and platform angle known");
  check(steer_ok,"combined: steering polarity and rider interlock maintained");
  check(common_hits>0,"combined: common drive responds to lean");
  check(active_seen && simultaneous_hits>0,
        "combined: expected common and differential drive coexist");
  $display("  combined: common_hits=%0d simultaneous_hits=%0d peak=%0d final_max=%0d",
           common_hits,simultaneous_hits,peak,final_max);
  if (known) check_convergence(peak,final_max,"Combined lean and steering");
  pwm_measure(pwm_l,pwm_r,pwm_known);
  check(pwm_known,"combined: PWM outputs known and non-overlapping");
  $display("  combined net PWM: L=%0d R=%0d",pwm_l,pwm_r);

  // Remove both inputs and reuse the existing recovery criteria.
  rider_lean=0; steerPot=steer_center;
  wait_adc(ok); if (!ok) return;
  monitor_theta_phase("Combined recovery",1'b0);
  check(!$isunknown({iDUT.lft_spd,iDUT.rght_spd}) &&
        speed_delta()>= -steer_min && speed_delta()<=steer_min,
        "combined: centered steering restores near-zero differential");
  check({iDUT.pwr_up,iDUT.rider_off,iDUT.en_steer} === 3'b101,
        "combined: system remains enabled after recovery");
endtask

task automatic test_combined_motion();
  if (high_pot_sign == 0) begin
    inconclusive("Specify steering polarity before combined motion test");
    return;
  end
  combined_case(16'sh0400,12'hE00);
  combined_case(16'sh0400,12'h200);
  combined_case(-16'sh0400,12'hE00);
  combined_case(-16'sh0400,12'h200);
endtask

task automatic run_case(input integer id, input string name);
  if (selected != 0 && selected != id) return;
  monitor_enabled=0; pwm_violations=0;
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
    15: test_combined_motion();
  endcase
  monitor_enabled=0;
  check(pwm_violations==0,$sformatf("continuous PWM known/non-overlap: %0d violating samples",pwm_violations));
  if (test_errors != 0) begin failures++; $display("TEST %0d FAIL (%0d checks)",id,test_errors); end
  else if (test_skips != 0) begin skips++; $display("TEST %0d INCONCLUSIVE",id); end
  else begin passed++; $display("TEST %0d PASS",id); end
endtask

initial begin : main_test
  clk = 0; RST_n = 0; cmd = 0; send_cmd = 0;
  rider_lean = 0; ld_cell_lft = 0; ld_cell_rght = 0;
  steerPot = 12'h800; batt = 12'hC00; OVR_I_lft = 0; OVR_I_rght = 0;
  if ($value$plusargs("TEST=%d",selected)) begin end
  if ($value$plusargs("RESPONSE_CYCLES=%d",RESPONSE_CYCLES)) begin end
  if ($value$plusargs("RIDER_LOAD=%h",rider_load)) begin end
  if ($value$plusargs("STEER_CENTER=%h",steer_center)) begin end
  if ($value$plusargs("THETA_TOL=%d",theta_tol)) begin end
  if ($value$plusargs("CONVERGENCE_PCT=%d",convergence_pct)) begin end
  if ($value$plusargs("SETTLE_WINDOW=%d",settle_window)) begin end
  if ($value$plusargs("STEER_MIN=%d",steer_min)) begin end
  if ($value$plusargs("DISTURB_MIN=%d",disturb_min)) begin end
  if ($value$plusargs("UNBALANCED_LOAD=%h",unbalanced_load)) begin end
  if (settle_window < 100 || settle_window % 100 != 0 ||
      RESPONSE_CYCLES < settle_window || RESPONSE_CYCLES < 400 || RESPONSE_CYCLES % 100 != 0 ||
      convergence_pct < 0 || convergence_pct > 100 || stop_deferred < -1 || stop_deferred > 1 || high_pot_sign < -1 || high_pot_sign > 1 ||
      disturb_min < 0 || unbalanced_load < 0 || unbalanced_load > 4095 ||
      selected < 0 || selected > NUM_TESTS || rider_load < 0 || rider_load > 4095 ||
      steer_center < 0 || steer_center > 4095 || theta_tol < 0 || steer_min < 1) begin
    $fatal(1,"Invalid test configuration");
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
    run_case(15,"Combined balancing and steering");
    $display("\nSUMMARY: RUN=%0d PASS=%0d FAIL=%0d INCONCLUSIVE=%0d",run_count,passed,failures,skips);
    if (failures != 0 || skips != 0 || run_count == 0)
      $fatal(1,"TEST SUITE NOT FULLY PASSED");
    $display("ALL SELECTED TESTS PASSED");
    $finish;
  end
end

initial begin : watchdog
  repeat (200_000_000) @(posedge clk);
  $fatal(1,"Global simulation timeout");
end

// Count violations throughout each case, not just during measurement windows.
always @(posedge clk) begin
  // Sample stable pre-NBA outputs; test tasks update on negedge.
  if (monitor_enabled && RST_n === 1'b1 && iDUT.rst_n === 1'b1) begin
    if ($isunknown({PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght}) ||
        (PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))
      pwm_violations++;
  end
end
always #10 clk = ~clk;

endmodule
