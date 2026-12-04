`timescale 1ns/1ps
module Segway_batt_post_tb();
			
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

// Test 11 only: external low-battery behavior after synthesis.
// Keep this setting consistent with the synthesized netlist, not the RTL default.
localparam bit FAST_SIM = 1'b1;
localparam integer ADC_TIMEOUT = 1000000;
localparam integer ADC_FRAMES = 16;
// Allow a complete six-note tune to finish, even after battery recovery.
localparam integer TUNE_GUARD = FAST_SIM ? 1500000 : 96000000;
// Observe longer than the specified three-second warning repeat interval.
localparam integer QUIET_WINDOW = FAST_SIM ? 3000000 : 192000000;
localparam integer ALARM_TIMEOUT = QUIET_WINDOW;

always #10 clk = ~clk; // 50 MHz

// Count complete ADC chip-select frames. This checks bus activity, not
// the exact ADC data received or the internal ADC holding registers.
task automatic wait_adc(input bit require_silent);
    integer frames;
    logic prev_ss;
    bit frame_started;
    frames = 0;
    frame_started = 0;
    prev_ss = A2D_SS_n;
    repeat (ADC_TIMEOUT) begin
        @(negedge clk);
        if (require_silent && {piezo,piezo_n} !== 2'b00)
            $fatal(1,"Unexpected piezo activity at batt=%h",batt);
        if (prev_ss === 1'b1 && A2D_SS_n === 1'b0)
            frame_started = 1;
        if (prev_ss === 1'b0 && A2D_SS_n === 1'b1 && frame_started) begin
            frames++;
            frame_started = 0;
        end
        prev_ss = A2D_SS_n;
        if (frames >= ADC_FRAMES) break;
    end
    if (frames < ADC_FRAMES)
        $fatal(1,"ADC communication timeout: frames=%0d batt=%h",frames,batt);
    $display("OK: ADC SPI activity observed, batt=%h frames=%0d",batt,frames);
endtask

// Both outputs are low when the buzzer is idle, per the original testbench.
task automatic check_silent(input string msg);
    repeat (QUIET_WINDOW) begin
        @(negedge clk);
        if ({piezo,piezo_n} !== 2'b00)
            $fatal(1,"%s: piezo=%b piezo_n=%b",msg,piezo,piezo_n);
    end
    $display("OK: %s",msg);
endtask

// Require repeated complementary transitions, not just a static high pin.
// This detects an audible-output pattern, not the exact six-note melody.
task automatic check_alarm();
    integer edges;
    logic prev;
    bit prev_active;
    edges = 0;
    prev = 0;
    prev_active = 0;
    repeat (ALARM_TIMEOUT) begin
        @(negedge clk);
        if ($isunknown({piezo,piezo_n}))
            $fatal(1,"Piezo contains X/Z");
        if ({piezo,piezo_n} === 2'b00) begin
            prev_active = 0;
            edges = 0;
        end else if (piezo_n !== ~piezo) begin
            $fatal(1,"Piezo outputs are not complementary when active");
        end else begin
            if (prev_active && piezo !== prev) edges++;
            prev = piezo;
            prev_active = 1;
            if (edges >= 8) break;
        end
    end
    if (edges < 8) $fatal(1,"Low-battery warning not detected");
    $display("OK: Low-battery warning observed, transitions=%0d",edges);
endtask

initial begin : low_battery_test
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

    $display("========== POST-SYNTHESIS TEST 11: Low battery ==========");
    // One cold reset; no DUT hierarchy access or force/release.
    repeat (32) @(negedge clk);
    RST_n = 1;
    wait_adc(0);
    // ADC registers may initially be zero, so allow a startup tune to end.
    repeat (TUNE_GUARD) @(negedge clk);
    check_silent("0xC00: initial battery normal");

    // No G command, no rider: ordinary steering tune should not be requested.
    batt = 12'h801;
    wait_adc(1);
    check_silent("0x801: above threshold, no warning");

    batt = 12'h800;
    wait_adc(1);
    check_silent("0x800: at threshold, no warning");

    batt = 12'h7FF;
    wait_adc(0);
    check_alarm();

    batt = 12'hC00;
    wait_adc(0);
    repeat (TUNE_GUARD) @(negedge clk);
    check_silent("0xC00: no recurring warning after recovery");

    $display("POST-SYNTHESIS LOW-BATTERY TEST PASS");
    $finish;
end
endmodule
