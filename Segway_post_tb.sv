`timescale 1ns/1ps

module Segway_start_post_tb;
  localparam int PWM_PERIOD = 2_048;
  localparam int UART_TIMEOUT = 60_000;
  localparam int STARTUP_CYCLES = 400_000;
  localparam int RESPONSE_WINDOWS = 16;
  localparam int MIN_FORWARD = 32;

  logic clk, RST_n, send_cmd;
  logic signed [15:0] rider_lean;
  wire rst_n, RX_TX, cmd_sent;
  wire SS_n, SCLK, MISO, MOSI, INT;
  wire A2D_SS_n, A2D_SCLK, A2D_MISO, A2D_MOSI;
  wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;

  // Use the same 50 MHz clock as the UART and sensor models.
  always #10 clk = ~clk;

  // Connect only top-level pins so the DUT can be a flat gate netlist.
  Segway iDUT(.clk(clk), .RST_n(RST_n), .RX(RX_TX),
              .INERT_SS_n(SS_n), .INERT_SCLK(SCLK), .INERT_MOSI(MOSI),
              .INERT_MISO(MISO), .INERT_INT(INT), .A2D_SS_n(A2D_SS_n),
              .A2D_SCLK(A2D_SCLK), .A2D_MOSI(A2D_MOSI), .A2D_MISO(A2D_MISO),
              .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
              .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght),
              .OVR_I_lft(1'b0), .OVR_I_rght(1'b0), .piezo(), .piezo_n());

  // The physics model uses the motor outputs to update the inertial sensor.
  SegwayModel iPHYS(.clk(clk), .RST_n(RST_n), .SS_n(SS_n), .SCLK(SCLK),
                     .MISO(MISO), .MOSI(MOSI), .INT(INT), .rider_lean(rider_lean),
                     .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
                     .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght));

  // Use a balanced rider, a centered steering knob, and a good battery.
  ADC128S_FC iA2D(.clk(clk), .rst_n(RST_n), .SS_n(A2D_SS_n), .SCLK(A2D_SCLK),
                  .MISO(A2D_MISO), .MOSI(A2D_MOSI), .ld_cell_lft(12'h800),
                  .ld_cell_rght(12'h800), .steerPot(12'h7FF), .batt(12'hC00));

  // Send ASCII 'G' on the real UART input.
  rst_synch iRST(.clk(clk), .RST_n(RST_n), .rst_n(rst_n));
  UART_tx iTX(.clk(clk), .rst_n(rst_n), .TX(RX_TX), .trmt(send_cmd),
              .tx_data(8'h47), .tx_done(cmd_sent));

  task automatic send_go;
    send_cmd = 1'b1;
    @(negedge clk);
    send_cmd = 1'b0;
    for (int n = 0; n < UART_TIMEOUT; n++) begin
      @(negedge clk);
      if (cmd_sent === 1'b1) return;
    end
    $fatal(1, "UART timed out while sending G");
  endtask

  // Count forward high samples minus reverse high samples over two PWM periods.
  // Both pins can toggle even when the motor has no net drive.
  task automatic measure_pwm(output int left_net, right_net);
    left_net = 0;
    right_net = 0;
    repeat (2 * PWM_PERIOD) begin
      @(negedge clk);
      if ($isunknown({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght}))
        $fatal(1, "Unknown motor PWM at %0t", $time);
      left_net += int'(PWM1_lft) - int'(PWM2_lft);
      right_net += int'(PWM1_rght) - int'(PWM2_rght);
    end
  endtask

  initial begin : startup_test
    int left_net, right_net;
    bit forward_seen;

    clk = 0;
    RST_n = 0;
    send_cmd = 0;
    rider_lean = 0;
    repeat (8) @(negedge clk);
    RST_n = 1;

    // Let reset and the sensor links settle before checking the idle drive.
    repeat (32_768) @(negedge clk);
    measure_pwm(left_net, right_net);
    $display("Before G: net PWM left=%0d right=%0d", left_net, right_net);
    if (left_net != 0 || right_net != 0)
      $fatal(1, "Expected zero net drive before G");

    send_go();
    $display("UART sent G (0x47)");
    // Give the controller time to start up in the fast_sim=1 netlist.
    repeat (STARTUP_CYCLES) @(negedge clk);
    rider_lean = 16'sh0FFF;
    $display("Applied forward lean: 0x0FFF");

    // Both wheels must show forward drive in the same measurement window.
    forward_seen = 0;
    for (int n = 0; n < RESPONSE_WINDOWS && !forward_seen; n++) begin
      measure_pwm(left_net, right_net);
      forward_seen = (left_net > MIN_FORWARD && right_net > MIN_FORWARD);
    end
    if (!forward_seen)
      $fatal(1, "Both wheels must drive forward (last net PWM left=%0d right=%0d)",
             left_net, right_net);
    $display("PASS: forward net PWM left=%0d right=%0d", left_net, right_net);
    $finish;
  end
endmodule
