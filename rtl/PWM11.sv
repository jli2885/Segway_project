module PWM11 (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [10:0] duty,
    output logic        PWM1,
    output logic        PWM2,
    output logic        PWM_synch,
    output logic        ovr_I_blank
);

    localparam logic [10:0] NONOVERLAP = 11'h040;

    logic [10:0] cnt;

    logic set_pwm1;
    logic rst_pwm1;
    logic set_pwm2;
    logic rst_pwm2;

    // Extended widths to prevent arithmetic overflow
    logic [11:0] pwm2_start;
    logic [11:0] pwm2_blank_end;

    assign pwm2_start = {1'b0, duty} + {1'b0, NONOVERLAP};
    assign pwm2_blank_end = pwm2_start + 12'd128;


    // 11-bit free-running counter
    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            cnt <= 11'h000;
        else
            cnt <= cnt + 11'd1;
    end


    // PWM1 control
    assign set_pwm1 = (cnt >= NONOVERLAP);
    assign rst_pwm1 = (cnt >= duty);

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            PWM1 <= 1'b0;
        else if (rst_pwm1)
            PWM1 <= 1'b0;
        else if (set_pwm1)
            PWM1 <= 1'b1;
    end


    // PWM2 control
    // Use 12-bit comparison to prevent overflow
    assign set_pwm2 = ({1'b0, cnt} >= pwm2_start);
    assign rst_pwm2 = ~|cnt;

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n)
            PWM2 <= 1'b0;
        else if (rst_pwm2)
            PWM2 <= 1'b0;
        else if (set_pwm2)
            PWM2 <= 1'b1;
    end


    // One pulse at the beginning of every PWM cycle
    assign PWM_synch = ~|cnt;


    // Blank the first 128 clocks of each PWM pulse
    // Extended arithmetic prevents blanking window overflow
    assign ovr_I_blank =
        ((cnt >= NONOVERLAP) &&
         (cnt < NONOVERLAP + 11'd128)) ||

        (({1'b0, cnt} >= pwm2_start) &&
         ({1'b0, cnt} < pwm2_blank_end));

endmodule
