module SegwayMath (
    input logic clk,
    input logic rst_n,
    input  logic signed [11:0] PID_cntrl,
    input  logic        [7:0]  ss_tmr,
    input  logic        [11:0] steer_pot,
    input  logic               en_steer,
    input  logic               pwr_up,
    output logic signed [11:0] lft_spd,
    output logic signed [11:0] rght_spd,
    output logic               too_fast
);

    localparam logic signed [12:0] MIN_DUTY = 13'h0A8;
    localparam logic signed [6:0]  LOW_TORQUE_BAND = 7'h2A;
    localparam logic signed [3:0]  GAIN_MULT = 4'h4;

    logic signed [16:0] mult_hi;
    logic signed [16:0] mult_lo;
    logic signed [16:0] mult_hi_pipe;
    logic signed [16:0] mult_lo_pipe;
    logic signed [16:0] mult_sum;
    logic signed [11:0] PID_ss;

    logic        [11:0] steer_pot_sat;
    logic signed [12:0] steer_centered;
    logic signed [14:0] steer_mult3;
    logic signed [12:0] steer_scaled;
    logic signed [12:0] PID_ss_ext;
    logic signed [11:0] PID_ss_pipe;
    logic signed [12:0] steer_partial_pipe;
    logic en_steer_partial_pipe;
    logic signed [12:0] steer_pipe;
    logic en_steer_pipe;
    logic signed [12:0] steer_active;

    logic signed [12:0] lft_torque;
    logic signed [12:0] rght_torque;

    logic signed [12:0] lft_torque_pipe, rght_torque_pipe;

    logic signed [12:0] lft_offset, rght_offset;
    logic signed [12:0] lft_torque_comp;
    logic signed [12:0] rght_torque_comp;

    logic signed [12:0] lft_shaped;
    logic signed [12:0] rght_shaped;

    // Stage 1: parallel signed partial products (unsigned timer nibbles).
    assign mult_hi = $signed(PID_cntrl) * $signed({1'b0, ss_tmr[7:4]});
    assign mult_lo = $signed(PID_cntrl) * $signed({1'b0, ss_tmr[3:0]});

    always_comb begin
        // limit steer pot
        if (steer_pot < 12'h200)
            steer_pot_sat = 12'h200;
        else if (steer_pot > 12'hE00)
            steer_pot_sat = 12'hE00;
        else
            steer_pot_sat = steer_pot;
    end
    // steering value
    assign steer_centered = $signed({1'b0, steer_pot_sat}) - $signed(13'h07FF);
    assign steer_mult3 = $signed({{2{steer_centered[12]}}, steer_centered}) * 15'sd3;
    assign steer_scaled = steer_mult3 >>> 4;


    // Pipeline register 1: separate the partial multipliers from the sum.
    // Delay steering and its enable by the same cycle.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mult_hi_pipe <= 17'sd0;
            mult_lo_pipe <= 17'sd0;
            steer_partial_pipe <= 13'sd0;
            en_steer_partial_pipe <= 1'b0;
        end else if (!pwr_up) begin
            mult_hi_pipe <= 17'sd0;
            mult_lo_pipe <= 17'sd0;
            steer_partial_pipe <= 13'sd0;
            en_steer_partial_pipe <= 1'b0;
        end else begin
            mult_hi_pipe <= mult_hi;
            mult_lo_pipe <= mult_lo;
            steer_partial_pipe <= steer_scaled;
            en_steer_partial_pipe <= en_steer;
        end
    end

    // Stage 2: exactly equivalent to (PID_cntrl * ss_tmr) >>> 8.
    // Both shifts are arithmetic; do not shift both partial products separately by 8.
    assign mult_sum = mult_hi_pipe + (mult_lo_pipe >>> 4);
    assign PID_ss = mult_sum >>> 4;

    // Pipeline register 2: separate the sum from torque add/subtract.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            PID_ss_pipe <= 12'sd0;
            steer_pipe <= 13'sd0;
            en_steer_pipe <= 1'b0;
        end else if (!pwr_up) begin
            PID_ss_pipe <= 12'sd0;
            steer_pipe <= 13'sd0;
            en_steer_pipe <= 1'b0;
        end else begin
            PID_ss_pipe <= PID_ss;
            steer_pipe <= steer_partial_pipe;
            en_steer_pipe <= en_steer_partial_pipe;
        end
    end

    // Sign-extend after registering to avoid duplicating the sign-bit register.
    assign PID_ss_ext = {PID_ss_pipe[11], PID_ss_pipe};

    // Gate the steering operand before the arithmetic.
    // Both motor paths share the same gated steering value.
    assign steer_active = en_steer_pipe ? steer_pipe : 13'sd0;
    assign lft_torque = PID_ss_ext + steer_active;
    assign rght_torque = PID_ss_ext - steer_active;

    // Pipeline register 3: separate torque calculation from shaping.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lft_torque_pipe  <= 13'sd0;
            rght_torque_pipe <= 13'sd0;
        end else if (!pwr_up) begin
            lft_torque_pipe  <= 13'sd0;
            rght_torque_pipe <= 13'sd0;
        end else begin
            lft_torque_pipe  <= lft_torque;
            rght_torque_pipe <= rght_torque;
        end
    end

    always_comb begin
        // left shaping
        lft_offset = lft_torque_pipe[12] ? -MIN_DUTY : MIN_DUTY;
        lft_torque_comp = lft_torque_pipe + lft_offset;

        if ((lft_torque_pipe > -LOW_TORQUE_BAND) &&
            (lft_torque_pipe < LOW_TORQUE_BAND))
            lft_shaped = lft_torque_pipe * $signed(GAIN_MULT);
        else
            lft_shaped = lft_torque_comp;

        // right shaping
        rght_offset = rght_torque_pipe[12] ? -MIN_DUTY : MIN_DUTY;
        rght_torque_comp = rght_torque_pipe + rght_offset;

        if ((rght_torque_pipe > -LOW_TORQUE_BAND) &&
            (rght_torque_pipe < LOW_TORQUE_BAND))
            rght_shaped = rght_torque_pipe * $signed(GAIN_MULT);
        else
            rght_shaped = rght_torque_comp;

        // power off
        if (!pwr_up) begin
            lft_shaped = 13'sd0;
            rght_shaped = 13'sd0;
        end

        // 13-bit to 12-bit saturation
        if (!lft_shaped[12] && lft_shaped[11])
            lft_spd = 12'sh7FF;
        else if (lft_shaped[12] && !lft_shaped[11])
            lft_spd = 12'sh800;
        else
            lft_spd = lft_shaped[11:0];

        if (!rght_shaped[12] && rght_shaped[11])
            rght_spd = 12'sh7FF;
        else if (rght_shaped[12] && !rght_shaped[11])
            rght_spd = 12'sh800;
        else
            rght_spd = rght_shaped[11:0];

        // over speed
        if ((lft_spd > $signed(12'd1536)) ||
            (rght_spd > $signed(12'd1536)))
            too_fast = 1'b1;
        else
            too_fast = 1'b0;

    end

endmodule
