module balance_cntrl #(parameter fast_sim = 1'b1) (
    input clk,
    input rst_n,
    input vld,
    input signed [15:0] ptch,
    input signed [15:0] ptch_rt,
    input pwr_up,
    input rider_off,
    input [11:0] steer_pot,
    input en_steer,
    output signed [11:0] lft_spd,
    output signed [11:0] rght_spd,
    output too_fast
);

wire signed [11:0] PID_cntrl;
wire [7:0] ss_tmr;

logic signed [11:0] PID_cntrl_pipe;
logic [7:0] ss_tmr_pipe;
logic [11:0] steer_pot_pipe;
logic en_steer_pipe;

// Match the extra cycle introduced by the P2 PID pipeline.
logic [7:0] ss_tmr_align;
logic [11:0] steer_pot_align;
logic en_steer_align;

wire signed [11:0] lft_spd_math, rght_spd_math;
wire too_fast_math;
logic signed [11:0] lft_spd_pipe, rght_spd_pipe;
logic too_fast_pipe;

PID #(.fast_sim(fast_sim)) iPID (
    .clk(clk),
    .rst_n(rst_n),
    .vld(vld),
    .ptch(ptch),
    .ptch_rt(ptch_rt),
    .pwr_up(pwr_up),
    .rider_off(rider_off),
    .PID_cntrl(PID_cntrl),
    .ss_tmr(ss_tmr)
);

// P2: align sideband signals with the pipelined PID output.
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        ss_tmr_align    <= 8'd0;
        steer_pot_align <= 12'h7FF;
        en_steer_align  <= 1'b0;
    end else if (!pwr_up) begin
        ss_tmr_align    <= 8'd0;
        steer_pot_align <= 12'h7FF;
        en_steer_align  <= 1'b0;
    end else begin
        ss_tmr_align    <= ss_tmr;
        steer_pot_align <= steer_pot;
        en_steer_align  <= en_steer;
    end
end

// Pipeline Optimization for SegwayMath inputs.
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        PID_cntrl_pipe <= 12'sd0;
        ss_tmr_pipe    <= 8'd0;
        steer_pot_pipe <= 12'h7FF;
        en_steer_pipe  <= 1'b0;
    end else if (!pwr_up) begin
        PID_cntrl_pipe <= 12'sd0;
        ss_tmr_pipe    <= 8'd0;
        steer_pot_pipe <= 12'h7FF;
        en_steer_pipe  <= 1'b0;
    end else begin
        PID_cntrl_pipe <= PID_cntrl;
        ss_tmr_pipe    <= ss_tmr_align;
        steer_pot_pipe <= steer_pot_align;
        en_steer_pipe  <= en_steer_align;
    end
end

SegwayMath iSegwayMath (
    .clk(clk),
    .rst_n(rst_n),
    .PID_cntrl(PID_cntrl_pipe),
    .ss_tmr(ss_tmr_pipe),
    .steer_pot(steer_pot_pipe),
    .en_steer(en_steer_pipe),
    .pwr_up(pwr_up),
    .lft_spd(lft_spd_math),
    .rght_spd(rght_spd_math),
    .too_fast(too_fast_math)
);

// Pipeline Optimization for motor and too fast signal.
always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        lft_spd_pipe  <= 12'sd0;
        rght_spd_pipe <= 12'sd0;
        too_fast_pipe <= 1'b0;
    end else if (!pwr_up) begin
        lft_spd_pipe  <= 12'sd0;
        rght_spd_pipe <= 12'sd0;
        too_fast_pipe <= 1'b0;
    end else begin
        lft_spd_pipe  <= lft_spd_math;
        rght_spd_pipe <= rght_spd_math;
        too_fast_pipe <= too_fast_math;
    end
end

// Preserve immediate power-off masking at the module outputs.
assign lft_spd  = pwr_up ? lft_spd_pipe  : 12'sd0;
assign rght_spd = pwr_up ? rght_spd_pipe : 12'sd0;
assign too_fast = pwr_up ? too_fast_pipe : 1'b0;

endmodule
