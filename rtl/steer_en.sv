// Determines rider presence and balance for steering control.
module steer_en #(
    parameter bit fast_sim = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [11:0] lft_ld,
    input  logic [11:0] rght_ld,
    output logic        en_steer,
    output logic        rider_off
);

    localparam logic [12:0] MIN_RIDER_WT = 13'h0200;
    localparam logic [12:0] WT_HYSTERESIS = 13'h0040;

    logic [12:0] sum, sum_1_4, sum_15_16;
    logic [11:0] abs_diff;
    logic [16:0] sum_times15;
    logic sum_gt_min, sum_lt_min;
    logic diff_gt_1_4, diff_gt_15_16;
    logic [25:0] tmr;
    logic tmr_full, clr_tmr;

    // Preserve the carry when adding two 12-bit loads.
    assign sum = {1'b0, lft_ld} + {1'b0, rght_ld};
    assign abs_diff = (lft_ld >= rght_ld) ?
                      (lft_ld - rght_ld) : (rght_ld - lft_ld);

    // Separate on/off thresholds reject small weight changes.
    assign sum_gt_min = (sum > (MIN_RIDER_WT + WT_HYSTERESIS));
    assign sum_lt_min = (sum < (MIN_RIDER_WT - WT_HYSTERESIS));

    // Integer scaling gives floor(sum/4) and floor(15*sum/16).
    assign sum_1_4 = {2'b00, sum[12:2]};
    // Compute 15*sum as 16*sum - sum using 17 bits to avoid overflow.
    assign sum_times15 = {sum, 4'b0000} - {4'b0000, sum};
    assign sum_15_16 = sum_times15[16:4];
    assign diff_gt_1_4 = ({1'b0, abs_diff} > sum_1_4);
    assign diff_gt_15_16 = ({1'b0, abs_diff} > sum_15_16);


    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            tmr <= 26'd0;
        else if (clr_tmr)
            tmr <= 26'd0;
        else
            tmr <= tmr + 26'd1;
    end

    // fast_sim shortens the wait; hardware uses all 26 timer bits.
    assign tmr_full = fast_sim ? (&tmr[14:0]) : (&tmr);

    steer_en_SM iSM (
        .clk(clk), .rst_n(rst_n), .tmr_full(tmr_full),
        .sum_gt_min(sum_gt_min), .sum_lt_min(sum_lt_min),
        .diff_gt_1_4(diff_gt_1_4), .diff_gt_15_16(diff_gt_15_16),
        .clr_tmr(clr_tmr), .en_steer(en_steer), .rider_off(rider_off)
    );

endmodule
