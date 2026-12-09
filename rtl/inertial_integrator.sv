module inertial_integrator (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               vld,
    input  logic signed [15:0] ptch_rt,
    input  logic signed [15:0] AZ,
    output logic signed [15:0] ptch
);

    localparam logic signed [15:0] PTCH_RT_OFFSET = 16'h0050;
    localparam logic signed [15:0] AZ_OFFSET = 16'h00A0;

    // Compensated sensor values
    logic signed [16:0] ptch_rt_comp;
    logic signed [16:0] AZ_comp;

    // Accelerometer pitch calculation
    logic signed [25:0] ptch_acc_product;
    logic signed [15:0] ptch_acc;

    // Sensor fusion correction
    logic signed [16:0] fusion_ptch_offset;
    logic signed [16:0] ptch_delta;

    // 27-bit pitch accumulator
    logic signed [26:0] ptch_int;

    // Offset compensation
    //assign ptch_rt_comp = $signed(ptch_rt) - $signed(PTCH_RT_OFFSET);

    assign AZ_comp = $signed(AZ) - $signed(AZ_OFFSET);

    // Acceleration-based pitch estimation
    assign ptch_acc_product = AZ_comp * 10'sd327;

    assign ptch_acc = {{3{ptch_acc_product[25]}},ptch_acc_product[25:13]};
    
    // Select direction of fusion
    //assign fusion_ptch_offset = (ptch_acc > ptch) ? 17'sd1024 : -17'sd1024;
    //assign ptch_delta = fusion_ptch_offset - ptch_rt_comp;
    assign ptch_delta = ((ptch_acc > ptch)
                     ? 17'sd1104 : -17'sd944)
                     - $signed(ptch_rt);
    // always_comb begin
    //     if (ptch_acc > ptch)
    //         fusion_ptch_offset = 27'sd1024;
    //     else
    //         fusion_ptch_offset = -27'sd1024;
    // end

    // Integrator
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            ptch_int <= 27'sd0;
        else if (vld)
            ptch_int <= ptch_int + ptch_delta;
    end

    assign ptch = ptch_int[26:11];

endmodule
