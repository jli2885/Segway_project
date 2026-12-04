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
    logic signed [16:0] AZ_comp;

    // Accelerometer pitch calculation
    logic signed [25:0] ptch_acc_product;
    logic signed [15:0] ptch_acc;

    // Sensor fusion correction
    logic signed [11:0] fusion_offset_comp;

    logic signed [16:0] integration_delta;

    // 27-bit pitch accumulator
    logic signed [26:0] ptch_int;

    // Offset compensation

    assign AZ_comp = $signed(AZ) - $signed(AZ_OFFSET);

    // Acceleration-based pitch estimation
    assign ptch_acc_product = AZ_comp * 10'sd327;

    assign ptch_acc = {{3{ptch_acc_product[25]}},ptch_acc_product[25:13]};

    // Select direction of fusion
    assign fusion_offset_comp = (ptch_acc > ptch)
        ? (12'sd1024 + $signed(PTCH_RT_OFFSET[11:0]))
        : (-12'sd1024 + $signed(PTCH_RT_OFFSET[11:0]));
    assign integration_delta = fusion_offset_comp - ptch_rt;

    // Split accumulator: unsigned low sum and signed upper correction.
    logic [17:0] lower_sum;
    logic [9:0] upper_next;

    assign lower_sum = {1'b0, ptch_int[16:0]} +
                       {1'b0, integration_delta[16:0]};

    always_comb begin
        case ({integration_delta[16], lower_sum[17]})
            2'b00, 2'b11: upper_next = ptch_int[26:17];
            2'b01: upper_next = ptch_int[26:17] + 10'd1;
            2'b10: upper_next = ptch_int[26:17] - 10'd1;
            default: upper_next = 10'bx;
        endcase
    end

    // Integrator (same update enable and latency)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            ptch_int <= 27'sd0;
        else if (vld)
            ptch_int <= {upper_next, lower_sum[16:0]};
    end

    assign ptch = ptch_int[26:11];

endmodule
