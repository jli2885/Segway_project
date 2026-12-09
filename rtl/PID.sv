module PID#(
    parameter fast_sim = 1
)(
    input signed [15:0] ptch,
    input signed [15:0] ptch_rt,
    
    output signed [11:0] PID_cntrl,
    input logic clk,
    input logic rst_n,
    input logic vld,
    input logic rider_off,

    input logic pwr_up,
    output logic [7:0] ss_tmr
);
    localparam signed[4:0] P_COEFF=5'h09;

    logic signed [10:0] D_term;
    logic signed [14:0] I_term;
    logic signed [13:0] P_term;
    logic signed [9:0] ptch_err_sat;

    // P2: register the common error and the P/D terms before
    // the integrator update and PID summation.
    logic signed [9:0] ptch_err_sat_q;
    logic signed [13:0] P_term_q;
    logic signed [10:0] D_term_q;
    logic vld_q;
    logic signed [15:0] sum;

    logic signed [15:0] D_ext;
    logic signed [15:0] I_ext;
    logic signed [15:0] P_ext;

    logic signed [17:0] integrator;
    logic signed [17:0] ptch_err_sat18;
    logic signed [17:0] SUM;
    logic signed [17:0] pre_integrator;
    logic ov;
    // logic signed [17:0] mux1;
    logic update_en;
    logic retain_en;

    logic [26:0] long_tmr;
    logic [26:0] mux2;
    logic [26:0] mux3;

    assign D_term = -(ptch_rt>>>6);

    assign ptch_err_sat = (!ptch[15] && |ptch[14:9]) ? 10'h1FF :(ptch[15] && !(&ptch[14:9])) ? 10'h200 :ptch[9:0];
    assign P_term = ptch_err_sat*P_COEFF;

    // Capture the error and its corresponding valid on the same edge.
    // Keep rider_off as an immediate synchronous clear of the integrator;
    // also discard pending updates sampled while the rider is off.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptch_err_sat_q <= 10'sd0;
            P_term_q       <= 14'sd0;
            D_term_q       <= 11'sd0;
            vld_q          <= 1'b0;
        end else begin
            ptch_err_sat_q <= ptch_err_sat;
            P_term_q       <= P_term;
            D_term_q       <= D_term;
            vld_q          <= vld && !rider_off;
        end
    end

    assign ptch_err_sat18 = {{8{ptch_err_sat_q[9]}},ptch_err_sat_q};
    assign SUM = ptch_err_sat18+integrator;
    assign ov = (ptch_err_sat18[17]&integrator[17]&~SUM[17])|(~ptch_err_sat18[17]&~integrator[17]&SUM[17]);

    // assign mux1 = ((~ov)&vld) ? SUM : integrator;
    // assign pre_integrator = rider_off ? 18'd0 : mux1;
    // Logic Optimization: Elimination (Flattening)
    assign update_en = !rider_off && vld_q && !ov;
    assign retain_en = !rider_off && (!vld_q || ov);

    assign pre_integrator =
        (SUM        & {18{update_en}}) |
        (integrator & {18{retain_en}});

    always_ff@(posedge clk or negedge rst_n)begin
        if(!rst_n)
            integrator <= 18'd0;
        else
            integrator <= pre_integrator;
    end

    //assign I_term = {{3{integrator[17]}},integrator[17:6]};
    generate
        if(fast_sim)begin: FAST_I
            assign I_term = {~integrator[17] && |integrator[16:15] ? 15'h3FFF :integrator[17] && !(&integrator[16:15]) ? 15'h4000 :integrator[15:1]};
        end else begin: NORMAL_I
            assign I_term = {{3{integrator[17]}},integrator[17:6]};
        end
    endgenerate

    //assign mux2 = (&long_tmr[26:19]) ? long_tmr : long_tmr+1'b1;
    generate
        if(fast_sim)begin: FAST_TMR
            assign mux2 = (&long_tmr[26:19]) ? long_tmr : long_tmr + 27'd256;
        end else begin: NORMAL_TMR
            assign mux2 = (&long_tmr[26:19]) ? long_tmr : long_tmr + 27'd1;
        end
    endgenerate

    assign mux3 = pwr_up ? mux2 : 27'd0;

    always_ff@(posedge clk or negedge rst_n)begin
        if(!rst_n)
            long_tmr <= 27'd0;
        else
            long_tmr <= mux3;
    end

    assign ss_tmr = long_tmr[26:19];

    assign D_ext = {{5{D_term_q[10]}},D_term_q};
    assign I_ext = {{1{I_term[14]}},I_term};
    assign P_ext = {{2{P_term_q[13]}},P_term_q};

    assign sum = D_ext+I_ext+P_ext;
    assign PID_cntrl = (!sum[15] && |sum[14:11]) ? 12'h7FF :(sum[15] && !(&sum[14:11])) ? 12'h800 :sum[11:0];

endmodule
