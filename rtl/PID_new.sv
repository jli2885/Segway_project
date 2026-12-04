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

    logic signed [12:0] D_term;
    logic signed [14:0] I_term;
    logic signed [14:0] P_term;
    logic signed [9:0] ptch_err_sat;
    localparam signed[4:0] P_COEFF=5'h09;
    logic signed [15:0] sum;

    logic signed [15:0] D_ext;
    logic signed [15:0] I_ext;
    logic signed [15:0] P_ext;

    logic signed [17:0] integrator;
    logic signed [17:0] ptch_err_sat18;
    logic signed [17:0] SUM;
    // Carry-select implementation of the original 18-bit sum.
    logic [9:0] sum_low;
    logic [8:0] sum_high_0;
    logic [8:0] sum_high_1;
    logic signed [17:0] pre_integrator;
    logic ov;
    logic signed [17:0] mux1;

    logic [26:0] long_tmr;
    logic [26:0] mux2;
    logic [26:0] mux3;

    assign D_term = -(ptch_rt>>>6);

    assign ptch_err_sat = (!ptch[15] && |ptch[14:9]) ? 12'h1FF :(ptch[15] && !(&ptch[14:9])) ? 12'h200 :ptch[9:0];
    assign P_term = ptch_err_sat*P_COEFF;

    assign ptch_err_sat18 = {{8{ptch_err_sat[9]}},ptch_err_sat};
    // Compute the upper half for both possible lower-half carry values.
    assign sum_low = {1'b0, ptch_err_sat18[8:0]}
                   + {1'b0, integrator[8:0]};
    assign sum_high_0 = ptch_err_sat18[17:9] + integrator[17:9];
    assign sum_high_1 = ptch_err_sat18[17:9] + integrator[17:9] + 9'd1;
    assign SUM = {sum_low[9] ? sum_high_1 : sum_high_0, sum_low[8:0]};
    assign ov = (ptch_err_sat18[17]&integrator[17]&~SUM[17])|(~ptch_err_sat18[17]&~integrator[17]&SUM[17]);

    assign mux1 = ((~ov)&vld) ? SUM : integrator;
    assign pre_integrator = rider_off ? 18'd0 : mux1;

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

    assign D_ext = {{3{D_term[12]}},D_term};
    assign I_ext = {{1{I_term[14]}},I_term};
    assign P_ext = {{1{P_term[14]}},P_term};

    assign sum = D_ext+I_ext+P_ext;
    assign PID_cntrl = (!sum[15] && |sum[14:11]) ? 12'h7FF :(sum[15] && !(&sum[14:11])) ? 12'h800 :sum[11:0];

endmodule