module PWM11(
    input logic clk,
    input logic rst_n,
    input logic [10:0] duty,
    
    output logic PWM1,
    output logic PWM2,
    output logic PWM_synch,
    output logic ovr_l_blank
);

    parameter NONOVERLAP = 11'h040;

    logic [10:0] cnt;

    always@(posedge clk or negedge rst_n) begin
        if(!rst_n)
            cnt <= 11'd0;
        else if(cnt<11'd2047)
            cnt <= cnt + 1'b1;
        else
            cnt <= 11'd0;
    end

    assign PWM_synch = ~|cnt;
    assign ovr_l_blank = ((NONOVERLAP<cnt)&&(NONOVERLAP+128>cnt))|((NONOVERLAP+duty<cnt)&&(NONOVERLAP+duty+128>cnt));

    logic S2;
    logic R2;
    logic S1;
    logic R1;

    assign S2 = (cnt >= duty + NONOVERLAP) ? 1 : 0;
    assign R2 = &cnt;
    assign S1 = (cnt >= NONOVERLAP) ? 1 : 0;
    assign R1 = (cnt >= duty) ? 1 : 0;

    always@(posedge clk or negedge rst_n)  begin
        if(!rst_n)
            PWM2 <= 1'b0;
        else if(S2 && !R2)
            PWM2 <= 1'b1;
        else if(S2 && R2)
            PWM2 <= 1'b0;
        //else if(!S2 && !R2)
            //PWM2 = PWM2;
        //else
            //PWM2 <= 1'bx;
    end

    always@(posedge clk or negedge rst_n)  begin
        if(!rst_n)
            PWM1 <= 1'b0;
        else if(S1 && !R1)
            PWM1 <= 1'b1;
        else if(S1 && R1)
            PWM1 <= 1'b0;
        //else if(!S1 && !R1)
            //PWM1 = PWM1;
        //else
            //PWM1 <= 1'bx;
    end

endmodule