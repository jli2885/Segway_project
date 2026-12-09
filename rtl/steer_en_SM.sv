`timescale 1ns/1ps
// Enables steering after the rider stays balanced for the timer interval.
module steer_en_SM(clk, rst_n, tmr_full, sum_gt_min, sum_lt_min,
                   diff_gt_1_4, diff_gt_15_16, clr_tmr, en_steer, rider_off);

  input clk, rst_n, tmr_full;
  input sum_gt_min, sum_lt_min;
  input diff_gt_1_4, diff_gt_15_16;
  output logic clr_tmr, en_steer, rider_off;

  // State encoding
  localparam logic [1:0] IDLE = 2'b00,
                         WAIT_BALANCE = 2'b01,
                         STEER_ENABLED = 2'b10;

  logic [1:0] state, next_state;

  // State register
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      state <= IDLE;
    else
      state <= next_state;
  end

  // Next-state logic
  always_comb begin
    next_state = state;
    case (state)
      IDLE: begin
        if (sum_gt_min)
          next_state = WAIT_BALANCE;
      end

      WAIT_BALANCE, STEER_ENABLED: begin
        // Common low-weight transition has priority in both states.
        if (sum_lt_min)
          next_state = IDLE;
        else if (state == WAIT_BALANCE) begin
          if (!diff_gt_1_4 && tmr_full)
            next_state = STEER_ENABLED;
        end else begin
          if (diff_gt_15_16)
            next_state = WAIT_BALANCE;
        end
      end

      default: next_state = IDLE;
    endcase
  end

  // Output logic
  always_comb begin
    clr_tmr = 1'b0;
    en_steer = 1'b0;
    rider_off = sum_lt_min;

    case (state)
      IDLE: begin
        clr_tmr = 1'b1;
        rider_off = 1'b1;
      end

      WAIT_BALANCE: begin
        // Restart the wait whenever the rider is outside the balance limit.
        if (diff_gt_1_4)
          clr_tmr = 1'b1;
      end

      STEER_ENABLED: begin
        en_steer = 1'b1;
        if (diff_gt_15_16)
          clr_tmr = 1'b1;
      end

      default: begin
        clr_tmr = 1'b1;
        rider_off = 1'b1;
      end
    endcase
  end

endmodule
