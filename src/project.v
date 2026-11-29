/*
 * Copyright (c) 2026 Balaji
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_cordic_engine (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    localparam [1:0] CMD_STOP   = 2'd0,
                     CMD_ROTATE = 2'd1,
                     CMD_VECTOR = 2'd2,
                     CMD_NCO    = 2'd3;

    // 8-entry atan LUT in 10-bit angle units (1024 = 360 deg, 256 = 90 deg)
    function automatic [9:0] atan_lut;
        input [2:0] idx;
        begin
            case (idx)
                3'd0: atan_lut = 10'd128; // 45.000 deg
                3'd1: atan_lut = 10'd76;  // 26.565 deg
                3'd2: atan_lut = 10'd40;  // 14.036 deg
                3'd3: atan_lut = 10'd20;  //  7.125 deg
                3'd4: atan_lut = 10'd10;  //  3.576 deg
                3'd5: atan_lut = 10'd5;   //  1.790 deg
                3'd6: atan_lut = 10'd3;   //  0.895 deg
                default: atan_lut = 10'd1; // 0.448 deg
            endcase
        end
    endfunction

    reg [7:0] ui_s1, ui_s2;
    reg [4:0] uio_s1, uio_s2;
    reg       wr_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ui_s1   <= 8'd0;
            ui_s2   <= 8'd0;
            uio_s1  <= 5'd0;
            uio_s2  <= 5'd0;
            wr_prev <= 1'b0;
        end else if (ena) begin
            ui_s1   <= ui_in;
            ui_s2   <= ui_s1;
            uio_s1  <= uio_in[4:0];
            uio_s2  <= uio_s1;
            wr_prev <= uio_s2[4];
        end
    end

    wire       wr_pulse = uio_s2[4] & ~wr_prev;
    wire [3:0] addr     = uio_s2[3:0];

    reg signed [9:0] x_reg, y_reg;
    reg        [9:0] z_reg;
    reg        [11:0] freq_reg;
    reg        [11:0] phase_acc;

    reg       busy;
    reg       done;
    reg       vec_mode;
    reg       nco_run;
    reg [2:0] iter;
    reg [7:0] sd_acc;
    reg       sd_out;
    reg [7:0] nco_sample;

    wire signed [9:0] x_shift = x_reg >>> iter;
    wire signed [9:0] y_shift = y_reg >>> iter;
    wire        [9:0] d_ang   = atan_lut(iter);
    wire              rot_dir = vec_mode ? (y_reg >= 10'sd0) : z_reg[9];

    wire signed [9:0] x_next = rot_dir ? (x_reg + y_shift) : (x_reg - y_shift);
    wire signed [9:0] y_next = rot_dir ? (y_reg - x_shift) : (y_reg + x_shift);
    wire        [9:0] z_next = rot_dir ? (z_reg + d_ang)   : (z_reg - d_ang);

    wire [11:0] next_phase = phase_acc + freq_reg;
    wire [9:0]  angle_in   = (nco_run && busy && (iter == 3'd7)) ? next_phase[11:2] : z_reg;

    // Shared quadrant pre-rotator for both ROTATE and NCO
    reg signed [9:0] q_x, q_y;
    reg        [9:0] q_z;
    always @(*) begin
        case (angle_in[9:8])
            2'b00:   begin q_x =  10'sd256; q_y =   10'sd0;   q_z = angle_in; end
            2'b01:   begin q_x =   10'sd0;  q_y =  10'sd256; q_z = angle_in - 10'd256; end
            2'b10:   begin q_x = -10'sd256; q_y =   10'sd0;   q_z = angle_in - 10'd512; end
            default: begin q_x =   10'sd0;  q_y = -10'sd256; q_z = angle_in - 10'd768; end
        endcase
    end

    wire [7:0] y_u8   = y_next[9:2] + 8'd128;
    wire [8:0] sd_sum = {1'b0, nco_sample} + {1'b0, sd_acc};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_reg      <= 10'sd0;
            y_reg      <= 10'sd0;
            z_reg      <= 10'd0;
            freq_reg   <= 12'd64;
            phase_acc  <= 12'd0;
            busy       <= 1'b0;
            done       <= 1'b0;
            vec_mode   <= 1'b0;
            nco_run    <= 1'b0;
            iter       <= 3'd0;
            sd_acc     <= 8'd0;
            sd_out     <= 1'b0;
            nco_sample <= 8'd128;
        end else if (ena) begin
            if (nco_run) begin
                sd_out <= sd_sum[8];
                sd_acc <= sd_sum[7:0];
            end else begin
                sd_out <= 1'b0;
                sd_acc <= 8'd0;
            end

            if (wr_pulse) begin
                case (addr)
                    4'd0: if (!busy) x_reg[1:0]  <= ui_s2[7:6];
                    4'd1: if (!busy) x_reg[9:2]  <= ui_s2;
                    4'd2: if (!busy) y_reg[1:0]  <= ui_s2[7:6];
                    4'd3: if (!busy) y_reg[9:2]  <= ui_s2;
                    4'd4: if (!busy) z_reg[1:0]  <= ui_s2[7:6];
                    4'd5: if (!busy) z_reg[9:2]  <= ui_s2;
                    4'd6: freq_reg[3:0]          <= ui_s2[7:4];
                    4'd7: freq_reg[11:4]         <= ui_s2;
                    4'd8: begin
                        case (ui_s2[1:0])
                            CMD_STOP: begin
                                busy    <= 1'b0;
                                done    <= 1'b0;
                                nco_run <= 1'b0;
                            end
                            CMD_ROTATE: if (!busy) begin
                                nco_run  <= 1'b0;
                                vec_mode <= 1'b0;
                                x_reg    <= q_x;
                                y_reg    <= q_y;
                                z_reg    <= q_z;
                                iter     <= 3'd0;
                                busy     <= 1'b1;
                                done     <= 1'b0;
                            end
                            CMD_VECTOR: if (!busy) begin
                                nco_run  <= 1'b0;
                                vec_mode <= 1'b1;
                                z_reg    <= 10'd0;
                                iter     <= 3'd0;
                                busy     <= 1'b1;
                                done     <= 1'b0;
                            end
                            CMD_NCO: begin
                                vec_mode  <= 1'b0;
                                nco_run   <= 1'b1;
                                phase_acc <= 12'd0;
                                x_reg     <= 10'sd256;
                                y_reg     <= 10'sd0;
                                z_reg     <= 10'd0;
                                iter      <= 3'd0;
                                busy      <= 1'b1;
                                done      <= 1'b0;
                            end
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end else if (busy) begin
                x_reg <= x_next;
                y_reg <= y_next;
                z_reg <= z_next;

                if (iter == 3'd7) begin
                    if (nco_run) begin
                        nco_sample <= y_u8;
                        phase_acc  <= next_phase;
                        x_reg      <= q_x;
                        y_reg      <= q_y;
                        z_reg      <= q_z;
                        iter       <= 3'd0;
                    end else begin
                        busy <= 1'b0;
                        done <= 1'b1;
                    end
                end else begin
                    iter <= iter + 3'd1;
                end
            end
        end
    end

    reg [7:0] reg_read;
    always @(*) begin
        case (addr)
            4'd0: reg_read = {x_reg[1:0], 6'b000000};
            4'd1: reg_read = x_reg[9:2];
            4'd2: reg_read = {y_reg[1:0], 6'b000000};
            4'd3: reg_read = y_reg[9:2];
            4'd4: reg_read = {z_reg[1:0], 6'b000000};
            4'd5: reg_read = z_reg[9:2];
            4'd6: reg_read = {freq_reg[3:0], 4'b0000};
            4'd7: reg_read = freq_reg[11:4];
            4'd8: reg_read = {3'b000, nco_run, 2'b00, done, busy};
            default: reg_read = 8'd0;
        endcase
    end

    assign uo_out  = nco_run ? nco_sample : reg_read;
    assign uio_out = {sd_out, 1'b0, busy, 5'b00000};
    assign uio_oe  = 8'b1110_0000;

    wire _unused = &{uio_in[7:5], 1'b0};

endmodule
