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

    function automatic [10:0] atan_lut;
        input [3:0] idx;
        begin
            case (idx)
                4'd0: atan_lut = 11'd256; // 45.000 deg (2048 = 360 deg)
                4'd1: atan_lut = 11'd151; // 26.565 deg
                4'd2: atan_lut = 11'd80;  // 14.036 deg
                4'd3: atan_lut = 11'd41;  //  7.125 deg
                4'd4: atan_lut = 11'd20;  //  3.576 deg
                4'd5: atan_lut = 11'd10;  //  1.790 deg
                4'd6: atan_lut = 11'd5;   //  0.895 deg
                4'd7: atan_lut = 11'd3;   //  0.448 deg
                default: atan_lut = 11'd0;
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

    reg signed [10:0] x_reg, y_reg;
    reg        [10:0] z_reg;
    reg        [15:0] freq_reg;
    reg        [10:0] phase_acc;

    reg       busy;
    reg       done;
    reg       vec_mode;
    reg       nco_run;
    reg [2:0] iter;
    reg [7:0] sd_acc;
    reg       sd_out;
    reg [7:0] nco_sample;

    wire signed [10:0] x_shift = x_reg >>> iter;
    wire signed [10:0] y_shift = y_reg >>> iter;
    wire        [10:0] d_ang   = atan_lut(iter);
    wire               rot_dir = vec_mode ? (y_reg >= 11'sd0) : z_reg[10];

    wire signed [10:0] x_next = rot_dir ? (x_reg + y_shift) : (x_reg - y_shift);
    wire signed [10:0] y_next = rot_dir ? (y_reg - x_shift) : (y_reg + x_shift);
    wire        [10:0] z_next = rot_dir ? (z_reg + d_ang)   : (z_reg - d_ang);

    reg signed [10:0] q_x, q_y;
    reg        [10:0] q_z;
    always @(*) begin
        case (z_reg[10:9])
            2'b00:   begin q_x =  11'sd512; q_y =   11'sd0;   q_z = z_reg; end
            2'b01:   begin q_x =   11'sd0; q_y =  11'sd512; q_z = z_reg - 11'h200; end
            2'b10:   begin q_x = -11'sd512; q_y =   11'sd0;   q_z = z_reg - 11'h400; end
            default: begin q_x =   11'sd0; q_y = -11'sd512; q_z = z_reg - 11'h600; end
        endcase
    end

    wire [15:0] x_out16 = {{5{x_reg[10]}}, x_reg};
    wire [15:0] y_out16 = {{5{y_reg[10]}}, y_reg};
    wire [15:0] z_out16 = {5'b00000, z_reg};

    wire [7:0] y_u8 = y_next[10:2] + 8'd128;
    wire [8:0] sd_sum = {1'b0, nco_sample} + {1'b0, sd_acc};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_reg      <= 11'sd0;
            y_reg      <= 11'sd0;
            z_reg      <= 11'd0;
            freq_reg   <= 16'd1024;
            phase_acc  <= 11'd0;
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
                    4'd0: if (!busy) x_reg[7:0]   <= ui_s2;
                    4'd1: if (!busy) x_reg[10:8]  <= ui_s2[2:0];
                    4'd2: if (!busy) y_reg[7:0]   <= ui_s2;
                    4'd3: if (!busy) y_reg[10:8]  <= ui_s2[2:0];
                    4'd4: if (!busy) z_reg[7:0]   <= ui_s2;
                    4'd5: if (!busy) z_reg[10:8]  <= ui_s2[2:0];
                    4'd6: freq_reg[7:0]          <= ui_s2;
                    4'd7: freq_reg[15:8]         <= ui_s2;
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
                                iter     <= 3'd0;
                                busy     <= 1'b1;
                                done     <= 1'b0;
                            end
                            CMD_NCO: begin
                                vec_mode  <= 1'b0;
                                nco_run   <= 1'b1;
                                phase_acc <= 11'd0;
                                x_reg     <= 11'sd512;
                                y_reg     <= 11'sd0;
                                z_reg     <= phase_acc;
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
                        phase_acc  <= phase_acc + freq_reg[10:0];
                        x_reg      <= 11'sd512;
                        y_reg      <= 11'sd0;
                        z_reg      <= phase_acc + freq_reg[10:0];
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
            4'd0: reg_read = x_out16[7:0];
            4'd1: reg_read = x_out16[15:8];
            4'd2: reg_read = y_out16[7:0];
            4'd3: reg_read = y_out16[15:8];
            4'd4: reg_read = z_out16[7:0];
            4'd5: reg_read = z_out16[15:8];
            4'd6: reg_read = freq_reg[7:0];
            4'd7: reg_read = freq_reg[15:8];
            4'd8: reg_read = {3'b000, nco_run, 2'b00, done, busy};
            default: reg_read = 8'd0;
        endcase
    end

    assign uo_out  = nco_run ? nco_sample : reg_read;
    assign uio_out = {sd_out, 1'b0, busy, 5'b00000};
    assign uio_oe  = 8'b1110_0000;

    wire _unused = &{uio_in[7:5], 1'b0};

endmodule
