/*
 * Copyright (c) 2026 Balaji
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_cordic_engine (
    input  wire [7:0] ui_in,    // Dedicated inputs (data byte)
    output wire [7:0] uo_out,   // Dedicated outputs (readback byte or NCO sine sample)
    input  wire [7:0] uio_in,   // IOs: Input path ([3:0]=addr, [4]=wr_stb)
    output wire [7:0] uio_out,  // IOs: Output path ([7]=sd_out, [6]=bist_pass, [5]=busy)
    output wire [7:0] uio_oe,   // IOs: Enable path (1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

    localparam [2:0] CMD_STOP   = 3'd0,
                     CMD_ROTATE = 3'd1,
                     CMD_VECTOR = 3'd2,
                     CMD_NCO    = 3'd3,
                     CMD_BIST   = 3'd4;

    // 10-entry atan lookup table in 12-bit binary angle format (4096 = 360 deg)
    function automatic [11:0] atan_lut;
        input [3:0] idx;
        begin
            case (idx)
                4'd0: atan_lut = 12'd512; // 45.000 deg
                4'd1: atan_lut = 12'd302; // 26.565 deg
                4'd2: atan_lut = 12'd160; // 14.036 deg
                4'd3: atan_lut = 12'd81;  //  7.125 deg
                4'd4: atan_lut = 12'd41;  //  3.576 deg
                4'd5: atan_lut = 12'd20;  //  1.790 deg
                4'd6: atan_lut = 12'd10;  //  0.895 deg
                4'd7: atan_lut = 12'd5;   //  0.448 deg
                4'd8: atan_lut = 12'd3;   //  0.224 deg
                4'd9: atan_lut = 12'd1;   //  0.112 deg
                default: atan_lut = 12'd0;
            endcase
        end
    endfunction

    // 2-FF input synchronizers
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

    // 12-bit internal CORDIC datapath & registers
    reg signed [11:0] x_reg, y_reg;
    reg        [11:0] z_reg;
    reg        [15:0] freq_reg;

    reg        busy;
    reg        done;
    reg        vec_mode;
    reg        nco_run;
    reg        nco_active;
    reg [1:0]  bist_state; // 0=off, 1=rotate 45 deg, 2=vector check
    reg        bist_done;
    reg        bist_pass;
    reg [3:0]  iter;
    reg [15:0] phase_acc;
    reg [8:0]  sd_err;
    reg        sd_out;
    reg [7:0]  nco_sample;

    // 12-bit arithmetic barrel shifter
    wire signed [11:0] x_shift = x_reg >>> iter;
    wire signed [11:0] y_shift = y_reg >>> iter;
    wire        [11:0] d_ang   = atan_lut(iter);

    wire rot_dir = vec_mode ? (y_reg >= 12'sd0) : z_reg[11];

    wire signed [11:0] x_next = rot_dir ? (x_reg + y_shift) : (x_reg - y_shift);
    wire signed [11:0] y_next = rot_dir ? (y_reg - x_shift) : (y_reg + x_shift);
    wire        [11:0] z_next = rot_dir ? (z_reg + d_ang)   : (z_reg - d_ang);

    // Quadrant pre-rotation for ROTATE mode (maps full 12-bit angle into [-90, +90] deg)
    reg signed [11:0] q_x, q_y;
    reg        [11:0] q_z;
    always @(*) begin
        case (z_reg[11:10])
            2'b00: begin
                q_x = 12'sd1024;
                q_y = 12'sd0;
                q_z = z_reg;
            end
            2'b01: begin
                q_x = 12'sd0;
                q_y = 12'sd1024;
                q_z = z_reg - 12'h400;
            end
            2'b10: begin
                q_x = -12'sd1024;
                q_y = 12'sd0;
                q_z = z_reg - 12'h800;
            end
            default: begin
                q_x = 12'sd0;
                q_y = -12'sd1024;
                q_z = z_reg - 12'hC00;
            end
        endcase
    end

    // Quadrant pre-rotation for VECTOR mode (maps left half-plane into right half-plane)
    reg signed [11:0] v_x, v_y;
    reg        [11:0] v_z;
    always @(*) begin
        if (x_reg < 12'sd0) begin
            v_x = -x_reg;
            v_y = -y_reg;
            v_z = 12'h800;
        end else begin
            v_x = x_reg;
            v_y = y_reg;
            v_z = 12'h000;
        end
    end

    // Quadrant pre-rotation for NCO phase_acc[15:4]
    wire [11:0] nco_ang = phase_acc[15:4];
    reg signed [11:0] n_x, n_y;
    reg        [11:0] n_z;
    always @(*) begin
        case (nco_ang[11:10])
            2'b00: begin
                n_x = 12'sd1024;
                n_y = 12'sd0;
                n_z = nco_ang;
            end
            2'b01: begin
                n_x = 12'sd0;
                n_y = 12'sd1024;
                n_z = nco_ang - 12'h400;
            end
            2'b10: begin
                n_x = -12'sd1024;
                n_y = 12'sd0;
                n_z = nco_ang - 12'h800;
            end
            default: begin
                n_x = 12'sd0;
                n_y = -12'sd1024;
                n_z = nco_ang - 12'hC00;
            end
        endcase
    end

    // Sign-extend 12-bit CORDIC outputs to 16-bit register view (scaled x16 to match 16384 unity)
    wire [15:0] x_out16 = {x_reg, 4'b0000};
    wire [15:0] y_out16 = {y_reg, 4'b0000};
    wire [15:0] z_out16 = {z_reg, 4'b0000};

    // Map signed 12-bit y_next (range ~[-1686, +1686]) to unsigned 8-bit sample [0..255]
    wire signed [11:0] y_clamp = (y_next > 12'sd1680)  ? 12'sd1680 :
                                 (y_next < -12'sd1680) ? -12'sd1680 : y_next;
    wire [11:0] y_bias = y_clamp + 12'd1680; // 0 .. 3360
    wire [7:0]  y_u8   = (y_bias[11:4] > 8'd210) ? 8'd255 :
                         (y_bias[11:4] + (y_bias[11:4] >> 3) + (y_bias[11:4] >> 4));

    wire [8:0] sd_sum = {1'b0, nco_sample} + {1'b0, sd_err[7:0]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_reg      <= 12'sd0;
            y_reg      <= 12'sd0;
            z_reg      <= 12'd0;
            freq_reg   <= 16'd1024;
            busy       <= 1'b0;
            done       <= 1'b0;
            vec_mode   <= 1'b0;
            nco_run    <= 1'b0;
            nco_active <= 1'b0;
            bist_state <= 2'd0;
            bist_done  <= 1'b0;
            bist_pass  <= 1'b0;
            iter       <= 4'd0;
            phase_acc  <= 16'd0;
            sd_err     <= 9'd0;
            sd_out     <= 1'b0;
            nco_sample <= 8'd128;
        end else if (ena) begin
            // 1st-order Sigma-Delta modulator updates every clock in NCO mode
            if (nco_run) begin
                sd_out <= sd_sum[8];
                sd_err <= {1'b0, sd_sum[7:0]};
            end else begin
                sd_out <= 1'b0;
                sd_err <= 9'd0;
            end

            // Host register write interface
            if (wr_pulse) begin
                case (addr)
                    4'd0: if (!busy) x_reg[3:0]    <= ui_s2[7:4];
                    4'd1: if (!busy) x_reg[11:4]   <= ui_s2;
                    4'd2: if (!busy) y_reg[3:0]    <= ui_s2[7:4];
                    4'd3: if (!busy) y_reg[11:4]   <= ui_s2;
                    4'd4: if (!busy) z_reg[3:0]    <= ui_s2[7:4];
                    4'd5: if (!busy) z_reg[11:4]   <= ui_s2;
                    4'd6: freq_reg[7:0]            <= ui_s2;
                    4'd7: freq_reg[15:8]           <= ui_s2;
                    4'd8: begin
                        case (ui_s2[2:0])
                            CMD_STOP: begin
                                busy       <= 1'b0;
                                done       <= 1'b0;
                                nco_run    <= 1'b0;
                                nco_active <= 1'b0;
                                bist_state <= 2'd0;
                                bist_done  <= 1'b0;
                                bist_pass  <= 1'b0;
                            end
                            CMD_ROTATE: if (!busy) begin
                                nco_run    <= 1'b0;
                                nco_active <= 1'b0;
                                bist_state <= 2'd0;
                                vec_mode   <= 1'b0;
                                x_reg      <= q_x;
                                y_reg      <= q_y;
                                z_reg      <= q_z;
                                iter       <= 4'd0;
                                busy       <= 1'b1;
                                done       <= 1'b0;
                            end
                            CMD_VECTOR: if (!busy) begin
                                nco_run    <= 1'b0;
                                nco_active <= 1'b0;
                                bist_state <= 2'd0;
                                vec_mode   <= 1'b1;
                                x_reg      <= v_x;
                                y_reg      <= v_y;
                                z_reg      <= v_z;
                                iter       <= 4'd0;
                                busy       <= 1'b1;
                                done       <= 1'b0;
                            end
                            CMD_NCO: begin
                                bist_state <= 2'd0;
                                vec_mode   <= 1'b0;
                                nco_run    <= 1'b1;
                                nco_active <= 1'b1;
                                phase_acc  <= 16'd0;
                                x_reg      <= 12'sd1024;
                                y_reg      <= 12'sd0;
                                z_reg      <= 12'd0;
                                iter       <= 4'd0;
                                busy       <= 1'b1;
                                done       <= 1'b0;
                            end
                            CMD_BIST: if (!busy) begin
                                nco_run    <= 1'b0;
                                nco_active <= 1'b0;
                                bist_state <= 2'd1;
                                bist_done  <= 1'b0;
                                bist_pass  <= 1'b0;
                                vec_mode   <= 1'b0;
                                x_reg      <= 12'sd1024;
                                y_reg      <= 12'sd0;
                                z_reg      <= 12'h200; // 45 deg
                                iter       <= 4'd0;
                                busy       <= 1'b1;
                                done       <= 1'b0;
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

                if (iter == 4'd9) begin
                    if (nco_active && nco_run) begin
                        nco_sample <= y_u8;
                        phase_acc  <= phase_acc + freq_reg;
                        x_reg      <= n_x;
                        y_reg      <= n_y;
                        z_reg      <= n_z;
                        iter       <= 4'd0;
                    end else if (bist_state == 2'd1) begin
                        // Stage 1 check: ROTATE(45 deg) -> x_next=1193, y_next=1192
                        if ((x_next == 12'sd1193) && (y_next == 12'sd1192)) begin
                            bist_state <= 2'd2;
                            vec_mode   <= 1'b1;
                            x_reg      <= x_next;
                            y_reg      <= y_next;
                            z_reg      <= 12'd0;
                            iter       <= 4'd0;
                        end else begin
                            bist_state <= 2'd0;
                            bist_done  <= 1'b1;
                            bist_pass  <= 1'b0;
                            busy       <= 1'b0;
                            done       <= 1'b1;
                        end
                    end else if (bist_state == 2'd2) begin
                        // Stage 2 check: VECTOR(1193, 1192) -> x_next=2778, y_next=0, z_next=0x200
                        bist_pass  <= (x_next == 12'sd2778) && (y_next == 12'sd0) && (z_next == 12'h200);
                        bist_done  <= 1'b1;
                        bist_state <= 2'd0;
                        busy       <= 1'b0;
                        done       <= 1'b1;
                    end else begin
                        busy <= 1'b0;
                        done <= 1'b1;
                    end
                end else begin
                    iter <= iter + 4'd1;
                end
            end
        end
    end

    // Readback mux on uo_out (or live 8-bit sine sample in NCO mode)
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
            4'd8: reg_read = {3'b000, nco_run, bist_pass, bist_done, done, busy};
            default: reg_read = 8'd0;
        endcase
    end

    assign uo_out  = nco_run ? nco_sample : reg_read;
    assign uio_out = {sd_out, bist_pass, busy, 5'b00000};
    assign uio_oe  = 8'b1110_0000;

    wire _unused = &{uio_in[7:5], 1'b0};

endmodule
