/*
 * CORDIC DSP Engine + Sine NCO with Sigma-Delta DAC and exact-signature BIST
 *
 * Tiny Tapeout (Sky130), 1x1 tile, single clock, no gated clocks, no latches.
 *
 *  - ROTATE : angle -> cos / sin          (16-bit binary angle, 65536 = 360 deg)
 *  - VECTOR : (x, y) -> atan2 / K*|v|     (K = 1.64676, CORDIC gain)
 *  - NCO    : free-running sine generator: 8-bit parallel sample on uo_out
 *             and a 1-bit sigma-delta stream on uio[7] (RC filter -> analog sine)
 *  - BIST   : runs ROTATE(45 deg) then VECTOR on the result and compares the
 *             exact integer outputs to golden constants (bit-exact datapath
 *             check; any stuck-at / delay fault in the adders, shifters or ROM
 *             changes the result).
 *
 * Bus protocol (all inputs go through a 2-flip-flop synchronizer):
 *   ui_in[7:0]   DATA byte
 *   uio_in[3:0]  ADDR     (also selects which register byte is shown on uo_out)
 *   uio_in[4]    WR_STB   (rising edge writes DATA into ADDR)
 *   uio_out[5]   BUSY     uio_out[6] BIST_PASS     uio_out[7] SD_OUT
 *
 *   ADDR  write                 read (uo_out)
 *    0    X[7:0]                X[7:0]
 *    1    X[15:8]               X[15:8]
 *    2    Y[7:0]                Y[7:0]
 *    3    Y[15:8]               Y[15:8]
 *    4    Z[7:0]  (angle)       Z[7:0]
 *    5    Z[15:8]               Z[15:8]
 *    6    FREQ[7:0]             FREQ[7:0]
 *    7    FREQ[15:8]            FREQ[15:8]
 *    8    COMMAND               STATUS {3'b0, NCO_RUN, BIST_PASS, BIST_DONE, DONE, BUSY}
 *
 *   COMMAND (DATA[2:0]): 0 STOP/clear, 1 ROTATE, 2 VECTOR, 3 NCO start, 4 BIST
 */

`default_nettype none

module tt_um_cordic_engine (
    input  wire [7:0] ui_in,    // Dedicated inputs: DATA byte
    output wire [7:0] uo_out,   // Dedicated outputs: register byte / NCO sample
    input  wire [7:0] uio_in,   // IOs: input path
    output wire [7:0] uio_out,  // IOs: output path
    output wire [7:0] uio_oe,   // IOs: enable path (1 = output)
    input  wire       ena,      // always 1 when powered
    input  wire       clk,      // clock
    input  wire       rst_n     // active-low reset
);

    // ------------------------------------------------------------------
    // Constants
    // ------------------------------------------------------------------
    localparam signed [15:0] X0   = 16'sd9949;   // round(2^14 / K), K = 1.646760
    localparam        [3:0]  LAST = 4'd13;       // 14 iterations: 0..13

    // ------------------------------------------------------------------
    // 2-stage input synchronizers (data and control stay time-aligned)
    // ------------------------------------------------------------------
    reg [7:0] ui_s1, ui_s2;
    reg [4:0] ctl_s1, ctl_s2;
    reg       stb_d;

    always @(posedge clk) begin
        if (!rst_n) begin
            ui_s1  <= 8'd0;
            ui_s2  <= 8'd0;
            ctl_s1 <= 5'd0;
            ctl_s2 <= 5'd0;
            stb_d  <= 1'b0;
        end else begin
            ui_s1  <= ui_in;
            ui_s2  <= ui_s1;
            ctl_s1 <= uio_in[4:0];
            ctl_s2 <= ctl_s1;
            stb_d  <= ctl_s2[4];
        end
    end

    wire [3:0] addr     = ctl_s2[3:0];
    wire       wr_pulse = ctl_s2[4] & ~stb_d;
    wire [7:0] din      = ui_s2;

    // ------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------
    reg signed [15:0] x, y;
    reg        [15:0] z;
    reg        [15:0] freq, phase;
    reg        [3:0]  iter;
    reg               busy, done, fin, vec_mode;
    reg               nco_run, nco_valid;
    reg        [1:0]  bist_stage;
    reg               bist_ok1, bist_done, bist_pass;
    reg        [9:0]  samp, sd_acc;
    reg               sd_bit;

    // ------------------------------------------------------------------
    // Arctan ROM: round(atan(2^-i) / 2pi * 65536)
    // ------------------------------------------------------------------
    function [15:0] atan_rom;
        input [3:0] i;
        begin
            case (i)
                4'd0:    atan_rom = 16'd8192;
                4'd1:    atan_rom = 16'd4836;
                4'd2:    atan_rom = 16'd2555;
                4'd3:    atan_rom = 16'd1297;
                4'd4:    atan_rom = 16'd651;
                4'd5:    atan_rom = 16'd326;
                4'd6:    atan_rom = 16'd163;
                4'd7:    atan_rom = 16'd81;
                4'd8:    atan_rom = 16'd41;
                4'd9:    atan_rom = 16'd20;
                4'd10:   atan_rom = 16'd10;
                4'd11:   atan_rom = 16'd5;
                4'd12:   atan_rom = 16'd3;
                4'd13:   atan_rom = 16'd1;
                default: atan_rom = 16'd0;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------
    // One CORDIC micro-rotation per clock (shared by rotation / vectoring)
    // ------------------------------------------------------------------
    wire signed [15:0] x_sh = x >>> iter;
    wire signed [15:0] y_sh = y >>> iter;
    wire        [15:0] atan_c = atan_rom(iter);

    // rotation mode: steer z to 0 ; vectoring mode: steer y to 0
    wire sigma_pos = vec_mode ? y[15] : ~z[15];

    wire signed [15:0] x_next = sigma_pos ? (x - y_sh) : (x + y_sh);
    wire signed [15:0] y_next = sigma_pos ? (y + x_sh) : (y - x_sh);
    wire        [15:0] z_next = sigma_pos ? (z - atan_c) : (z + atan_c);

    // ------------------------------------------------------------------
    // Start-up values
    //   rotation : quadrant fold, start vector (1/K, 0) rotated by q*90 deg,
    //              residual angle (0..90 deg) in z
    //   vectoring: fold left half-plane to the right (negate, +180 deg)
    // ------------------------------------------------------------------
    wire [15:0] zsrc = nco_run ? phase : z;

    reg signed [15:0] x_rin, y_rin;
    always @(*) begin
        case (zsrc[15:14])
            2'b00:   begin x_rin =  X0;     y_rin = 16'sd0; end
            2'b01:   begin x_rin = 16'sd0;  y_rin =  X0;    end
            2'b10:   begin x_rin = -X0;     y_rin = 16'sd0; end
            default: begin x_rin = 16'sd0;  y_rin = -X0;    end
        endcase
    end
    wire        [15:0] z_rin = {2'b00, zsrc[13:0]};

    wire signed [15:0] x_vin = x[15] ? -x : x;
    wire signed [15:0] y_vin = x[15] ? -y : y;
    wire        [15:0] z_vin = x[15] ? 16'h8000 : 16'h0000;

    // ------------------------------------------------------------------
    // NCO sample conditioning: sin (+-16384) -> unsigned 10-bit (0..1023)
    // ------------------------------------------------------------------
    wire signed [10:0] y11     = y[15:5];
    wire        [11:0] s_off   = {y11[10], y11} + 12'd512;
    wire        [9:0]  samp_nx = s_off[11] ? 10'd0 : (s_off[10] ? 10'd1023 : s_off[9:0]);

    // ------------------------------------------------------------------
    // BIST golden signature (bit-exact; from the reference model)
    //   stage 1: ROTATE 45 deg   -> x = 11586, y = 11585
    //   stage 2: VECTOR on that  -> x = 26984, y = -1, z = 0x2001
    // ------------------------------------------------------------------
    wire [15:0] gold_x = (bist_stage == 2'd1) ? 16'd11586 : 16'd26984;
    wire [15:0] gold_y = (bist_stage == 2'd1) ? 16'd11585 : 16'hFFFF;
    wire bist_match = (x == gold_x) && (y == gold_y) &&
                      ((bist_stage == 2'd1) || (z == 16'h2001));

    wire stop_cmd = wr_pulse && (addr == 4'd8) && (din[2:0] == 3'd0);

    // ------------------------------------------------------------------
    // Control + datapath registers
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            x          <= 16'sd0;
            y          <= 16'sd0;
            z          <= 16'd0;
            freq       <= 16'd1024;     // default NCO step
            phase      <= 16'd0;
            iter       <= 4'd0;
            busy       <= 1'b0;
            done       <= 1'b0;
            fin        <= 1'b0;
            vec_mode   <= 1'b0;
            nco_run    <= 1'b0;
            nco_valid  <= 1'b0;
            bist_stage <= 2'd0;
            bist_ok1   <= 1'b0;
            bist_done  <= 1'b0;
            bist_pass  <= 1'b0;
            samp       <= 10'd512;
            sd_acc     <= 10'd0;
            sd_bit     <= 1'b0;
        end else begin
            fin <= 1'b0;

            // first-order sigma-delta modulator (only toggles while NCO runs)
            if (nco_run) begin
                {sd_bit, sd_acc} <= {1'b0, sd_acc} + {1'b0, samp};
            end else begin
                sd_bit <= 1'b0;
                sd_acc <= 10'd0;
            end

            if (busy) begin
                // ---- CORDIC iteration ----
                x <= x_next;
                y <= y_next;
                z <= z_next;
                if (iter == LAST) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    fin  <= 1'b1;
                end else begin
                    iter <= iter + 4'd1;
                end
            end else if (fin && (bist_stage == 2'd1)) begin
                // ---- BIST stage 1 finished: check, then start VECTOR ----
                bist_ok1   <= bist_match;
                bist_stage <= 2'd2;
                x          <= x_vin;
                y          <= y_vin;
                z          <= z_vin;
                vec_mode   <= 1'b1;
                iter       <= 4'd0;
                busy       <= 1'b1;
                done       <= 1'b0;
            end else if (fin && (bist_stage == 2'd2)) begin
                // ---- BIST stage 2 finished: final verdict ----
                bist_pass  <= bist_ok1 && bist_match;
                bist_done  <= 1'b1;
                bist_stage <= 2'd0;
            end else if (wr_pulse) begin
                // ---- register / command writes (ignored while busy) ----
                case (addr)
                    4'd0: x[7:0]    <= din;
                    4'd1: x[15:8]   <= din;
                    4'd2: y[7:0]    <= din;
                    4'd3: y[15:8]   <= din;
                    4'd4: z[7:0]    <= din;
                    4'd5: z[15:8]   <= din;
                    4'd6: freq[7:0] <= din;
                    4'd7: freq[15:8] <= din;
                    4'd8: begin
                        case (din[2:0])
                            3'd1: begin   // ROTATE
                                x <= x_rin; y <= y_rin; z <= z_rin;
                                vec_mode <= 1'b0; iter <= 4'd0;
                                busy <= 1'b1; done <= 1'b0;
                            end
                            3'd2: begin   // VECTOR
                                x <= x_vin; y <= y_vin; z <= z_vin;
                                vec_mode <= 1'b1; iter <= 4'd0;
                                busy <= 1'b1; done <= 1'b0;
                            end
                            3'd3: begin   // NCO start
                                nco_run   <= 1'b1;
                                nco_valid <= 1'b0;
                                phase     <= 16'd0;
                                done      <= 1'b0;
                            end
                            3'd4: begin   // BIST: ROTATE 45 deg
                                x <= X0; y <= 16'sd0; z <= 16'h2000;
                                vec_mode <= 1'b0; iter <= 4'd0;
                                busy <= 1'b1; done <= 1'b0;
                                bist_stage <= 2'd1;
                                bist_done  <= 1'b0;
                                bist_pass  <= 1'b0;
                            end
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end else if (nco_run) begin
                // ---- NCO: grab previous sample, start next rotation ----
                if (nco_valid) samp <= samp_nx;
                nco_valid <= 1'b1;
                x <= x_rin; y <= y_rin; z <= z_rin;
                vec_mode <= 1'b0; iter <= 4'd0;
                busy <= 1'b1; done <= 1'b0;
                phase <= phase + freq;
            end

            // STOP / clear wins over everything above
            if (stop_cmd) begin
                nco_run   <= 1'b0;
                nco_valid <= 1'b0;
                done      <= 1'b0;
                bist_done <= 1'b0;
                bist_pass <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Read-back mux and outputs
    // ------------------------------------------------------------------
    wire [7:0] status = {3'b000, nco_run, bist_pass, bist_done, done, busy};

    reg [7:0] rd;
    always @(*) begin
        case (addr)
            4'd0:    rd = x[7:0];
            4'd1:    rd = x[15:8];
            4'd2:    rd = y[7:0];
            4'd3:    rd = y[15:8];
            4'd4:    rd = z[7:0];
            4'd5:    rd = z[15:8];
            4'd6:    rd = freq[7:0];
            4'd7:    rd = freq[15:8];
            4'd8:    rd = status;
            default: rd = 8'h00;
        endcase
    end

    assign uo_out  = nco_run ? samp[9:2] : rd;
    assign uio_oe  = 8'b1110_0000;
    assign uio_out = {sd_bit, bist_pass, busy, 5'b00000};

    wire _unused = &{ena, uio_in[7:5], 1'b0};

endmodule
