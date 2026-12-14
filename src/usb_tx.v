/*
 * Copyright (c) 2026 Siddhartha
 * SPDX-License-Identifier: Apache-2.0
 *
 * Low-speed USB (1.5 Mbit/s) packet transmitter for a 50 MHz clock.
 * Sends SYNC, the bytes in the FIFO (PID first), the CRC, then end-of-packet.
 * NRZI coding and bit stuffing are done here.
 */
`default_nettype none

module usb_tx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start,      // one-cycle pulse
    input  wire [7:0] tx_data,    // FIFO head
    input  wire       tx_empty,
    output reg        tx_pop,
    output wire       dp,
    output wire       dm,
    output reg        drive,      // 1 while the chip drives D+/D-
    output wire       busy
);

    localparam [3:0] T_IDLE  = 4'd0, T_SYNC = 4'd1, T_PID = 4'd2, T_DATA = 4'd3,
                     T_TOKEN = 4'd4, T_CRC  = 4'd5, T_SE0 = 4'd6, T_EOPJ = 4'd7,
                     T_END   = 4'd8, T_FLUSH = 4'd9;

    reg [3:0]  state;
    reg [6:0]  acc;        // +3 per clock, wraps at 100: exactly 1.5 MHz on average
    reg [3:0]  idx;
    reg [7:0]  sh;
    reg [15:0] crc;        // also holds the 5-bit CRC of token packets
    reg [2:0]  ones;
    reg        level_k;    // 0 = J, 1 = K
    reg        se0;
    reg        is_token;

    wire tick = (acc >= 7'd97);

    // low speed: J is D- high, K is D+ high
    assign dp   = se0 ? 1'b0 :  level_k;
    assign dm   = se0 ? 1'b0 : ~level_k;
    assign busy = (state != T_IDLE);

    function [15:0] crc_step(input [15:0] c, input b, input [15:0] poly);
        crc_step = (c >> 1) ^ ((c[0] ^ b) ? poly : 16'h0000);
    endfunction

    // the data bit this state wants to send next
    reg next_bit;
    always @(*) begin
        case (state)
            T_SYNC:                 next_bit = (idx[2:0] == 3'd7);
            T_PID, T_DATA, T_TOKEN: next_bit = sh[idx[2:0]];
            T_CRC:                  next_bit = ~crc[0];
            default:                next_bit = 1'b0;
        endcase
    end

    wire sending = (state == T_SYNC) || (state == T_PID) || (state == T_DATA) ||
                   (state == T_TOKEN) || (state == T_CRC);
    wire stuff   = (ones == 3'd6);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= T_IDLE;
            acc      <= 7'd0;
            idx      <= 4'd0;
            sh       <= 8'd0;
            crc      <= 16'd0;
            ones     <= 3'd0;
            level_k  <= 1'b0;
            se0      <= 1'b0;
            is_token <= 1'b0;
            drive    <= 1'b0;
            tx_pop   <= 1'b0;
        end else begin
            tx_pop <= 1'b0;

            if (state == T_IDLE) begin
                acc <= 7'd0;
                if (start && !tx_empty) begin
                    state   <= T_SYNC;
                    drive   <= 1'b1;
                    level_k <= 1'b0;
                    se0     <= 1'b0;
                    idx     <= 4'd0;
                    ones    <= 3'd0;
                end
            end else if (state == T_FLUSH) begin
                // drop bytes a handshake packet had no use for
                if (tx_empty) state <= T_IDLE;
                else          tx_pop <= 1'b1;
            end else begin
                acc <= tick ? acc - 7'd97 : acc + 7'd3;

                if (tick && stuff) begin
                    level_k <= ~level_k;          // stuffed 0
                    ones    <= 3'd0;
                end else if (tick) begin
                    if (sending) begin            // NRZI: a 0 toggles the line
                        if (next_bit) ones <= ones + 3'd1;
                        else begin
                            level_k <= ~level_k;
                            ones    <= 3'd0;
                        end
                        idx <= idx + 4'd1;
                    end

                    case (state)
                        T_SYNC: begin
                            if (idx == 4'd7) begin
                                state  <= T_PID;
                                idx    <= 4'd0;
                                sh     <= tx_data;
                                tx_pop <= 1'b1;
                            end
                        end

                        T_PID: begin
                            if (idx == 4'd7) begin
                                idx <= 4'd0;
                                if (sh[1:0] == 2'b01) begin           // token
                                    is_token <= 1'b1;
                                    crc      <= 16'h001F;
                                    if (tx_empty) state <= T_SE0;
                                    else begin
                                        state  <= T_TOKEN;
                                        sh     <= tx_data;
                                        tx_pop <= 1'b1;
                                    end
                                end else if (sh[1:0] == 2'b11) begin  // data
                                    is_token <= 1'b0;
                                    crc      <= 16'hFFFF;
                                    if (tx_empty) state <= T_CRC;
                                    else begin
                                        state  <= T_DATA;
                                        sh     <= tx_data;
                                        tx_pop <= 1'b1;
                                    end
                                end else begin                        // handshake
                                    state <= T_SE0;
                                end
                            end
                        end

                        T_DATA: begin
                            crc <= crc_step(crc, next_bit, 16'hA001);
                            if (idx == 4'd7) begin
                                idx <= 4'd0;
                                if (tx_empty) state <= T_CRC;
                                else begin
                                    sh     <= tx_data;
                                    tx_pop <= 1'b1;
                                end
                            end
                        end

                        T_TOKEN: begin                // 7 address + 4 endpoint bits
                            crc <= crc_step(crc, next_bit, 16'h0014);
                            if (idx == 4'd7) begin
                                sh <= tx_empty ? 8'h00 : tx_data;
                                if (!tx_empty) tx_pop <= 1'b1;
                            end
                            if (idx == 4'd10) begin
                                state <= T_CRC;
                                idx   <= 4'd0;
                            end
                        end

                        T_CRC: begin                  // sent inverted
                            crc <= crc >> 1;
                            if (idx == (is_token ? 4'd4 : 4'd15)) begin
                                state <= T_SE0;
                                idx   <= 4'd0;
                            end
                        end

                        T_SE0: begin                  // two bit times of SE0
                            se0  <= 1'b1;
                            ones <= 3'd0;
                            if (idx == 4'd1) state <= T_EOPJ;
                            idx  <= idx + 4'd1;
                        end

                        T_EOPJ: begin                 // one bit time of J
                            se0     <= 1'b0;
                            level_k <= 1'b0;
                            state   <= T_END;
                        end

                        T_END: begin                  // let go of the bus
                            drive <= 1'b0;
                            state <= T_FLUSH;
                        end

                        default: state <= T_IDLE;
                    endcase
                end
            end
        end
    end

endmodule
