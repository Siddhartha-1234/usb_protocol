/*
 * Copyright (c) 2026 Siddhartha
 * SPDX-License-Identifier: Apache-2.0
 *
 * Low-speed USB (1.5 Mbit/s) packet receiver for a 50 MHz clock.
 * Recovers the bit clock from line transitions, undoes NRZI and bit stuffing,
 * checks the PID and CRC, and pushes every byte after SYNC into a FIFO with a
 * flag on the last byte of the packet.
 */
`default_nettype none

module usb_rx (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       enable,     // low while we transmit
    input  wire       dp,         // synchronised
    input  wire       dm,         // synchronised
    output reg  [8:0] rx_data,    // {last byte of packet, byte}
    output reg        rx_push,
    output reg        pkt_ok,
    output reg        crc_err,
    output reg        stuff_err,
    output reg        pid_err,
    output reg        pkt_start,  // one-cycle pulse after a good SYNC
    output wire       active
);

    localparam [2:0] R_IDLE = 3'd0, R_SYNC = 3'd1, R_DATA = 3'd2,
                     R_EOP  = 3'd3, R_ABORT = 3'd4;

    reg [2:0]  state;
    reg [6:0]  acc;
    reg        dp_prev;
    reg        last_level;   // D+ at the previous sample
    reg [2:0]  zeros;        // SYNC zeros seen; also idle samples in R_ABORT
    reg [2:0]  ones;
    reg [2:0]  nbits;
    reg [6:0]  sh;
    reg [7:0]  hold;         // last whole byte, pushed once we know if it is last
    reg [1:0]  nbytes;       // saturates at 3
    reg [1:0]  kind;         // PID[1:0]: 01 token, 11 data, 10 handshake
    reg        pid_ok;
    reg        crc_ok;       // residual was right at the last byte boundary
    reg [15:0] crc;

    wire edge_seen = (dp != dp_prev);
    // the edge resets the phase; sample one third of the way round = mid-bit
    wire sample    = !edge_seen && (acc >= 7'd47) && (acc < 7'd50);

    wire se0 = ~dp & ~dm;
    wire j   = ~dp &  dm;

    wire bit_in = (dp == last_level);       // NRZI: no change = 1
    wire [7:0] byte_in = {bit_in, sh};

    wire [15:0] poly     = kind[1] ? 16'hA001 : 16'h0014;
    wire [15:0] crc_next = (crc >> 1) ^ ((crc[0] ^ bit_in) ? poly : 16'h0000);
    wire [15:0] residual = kind[1] ? 16'hB001 : 16'h0006;

    assign active = (state != R_IDLE);

    // what the finished packet must satisfy
    reg  too_long;                           // more than 3 bytes seen
    wire has_crc = kind[0];
    wire len_ok  = (kind == 2'b01) ? (nbytes == 2'd3 && !too_long) :   // token
                   (kind == 2'b11) ? (nbytes == 2'd3) :                // data
                   (nbytes == 2'd1);                                   // handshake

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= R_IDLE;
            acc        <= 7'd0;
            dp_prev    <= 1'b0;
            last_level <= 1'b0;
            zeros      <= 3'd0;
            ones       <= 3'd0;
            nbits      <= 3'd0;
            sh         <= 7'd0;
            hold       <= 8'd0;
            nbytes     <= 2'd0;
            too_long   <= 1'b0;
            kind       <= 2'd0;
            pid_ok     <= 1'b0;
            crc_ok     <= 1'b0;
            crc        <= 16'd0;
            rx_data    <= 9'd0;
            rx_push    <= 1'b0;
            pkt_ok     <= 1'b0;
            crc_err    <= 1'b0;
            stuff_err  <= 1'b0;
            pid_err    <= 1'b0;
            pkt_start  <= 1'b0;
        end else begin
            rx_push   <= 1'b0;
            pkt_start <= 1'b0;
            dp_prev   <= dp;

            if (edge_seen)          acc <= 7'd0;
            else if (acc >= 7'd97)  acc <= acc - 7'd97;
            else                    acc <= acc + 7'd3;

            if (!enable) begin
                state <= R_IDLE;
            end else begin
                case (state)
                    R_IDLE: begin
                        last_level <= 1'b0;              // line was J
                        zeros      <= 3'd0;
                        if (edge_seen && dp) state <= R_SYNC;   // J to K
                    end

                    R_SYNC: if (sample) begin
                        last_level <= dp;
                        if (se0) begin
                            state <= R_IDLE;
                        end else if (!bit_in) begin
                            if (zeros != 3'd7) zeros <= zeros + 3'd1;
                        end else if (zeros >= 3'd3) begin  // the final KK of SYNC
                            state     <= R_DATA;
                            ones      <= 3'd1;
                            nbits     <= 3'd0;
                            nbytes    <= 2'd0;
                            too_long  <= 1'b0;
                            kind      <= 2'd0;
                            pid_ok    <= 1'b0;
                            crc_ok    <= 1'b0;
                            pkt_ok    <= 1'b0;
                            crc_err   <= 1'b0;
                            stuff_err <= 1'b0;
                            pid_err   <= 1'b0;
                            pkt_start <= 1'b1;
                        end else begin
                            state <= R_IDLE;             // noise
                        end
                    end

                    R_DATA: if (sample) begin
                        if (se0) begin
                            state <= R_EOP;
                        end else begin
                            last_level <= dp;
                            if (ones == 3'd6) begin      // must be a stuffed 0
                                ones <= 3'd0;
                                if (bit_in) begin
                                    stuff_err <= 1'b1;
                                    state     <= R_ABORT;
                                    zeros     <= 3'd0;
                                end
                            end else begin
                                ones  <= bit_in ? ones + 3'd1 : 3'd0;
                                sh    <= byte_in[7:1];
                                nbits <= nbits + 3'd1;
                                if (nbytes != 2'd0) crc <= crc_next;
                                if (nbits == 3'd7) begin
                                    if (nbytes != 2'd0) begin
                                        rx_data <= {1'b0, hold};
                                        rx_push <= 1'b1;
                                        crc_ok  <= (crc_next == residual);
                                    end else begin
                                        kind   <= byte_in[1:0];
                                        pid_ok <= (byte_in[3:0] == ~byte_in[7:4]) &&
                                                  (byte_in[1:0] != 2'b00);
                                        crc    <= byte_in[1] ? 16'hFFFF : 16'h001F;
                                    end
                                    hold <= byte_in;
                                    if (nbytes == 2'd3) too_long <= 1'b1;
                                    else                nbytes   <= nbytes + 2'd1;
                                end
                            end
                        end
                    end

                    R_EOP: if (sample && !se0) begin
                        if (nbytes != 2'd0) begin
                            rx_data <= {1'b1, hold};
                            rx_push <= 1'b1;
                        end
                        pid_err <= !pid_ok;
                        crc_err <= pid_ok && has_crc && !crc_ok;
                        pkt_ok  <= pid_ok && len_ok && (!has_crc || crc_ok) &&
                                   (nbits <= 3'd1);      // one dribble bit allowed
                        state   <= R_IDLE;
                    end

                    R_ABORT: if (sample) begin           // wait for a quiet bus
                        if (j) begin
                            if (zeros == 3'd7) state <= R_IDLE;
                            zeros <= zeros + 3'd1;
                        end else begin
                            zeros <= 3'd0;
                        end
                    end

                    default: state <= R_IDLE;
                endcase
            end
        end
    end

endmodule
