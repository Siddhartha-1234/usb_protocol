/*
 * Copyright (c) 2026 Siddhartha
 * SPDX-License-Identifier: Apache-2.0
 *
 * Low-speed USB packet transceiver with 16-byte transmit and receive FIFOs.
 * It sends and receives packets; it does not do enumeration.
 *
 *   ui_in    byte to queue (PUSH)
 *   uo_out   oldest received byte (SEL=0), or the status byte (SEL=1)
 *   uio[0]   D+        uio[1]  D-
 *   uio[2]   PUSH      uio[3]  POP      uio[4] GO      uio[5] SEL
 *   uio[6]   TX_BUSY (output)           uio[7] RX_AVAIL (output)
 */
`default_nettype none

module tt_um_SiddMadeUp_usb (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,      // always 1 when powered, so you can ignore it
    input  wire       clk,      // clock (50 MHz)
    input  wire       rst_n     // active-low reset
);

    // ---- two flip-flops on every input that comes from outside ----
    reg [5:0] uio_meta, uio_sync;
    reg [2:0] strobe_prev;      // PUSH, POP, GO

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uio_meta    <= 6'b000010;   // idle J: D- high
            uio_sync    <= 6'b000010;
            strobe_prev <= 3'b000;
        end else begin
            uio_meta    <= uio_in[5:0];
            uio_sync    <= uio_meta;
            strobe_prev <= uio_sync[4:2];
        end
    end

    wire push_rise = uio_sync[2] & ~strobe_prev[0];
    wire pop_rise  = uio_sync[3] & ~strobe_prev[1];
    wire go_rise   = uio_sync[4] & ~strobe_prev[2];
    wire sel       = uio_sync[5];

    // ---- transmit ----
    wire [7:0] tx_data;
    wire       tx_empty, tx_full, tx_pop;
    wire       tx_dp, tx_dm, tx_drive, tx_busy;
    wire       rx_active;

    fifo #(.W(8), .DEPTH_LOG2(4)) u_tx_fifo (
        .clk (clk), .rst_n (rst_n),
        .push (push_rise), .din (ui_in),
        .pop (tx_pop), .dout (tx_data),
        .empty (tx_empty), .full (tx_full)
    );

    usb_tx u_tx (
        .clk (clk), .rst_n (rst_n),
        .start (go_rise & ~rx_active),
        .tx_data (tx_data), .tx_empty (tx_empty), .tx_pop (tx_pop),
        .dp (tx_dp), .dm (tx_dm), .drive (tx_drive), .busy (tx_busy)
    );

    // ---- receive ----
    wire [8:0] rx_data, rx_head;
    wire       rx_push, rx_empty, rx_full;
    wire       pkt_ok, crc_err, stuff_err, pid_err, pkt_start;

    usb_rx u_rx (
        .clk (clk), .rst_n (rst_n),
        .enable (~tx_busy),
        .dp (uio_sync[0]), .dm (uio_sync[1]),
        .rx_data (rx_data), .rx_push (rx_push),
        .pkt_ok (pkt_ok), .crc_err (crc_err), .stuff_err (stuff_err),
        .pid_err (pid_err), .pkt_start (pkt_start), .active (rx_active)
    );

    // bit 8 of each entry marks the last byte of a packet
    fifo #(.W(9), .DEPTH_LOG2(4)) u_rx_fifo (
        .clk (clk), .rst_n (rst_n),
        .push (rx_push), .din (rx_data),
        .pop (pop_rise), .dout (rx_head),
        .empty (rx_empty), .full (rx_full)
    );

    reg rx_overflow;            // a received byte was dropped
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                  rx_overflow <= 1'b0;
        else if (rx_push && rx_full) rx_overflow <= 1'b1;
        else if (pkt_start)          rx_overflow <= 1'b0;
    end

    // ---- pins ----
    assign uio_out = {~rx_empty, tx_busy, 4'b0000, tx_dm, tx_dp};
    assign uio_oe  = {2'b11, 4'b0000, tx_drive, tx_drive};

    wire [7:0] status = {rx_overflow, pid_err, stuff_err, crc_err, pkt_ok,
                         ~rx_empty & rx_head[8], ~rx_empty, tx_busy};

    assign uo_out = sel ? status : (rx_empty ? 8'h00 : rx_head[7:0]);

    wire _unused = &{ena, uio_in[7:6], tx_full, 1'b0};

endmodule
