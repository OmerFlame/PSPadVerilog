`timescale 1ns / 1ps

module tb_psx;
    reg clk = 0;
    reg rst = 0;

    always #10 clk = ~clk; // 50 MHz

    wire psCLK, psSEL, psTXD, psRXD, psACK;

    wire [7:0] rxd_byte_1; // received data byte 1
    wire [7:0] rxd_byte_2; // received data byte 2
    wire [7:0] rxd_byte_3; // received data byte 3
    wire [7:0] rxd_byte_4; // received data byte 4
    wire [7:0] rxd_byte_5; // received data byte 5
    wire [7:0] rxd_byte_6; // received data byte 6

    wire has_analog_capability;
    wire is_dualshock;

    // your module
    ps_pad #(
        .FPGA_CLK_HZ(50_000_000),
        .TARGET_PAD_CLK_HZ(250_000),
        .SCAN_RATE_HZ(60)
    ) uut (
        .clk(clk),
        .rst(rst),
        .pad_rx_bus(psRXD),
        .ack_bus(psACK),
        .configure_gamepad(0),
        .enable_small_motor(1),
        .enable_large_motor(1),
        .should_lock_input_mode(0),
        .input_mode(1),
        .small_motor_vibration_data(8'b10101010),
        .large_motor_vibration_data(8'b01010101),
        .pad_cs(psSEL),
        .pad_tx_bus(psTXD),
        .pad_clk_bus(psCLK),
        .rxd_byte_1(rxd_byte_1),
        .rxd_byte_2(rxd_byte_2),
        .rxd_byte_3(rxd_byte_3),
        .rxd_byte_4(rxd_byte_4),
        .rxd_byte_5(rxd_byte_5),
        .rxd_byte_6(rxd_byte_6),
        .has_analog_capability(has_analog_capability),
        .is_dualshock(is_dualshock)
    );

    // simulated controller
    psx_controller_sim controller (
        .sel(psSEL),
        .sclk(psCLK),
        .cmd(psTXD),
        .data(psRXD),
        .ack(psACK)
    );

    initial begin
        $dumpfile("psx.vcd");
        $dumpvars(0, tb_psx);
        rst = 0;
        #10000 rst = 1;
        #100000000 $finish; // run long enough for a few polls
    end
endmodule