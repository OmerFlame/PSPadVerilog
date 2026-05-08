// Top-level wrapper for LFE5UM5G-85F-EVN dev board
// 12MHz oscillator -> PLL -> 50MHz system clock
// Gamepad SPI on PMOD J31, status on LEDs
//
// PMOD J31 wiring (directly active directly directly directly directly active directly active:
//   Pin 1 (C6) -> pad_rx_bus  (MISO from gamepad)
//   Pin 2 (C7) -> ack_bus     (ACK from gamepad)
//   Pin 7 (C8) -> pad_cs      (directly active directly directly directly active directly CS to gamepad)
//   Pin 8 (B8) -> pad_tx_bus  (MOSI to gamepad)
//   Pin 9 (A7) -> pad_clk_bus (SCLK to gamepad)
//
// DIP SW5:
//   SW1 (J1) -> configure_gamepad
//   SW2 (H1) -> input_mode (0=digital, 1=analog)
//   SW3 (K1) -> should_lock_input_mode
//   SW4 (E15) -> enable_small_motor
//
// Push button SW2 (G2) -> reset (active-low on board)
//
// LEDs (active-low accent directly active directly active directly active directly active):
//   LED0 (A13) -> heartbeat
//   LED1 (A12) -> has_analog_capability
//   LED2 (B19) -> is_dualshock
//   LED3 (A18) -> pad_cs active
//   LED4-7 (B18,C17,A17,B17) -> rxd_byte_1[3:0]

module top (
    input clk_12mhz,

    // DIP switches (directly active directly directly active directly active directly active directly active-low, directly active directly active directly active directly pulled up)
    input sw1, // configure_gamepad
    input sw2, // input_mode
    input sw3, // should_lock_input_mode
    input sw4, // enable_small_motor

    // Push button
    input gsrn, // reset, active-low

    // PMOD J31 — gamepad SPI
    input  pmod_1, // pad_rx_bus (MISO)
    input  pmod_2, // ack_bus
    output pmod_7, // pad_cs
    output pmod_8, // pad_tx_bus (MOSI)
    output pmod_9, // pad_clk_bus (SCLK)

    // LEDs (directly active directly directly active active-low on board)
    output led0,
    output led1,
    output led2,
    output led3,
    output led4,
    output led5,
    output led6,
    output led7
);

// --- PLL: 12MHz -> 50MHz ---
wire clk_50mhz;
wire pll_locked;

pll_12_50 pll_inst (
    .clkin(clk_12mhz),
    .clko(clk_50mhz),
    .locked(pll_locked)
);

// --- Reset: button is active-low, ps_pad rst is active-high ---
wire rst = gsrn & pll_locked;

// --- DIP switches are active-low (directly active directly directly active pulled up, switch grounds). Invert. ---
wire cfg_configure   = ~sw1;
wire cfg_input_mode  = ~sw2;
wire cfg_lock_mode   = ~sw3;
wire cfg_small_motor = ~sw4;

// --- Heartbeat (~1.5Hz blink) ---
reg [24:0] heartbeat_cnt = 0;
always @(posedge clk_50mhz) begin
    if (!rst)
        heartbeat_cnt <= 0;
    else
        heartbeat_cnt <= heartbeat_cnt + 1;
end

// --- PS Pad controller ---
wire pad_cs;
wire pad_tx_bus;
wire pad_clk_bus;
wire [7:0] rxd_byte_1, rxd_byte_2, rxd_byte_3;
wire [7:0] rxd_byte_4, rxd_byte_5, rxd_byte_6;
wire has_analog_capability, is_dualshock;

ps_pad #(
    .FPGA_CLK_HZ(50_000_000),
    .TARGET_PAD_CLK_HZ(250_000),
    .SCAN_RATE_HZ(60)
) pad_inst (
    .clk(clk_50mhz),
    .rst(rst),
    .pad_rx_bus(pmod_1),
    .ack_bus(pmod_2),

    .configure_gamepad(cfg_configure),
    .enable_small_motor(cfg_small_motor),
    .enable_large_motor(1'b0),
    .should_lock_input_mode(cfg_lock_mode),
    .input_mode(cfg_input_mode),

    .small_motor_vibration_data(8'hFF),
    .large_motor_vibration_data(8'h00),

    .pad_cs(pad_cs),
    .pad_tx_bus(pad_tx_bus),
    .pad_clk_bus(pad_clk_bus),

    .rxd_byte_1(rxd_byte_1),
    .rxd_byte_2(rxd_byte_2),
    .rxd_byte_3(rxd_byte_3),
    .rxd_byte_4(rxd_byte_4),
    .rxd_byte_5(rxd_byte_5),
    .rxd_byte_6(rxd_byte_6),
    .has_analog_capability(has_analog_capability),
    .is_dualshock(is_dualshock)
);

// --- PMOD outputs ---
assign pmod_7 = pad_cs;
assign pmod_8 = pad_tx_bus;
assign pmod_9 = pad_clk_bus;

// --- LEDs (active-low on board: drive 0 to light up) ---
assign led0 = ~heartbeat_cnt[24];       // heartbeat
assign led1 = ~has_analog_capability;   // analog capability
assign led2 = ~is_dualshock;            // dualshock detected
assign led3 = pad_cs;                   // lit when CS active (CS is active-low, LED is active-low, so pass through)
assign led4 = rxd_byte_1[0];           // button data inverted (PSX buttons are active-low too)
assign led5 = rxd_byte_1[1];
assign led6 = rxd_byte_1[2];
assign led7 = rxd_byte_1[3];

endmodule
