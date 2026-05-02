module ps_pad #(
    parameter FPGA_CLK_HZ = 50_000_000, // FPGA clock speed parameter
    parameter TARGET_PAD_CLK_HZ = 250_000, // Target gamepad clock speed,
    parameter SCAN_RATE_HZ = 60 // how often to poll the controller for input data
) (
    // PHYSICAL INPUTS
    input clk, // Main FPGA fabric clock
    input rst, // Main reset signal
    input pad_rx_bus, // Gamepad receive (MISO) bus
    input ack_bus, // Gamepad ACK signal bus

    // DATA BUS INPUTS
    input configure_gamepad, // whether or not to configure the controller immediately at module initialization. set this at invocation.
    input enable_small_motor, // whether or not to enable the small motor in the gamepad. set this at invocation.
    input enable_large_motor, // whether or not the enable the large motor in the gamepad. set this at invocation.
    input should_lock_input_mode, // whether the controller's input mode should be locked or not. set this at invocation.
    input input_mode, // whether the controller should work in digital mode or analog mode. 0 = digital mode, 1 = analog mode. set this at invocation.

    input [7:0] small_motor_vibration_data, // vibration data byte for small motor. update this value live.
    input [7:0] large_motor_vibration_data, // vibration data byte for large motor. update this value live.

    // PHYSICAL OUTPUTS
    output pad_cs, // Gamepad CS bus
    output pad_tx_bus, // Gamepad transmit (MOSI) bus
    output pad_clk_bus, // Gamepad clock (SCLK) bus

    // DATA BUS OUTPUTS
    output reg [7:0] rxd_byte_1, // received data byte 1
    output reg [7:0] rxd_byte_2, // received data byte 2
    output reg [7:0] rxd_byte_3, // received data byte 3
    output reg [7:0] rxd_byte_4, // received data byte 4
    output reg [7:0] rxd_byte_5, // received data byte 5
    output reg [7:0] rxd_byte_6, // received data byte 6
    output has_analog_capability,
    output is_dualshock
);

reg should_generate_pad_clk = 0;

reg should_prepare_tx_byte;
reg [3:0] global_byte_counter = 0;
wire [7:0] current_rxd_byte;
wire [7:0] current_txd_byte;
wire transceiver_data_ready;

reg begin_transaction = 0;

reg ack_detected;
reg nack = 1;

// poll tick generator
localparam POLL_DIVIDER = (FPGA_CLK_HZ / SCAN_RATE_HZ);

reg [$clog2(POLL_DIVIDER + 1) - 1:0] poll_counter = 0;
wire poll_tick = (poll_counter == POLL_DIVIDER - 1);

always @(posedge clk) begin
    if (!rst || poll_tick) begin
        poll_counter <= 0;
    end else begin
        poll_counter <= poll_counter + 1;
    end
end

command_state_machine cmd_state_machine(
    .clk(clk),
    .rst(rst && nack),

    .should_configure(configure_gamepad),
    .should_prepare_byte(should_prepare_tx_byte),

    .byte_counter(global_byte_counter),

    .should_enable_small_motor(enable_small_motor),
    .should_enable_large_motor(enable_large_motor),

    .small_motor_vibration_data(small_motor_vibration_data),
    .large_motor_vibration_data(large_motor_vibration_data),
    .should_lock_input_mode(should_lock_input_mode),
    .controller_input_mode(input_mode),
    .rxd_byte(current_rxd_byte),

    .txd_byte(current_txd_byte),
    .has_analog_capability(has_analog_capability),
    .is_dualshock(is_dualshock)
);

transceiver #(
    .FPGA_CLK_HZ(FPGA_CLK_HZ),
    .TARGET_PAD_CLK_HZ(TARGET_PAD_CLK_HZ)
) pad_transceiver (
    .clk(clk),
    .rst(rst && nack),
    .pad_rx_bus(pad_rx_bus),
    .should_send(begin_transaction),
    .txd_byte(current_txd_byte),
    .current_byte_number(global_byte_counter),
    .pad_cs(pad_cs),
    .pad_tx_bus(pad_tx_bus),
    .pad_clk(pad_clk_bus),
    .rxd_byte(current_rxd_byte),
    .data_ready(transceiver_data_ready)
);

// Poll loop
reg prepared_byte = 0;
reg sent_byte = 0;
reg received_ack = 0;

localparam ACK_TIMEOUT_TICKS = FPGA_CLK_HZ / 10_000; // 100µs
reg [$clog2(ACK_TIMEOUT_TICKS + 1) - 1:0] pad_ack_timeout_counter = 0;
reg ack_prev = 1;

wire ack_falling_edge = ack_prev && !ack_bus; // ACK line idles high, pulses low.

wire ack_tick = (pad_ack_timeout_counter == ACK_TIMEOUT_TICKS);

reg [2:0] poll_state = 3'b00;
localparam POLL_STATE_IDLE = 3'b000;
localparam POLL_STATE_REQUEST_BYTE = 3'b001;
localparam POLL_STATE_TRANSCEIVE = 3'b010;
localparam POLL_STATE_WAIT_FOR_DATA = 3'b011;
localparam POLL_STATE_STORE_BYTE = 3'b100;
localparam POLL_STATE_WAIT_FOR_ACK = 3'b101;

always @(posedge clk) begin
    begin_transaction <= 0;
    should_prepare_tx_byte <= 0;
    nack <= 1;

    if (poll_tick) begin
        poll_state <= POLL_STATE_REQUEST_BYTE;
    end else begin
        case (poll_state)
            POLL_STATE_REQUEST_BYTE: begin
                should_prepare_tx_byte <= 1;
                poll_state <= POLL_STATE_TRANSCEIVE;
            end

            POLL_STATE_TRANSCEIVE: begin
                begin_transaction <= 1;
                poll_state <= POLL_STATE_WAIT_FOR_DATA;
            end

            POLL_STATE_WAIT_FOR_DATA: begin
                if (transceiver_data_ready) begin
                    poll_state <= POLL_STATE_STORE_BYTE;
                end
            end

            POLL_STATE_STORE_BYTE: begin
                // this sucks
                case (global_byte_counter)
                    3: rxd_byte_1 <= current_rxd_byte;
                    4: rxd_byte_2 <= current_rxd_byte;
                    5: rxd_byte_3 <= current_rxd_byte;
                    6: rxd_byte_4 <= current_rxd_byte;
                    7: rxd_byte_5 <= current_rxd_byte;
                    8: rxd_byte_6 <= current_rxd_byte;
                    default:;
                endcase

                poll_state <= POLL_STATE_WAIT_FOR_ACK;
            end

            POLL_STATE_WAIT_FOR_ACK: begin
                // we'll give a safe 100-microsecond watchdog for ACK/NACK.

                if (global_byte_counter < 8) begin // we only wait for ACK/NACK when we're still not on the last byte.
                    if (ack_detected) begin
                        pad_ack_timeout_counter <= 0;
                        global_byte_counter <= global_byte_counter + 1;
                        poll_state <= POLL_STATE_REQUEST_BYTE; // if we're still not on the last byte, we need to prepare another one and transceive!
                    end else begin
                        if (ack_tick) begin // TIMEOUT: pull NACK signal line low, restart everything.
                            pad_ack_timeout_counter <= 0;
                            nack <= 0;
                            global_byte_counter <= 0;
                            rxd_byte_1 <= 0;
                            rxd_byte_2 <= 0;
                            rxd_byte_3 <= 0;
                            rxd_byte_4 <= 0;
                            rxd_byte_5 <= 0;
                            rxd_byte_6 <= 0;
                        end else begin
                            pad_ack_timeout_counter <= pad_ack_timeout_counter + 1;
                        end
                    end
                end else begin
                    poll_state <= POLL_STATE_IDLE;
                    global_byte_counter <= 0;
                end
            end

            default:;
        endcase
    end
end

// ACK acquisition and latching
always @(posedge clk) begin
    if (!rst) begin
        ack_detected <= 0;
        ack_prev <= 1;
    end else begin
        ack_prev <= ack_bus;

        if (ack_prev && !ack_bus) begin
            ack_detected <= 1;
        end

        // clear the latch when the poll state machine consumes it
        if (poll_state == POLL_STATE_WAIT_FOR_ACK && ack_detected) begin
            ack_detected <= 0;
        end
    end
end

endmodule

// The module that takes care of assigning the data inside the byte to transmit.
module command_state_machine (
    // PHYSICAL INPUTS
    input clk, // Main FPGA fabric clock
    input rst, // Main reset line

    // LOGIC ENABLE INPUTS
    input should_configure, // whether or not to configure the controller at module init
    input should_prepare_byte, // signal to start preparing the byte to be sent

    input [3:0] byte_counter, // the current byte in the full message that needs to be assigned

    // GAMEPAD CONFIG INPUTS
    input should_enable_small_motor, // whether to enable the small vibration motor
    input should_enable_large_motor, // whether to enable the large vibration motor
    input should_lock_input_mode, // whether to lock the controller to the mode set in controller_input_mode
    input controller_input_mode, // whether to set the controller to digital/analog. 0 = digital, 1 = analog.

    // DATA BUS INPUTS
    input [7:0] small_motor_vibration_data, // vibration data byte for small motor
    input [7:0] large_motor_vibration_data, // vibration data byte for large motor
    input [7:0] rxd_byte, // the currently received byte from the controller

    // DATA BUS OUTPUTS
    output reg [7:0] txd_byte, // the data to be transmitted down to the controller
    output reg has_analog_capability, // whether the connected controller reports analog values
    output reg is_dualshock // whether the connected controller is a DualShock controller
);

reg already_configured = 0;

reg [2:0] config_mode_state = 3'b000;
localparam CONFIG_MODE_ENTER = 3'b000;
localparam CONFIG_MODE_QUERY_MODEL_AND_MODE = 3'b001;
localparam CONFIG_MODE_SET_MODE_AND_LOCK = 3'b010;
localparam CONFIG_MODE_SET_VIBRATION = 3'b011;
localparam CONFIG_MODE_EXIT_CONFIG = 3'b100;
localparam CONFIG_MODE_CONFIGURED = 3'b110;

// this logic block sets the has_analog_capability flag based on the RX byte from the LAST byte transmission
always @(posedge clk) begin
    if (!rst) begin
        has_analog_capability <= 0;
    end else if (byte_counter == 2) begin
        case (rxd_byte)
            8'h23: has_analog_capability <= 1; // NegCon racing twist controller
            8'h41: has_analog_capability <= 0; // Standard digital pad
            8'h53: has_analog_capability <= 1; // Analog flight joystick
            8'h73: has_analog_capability <= 1; // Dualshock in analog mode
            8'hE3: has_analog_capability <= 1; // Jogcon (dial controller)
            //8'hF3: has_analog_capability <= 1; // Config mode response
            default: has_analog_capability <= 0;
        endcase
    end
end

always @(posedge clk) begin
    // if the reset line is pulled low, we need to reset our configuration state machine.
    if (!rst) begin
        already_configured <= should_configure ? 0 : 1;
        config_mode_state <= should_configure ? CONFIG_MODE_ENTER : CONFIG_MODE_CONFIGURED;
        txd_byte <= 8'h00;
        is_dualshock <= 0;
    end else if (already_configured) begin
        if (should_prepare_byte) begin
            case (byte_counter) 
                0: txd_byte <= 8'h01;
                1: txd_byte <= 8'h42;
                2: txd_byte <= 8'h00;
                3: txd_byte <= should_enable_small_motor ? small_motor_vibration_data : 8'h00;
                4: txd_byte <= should_enable_large_motor ? large_motor_vibration_data : 8'h00;
                8: begin
                    txd_byte <= 8'h00;
                end
                default: txd_byte <= 8'h00;
            endcase
        end
    end else if (!already_configured) begin
        if (should_prepare_byte) begin
            case (config_mode_state)
                CONFIG_MODE_ENTER: begin // here, we enter config mode.
                    case (byte_counter)
                        0: txd_byte <= 8'h01; // begin transaction
                        1: txd_byte <= 8'h43; // command to enter/exit config mode
                        2: txd_byte <= 8'h00; // protocol overhead
                        3: txd_byte <= 8'h01; // enter config mode!
                        8: begin
                            config_mode_state <= CONFIG_MODE_QUERY_MODEL_AND_MODE; // advance 1 config state at the end of the transaction
                            txd_byte <= 8'h00; // TX byte 8 should be zero
                        end
                        default: txd_byte <= 8'h00; // the rest is zero-padded, so no reason to check for the case
                    endcase
                end

                CONFIG_MODE_QUERY_MODEL_AND_MODE: begin
                    case (byte_counter)
                        0: txd_byte <= 8'h01; // begin transaction
                        1: txd_byte <= 8'h45; // get controller type
                        2: txd_byte <= 8'h00; // protocol overhead
                        4: begin
                            // at byte 4, the last byte that we RECEIVED from the connected controller is a byte that describes the controller's type.
                            // the reported type can be 1 of 2 things:
                            //
                            // 0x01: PSX/Analog Pad
                            // 0x03: DualShock
                            //
                            // we wish to properly report if the connected controller is a DualShock or something else.
                            
                            is_dualshock <= rxd_byte == 8'h03 ? 1 : 0;
                            txd_byte <= 8'h00;
                        end
                        8: begin
                            config_mode_state <= CONFIG_MODE_SET_MODE_AND_LOCK; // advance 1 config state at the end of the transaction
                            txd_byte <= 8'h00;
                            //prepare <= 0; // lower the "prepare" flag to stop the state machine from continuing any further
                        end
                        default: txd_byte <= 8'h00; // the rest is zero-padded, so no reason to check for the case
                    endcase
                end

                CONFIG_MODE_SET_MODE_AND_LOCK: begin
                    case (byte_counter)
                        0: txd_byte <= 8'h01; // begin transaction
                        1: txd_byte <= 8'h44; // set input mode and lock status
                        2: txd_byte <= 8'h00; // protocol overhead
                        3: txd_byte <= controller_input_mode; // set it to the requested input mode
                        4: txd_byte <= should_lock_input_mode ? 8'h03 : 8'h00; // set it to the requested lock mode
                        8: begin
                            config_mode_state <= CONFIG_MODE_SET_VIBRATION; // advance 1 config state at the end of the transaction
                            txd_byte <= 8'h00; // TX byte 8 should be zero
                            //prepare <= 0; // lower the "prepare" flag to stop the state machine from continuing any further
                        end
                        default: txd_byte <= 8'h00; // the rest is zero-padded, so no reason to check for the case
                    endcase
                end

                CONFIG_MODE_SET_VIBRATION: begin
                    case (byte_counter)
                        0: txd_byte <= 8'h01; // begin transaction
                        1: txd_byte <= 8'h4D; // set vibration
                        2: txd_byte <= 8'h00; // protocol overhead
                        3: txd_byte <= should_enable_small_motor ? 8'h00 : 8'hFF; // if the small motor should not be enabled, send 0xFF to signal that nothing should be mapped to this byte offset
                        4: txd_byte <= should_enable_large_motor ? 8'h01 : 8'hFF; // if the large motor should not be enabled, send 0xFF to signal that nothing should be mapped to this byte offset
                        8: begin
                            config_mode_state <= CONFIG_MODE_EXIT_CONFIG; // advance 1 config state at the end of the transaction
                            txd_byte <= 8'hFF; // TX byte 8 should be 0xFF to ensure that nothing should be mapped to this byte offset
                            //prepare <= 0; // lower the "prepare" flag to stop the state machine from continuing any further
                        end
                        default: txd_byte <= 8'hFF; // the rest is padded with 0xFF, so no reason to check for the case
                    endcase
                end

                CONFIG_MODE_EXIT_CONFIG: begin
                    case (byte_counter)
                        0: txd_byte <= 8'h01; // begin transaction
                        1: txd_byte <= 8'h43; // command to enter/exit config mode
                        2: txd_byte <= 8'h00; // protocol overhead
                        3: txd_byte <= 8'h00; // exit config mode!
                        8: begin
                            config_mode_state <= CONFIG_MODE_CONFIGURED; // advance 1 config state at the end of the transaction
                            already_configured <= 1; // we finished configuring! raise the flag.
                            txd_byte <= 8'h00; // TX byte should be zero
                            //prepare <= 0; // lower the "prepare" flag to stop the state machine from continuing any further
                        end
                        default: txd_byte <= 8'h00; // the rest is zero-padded, so no reason to check for the case
                    endcase
                end
                default:;
            endcase
        end
    end
end
    
endmodule

module ps_pad_clkgen #(
    parameter FPGA_CLK_HZ = 50_000_000, // FPGA clock speed parameter
    parameter TARGET_PAD_CLK_HZ = 250_000 // Target gamepad clock speed,
) (
    input clk, //FPGA fabric clock
    input should_generate, // if equals to 1, the clock will be generated.
    output reg sclk // the output clock wire
);

localparam PAD_DIVIDER = (FPGA_CLK_HZ / (2 * TARGET_PAD_CLK_HZ)) - 1; // calculates how many FPGA clock cycles we need to count

reg [$clog2(PAD_DIVIDER + 1) - 1:0] pad_clk_counter = 0;
wire pad_clk_tick = (pad_clk_counter == PAD_DIVIDER);

always @(posedge clk) begin
    if (should_generate) begin
        if (pad_clk_tick) begin
            sclk <= ~sclk;
            pad_clk_counter <= 0;
        end else begin
            pad_clk_counter <= pad_clk_counter + 1;
        end
    end else begin
        pad_clk_counter <= 0;
        sclk <= 1; // since this is SPI mode 3, the clock idles high.
    end
end

endmodule;

module transceiver #(
    parameter FPGA_CLK_HZ = 50_000_000, // FPGA clock speed parameter
    parameter TARGET_PAD_CLK_HZ = 250_000 // Target gamepad clock speed,
) (
    // PHYSICAL INPUTS
    input clk, // FPGA fabric clock
    input rst, // main reset line
    input pad_rx_bus, // the physical gamepad's RX (MISO) line

    // DATA BUS INPUTS
    input should_send,
    input [7:0] txd_byte, // the byte to send to the controller
    input [3:0] current_byte_number, // the current byte we're on

    // PHYSICAL OUTPUTS
    output reg pad_cs, // the physical gamepad's CS line
    output reg pad_tx_bus, // the physical gamepad's TX (MOSI) line
    output pad_clk, // gamepad clock

    // DATA BUS OUTPUTS
    output reg [7:0] rxd_byte,
    output reg data_ready
);

//reg sending = 0;
reg [3:0] bits_received = 0;
reg sclk_prev = 1; // default this to 1 because the clock is resting high when the bus is idle.
reg [7:0] tx_shift_reg;

wire sclk_falling = (sclk_prev == 1 && pad_clk == 0);
wire sclk_rising = (sclk_prev == 0 && pad_clk == 1);

/*always @(posedge clk) begin
    if (should_send) begin
        tx_shift_reg <= txd_byte; // set the shift register to the current byte we're supposed to send.
        sending <= 1;
    end
end

// this logic block ensures that the SPI bus's chip select line always reflects the transmitter's current state.
always @(posedge clk) begin
    if (current_byte_number == 7 && bits_received == 7) begin
        pad_cs <= 1; // terminate the transaction after the last bit on the last byte
    end else if (current_byte_number == 0 && bits_received == 0 && sending) begin
        pad_cs <= 0;
    end
end*/

ps_pad_clkgen #(.FPGA_CLK_HZ(FPGA_CLK_HZ), .TARGET_PAD_CLK_HZ(TARGET_PAD_CLK_HZ)) clkgen (
    .clk(clk),
    .should_generate(~pad_cs && bits_received < 8),
    .sclk(pad_clk)
);

// CONTEXT: we're in SPI mode 3, meaning bits are shifted out on the falling edge. the controller operates at LSB first mode.
always @(posedge clk) begin
    data_ready <= 0; // data_ready is a pulse, so have it at logical 1 for only 1 clock cycle then turn it off.

    if (!rst) begin
        pad_tx_bus <= 1;
        tx_shift_reg <= 0;
        bits_received <= 0;
        pad_cs <= 1;
        rxd_byte <= 0;
    end else begin
        if (!pad_cs && bits_received < 8) begin
            if (sclk_falling) begin
                pad_tx_bus <= tx_shift_reg[0];
                tx_shift_reg <= tx_shift_reg >> 1;
            end else if (sclk_rising) begin
                rxd_byte <= {pad_rx_bus, rxd_byte[7:1]};
                bits_received <= bits_received + 1;
            end
        end else if (bits_received == 8) begin
            data_ready <= 1;
            bits_received <= 9; // just do this so that this block only runs once per byte transfer

            if (current_byte_number == 8) begin
                pad_cs <= 1;
            end
        end else begin
            if (should_send) begin
                tx_shift_reg <= txd_byte;
                pad_cs <= 0;
                bits_received <= 0;
                rxd_byte <= 0;
            end
        end        
    end
end

always @(posedge clk) begin
    sclk_prev <= pad_clk;
end
    
endmodule