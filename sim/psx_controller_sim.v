module psx_controller_sim (
    input wire sel,
    input wire sclk,
    input wire cmd,
    output reg data,
    output reg ack
);
    reg [7:0] response [0:8];
    reg [2:0] bit_cnt;
    reg [3:0] byte_cnt;
    reg [7:0] cmd_byte;

    initial begin
        response[0] = 8'hFF;  // header
        response[1] = 8'h73;  // analog ID
        response[2] = 8'h5A;  // ready
        response[3] = 8'hFF;  // buttons 1
        response[4] = 8'hFF;  // buttons 2
        response[5] = 8'h80;  // RX center
        response[6] = 8'h80;  // RY center
        response[7] = 8'h80;  // LX center
        response[8] = 8'h80;  // LY center
        ack = 1;
        data = 1;
    end

    // shift out response on falling edge
    always @(negedge sclk or posedge sel) begin
        if (sel) begin
            bit_cnt <= 0;
            byte_cnt <= 0;
            data <= 1;
        end else begin
            data <= response[byte_cnt][bit_cnt];
            bit_cnt <= bit_cnt + 1;
        end
    end

    // capture command on rising edge
    always @(posedge sclk) begin
        if (!sel) begin
            cmd_byte[bit_cnt] <= cmd;
            if (bit_cnt == 0) begin
                byte_cnt <= byte_cnt + 1;
                ack <= 0;
                #2000 ack <= 1;
            end
        end
    end
endmodule