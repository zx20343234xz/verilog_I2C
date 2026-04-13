`timescale 1ns/1ps

module testbench;

reg        clk, rst_n;
reg  [6:0] addr;
reg  [7:0] data_in;
wire [7:0] data_out;
reg        rw, start;
wire       done, ack_err;
wire       scl;
wire       sda;

reg sda_slave;
reg sda_slave_oe;
assign sda = sda_slave_oe ? sda_slave : 1'bz;

i2c_master #(
    .CLK_FREQ(50_000_000),
    .I2C_FREQ(100_000)
) dut (
    .clk      (clk),
    .rst_n    (rst_n),
    .addr     (addr),
    .data_in  (data_in),
    .data_out (data_out),
    .rw       (rw),
    .start    (start),
    .done     (done),
    .ack_err  (ack_err),
    .sda      (sda),
    .scl      (scl)
);

initial clk = 1'b0;
always #10 clk = ~clk;

reg [3:0] slave_state;
reg [3:0] scl_cnt;
reg [7:0] tx_data;
reg [2:0] tx_bit;
reg       test_rw;
reg       slave_active;

// 狀態定義
localparam S_IDLE      = 4'd0;
localparam S_ADDR_ACK  = 4'd1;  // negedge: 拉低 SDA
localparam S_ADDR_ACK2 = 4'd2;  // negedge: 放手，跳下一步
localparam S_DATA_WAIT = 4'd3;  // 等 8 個 data bit
localparam S_DATA_ACK  = 4'd4;  // negedge: 拉低 SDA
localparam S_DATA_ACK2 = 4'd5;  // negedge: 放手
localparam S_SEND      = 4'd6;  // 送資料
localparam S_DONE      = 4'd7;

// negedge scl: 驅動 SDA
always @(negedge scl) begin
    if (slave_active) begin
        case (slave_state)
            S_ADDR_ACK: begin
                sda_slave_oe = 1'b1;
                sda_slave    = 1'b0;
                slave_state  = S_ADDR_ACK2;
            end
            S_ADDR_ACK2: begin
                sda_slave_oe = 1'b0;
                if (test_rw) begin
                    tx_bit      = 7;
                    slave_state = S_SEND;
                end else begin
                    scl_cnt     = 0;
                    slave_state = S_DATA_WAIT;
                end
            end
            S_DATA_WAIT: begin
                scl_cnt = scl_cnt + 1;
                if (scl_cnt >= 8)
                    slave_state = S_DATA_ACK;
            end
            S_DATA_ACK: begin
                sda_slave_oe = 1'b1;
                sda_slave    = 1'b0;
                slave_state  = S_DATA_ACK2;
            end
            S_DATA_ACK2: begin
                sda_slave_oe = 1'b0;
                slave_state  = S_DONE;
            end
            S_SEND: begin
                sda_slave_oe = 1'b1;
                sda_slave    = tx_data[tx_bit];
                if (tx_bit == 0)
                    slave_state = S_DONE;
                else
                    tx_bit = tx_bit - 1;
            end
            default: begin
                sda_slave_oe = 1'b0;
            end
        endcase
    end
end

// posedge scl: 數脈衝進入 ADDR_ACK
always @(posedge scl) begin
    if (slave_active) begin
        case (slave_state)
            S_IDLE: begin
                scl_cnt = scl_cnt + 1;
                if (scl_cnt >= 8) begin
                    slave_state = S_ADDR_ACK;
                    scl_cnt     = 0;
                end
            end
            default: ;
        endcase
    end
end

initial begin
    clk             = 1'b0;
    rst_n           = 1'b0;
    start           = 1'b0;
    rw              = 1'b0;
    addr            = 7'h50;
    data_in         = 8'hAB;
    sda_slave       = 1'b1;
    sda_slave_oe    = 1'b0;
    slave_active    = 1'b0;
    slave_state     = S_IDLE;
    scl_cnt         = 0;
    tx_data         = 8'hCD;
    tx_bit          = 7;
    test_rw         = 1'b0;

    #100;
    rst_n = 1'b1;
    #100;

    // Test 1: Write
    $display("[%0t] === Test 1: Write addr=0x50 data=0xAB ===", $time);
    test_rw      = 1'b0;
    slave_state  = S_IDLE;
    scl_cnt      = 0;
    sda_slave_oe = 1'b0;
    slave_active = 1'b1;
    addr         = 7'h50;
    data_in      = 8'hAB;
    rw           = 1'b0;

    @(posedge clk); #1; start = 1'b1;
    @(posedge clk); #1; start = 1'b0;

    wait(done === 1'b1 || ack_err === 1'b1);
    slave_active = 1'b0;
    sda_slave_oe = 1'b0;
    #1;
    if (ack_err === 1'b1)
        $display("[%0t] FAIL: Write ACK Error", $time);
    else if (done === 1'b1)
        $display("[%0t] PASS: Write done", $time);

    #5000;

    // Test 2: Read
    $display("[%0t] === Test 2: Read from addr=0x50 ===", $time);
    test_rw      = 1'b1;
    slave_state  = S_IDLE;
    scl_cnt      = 0;
    tx_data      = 8'hCD;
    tx_bit       = 7;
    sda_slave_oe = 1'b0;
    slave_active = 1'b1;
    addr         = 7'h50;
    rw           = 1'b1;

    @(posedge clk); #1; start = 1'b1;
    @(posedge clk); #1; start = 1'b0;

    wait(done === 1'b1 || ack_err === 1'b1);
    slave_active = 1'b0;
    sda_slave_oe = 1'b0;
    @(posedge clk); #1;
    if (ack_err === 1'b1)
        $display("[%0t] FAIL: Read ACK Error", $time);
    else if (done === 1'b1)
        $display("[%0t] PASS: Read done, data_out=0x%02X (expect 0xCD)", $time, data_out);

    #5000;
    $display("[%0t] Test finished", $time);
    $finish;
end

initial begin
    #100_000_000;
    $display("[%0t] TIMEOUT", $time);
    $finish;
end

endmodule