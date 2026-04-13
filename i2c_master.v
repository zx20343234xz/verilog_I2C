`timescale 1ns/1ps

module i2c_master #(
    parameter CLK_FREQ = 50_000_000,
    parameter I2C_FREQ = 100_000
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire [6:0] addr,
    input  wire [7:0] data_in,
    output reg  [7:0] data_out,
    input  wire       rw,
    input  wire       start,
    output reg        done,
    output reg        ack_err,
    inout  wire       sda,
    output wire       scl
);

localparam CLK_DIV = CLK_FREQ / (I2C_FREQ * 4);

localparam IDLE      = 4'd0;
localparam START     = 4'd1;
localparam ADDR      = 4'd2;
localparam ADDR_ACK  = 4'd3;
localparam WRITE     = 4'd4;
localparam WRITE_ACK = 4'd5;
localparam READ      = 4'd6;
localparam READ_ACK  = 4'd7;
localparam STOP      = 4'd8;

reg [3:0]  state;
reg [15:0] clk_cnt;
reg [1:0]  phase;
reg        scl_r;
reg        sda_r;
reg        sda_oe;
reg [3:0]  bit_cnt;
reg [7:0]  shift_reg;
reg        rw_r;
reg [2:0]  retry_cnt;
reg        ack_err_r;   // 內部 ack 旗標，不會被每週期清零

assign sda = sda_oe ? sda_r : 1'bz;
assign scl = scl_r;

// 時鐘分頻
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        clk_cnt <= 0;
        phase   <= 0;
    end else if (state != IDLE) begin
        if (clk_cnt >= CLK_DIV - 1) begin
            clk_cnt <= 0;
            phase   <= phase + 1;
        end else begin
            clk_cnt <= clk_cnt + 1;
        end
    end else begin
        clk_cnt <= 0;
        phase   <= 0;
    end
end

wire tick = (clk_cnt == CLK_DIV - 1);

// 主狀態機
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state     <= IDLE;
        scl_r     <= 1'b1;
        sda_r     <= 1'b1;
        sda_oe    <= 1'b1;
        bit_cnt   <= 4'd0;
        shift_reg <= 8'd0;
        data_out  <= 8'd0;
        done      <= 1'b0;
        ack_err   <= 1'b0;
        ack_err_r <= 1'b0;
        rw_r      <= 1'b0;
        retry_cnt <= 3'd0;
    end else begin
        done <= 1'b0;

        case (state)

            IDLE: begin
                scl_r     <= 1'b1;
                sda_r     <= 1'b1;
                sda_oe    <= 1'b1;
                ack_err   <= 1'b0;
                ack_err_r <= 1'b0;
                if (start) begin
                    state     <= START;
                    rw_r      <= rw;
                    shift_reg <= {addr, rw};
                    bit_cnt   <= 4'd7;
                end
            end

            // START: SCL 高時 SDA 下降
            START: begin
                if (tick && phase == 2'd0) begin
                    sda_r <= 1'b0;
                end else if (tick && phase == 2'd3) begin
                    scl_r <= 1'b0;
                    state <= ADDR;
                end
            end


            ADDR: begin
                if (tick) begin
                    case (phase)
                        2'd0: sda_r <= shift_reg[7];
                        2'd1: scl_r <= 1'b1;
                        2'd3: begin
                            scl_r <= 1'b0;
                            if (bit_cnt == 0) begin
                                sda_oe <= 1'b0;
                                state  <= ADDR_ACK;
                            end else begin
                                shift_reg <= shift_reg << 1;
                                bit_cnt   <= bit_cnt - 1;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // ADDR_ACK: 在 phase 2 取樣，phase 3 決定去哪
            ADDR_ACK: begin
                if (tick) begin
                    case (phase)
                        2'd1: scl_r <= 1'b1;
                        2'd2: begin
                            if (sda !== 1'b0)
                                ack_err_r <= 1'b1;
                        end
                        2'd3: begin
                            scl_r <= 1'b0;
                            if (ack_err_r) begin
                                ack_err <= 1'b1;
                                state   <= STOP;
                            end else begin
                                if (rw_r) begin
                                    sda_oe  <= 1'b0;
                                    bit_cnt <= 4'd7;
                                    state   <= READ;
                                end else begin
                                    sda_oe    <= 1'b1;
                                    shift_reg <= data_in;
                                    bit_cnt   <= 4'd7;
                                    state     <= WRITE;
                                end
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // WRITE: 送 8 bits
            WRITE: begin
                if (tick) begin
                    case (phase)
                        2'd0: sda_r <= shift_reg[7];
                        2'd1: scl_r <= 1'b1;
                        2'd3: begin
                            scl_r <= 1'b0;
                            if (bit_cnt == 0) begin
                                sda_oe <= 1'b0;
                                state  <= WRITE_ACK;
                            end else begin
                                shift_reg <= shift_reg << 1;
                                bit_cnt   <= bit_cnt - 1;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // WRITE_ACK
            WRITE_ACK: begin
                if (tick) begin
                    case (phase)
                        2'd1: scl_r <= 1'b1;
                        2'd2: begin
                            if (sda !== 1'b0)
                                ack_err_r <= 1'b1;
                        end
                        2'd3: begin
                            scl_r  <= 1'b0;
                            sda_oe <= 1'b1;
                            if (ack_err_r) begin
                                if (retry_cnt < 3'd3) begin
                                    retry_cnt <= retry_cnt + 1;
                                    ack_err_r <= 1'b0;
                                    shift_reg <= data_in;
                                    bit_cnt   <= 4'd7;
                                    state     <= WRITE;
                                end else begin
                                    retry_cnt <= 3'd0;
                                    ack_err   <= 1'b1;
                                    state     <= STOP;
                                end
                            end else begin
                                retry_cnt <= 3'd0;
                                state     <= STOP;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // READ: 收 8 bits，全部在 phase 2 取樣
            READ: begin
                if (tick) begin
                    case (phase)
                        2'd1: scl_r <= 1'b1;
                        2'd2: shift_reg <= {shift_reg[6:0], sda};
                        2'd3: begin
                            scl_r <= 1'b0;
                            if (bit_cnt == 0) begin
                                data_out <= shift_reg;
                                sda_oe   <= 1'b1;
                                sda_r    <= 1'b1;
                                state    <= READ_ACK;
                            end else begin
                                bit_cnt <= bit_cnt - 1;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // READ_ACK: 送 NACK
            READ_ACK: begin
                if (tick) begin
                    case (phase)
                        2'd1: scl_r <= 1'b1;
                        2'd3: begin
                            scl_r <= 1'b0;
                            state <= STOP;
                        end
                        default: ;
                    endcase
                end
            end

            // STOP: SCL 高時 SDA 上升
            // phase 0: SDA 拉低
            // phase 1: SCL 拉高
            // phase 2: SDA 拉高 → STOP 條件
            // phase 3: done
            STOP: begin
                if (tick) begin
                    case (phase)
                        2'd0: begin
                            sda_oe <= 1'b1;
                            sda_r  <= 1'b0;
                        end
                        2'd1: scl_r <= 1'b1;
                        2'd2: sda_r <= 1'b1;
                        2'd3: begin
                            done  <= 1'b1;
                            state <= IDLE;
                        end
                        default: ;
                    endcase
                end
            end

            default: state <= IDLE;
        endcase
    end
end

endmodule