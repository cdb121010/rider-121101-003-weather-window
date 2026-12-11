// Level-accurate CDC for an external packet bus.
//
// 源域在 src_valid&src_ready 时翻转 src_toggle 并锁存数据；目的域经两级
// 同步器看到电平变化后置 dst_valid。目的端取走(dst_ready)后翻转本域 ack，
// ack 再经两级同步回到源域产生下一次 src_ready。这是标准 toggle/ack 四相
// 握手：目的端未读走上一个字之前，源端不能发起下一个字，无丢事件风险。
module cdc_packet #(
    parameter WIDTH = 32
)(
    input  wire             src_clk,
    input  wire             src_rst_n,
    input  wire             src_valid,
    output wire             src_ready,
    input  wire [WIDTH-1:0] src_data,

    input  wire             dst_clk,
    input  wire             dst_rst_n,
    output reg              dst_valid,
    input  wire             dst_ready,
    output reg  [WIDTH-1:0] dst_data
);
    // 源域：事件计数翻转位 + 保持数据
    reg               src_toggle;
    reg [WIDTH-1:0]   src_hold;

    // 目的域同步器
    reg               s_meta, s_sync;
    // 源域同步器（目的端 ack）
    reg               a_meta, a_sync;
    // 目的域已消费的翻转位
    reg               consumed;

    always @(posedge src_clk or negedge src_rst_n) begin
        if (!src_rst_n) begin
            src_toggle <= 1'b0;
            src_hold   <= {WIDTH{1'b0}};
        end else if (src_valid && src_ready) begin
            src_toggle <= ~src_toggle;
            src_hold   <= src_data;
        end
    end

    always @(posedge dst_clk or negedge dst_rst_n) begin
        if (!dst_rst_n) begin
            s_meta <= 1'b0;
            s_sync <= 1'b0;
        end else begin
            s_meta <= src_toggle;
            s_sync <= s_meta;
        end
    end

    always @(posedge src_clk or negedge src_rst_n) begin
        if (!src_rst_n) begin
            a_meta <= 1'b0;
            a_sync <= 1'b0;
        end else begin
            a_meta <= consumed;
            a_sync <= a_meta;
        end
    end

    // 源域 ready：本域观察到的 ack 已回到当前 toggle 电平
    assign src_ready = (a_sync === src_toggle);

    // 目的域：新 toggle 到达则锁存并置 valid；仅在被取走的拍翻转 ack，
    // 因此源端在目的端真正消费之前无法发起下一个字（无覆盖、无丢事件）
    always @(posedge dst_clk or negedge dst_rst_n) begin
        if (!dst_rst_n) begin
            consumed  <= 1'b0;
            dst_valid <= 1'b0;
            dst_data  <= {WIDTH{1'b0}};
        end else begin
            if (!dst_valid && (s_sync !== consumed)) begin
                dst_valid <= 1'b1;
                dst_data  <= src_hold;
            end else if (dst_valid && dst_ready) begin
                dst_valid <= 1'b0;
                consumed  <= s_sync; // 取走后才回 ack
            end
        end
    end
endmodule
