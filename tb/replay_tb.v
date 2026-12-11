`timescale 1ns/1ps
// =============================================================================
// replay_tb: 从协议编码的 64 位事件字 ROM 回放，实际驱动 subsidy_control。
//
// 记录格式（protocol.md）:
//   [63:56] 延迟拍数 [47:40] 类型 [39:24] 参数A [23:8] 参数B
// 字段约定见 tb/gen_inputs.py 文件头。类型2/7 由两条相邻记录组成 CDC 双包。
// 类型3 第二次出现（同业务日）解释为"核对"触发而非新边界。
// =============================================================================
module replay_tb;
    parameter        FILE    = "tb/inputs/subsidy_a.hex";
    parameter [7:0]  STATION = 8'd1;

    localparam [3:0] ST_EMPTY=4'd0, ST_PENDING=4'd1, ST_FULL=4'd2,
                     ST_CLAIM=4'd3, ST_REDEEM=4'd4, ST_LOCKED=4'd5;

    reg clk=0, gate_clk=0, weather_clk=0;
    reg rst_n=0, warm_rst_n=1, gate_rst_n=0, weather_rst_n=0;

    reg         g_valid=0;
    wire        g_ready;
    reg  [63:0] g_data=0;
    reg         w_valid=0;
    wire        w_ready;
    reg  [63:0] w_data=0;

    reg         bd_valid=0;
    wire        bd_ready;
    reg  [15:0] bd_date=0;
    reg         qu_valid=0;
    wire        qu_ready;
    reg  [7:0]  qu_station=0;
    reg [15:0] qu_date=0, qu_amount=0;
    reg         cl_valid=0;
    wire        cl_ready;
    reg  [3:0]  cl_op=0;
    reg  [7:0]  cl_station=0;
    reg [15:0] cl_rider=0;
    reg         rc_valid=0;
    wire        rc_ready;

    reg  [2:0]  q_index=0;
    wire [3:0]  q_state;
    wire        q_corr;
    wire [7:0]  q_station;
    wire [15:0] q_rider, q_bdate;
    wire [7:0]  q_shift;
    wire        corr_head_valid;
    wire [7:0]  corr_head_station, corr_head_shift;
    wire [15:0] corr_head_rider;
    wire [2:0]  phase;
    wire        round_tick;
    wire [15:0] round_count;
    wire        nvm_err;

    integer     errors=0, idx=0;
    wire [63:0] cur_w;
    reg [63:0]  cur, nxt;
    reg [7:0]   etype, delay8;
    reg [15:0]  arg_a, arg_b;
    reg         boundary_seen;

    trace_rom #(.FILE(FILE)) rom (.address(idx[4:0]), .word(cur_w));

    subsidy_control dut (
        .clk(clk), .rst_n(rst_n), .warm_rst_n(warm_rst_n),
        .gate_clk(gate_clk), .gate_rst_n(gate_rst_n),
        .g_valid(g_valid), .g_ready(g_ready), .g_data(g_data),
        .weather_clk(weather_clk), .weather_rst_n(weather_rst_n),
        .w_valid(w_valid), .w_ready(w_ready), .w_data(w_data),
        .bd_valid(bd_valid), .bd_ready(bd_ready), .bd_date(bd_date),
        .qu_valid(qu_valid), .qu_ready(qu_ready),
        .qu_station(qu_station), .qu_date(qu_date), .qu_amount(qu_amount),
        .cl_valid(cl_valid), .cl_ready(cl_ready), .cl_op(cl_op),
        .cl_station(cl_station), .cl_rider(cl_rider),
        .rc_valid(rc_valid), .rc_ready(rc_ready),
        .q_index(q_index), .q_state(q_state), .q_corr(q_corr),
        .q_station(q_station), .q_rider(q_rider), .q_bdate(q_bdate),
        .q_shift(q_shift),
        .corr_head_valid(corr_head_valid),
        .corr_head_station(corr_head_station),
        .corr_head_rider(corr_head_rider),
        .corr_head_shift(corr_head_shift),
        .phase(phase), .round_tick(round_tick),
        .round_count(round_count), .nvm_err(nvm_err)
    );

    always #5  clk = ~clk;
    always #7  gate_clk = ~gate_clk;
    always #11 weather_clk = ~weather_clk;

    task wait_round;
        begin @(posedge round_tick); @(posedge clk); end
    endtask

    // 类型1：A=骑手；B[15:9]=班次，B[8]=沿，B[7:0]=业务时刻低 8 位
    task gate_send;
        input [15:0] rider;
        input [15:0] bfield;
        reg [23:0] mark;
        reg        edge_in;
        reg [7:0]  shift;
        reg [63:0] pkt;
        begin
            edge_in = bfield[8];
            mark    = {16'd0, bfield[7:0]};
            shift   = {1'b0, bfield[15:9]};
            pkt     = {STATION, mark, rider, shift, edge_in, 7'd0};
            @(posedge gate_clk);
            g_data <= pkt; g_valid <= 1'b1;
            while (!g_ready) @(posedge gate_clk);
            @(posedge gate_clk);
            g_valid <= 1'b0;
        end
    endtask

    // 双包发送（气象域），包间撤销 valid 至少一个源时钟
    task weather_send;
        input [63:0] p1;
        input [63:0] p2;
        begin
            @(posedge weather_clk);
            w_data <= p1; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
            @(posedge weather_clk);
            w_data <= p2; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
        end
    endtask

    integer find_i;
    task find_slot;
        input  [7:0]  st;
        input  [15:0] rider;
        input  [7:0]  shift;
        output integer out;
        begin
            out = -1;
            for (find_i = 0; find_i < 8; find_i = find_i + 1) begin
                q_index = find_i[2:0]; #1;
                if (q_station == st && q_rider == rider && q_shift == shift)
                    out = find_i;
            end
        end
    endtask

    task check_slot;
        input [7:0]  st;
        input [15:0] rider;
        input [7:0]  shift;
        input [3:0]  exp_state;
        input [15:0] exp_bdate;
        input        exp_corr;
        input [127:0] tag;
        integer slot;
        begin
            find_slot(st, rider, shift, slot);
            if (slot < 0) begin
                $display("FAIL [%0s] missing st=%0d r=%0d sh=%0d",
                         tag, st, rider, shift);
                errors = errors + 1;
            end else begin
                q_index = slot[2:0]; #1;
                if (q_state !== exp_state || q_bdate !== exp_bdate ||
                    q_corr !== exp_corr) begin
                    $display("FAIL [%0s] got(s=%0d,d=%0d,c=%0d) exp(s=%0d,d=%0d,c=%0d)",
                             tag, q_state, q_bdate, q_corr,
                             exp_state, exp_bdate, exp_corr);
                    errors = errors + 1;
                end else
                    $display("ok   [%0s] state=%0d bdate=%0d corr=%0d",
                             tag, q_state, q_bdate, q_corr);
            end
        end
    endtask

    integer settle;
    initial begin
        $dumpfile("build/replay.vcd");
        $dumpvars(0, replay_tb);
        gate_rst_n = 0; weather_rst_n = 0;
        rst_n = 0; warm_rst_n = 1; boundary_seen = 1'b0;
        repeat (4) @(posedge clk);
        rst_n = 1; gate_rst_n = 1; weather_rst_n = 1;
        repeat (2) @(posedge clk);

        idx = 0;
        while (idx < 32) begin
            cur = cur_w;            etype  = cur[47:40];
            delay8 = cur[63:56];
            arg_a  = cur[39:24];
            arg_b  = cur[23:8];
            if (etype == 8'd0) begin
                repeat (delay8) @(posedge clk);
                idx = idx + 1;
            end else begin
                repeat (delay8) @(posedge clk);
                case (etype)
                8'd1: begin
                    gate_send(arg_a, arg_b);
                    idx = idx + 1;
                end
                8'd2: begin
                    nxt = rom.memory[idx+1];
                    // 记录1: A=开始 B=告警编号；记录2: A=结束 B=严重级
                    // DUT p1: [63:56]站点 [55:40]编号 [39:16]开始
                    //         [15:8]严重级(=记录2的B) [7:4]=2；p2[39:16]=结束
                    weather_send(
                        {STATION, arg_b, {8'd0, arg_a},
                         nxt[15:8], 4'd2, 4'd0},
                        {24'd0, {8'd0, nxt[39:24]}, 16'd0});
                    repeat (nxt[63:56]) @(posedge clk);
                    idx = idx + 2;
                end
                8'd3: begin
                    if (!boundary_seen) begin
                        boundary_seen = 1'b1;
                        @(posedge clk);
                        while (phase != 3'd7) @(posedge clk);
                        bd_date <= arg_a; bd_valid <= 1'b1;
                        @(posedge clk);
                        while (!bd_ready) @(posedge clk);
                        @(posedge clk); bd_valid <= 1'b0;
                    end else begin
                        @(posedge clk);
                        while (phase != 3'd7) @(posedge clk);
                        rc_valid <= 1'b1;
                        @(posedge clk);
                        while (!rc_ready) @(posedge clk);
                        @(posedge clk); rc_valid <= 1'b0;
                    end
                    idx = idx + 1;
                end
                8'd4: begin
                    @(posedge clk);
                    while (phase != 3'd7) @(posedge clk);
                    qu_station <= STATION; qu_date <= arg_a;
                    qu_amount  <= arg_b; qu_valid <= 1'b1;
                    @(posedge clk);
                    while (!qu_ready) @(posedge clk);
                    @(posedge clk); qu_valid <= 1'b0;
                    idx = idx + 1;
                end
                8'd5, 8'd6: begin
                    @(posedge clk);
                    while (phase != 3'd7) @(posedge clk);
                    cl_op <= etype[3:0]; cl_station <= STATION;
                    cl_rider <= arg_a; cl_valid <= 1'b1;
                    @(posedge clk);
                    while (!cl_ready) @(posedge clk);
                    @(posedge clk); cl_valid <= 1'b0;
                    idx = idx + 1;
                end
                8'd7: begin
                    nxt = rom.memory[idx+1];
                    // p1: 站点/引用编号/骑手/保留/班次/类型7
                    weather_send(
                        {STATION, nxt[39:24], arg_a, 8'd0,
                         arg_b[7:0], 4'd7, 4'd0},
                        64'd0);
                    repeat (nxt[63:56]) @(posedge clk);
                    idx = idx + 2;
                end
                default: idx = idx + 1;
                endcase
                wait_round;
            end
        end

        // 等待：先让闸机 FIFO 与气象装配全部排空，再留足多轮仲裁收敛
        begin : drain_wait
            integer w;
            for (w = 0; w < 40; w = w + 1) begin
                @(posedge clk);
                if (dut.g_empty && !dut.w_pend_evt && !dut.w_pend1 &&
                    w >= 12) disable drain_wait;
            end
        end
        for (settle = 0; settle < 8; settle = settle + 1) wait_round;

        if (FILE == "tb/inputs/subsidy_a.hex") begin
            check_slot(8'd1, 16'd10, 8'd1,  ST_CLAIM,  16'd101, 1'b0, "A r10");
            check_slot(8'd1, 16'd20, 8'd2,  ST_REDEEM, 16'd100, 1'b0, "A r20");
            check_slot(8'd1, 16'd30, 8'd3,  ST_CLAIM,  16'd101, 1'b0, "A r30");
        end else begin
            check_slot(8'd2, 16'd30, 8'h11, ST_REDEEM, 16'd100, 1'b0, "B r30");
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM,  16'd100, 1'b0, "B r40");
            check_slot(8'd2, 16'd50, 8'h12, ST_REDEEM, 16'd101, 1'b0, "B r50");
        end

        if (nvm_err) begin
            $display("FAIL: nvm_err asserted");
            errors = errors + 1;
        end
        if (errors == 0) $display("REPLAY %0s PASSED", FILE);
        else             $display("REPLAY %0s FAILED (%0d)", FILE, errors);
        if (errors != 0) $finish_and_return(1);
        $finish;
    end

    initial begin
        #2_000_000;
        $display("FAIL: watchdog");
        $finish_and_return(1);
    end
endmodule
