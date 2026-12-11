`timescale 1ns/1ps
// =============================================================================
// subsidy_tb: 三时钟域自检测试台
//   场景 A：跨午夜业务日 + 告警迟到 + 限额收紧 + 重发去重 + 已授权保护
//   场景 B：跨午夜 + 迟到告警 + 限额变化 + 号码次序授予 + 断电恢复 +
//           上一日清单待更正与下一次核对
// 另含节拍测试：气象输入连续变化时，每 8 个系统时钟固定完成一轮。
// =============================================================================
module subsidy_tb;
    localparam [3:0] ST_EMPTY=4'd0, ST_PENDING=4'd1, ST_FULL=4'd2,
                     ST_CLAIM=4'd3, ST_REDEEM=4'd4, ST_LOCKED=4'd5;

    reg         clk=0, gate_clk=0, weather_clk=0;
    reg         rst_n=0, warm_rst_n=1, gate_rst_n=0, weather_rst_n=0;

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

    integer     errors=0;
    integer     t;
    integer     rc_seen;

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

    always #5  clk = ~clk;         // 100 MHz 系统域
    always #7  gate_clk = ~gate_clk;
    always #11 weather_clk = ~weather_clk;

    // ------------------------------------------------------------------
    // BFM 任务
    // ------------------------------------------------------------------
    task wait_sys_round;
        begin
            @(posedge round_tick);
            @(posedge clk);
        end
    endtask

    // 闸机事件：edge=1 进站, 0 离站
    task gate_evt;
        input [7:0]  st;
        input [15:0] rider;
        input [7:0]  shift;
        input [23:0] mark;
        input       edge_in;
        reg  [63:0] word;
        begin
            // 64 位包布局: [63:56]站点 [55:32]业务时刻 [31:16]骑手
            //             [15:8]班次 [7]沿(1进/0离)
            word = {st, mark, rider, shift, edge_in, 7'd0};
            @(posedge gate_clk);
            g_data  <= word;
            g_valid <= 1'b1;
            while (!g_ready) @(posedge gate_clk);
            @(posedge gate_clk);
            g_valid <= 1'b0;
        end
    endtask

    // 气象告警（类型2，两包）
    task weather_alert;
        input [7:0]  st;
        input [15:0] aid;
        input [23:0] tstart;
        input [23:0] tfinish;
        input [7:0]  sev;
        reg  [63:0] p1, p2;
        begin
            // p1: [63:56]站点 [55:40]告警编号 [39:16]开始 [15:8]严重级
            //     [7:4]=类型2 [3:0]保留
            p1 = {st, aid, tstart, sev, 4'd2, 4'd0};
            // p2: [63:40]来源时钟标记 [39:16]结束 [15:0]保留
            p2 = {24'd0, tfinish, 16'd0};
            // 包间撤销 valid 至少一个源时钟，满足四相握手的电平间隔
            @(posedge weather_clk);
            w_data  <= p1; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
            @(posedge weather_clk);
            w_data  <= p2; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
        end
    endtask

    // 迟到气象更正（类型7，两包）
    task weather_corr;
        input [7:0]  st;
        input [15:0] aid;
        input [15:0] rider;
        input [7:0]  shift;
        reg  [63:0] p1, p2;
        begin
            // p1: [63:56]站点 [55:40]告警编号 [39:24]受影响骑手
            //     [23:16]保留 [15:8]班次 [7:4]=类型7 [3:0]保留
            p1 = {st, aid, rider, 8'd0, shift, 4'd7, 4'd0};
            p2 = 64'd0;
            @(posedge weather_clk);
            w_data  <= p1; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
            @(posedge weather_clk);
            w_data  <= p2; w_valid <= 1'b1;
            while (!w_ready) @(posedge weather_clk);
            @(posedge weather_clk);
            w_valid <= 1'b0;
        end
    endtask

    task quota_set;
        input [7:0]  st;
        input [15:0] d;
        input [15:0] amt;
        begin
            @(posedge clk);
            while (phase != 3'd7) @(posedge clk);
            qu_station <= st; qu_date <= d; qu_amount <= amt;
            qu_valid   <= 1'b1;
            @(posedge clk);
            while (!qu_ready) @(posedge clk);
            @(posedge clk);
            qu_valid <= 1'b0;
        end
    endtask

    task day_boundary;
        input [15:0] d;
        begin
            @(posedge clk);
            while (phase != 3'd7) @(posedge clk);
            bd_date  <= d;
            bd_valid <= 1'b1;
            @(posedge clk);
            while (!bd_ready) @(posedge clk);
            @(posedge clk);
            bd_valid <= 1'b0;
        end
    endtask

    task claim_op;
        input [3:0]  op;
        input [7:0]  st;
        input [15:0] rider;
        begin
            @(posedge clk);
            while (phase != 3'd7) @(posedge clk);
            cl_op <= op; cl_station <= st; cl_rider <= rider;
            cl_valid <= 1'b1;
            @(posedge clk);
            while (!cl_ready) @(posedge clk);
            @(posedge clk);
            cl_valid <= 1'b0;
        end
    endtask

    task reconcile;
        begin
            @(posedge clk);
            while (phase != 3'd7) @(posedge clk);
            rc_valid <= 1'b1;
            @(posedge clk);
            while (!rc_ready) @(posedge clk);
            @(posedge clk);
            rc_valid <= 1'b0;
        end
    endtask

    // 按 (站点,骑手,班次) 找槽
    integer find_i;
    task find_slot;
        input  [7:0]  st;
        input  [15:0] rider;
        input  [7:0]  shift;
        output integer idx;
        begin
            idx = -1;
            for (find_i = 0; find_i < 8; find_i = find_i + 1) begin
                q_index = find_i[2:0];
                #1;
                if (q_station == st && q_rider == rider && q_shift == shift)
                    idx = find_i;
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
        integer idx;
        begin
            find_slot(st, rider, shift, idx);
            if (idx < 0) begin
                $display("FAIL [%0s] slot not found st=%0d rider=%0d shift=%0d",
                         tag, st, rider, shift);
                errors = errors + 1;
            end else begin
                q_index = idx[2:0]; #1;
                if (q_state !== exp_state || q_bdate !== exp_bdate ||
                    q_corr  !== exp_corr) begin
                    $display("FAIL [%0s] st=%0d r=%0d sh=%0d got(state=%0d,bdate=%0d,corr=%0d) exp(state=%0d,bdate=%0d,corr=%0d)",
                             tag, st, rider, shift, q_state, q_bdate, q_corr,
                             exp_state, exp_bdate, exp_corr);
                    errors = errors + 1;
                end else begin
                    $display("ok   [%0s] st=%0d r=%0d sh=%0d state=%0d bdate=%0d corr=%0d",
                             tag, st, rider, shift, q_state, q_bdate, q_corr);
                end
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 场景 A
    // ------------------------------------------------------------------
    task scenario_a;
        integer idx;
        begin
            $display("==== scenario A: cross-midnight, late alerts, quota shrink ====");
            // 班次 0x01 骑手10：进90 离110，跨午夜，业务日=101
            gate_evt(8'd1, 16'd10, 8'h01, 24'd90, 1'b1);
            gate_evt(8'd1, 16'd10, 8'h01, 24'd110, 1'b0);
            // 班次 0x02 骑手20：进20 离40，业务日100
            gate_evt(8'd1, 16'd20, 8'h02, 24'd20, 1'b1);
            gate_evt(8'd1, 16'd20, 8'h02, 24'd40, 1'b0);
            // 重发：同一离站沿不得重复累计
            gate_evt(8'd1, 16'd20, 8'h02, 24'd40, 1'b0);
            wait_sys_round;

            // 限额：day100 名额1，day101 名额1
            quota_set(8'd1, 16'd100, 16'd1);
            quota_set(8'd1, 16'd101, 16'd1);

            // 迟到告警 A1：20..60（仅与骑手20重叠）
            weather_alert(8'd1, 16'd101, 24'd20, 24'd60, 8'd1);
            // 重发同一告警
            weather_alert(8'd1, 16'd101, 24'd20, 24'd60, 8'd1);
            wait_sys_round;
            wait_sys_round;

            check_slot(8'd1, 16'd20, 8'h02, ST_CLAIM, 16'd100, 1'b0, "A grant20");
            // 骑手10 跨午夜但 A1 不覆盖 90..110 -> 仍待核
            check_slot(8'd1, 16'd10, 8'h01, ST_PENDING, 16'd101, 1'b0, "A r10 pending");

            // 展示确认 + 领取确认 -> 已兑现
            claim_op(4'd5, 8'd1, 16'd20);
            claim_op(4'd6, 8'd1, 16'd20);
            check_slot(8'd1, 16'd20, 8'h02, ST_REDEEM, 16'd100, 1'b0, "A redeem20");

            // day100 限额收紧到 0：已兑现授权不得被悄悄取消
            quota_set(8'd1, 16'd100, 16'd0);
            wait_sys_round;
            check_slot(8'd1, 16'd20, 8'h02, ST_REDEEM, 16'd100, 1'b0, "A shrink protect");

            // 迟到告警 A2：95..110 跨午夜，与骑手10重叠
            weather_alert(8'd1, 16'd102, 24'd95, 24'd110, 8'd2);
            wait_sys_round;
            wait_sys_round;
            check_slot(8'd1, 16'd10, 8'h01, ST_CLAIM, 16'd101, 1'b0, "A late grant10");

            // 新班次 0x03 骑手30：进100 离105，业务日101，与 A2 重叠；名额仅1
            gate_evt(8'd1, 16'd30, 8'h03, 24'd100, 1'b1);
            gate_evt(8'd1, 16'd30, 8'h03, 24'd105, 1'b0);
            wait_sys_round;
            wait_sys_round;
            check_slot(8'd1, 16'd30, 8'h03, ST_FULL, 16'd101, 1'b0, "A full30");
            // 限额放松到 2：未展示资格重新按当前限额判断 -> 可领取
            quota_set(8'd1, 16'd101, 16'd2);
            wait_sys_round;
            wait_sys_round;
            check_slot(8'd1, 16'd30, 8'h03, ST_CLAIM, 16'd101, 1'b0, "A relax30");

            // 结账 day100 -> 冻结上一日清单
            day_boundary(16'd101);
            wait_sys_round;
            // 迟到更正指向已完成上一日班次 -> 只挂待更正编号
            weather_corr(8'd1, 16'd201, 16'd20, 8'h02);
            wait_sys_round;
            wait_sys_round;
            check_slot(8'd1, 16'd20, 8'h02, ST_REDEEM, 16'd100, 1'b1, "A corr pending");
            if (!corr_head_valid || corr_head_rider != 16'd20 ||
                corr_head_shift != 8'h02) begin
                $display("FAIL [A corr queue] head=%0d rider=%0d shift=%0d",
                         corr_head_valid, corr_head_rider, corr_head_shift);
                errors = errors + 1;
            end else $display("ok   [A corr queue] rider=20 shift=02");

            // 下一次核对：办理待更正编号
            reconcile;
            wait_sys_round;
            check_slot(8'd1, 16'd20, 8'h02, ST_REDEEM, 16'd100, 1'b0, "A reconciled");
            if (corr_head_valid) begin
                $display("FAIL [A corr drained] queue not empty");
                errors = errors + 1;
            end else $display("ok   [A corr drained]");
            if (nvm_err) begin
                $display("FAIL [A nvm_err] unexpected table fault");
                errors = errors + 1;
            end
        end
    endtask

    // ------------------------------------------------------------------
    // 场景 B
    // ------------------------------------------------------------------
    task scenario_b;
        begin
            $display("==== scenario B: ordering, power recovery, quota changes ====");
            // 三个同站班次同时合格；r1 跨午夜（业务日101）
            gate_evt(8'd2, 16'd40, 8'h10, 24'd20, 1'b1);
            gate_evt(8'd2, 16'd40, 8'h10, 24'd30, 1'b0);
            gate_evt(8'd2, 16'd30, 8'h11, 24'd25, 1'b1);
            gate_evt(8'd2, 16'd30, 8'h11, 24'd35, 1'b0);
            gate_evt(8'd2, 16'd50, 8'h12, 24'd90, 1'b1);
            gate_evt(8'd2, 16'd50, 8'h12, 24'd110, 1'b0); // 跨午夜 -> day101
            wait_sys_round;
            // 基准日已被场景 A 的边界事件推进：本站当日=101，跨午夜次日=102
            quota_set(8'd2, 16'd101, 16'd1);
            quota_set(8'd2, 16'd102, 16'd1);

            // 迟到告警覆盖全部三段（90..110 跨午夜）；经 CDC+两包装配需跨轮生效
            // 仲裁每轮按骑手号码升序授予一名，故三个槽需多个轮次稳定
            weather_alert(8'd2, 16'd301, 24'd10, 24'd115, 8'd1);
            wait_sys_round;
            wait_sys_round;
            wait_sys_round;
            wait_sys_round;

            // day101：r30 先于 r40（号码次序），名额1
            check_slot(8'd2, 16'd30, 8'h11, ST_CLAIM, 16'd101, 1'b0, "B order30");
            check_slot(8'd2, 16'd40, 8'h10, ST_FULL,  16'd101, 1'b0, "B full40");
            check_slot(8'd2, 16'd50, 8'h12, ST_CLAIM, 16'd102, 1'b0, "B cross50");

            // 限额放松：r40 重新判断 -> 可领取
            quota_set(8'd2, 16'd101, 16'd2);
            wait_sys_round;
            wait_sys_round;
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM, 16'd101, 1'b0, "B relax40");

            // r30 已展示可领取；限额随后收紧到1，授权不得取消
            quota_set(8'd2, 16'd101, 16'd1);
            wait_sys_round;
            check_slot(8'd2, 16'd30, 8'h11, ST_CLAIM, 16'd101, 1'b0, "B lock30");
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM, 16'd101, 1'b0, "B lock40");

            // r30 兑现；r50 仅展示未领取
            claim_op(4'd5, 8'd2, 16'd30);
            claim_op(4'd6, 8'd2, 16'd30);
            claim_op(4'd5, 8'd2, 16'd50);
            check_slot(8'd2, 16'd30, 8'h11, ST_REDEEM, 16'd101, 1'b0, "B redeem30");
            check_slot(8'd2, 16'd50, 8'h12, ST_LOCKED, 16'd102, 1'b0, "B locked50");

            // 断电恢复：授权表保留，状态可区分
            @(posedge clk);
            warm_rst_n = 1'b0;
            repeat (4) @(posedge clk);
            warm_rst_n = 1'b1;
            wait_sys_round;
            check_slot(8'd2, 16'd30, 8'h11, ST_REDEEM, 16'd101, 1'b0, "B pwr redeemed");
            check_slot(8'd2, 16'd50, 8'h12, ST_LOCKED, 16'd102, 1'b0, "B pwr unclaimed");
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM,  16'd101, 1'b0, "B pwr claim40");

            // 恢复后续办未领取授权
            claim_op(4'd6, 8'd2, 16'd50);
            check_slot(8'd2, 16'd50, 8'h12, ST_REDEEM, 16'd102, 1'b0, "B resume50");

            // 上一日清单更正流程
            day_boundary(16'd102);
            wait_sys_round;
            weather_corr(8'd2, 16'd401, 16'd40, 8'h10);
            wait_sys_round;
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM, 16'd101, 1'b1, "B corr flag");
            if (!corr_head_valid || corr_head_rider != 16'd40) begin
                $display("FAIL [B corr queue]");
                errors = errors + 1;
            end else $display("ok   [B corr queue] rider=40");
            reconcile;
            wait_sys_round;
            check_slot(8'd2, 16'd40, 8'h10, ST_CLAIM, 16'd101, 1'b0, "B corr cleared");
        end
    endtask

    // 节拍测试：气象输入连续变化时，轮询间隔恒为 8 拍
    task round_timing_test;
        integer n, prev_rc;
        begin
            $display("==== round timing: continuous weather churn, 8 clk/round ====");
            // 连续发起 12 个气象事件
            for (n = 0; n < 12; n = n + 1)
                weather_alert(8'd7, 16'd500 + n[15:0],
                              24'd10, 24'd20, 8'd1);
            // 再观察 40 拍，统计相邻 round_tick 间隔恰好 8 拍
            rc_seen = 0;
            prev_rc = -1;
            for (n = 0; n < 40; n = n + 1) begin
                @(posedge clk);
                #1;
                if (round_tick) begin
                    rc_seen = rc_seen + 1;
                    if (prev_rc >= 0 && (n - prev_rc) != 8) begin
                        $display("FAIL [timing] gap=%0d != 8", n - prev_rc);
                        errors = errors + 1;
                    end
                    prev_rc = n;
                end
            end
            if (rc_seen < 4) begin
                $display("FAIL [timing] only %0d rounds observed", rc_seen);
                errors = errors + 1;
            end else
                $display("ok   [timing] %0d rounds, every 8 clk under churn",
                         rc_seen);
        end
    endtask

    initial begin
        $dumpfile("build/subsidy.vcd");
        $dumpvars(0, subsidy_tb);
        gate_rst_n = 0; weather_rst_n = 0;
        rst_n = 0; warm_rst_n = 1;
        repeat (4) @(posedge clk);
        rst_n = 1; gate_rst_n = 1; weather_rst_n = 1;
        repeat (2) @(posedge clk);

        scenario_a;
        scenario_b;
        round_timing_test;

        if (errors == 0)
            $display("ALL CHECKS PASSED");
        else
            $display("CHECKS FAILED: %0d", errors);
        $finish;
    end

    // 看门狗
    initial begin
        #2_000_000;
        $display("FAIL: watchdog timeout");
        $finish_and_return(1);
    end
endmodule
