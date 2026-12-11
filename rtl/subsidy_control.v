// =============================================================================
// subsidy_control: 特殊天气骑手补助控制顶层（可综合 Verilog-2001）
//
// 三个时钟域:
//   - gate_clk    : 站点闸机帧（进站/离站），经 cdc_packet 进入系统域
//   - weather_clk : 室外气象设备告警（可迟到、可重发），经 cdc_packet 进入
//   - clk         : 系统域，结算端限额/日期/握手与 8 拍一轮的状态更新
//
// 业务规则要点:
//   * 业务日期由离站事件的业务时刻决定，跨午夜班次归退出时刻所在业务日
//   * 补助只授予已核实出勤（进+离）且与同站点有效气象告警重叠的班次
//   * 已展示"可领取"的授权不受之后限额收紧影响；未展示资格每轮按当前限额重判
//   * 同一轮多人合格时按站点公布的骑手号码升序处理
//   * 闸机重复沿、气象重发按 (站点,编号) 去重，不重复累计
//   * 迟到更正指向已结账上一日清单时只挂"待更正"编号，下一次核对再办
//   * 暖复位(断电恢复)保留授权表，可区分已兑现/未领取/待更正
//
// 系统域每 8 个 clk 完成一轮: phase 0..6 顺序扫描班次槽，phase 7 统一提交
// 所有暂存来件并做本轮授予仲裁；气象输入连续变化不会拖慢轮询节拍。
// =============================================================================
module subsidy_control #(
    parameter integer N_SLOTS   = 8,   // 授权查询槽位（>=4 班）
    parameter integer N_ALERTS  = 8,   // 气象告警表深度
    parameter integer N_QUOTA   = 8,   // 站点业务日限额表深度
    parameter integer N_CORR    = 4,   // 待更正编号队列深度
    parameter integer DAY_TICKS = 100, // 一个业务日的时基刻度
    parameter integer TIME_W    = 24
)(
    input  wire        clk,
    input  wire        rst_n,        // 上电复位：清空全部表
    input  wire        warm_rst_n,   // 暖复位/断电恢复：仅清流水线，保留授权表

    // ---------------- 闸机时钟域（每事件一个 64 位包，见文件尾包格式） ----------
    input  wire        gate_clk,
    input  wire        gate_rst_n,
    input  wire        g_valid,
    output wire        g_ready,
    input  wire [63:0] g_data,

    // ---------------- 气象时钟域（每事件两个 64 位包） -------------------------
    input  wire        weather_clk,
    input  wire        weather_rst_n,
    input  wire        w_valid,
    output wire        w_ready,
    input  wire [64-1:0] w_data,

    // ---------------- 结算端（系统域，phase 7 握手） ---------------------------
    input  wire        bd_valid,     // 类型3：站点日期边界
    output wire        bd_ready,
    input  wire [15:0] bd_date,      // 新业务日绝对编号

    input  wire        qu_valid,     // 类型4：当天限额更新（可紧可松）
    output wire        qu_ready,
    input  wire [7:0]  qu_station,
    input  wire [15:0] qu_date,
    input  wire [15:0] qu_amount,

    input  wire        cl_valid,     // 类型5/6：提示确认(5) / 领取确认(6)
    output wire        cl_ready,
    input  wire [3:0]  cl_op,
    input  wire [7:0]  cl_station,
    input  wire [15:0] cl_rider,

    input  wire        rc_valid,     // 核对：办理一条待更正编号
    output wire        rc_ready,

    // ---------------- 授权查询（组合读，保留全部 N_SLOTS 班） ------------------
    input  wire [2:0]  q_index,
    output reg  [3:0]  q_state,      // 见 ST_* 编码
    output reg         q_corr,       // 1 = 该班挂有待更正编号
    output reg  [7:0]  q_station,
    output reg  [15:0] q_rider,
    output reg  [15:0] q_bdate,      // 业务日期（由离站时刻决定）
    output reg  [7:0]  q_shift,

    // 待更正队列队首（便于核对端检查）
    output wire        corr_head_valid,
    output wire [7:0]  corr_head_station,
    output wire [15:0] corr_head_rider,
    output wire [7:0]  corr_head_shift,

    // ---------------- 轮询/状态指示 --------------------------------------------
    output wire [2:0]  phase,
    output wire        round_tick,   // 每 8 拍一个脉冲
    output reg  [15:0] round_count,
    output reg         nvm_err       // 表满/队列满故障
);
    localparam [3:0]
        ST_EMPTY   = 4'd0, // 空槽
        ST_PENDING = 4'd1, // 资格待核
        ST_FULL    = 4'd2, // 名额已满
        ST_CLAIM   = 4'd3, // 可领取（已展示，授权锁定）
        ST_REDEEM  = 4'd4, // 已兑现
        ST_LOCKED  = 4'd5; // 提示已确认、待领取（展示仍为可领取）

    // -------------------------------------------------------------------------
    // 班次授权表
    // -------------------------------------------------------------------------
    reg [3:0]        sl_state   [0:N_SLOTS-1];
    reg              sl_used    [0:N_SLOTS-1];
    reg              sl_exited  [0:N_SLOTS-1];
    reg              sl_closed  [0:N_SLOTS-1];
    reg              sl_corr    [0:N_SLOTS-1];
    reg [7:0]        sl_station [0:N_SLOTS-1];
    reg [15:0]       sl_rider   [0:N_SLOTS-1];
    reg [7:0]        sl_shift   [0:N_SLOTS-1];
    reg [TIME_W-1:0] sl_entry   [0:N_SLOTS-1];
    reg [TIME_W-1:0] sl_exit    [0:N_SLOTS-1];
    reg [15:0]       sl_bdate   [0:N_SLOTS-1];
    reg [15:0]       sl_gmark   [0:N_SLOTS-1];

    // -------------------------------------------------------------------------
    // 气象告警表
    // -------------------------------------------------------------------------
    reg              al_valid   [0:N_ALERTS-1];
    reg [7:0]        al_station [0:N_ALERTS-1];
    reg [15:0]       al_id      [0:N_ALERTS-1];
    reg [TIME_W-1:0] al_start   [0:N_ALERTS-1];
    reg [TIME_W-1:0] al_finish  [0:N_ALERTS-1];
    reg [7:0]        al_sev     [0:N_ALERTS-1];

    // -------------------------------------------------------------------------
    // 站点业务日限额表
    // -------------------------------------------------------------------------
    reg        qt_valid   [0:N_QUOTA-1];
    reg [7:0]  qt_station [0:N_QUOTA-1];
    reg [15:0] qt_date    [0:N_QUOTA-1];
    reg [15:0] qt_amount  [0:N_QUOTA-1];

    // -------------------------------------------------------------------------
    // 待更正编号队列
    // -------------------------------------------------------------------------
    reg        cq_valid   [0:N_CORR-1];
    reg [7:0]  cq_station [0:N_CORR-1];
    reg [15:0] cq_rider   [0:N_CORR-1];
    reg [7:0]  cq_shift   [0:N_CORR-1];

    // -------------------------------------------------------------------------
    // CDC 实例
    // -------------------------------------------------------------------------
    wire        g_dv;
    wire        g_dr;
    wire [63:0] g_dd;
    cdc_packet #(.WIDTH(64)) u_cdc_gate (
        .src_clk(gate_clk), .src_rst_n(gate_rst_n),
        .src_valid(g_valid), .src_ready(g_ready), .src_data(g_data),
        .dst_clk(clk), .dst_rst_n(rst_n),
        .dst_valid(g_dv), .dst_ready(g_dr), .dst_data(g_dd)
    );

    wire        w_dv;
    wire        w_dr;
    wire [63:0] w_dd;
    cdc_packet #(.WIDTH(64)) u_cdc_weather (
        .src_clk(weather_clk), .src_rst_n(weather_rst_n),
        .src_valid(w_valid), .src_ready(w_ready), .src_data(w_data),
        .dst_clk(clk), .dst_rst_n(rst_n),
        .dst_valid(w_dv), .dst_ready(w_dr), .dst_data(w_dd)
    );

    // -------------------------------------------------------------------------
    // 轮询节拍：自由运行的 8 状态计数器，任何输入变化都不阻塞
    // -------------------------------------------------------------------------
    reg [2:0] phase_r;
    assign phase      = phase_r;
    assign round_tick = (phase_r == 3'd7);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            phase_r <= 3'd0;
        else if (!warm_rst_n)
            phase_r <= 3'd0;
        else
            phase_r <= phase_r + 3'd1;
    end

    // -------------------------------------------------------------------------
    // 系统域暂存：CDC 来件先落地，phase 7 每轮提交一条
    // 闸机事件可能在一轮内连续到达，使用 4 深 FIFO，满则反压不丢事件
    // -------------------------------------------------------------------------
    localparam integer GQ = 4;
    reg        g_pend   [0:GQ-1];
    reg [63:0] g_word   [0:GQ-1];
    reg [2:0]  g_head, g_tail;
    wire       g_empty = (g_head == g_tail);
    wire       g_full  = (g_head == ((g_tail + 3'd1) % GQ));
    assign g_dr = !g_full;   // 背压：FIFO 满则令闸机域等待

    always @(posedge clk or negedge rst_n) begin : gate_fifo
        integer fi;
        if (!rst_n) begin
            g_head <= 3'd0;
            g_tail <= 3'd0;
            for (fi = 0; fi < GQ; fi = fi + 1) begin
                g_pend[fi] <= 1'b0;
                g_word[fi] <= 64'd0;
            end
        end else if (!warm_rst_n) begin
            g_head <= 3'd0;
            g_tail <= 3'd0;
            for (fi = 0; fi < GQ; fi = fi + 1)
                g_pend[fi] <= 1'b0;
        end else begin
            if (g_dv && !g_full) begin
                g_pend[g_tail] <= 1'b1;
                g_word[g_tail] <= g_dd;
                g_tail         <= (g_tail + 3'd1) % GQ;
            end
            // phase 7 提交队首一条并出队
            if (round_tick && !g_empty) begin
                g_pend[g_head] <= 1'b0;
                g_head         <= (g_head + 3'd1) % GQ;
            end
        end
    end

    // 气象事件两个包的装配（p1 -> p2）
    reg        w_pend1;
    reg        w_pend_evt;
    reg [63:0] w_p1;
    reg [63:0] w_p2;
    // 完整事件在 phase7 取走前反压；两包之间不反压，源端按 BFM 顺序发包
    assign w_dr = !w_pend_evt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_pend1    <= 1'b0;
            w_pend_evt <= 1'b0;
            w_p1       <= 64'd0;
            w_p2       <= 64'd0;
        end else if (!warm_rst_n) begin
            w_pend1    <= 1'b0;
            w_pend_evt <= 1'b0;
        end else if (w_dv && w_dr) begin
            if (!w_pend1) begin
                w_p1    <= w_dd;
                w_pend1 <= 1'b1;
            end else begin
                w_p2       <= w_dd;
                w_pend1    <= 1'b0;
                w_pend_evt <= 1'b1;
            end
        end else if (round_tick) begin
            w_pend_evt <= 1'b0;
        end
    end

    // 结算端输入只在 phase 7 采样，故 ready 在该拍给出
    assign bd_ready = round_tick & bd_valid;
    assign qu_ready = round_tick & qu_valid;
    assign cl_ready = round_tick & cl_valid;
    assign rc_ready = round_tick & rc_valid;

    reg [15:0] base_date;

    // -------------------------------------------------------------------------
    // 组合辅助：圆环区间重叠（s>=f 表示跨 0 刻度，即跨午夜告警）
    // -------------------------------------------------------------------------
    function interval_overlap;
        input [TIME_W-1:0] lo;
        input [TIME_W-1:0] hi;
        input [TIME_W-1:0] s;
        input [TIME_W-1:0] f;
        reg wrap_a;
        reg wrap_b;
        begin
            wrap_a = (lo >= hi);
            wrap_b = (s  >= f);
            if (!wrap_a && !wrap_b)
                interval_overlap = (lo < f) && (s < hi);
            else if (!wrap_a && wrap_b)
                interval_overlap = (lo < f) || (s < hi);
            else if (wrap_a && !wrap_b)
                interval_overlap = (s < hi) || (lo < f);
            else
                interval_overlap = 1'b1;
        end
    endfunction

    // 业务日绝对编号：时刻 [0,DAY_TICKS) 归基准日，之后每 DAY_TICKS 进一日
    function [15:0] bdate_of;
        input [TIME_W-1:0] t;
        reg [31:0] idx;
        begin
            idx      = (t + DAY_TICKS) / DAY_TICKS;
            bdate_of = base_date + idx[15:0] - 16'd1;
        end
    endfunction

    // -------------------------------------------------------------------------
    // 组合：每槽资格 = 已核实出勤（进+离）、未冻结、与同站点告警重叠
    // -------------------------------------------------------------------------
    reg slot_elig [0:N_SLOTS-1];
    always @(*) begin : elig_comb
        integer ci, cj;
        ci = 0;
        cj = 0;
        for (ci = 0; ci < N_SLOTS; ci = ci + 1) begin
            slot_elig[ci] = 1'b0;
            if (sl_exited[ci] && !sl_closed[ci]) begin
                for (cj = 0; cj < N_ALERTS; cj = cj + 1) begin
                    if (al_valid[cj] &&
                        al_station[cj] == sl_station[ci] &&
                        interval_overlap(sl_entry[ci], sl_exit[ci],
                                         al_start[cj], al_finish[cj]))
                        slot_elig[ci] = 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 主时序块
    // -------------------------------------------------------------------------
    integer si, sj, sk, sl;
    integer free_slot, found_slot, free_alert, free_quota, free_corr;
    integer grant_i;
    reg [15:0] look_rem;
    reg        look_known;
    reg [7:0]  g_st;
    reg [15:0] g_rd;
    reg [7:0]  g_sh;
    reg [23:0] g_mk;
    reg        g_edge;
    reg [7:0]  w_st;
    reg [15:0] w_id;
    reg [23:0] w_start, w_finish;
    reg [7:0]  w_sev;
    reg [3:0]  w_kind;
    reg [15:0] w_corr_rider;
    reg [7:0]  w_corr_shift;
    reg        rc_done;

    // 剩余名额：当前已锁定授权数（不含本轮 PENDING），限额缺失视为未知
    task calc_rem;
        input  [7:0]  st_in;
        input  [15:0] date_in;
        output [15:0] rem_out;
        output        known_out;
        integer m, c;
        begin
            c = 0;
            for (m = 0; m < N_SLOTS; m = m + 1) begin
                if ((sl_state[m] == ST_CLAIM || sl_state[m] == ST_LOCKED ||
                     sl_state[m] == ST_REDEEM) &&
                    sl_station[m] == st_in && sl_bdate[m] == date_in)
                    c = c + 1;
            end
            rem_out   = 16'd0;
            known_out = 1'b0;
            for (m = 0; m < N_QUOTA; m = m + 1) begin
                if (qt_valid[m] && qt_station[m] == st_in &&
                    qt_date[m] == date_in) begin
                    known_out = 1'b1;
                    if (qt_amount[m] >= c[15:0])
                        rem_out = qt_amount[m] - c[15:0];
                    else
                        rem_out = 16'd0; // 已展示授权不被收紧取消
                end
            end
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (si = 0; si < N_SLOTS; si = si + 1) begin
                sl_state[si]   <= ST_EMPTY;
                sl_used[si]    <= 1'b0;
                sl_exited[si]  <= 1'b0;
                sl_closed[si]  <= 1'b0;
                sl_corr[si]    <= 1'b0;
                sl_station[si] <= 8'd0;
                sl_rider[si]   <= 16'd0;
                sl_shift[si]   <= 8'd0;
                sl_entry[si]   <= {TIME_W{1'b0}};
                sl_exit[si]    <= {TIME_W{1'b0}};
                sl_bdate[si]   <= 16'd0;
                sl_gmark[si]   <= 16'd0;
            end
            for (si = 0; si < N_ALERTS; si = si + 1) begin
                al_valid[si]   <= 1'b0;
                al_station[si] <= 8'd0;
                al_id[si]      <= 16'd0;
                al_start[si]   <= {TIME_W{1'b0}};
                al_finish[si]  <= {TIME_W{1'b0}};
                al_sev[si]     <= 8'd0;
            end
            for (si = 0; si < N_QUOTA; si = si + 1) begin
                qt_valid[si]   <= 1'b0;
                qt_station[si] <= 8'd0;
                qt_date[si]    <= 16'd0;
                qt_amount[si]  <= 16'd0;
            end
            for (si = 0; si < N_CORR; si = si + 1) begin
                cq_valid[si]   <= 1'b0;
                cq_station[si] <= 8'd0;
                cq_rider[si]   <= 16'd0;
                cq_shift[si]   <= 8'd0;
            end
            // 基准业务日 100：时刻 [0,DAY_TICKS) 即业务日 100
            base_date   <= 16'd100;
            round_count <= 16'd0;
            nvm_err     <= 1'b0;
        end else if (!warm_rst_n) begin
            // 断电恢复：全部授权/告警/限额/更正表保留，仅节拍计数重启
            round_count <= 16'd0;
        end else begin
            nvm_err <= 1'b0;

            if (phase_r != 3'd7) begin
                // -----------------------------------------------------------
                // phase 0..6：扫描槽 phase_r，未展示资格按当前限额重判
                // -----------------------------------------------------------
                si = phase_r;
                if (sl_state[si] == ST_PENDING || sl_state[si] == ST_FULL) begin
                    if (slot_elig[si]) begin
                        calc_rem(sl_station[si], sl_bdate[si],
                                 look_rem, look_known);
                        if (look_known && look_rem > 16'd0)
                            sl_state[si] <= ST_PENDING; // 等 phase7 按号码授予
                        else
                            sl_state[si] <= ST_FULL;
                    end else begin
                        sl_state[si] <= ST_PENDING;    // 资格待核
                    end
                end
            end else begin
                // ===========================================================
                // phase 7：统一提交点
                // ===========================================================
                round_count <= round_count + 16'd1;

                // 解码闸机队首事件（FIFO 每轮提交一条，满则反压不丢） -------
                if (!g_empty) begin
                    g_st   = g_word[g_head][63:56];
                    g_mk   = g_word[g_head][55:32];
                    g_rd   = g_word[g_head][31:16];
                    g_sh   = g_word[g_head][15:8];
                    g_edge = g_word[g_head][7];

                    found_slot = -1;
                    for (si = 0; si < N_SLOTS; si = si + 1) begin
                        if (sl_station[si] == g_st &&
                            sl_rider[si]   == g_rd   &&
                            sl_shift[si]   == g_sh)
                            found_slot = si;
                    end

                    if (found_slot >= 0) begin
                        si = found_slot;
                        // 重发去重：同一沿已处理则不重复累计
                        if (g_edge && !sl_used[si]) begin
                            sl_used[si]  <= 1'b1;
                            sl_gmark[si] <= g_mk[15:0];
                            sl_entry[si] <= g_mk;
                        end else if (!g_edge && sl_used[si] &&
                                     !sl_exited[si]) begin
                            sl_exited[si] <= 1'b1;
                            sl_exit[si]   <= g_mk;
                            // 业务日由离站业务时刻决定，与电路收件日期无关
                            sl_bdate[si]  <= bdate_of(g_mk);
                            if (sl_state[si] == ST_EMPTY)
                                sl_state[si] <= ST_PENDING;
                        end
                    end else if (g_edge) begin
                        free_slot = -1;
                        for (si = 0; si < N_SLOTS; si = si + 1) begin
                            if (sl_state[si] == ST_EMPTY && free_slot < 0)
                                free_slot = si;
                        end
                        if (free_slot >= 0) begin
                            si            = free_slot;
                            sl_state[si]   <= ST_EMPTY;
                            sl_used[si]    <= 1'b1;
                            sl_exited[si]  <= 1'b0;
                            sl_closed[si]  <= 1'b0;
                            sl_corr[si]    <= 1'b0;
                            sl_station[si] <= g_st;
                            sl_rider[si]   <= g_rd;
                            sl_shift[si]   <= g_sh;
                            sl_entry[si]   <= g_mk;
                            sl_gmark[si]   <= g_mk[15:0];
                            sl_bdate[si]   <= bdate_of(g_mk);
                        end else begin
                            nvm_err <= 1'b1;
                        end
                    end
                end

                // 解码气象事件 ----------------------------------------------
                if (w_pend_evt) begin
                    w_st          = w_p1[63:56];
                    w_id          = w_p1[55:40];
                    w_start       = w_p1[39:16];
                    w_sev         = w_p1[15:8];
                    w_kind        = w_p1[7:4];
                    w_corr_rider  = w_p1[39:24];
                    w_corr_shift  = w_p1[15:8];

                    if (w_kind == 4'd2) begin
                        w_finish = w_p2[39:16];
                        free_alert  = -1;
                        found_slot  = -1;
                        for (sj = 0; sj < N_ALERTS; sj = sj + 1) begin
                            if (al_valid[sj] && al_station[sj] == w_st &&
                                al_id[sj] == w_id)
                                found_slot = sj;
                            if (!al_valid[sj] && free_alert < 0)
                                free_alert = sj;
                        end
                        // 重发去重：同 (站点,告警编号) 不重复累计
                        if (found_slot < 0 && free_alert >= 0) begin
                            sj             = free_alert;
                            al_valid[sj]   <= 1'b1;
                            al_station[sj] <= w_st;
                            al_id[sj]      <= w_id;
                            al_start[sj]   <= w_start;
                            al_finish[sj]  <= w_finish;
                            al_sev[sj]     <= w_sev;
                        end
                    end else if (w_kind == 4'd7) begin
                        // 迟到更正：定位受影响的既有班次
                        found_slot = -1;
                        for (si = 0; si < N_SLOTS; si = si + 1) begin
                            if (sl_station[si] == w_st &&
                                sl_rider[si]   == w_corr_rider &&
                                sl_shift[si]   == w_corr_shift)
                                found_slot = si;
                        end
                        if (found_slot >= 0 && sl_closed[found_slot]) begin
                            // 已完成上一日清单：只附待更正编号，不原地改写
                            si          = found_slot;
                            sl_corr[si] <= 1'b1;
                            free_corr = -1;
                            for (sk = 0; sk < N_CORR; sk = sk + 1) begin
                                if (!cq_valid[sk] && free_corr < 0)
                                    free_corr = sk;
                            end
                            if (free_corr >= 0) begin
                                sk             = free_corr;
                                cq_valid[sk]   <= 1'b1;
                                cq_station[sk] <= w_st;
                                cq_rider[sk]   <= w_corr_rider;
                                cq_shift[sk]   <= w_corr_shift;
                            end else begin
                                nvm_err <= 1'b1;
                            end
                        end
                    end
                end

                // 限额更新（同键覆盖，可收紧也可放松） ------------------------
                if (qu_valid) begin
                    free_quota = -1;
                    found_slot = -1;
                    for (sk = 0; sk < N_QUOTA; sk = sk + 1) begin
                        if (qt_valid[sk] && qt_station[sk] == qu_station &&
                            qt_date[sk] == qu_date)
                            found_slot = sk;
                        if (!qt_valid[sk] && free_quota < 0)
                            free_quota = sk;
                    end
                    if (found_slot >= 0)
                        qt_amount[found_slot] <= qu_amount;
                    else if (free_quota >= 0) begin
                        sk             = free_quota;
                        qt_valid[sk]   <= 1'b1;
                        qt_station[sk] <= qu_station;
                        qt_date[sk]    <= qu_date;
                        qt_amount[sk]  <= qu_amount;
                    end else begin
                        nvm_err <= 1'b1;
                    end
                end

                // 日期边界：早于新业务日的班次冻结为已结账清单 ----------------
                if (bd_valid) begin
                    base_date <= bd_date;
                    for (si = 0; si < N_SLOTS; si = si + 1) begin
                        if (sl_state[si] != ST_EMPTY &&
                            sl_bdate[si] < bd_date)
                            sl_closed[si] <= 1'b1;
                    end
                end

                // 提示确认(5) / 领取确认(6) ----------------------------------
                if (cl_valid) begin
                    for (si = 0; si < N_SLOTS; si = si + 1) begin
                        if (sl_station[si] == cl_station &&
                            sl_rider[si]   == cl_rider) begin
                            if (cl_op == 4'd5 &&
                                (sl_state[si] == ST_CLAIM ||
                                 sl_state[si] == ST_LOCKED))
                                sl_state[si] <= ST_LOCKED;
                            else if (cl_op == 4'd6 &&
                                (sl_state[si] == ST_CLAIM ||
                                 sl_state[si] == ST_LOCKED))
                                sl_state[si] <= ST_REDEEM;
                        end
                    end
                end

                // 核对：办理队首一条待更正编号 --------------------------------
                if (rc_valid) begin
                    rc_done = 1'b0;
                    for (sk = 0; sk < N_CORR; sk = sk + 1) begin
                        if (cq_valid[sk] && !rc_done) begin
                            rc_done       = 1'b1;
                            for (si = 0; si < N_SLOTS; si = si + 1) begin
                                if (sl_station[si] == cq_station[sk] &&
                                    sl_rider[si]   == cq_rider[sk] &&
                                    sl_shift[si]   == cq_shift[sk])
                                    sl_corr[si] <= 1'b0;
                            end
                            cq_valid[sk] <= 1'b0;
                            for (sl = sk + 1; sl < N_CORR; sl = sl + 1) begin
                                cq_valid[sl-1]   <= cq_valid[sl];
                                cq_station[sl-1] <= cq_station[sl];
                                cq_rider[sl-1]   <= cq_rider[sl];
                                cq_shift[sl-1]   <= cq_shift[sl];
                            end
                            cq_valid[N_CORR-1] <= 1'b0;
                        end
                    end
                end

                // 槽 7 的重判（槽 0..6 已在各自相位处理） ---------------------
                if (sl_state[7] == ST_PENDING || sl_state[7] == ST_FULL) begin
                    if (slot_elig[7]) begin
                        calc_rem(sl_station[7], sl_bdate[7],
                                 look_rem, look_known);
                        if (!(look_known && look_rem > 16'd0))
                            sl_state[7] <= ST_FULL;
                    end else begin
                        sl_state[7] <= ST_PENDING;
                    end
                end

                // 本轮授予仲裁：在合格的未展示班次中取骑手号码最小者，
                // 每轮最多授予一名 -> 同站点/业务日剩余名额在跨轮间自然生效，
                // 杜绝同一轮因非阻塞赋值未更新而超额授予。
                grant_i = -1;
                for (si = 0; si < N_SLOTS; si = si + 1) begin
                    if (sl_state[si] == ST_PENDING && slot_elig[si] &&
                        !sl_closed[si] &&
                        (grant_i < 0 || sl_rider[si] < sl_rider[grant_i]))
                        grant_i = si;
                end
                if (grant_i >= 0) begin
                    si = grant_i;
                    calc_rem(sl_station[si], sl_bdate[si],
                             look_rem, look_known);
                    if (look_known && look_rem > 16'd0)
                        sl_state[si] <= ST_CLAIM; // 展示即锁定
                    else
                        sl_state[si] <= ST_FULL;  // 名额已满
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 授权查询端口（组合读，保留全部 N_SLOTS 班）
    // -------------------------------------------------------------------------
    always @(*) begin
        if (q_index <= (N_SLOTS - 1)) begin
            q_state   = sl_state[q_index];
            q_corr    = sl_corr[q_index];
            q_station = sl_station[q_index];
            q_rider   = sl_rider[q_index];
            q_bdate   = sl_bdate[q_index];
            q_shift   = sl_shift[q_index];
        end else begin
            q_state   = ST_EMPTY;
            q_corr    = 1'b0;
            q_station = 8'd0;
            q_rider   = 16'd0;
            q_bdate   = 16'd0;
            q_shift   = 8'd0;
        end
    end

    assign corr_head_valid   = cq_valid[0];
    assign corr_head_station = cq_station[0];
    assign corr_head_rider   = cq_rider[0];
    assign corr_head_shift   = cq_shift[0];

    // =========================================================================
    // 跨时钟域 64 位包格式
    //
    // 闸机包 g_data（单包/事件）:
    //   [63:56] 站点  [55:32] 业务时刻(24b)  [31:16] 骑手
    //   [15:8]  班次  [7] 沿(1=进站,0=离站)  [6:0] 保留
    //
    // 气象事件 w_data（两包/事件，源域包间须撤销 valid 至少一个源时钟）:
    //   包1 [63:56]站点 [55:40]告警编号 [39:16]开始刻度 [15:8]严重级
    //       [7:4]=类型(2=告警,7=迟到更正) [3:0]保留
    //     类型7 时 [39:24]改载受影响骑手、[15:8]改载班次
    //   包2 类型2: [39:16]=结束刻度（开始>=结束表示跨 0 刻度即跨午夜）
    //       类型7: 全 0（编号引用已在包1给出）
    //
    // 授权状态机 ST_*:
    //   EMPTY(空槽) -> PENDING(资格待核) -> FULL(名额已满)
    //                -> CLAIM(可领取,展示即锁定) -> LOCKED(提示已确认待领取)
    //                -> REDEEM(已兑现,不可撤销)
    //   PENDING/FULL 每轮按当前限额与告警重叠重判；CLAIM 及之后不受限额收紧影响。
    // =========================================================================

endmodule
